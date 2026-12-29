//! Telling what kind of transmission a signal is, without decoding its contents: a short
//! capture of the whole band is taken apart into channels, and each is compared with
//! what the known systems send in the open: synchronisation words, symbol rates, cyclic
//! prefixes, frequency-correction bursts. What fits nothing is reported as unknown, with
//! what was measured.

use std::f64::consts::PI;

use num_complex::Complex;
use rustfft::FftPlanner;

use crate::bandplan;
use crate::classify::{self, Reason};
use crate::demod::Mode;
use crate::ft8::worker::{DIALS, FT4_DIALS};

type C32 = Complex<f32>;

/// Kinds of transmission told apart. The UI names them in its own language, by index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Kind {
    Unknown,
    FmBroadcast,
    Nfm,
    Am,
    Ssb,
    Cw,
    Carrier,
    Rtty,
    Psk31,
    Ft8,
    Ft4,
    Dmr,
    P25,
    Ysf,
    DStar,
    Nxdn,
    Dpmr,
    M17,
    Tetra,
    Pocsag,
    Ais,
    Packet,
    Acars,
    Vdl2,
    Radiosonde,
    LoRa,
    Ook,
    AdsB,
    Gsm,
    Umts,
    Lte,
    Nr,
    Dab,
    DvbT,
    /// Frequency-shift data of no known system.
    Fsk,
    /// Phase- or amplitude-modulated data carrier of no known system.
    PskQam,
}

pub const KINDS: usize = Kind::PskQam as usize + 1;

/// What was found on a stretch of the band (Hz, in the capture's frequencies).
#[derive(Clone, Debug, PartialEq)]
pub struct Identity {
    pub kind: Kind,
    /// The system's own marks were found; otherwise only its shape or place fits.
    pub certain: bool,
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub snr_db: f32,
    /// Symbol rate measured on data of no known system (Bd).
    pub baud: Option<f64>,
}

impl Identity {
    pub fn center_hz(&self) -> f64 {
        (self.lo_hz + self.hi_hz) / 2.0
    }
    pub fn width_hz(&self) -> f64 {
        self.hi_hz - self.lo_hz
    }
}

/// A stretch of the received band, held as its spectrum so that any channel of it can be
/// taken out at any rate cheaply.
pub struct Capture {
    bins: Vec<C32>,
    rate: f64,
    /// Receiver frequency of the middle, and what to add for the radio frequency.
    center_hz: f64,
    lo_hz: f64,
    planner: std::cell::RefCell<FftPlanner<f32>>,
}

/// Largest size up to `n` made of the factors 2, 3 and 5, quick to transform.
fn smooth_size(n: usize) -> usize {
    (1..=n)
        .rev()
        .find(|&k| {
            let mut k = k;
            for p in [2, 3, 5] {
                while k % p == 0 {
                    k /= p;
                }
            }
            k == 1
        })
        .unwrap_or(1)
}

impl Capture {
    /// `lo_hz`: converter offset, added for the radio frequency the band plan knows.
    pub fn new(mut samples: Vec<C32>, rate: f64, center_hz: f64, lo_hz: f64) -> Self {
        samples.truncate(smooth_size(samples.len()));
        let n = samples.len();
        let mut planner = FftPlanner::new();
        planner.plan_fft_forward(n).process(&mut samples);
        let scale = 1.0 / n as f32;
        for x in &mut samples {
            *x *= scale;
        }
        Self { bins: samples, rate, center_hz, lo_hz, planner: planner.into() }
    }

    fn bin_hz(&self) -> f64 {
        self.rate / self.bins.len() as f64
    }

    /// Part of the band the receiver passes well.
    fn edges(&self) -> (f64, f64) {
        (self.center_hz - self.rate * 0.48, self.center_hz + self.rate * 0.48)
    }

    fn holds(&self, lo: f64, hi: f64) -> bool {
        let (a, b) = self.edges();
        lo >= a && hi <= b
    }

    /// Radio frequency of a receiver frequency.
    fn rf(&self, hz: f64) -> f64 {
        hz + self.lo_hz
    }

    /// Bin of a receiver frequency, as an offset from the middle.
    fn bin(&self, hz: f64) -> i64 {
        ((hz - self.center_hz) / self.bin_hz()).round() as i64
    }

    fn at(&self, bin: i64) -> C32 {
        let n = self.bins.len() as i64;
        if bin.abs() >= n / 2 { C32::default() } else { self.bins[bin.rem_euclid(n) as usize] }
    }

    /// The signal around `hz` at (almost exactly) `out_rate`, through a filter given as
    /// the gain at each offset (Hz) up to `reach`.
    fn shaped(&self, hz: f64, out_rate: f64, reach: f64, gain: impl Fn(f64) -> f64) -> Vec<C32> {
        let bin_hz = self.bin_hz();
        let m = ((out_rate / bin_hz).round() as usize).max(2);
        let middle = self.bin(hz);
        let h = ((reach / bin_hz) as i64).min(m as i64 / 2 - 1).max(0);
        let mut out = vec![C32::default(); m];
        for j in -h..=h {
            out[j.rem_euclid(m as i64) as usize] = self.at(middle + j) * gain(j as f64 * bin_hz) as f32;
        }
        self.planner.borrow_mut().plan_fft_inverse(m).process(&mut out);
        out
    }

    /// The channel `half` Hz either side of `hz`, its edges rounded off.
    fn channel(&self, hz: f64, out_rate: f64, half: f64) -> Vec<C32> {
        self.shaped(hz, out_rate, half, |f| {
            let x = (f.abs() / half - 0.85) / 0.15;
            if x <= 0.0 { 1.0 } else { 0.5 + 0.5 * (PI * x.min(1.0)).cos() }
        })
    }

    /// Power in steps of `step` Hz from `lo` to `hi`.
    fn power(&self, lo: f64, hi: f64, step: f64) -> Vec<f64> {
        let count = ((hi - lo) / step).round().max(1.0) as usize;
        (0..count)
            .map(|k| {
                let a = self.bin(lo + k as f64 * step);
                let b = self.bin(lo + (k + 1) as f64 * step).max(a + 1);
                (a..b).map(|i| self.at(i).norm_sqr() as f64).sum::<f64>() / (b - a) as f64
            })
            .collect()
    }
}

fn percentile(values: &[f64], share: f64) -> f64 {
    let mut v = values.to_vec();
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[((v.len() - 1) as f64 * share) as usize]
}

/// The signal near `hz`, measured finely: (low edge, high edge, SNR as a power ratio).
fn outline(cap: &Capture, hz: f64, width_hz: f64) -> Option<(f64, f64, f64)> {
    let step = (width_hz / 100.0).clamp(20.0, 2e3).max(cap.bin_hz() * 4.0);
    let reach = width_hz / 2.0 + (width_hz * 1.5).max(20e3);
    let (a, b) = cap.edges();
    let (from, to) = ((hz - reach).max(a), (hz + reach).min(b));
    if to - from < 20.0 * step || !(from..to).contains(&hz) {
        return None;
    }
    let raw = cap.power(from, to, step);
    let n = raw.len();
    let p: Vec<f64> = (0..n).map(|i| raw[i.saturating_sub(1)..(i + 2).min(n)].iter().sum::<f64>() / ((i + 2).min(n) - i.saturating_sub(1)) as f64).collect();
    let noise = percentile(&p, 0.2).max(1e-30);
    let index = |f: f64| (((f - from) / step) as usize).min(n - 1);
    let slack = width_hz / 2.0 + step;
    let peak = (index(hz - slack)..=index(hz + slack)).max_by(|&i, &j| p[i].total_cmp(&p[j]))?;
    // The receiver's own clicks and window skirts lie 40 dB under a strong signal.
    let limit = (noise * 4.0).max(p[peak] * 1e-4);
    if p[peak] < noise * 6.0 {
        return None;
    }
    let gap = ((600.0f64).max(width_hz * 0.05) / step) as usize + 1;
    let (mut lo, mut hi) = (peak, peak);
    let mut i = peak;
    while i > 0 && lo - i <= gap {
        i -= 1;
        if p[i] > limit {
            lo = i;
        }
    }
    i = peak;
    while i + 1 < n && i - hi <= gap {
        i += 1;
        if p[i] > limit {
            hi = i;
        }
    }
    // The band holding 99 % of it, a carrier standing out left aside: beside it an AM
    // station's sidebands would not count.
    let near = |k: usize| k.abs_diff(peak) <= 2;
    let rest: f64 = (lo..=hi).filter(|&k| !near(k)).map(|k| raw[k]).sum();
    let all: f64 = raw[lo..=hi].iter().sum();
    let raw: Vec<f64> = if rest > all * 1e-3 { (0..n).map(|k| if near(k) { raw[k].min(rest / (hi - lo + 1) as f64) } else { raw[k] }).collect() } else { raw };
    let total: f64 = raw[lo..=hi].iter().sum();
    let (mut run, mut first, mut last) = (0.0, lo, hi);
    for k in lo..=hi {
        if run < total * 0.005 {
            first = k;
        }
        run += raw[k];
        if run >= total * 0.995 {
            last = k;
            break;
        }
    }
    let mean = all / (last - first + 1) as f64;
    Some((from + first as f64 * step, from + (last + 1) as f64 * step, mean / noise))
}

/// Which samples belong to a transmission: the power smoothed over `window` samples
/// stands near its highest level.
fn active(x: &[C32], window: usize) -> Vec<bool> {
    let w = window.max(1);
    let mut sum = 0.0f64;
    let mut smooth = Vec::with_capacity(x.len());
    for i in 0..x.len() {
        sum += x[i].norm_sqr() as f64;
        if i >= w {
            sum -= x[i - w].norm_sqr() as f64;
        }
        smooth.push(sum / w as f64);
    }
    let level = percentile(&smooth.iter().copied().step_by(w.max(4)).collect::<Vec<_>>(), 0.97);
    (0..x.len()).map(|i| smooth[(i + w / 2).min(x.len() - 1)] > level * 0.25).collect()
}

/// Variation of the amplitude while on, `guard` samples away from the edges of bursts,
/// relative to its mean.
fn evenness(x: &[C32], on: &[bool], guard: usize) -> f32 {
    let steady: Vec<f32> = (guard..x.len().saturating_sub(guard)).filter(|&i| on[i] && on[i - guard] && on[i + guard]).map(|i| x[i].norm()).collect();
    let count = steady.len().max(1) as f32;
    let mean = steady.iter().sum::<f32>() / count;
    (steady.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / count).sqrt() / mean.max(1e-30)
}

/// Instantaneous frequency (Hz) where the signal is on, zero elsewhere.
fn discriminate(x: &[C32], on: &[bool], rate: f64) -> Vec<f32> {
    let k = (rate / (2.0 * PI)) as f32;
    (0..x.len()).map(|i| if i > 0 && on[i] && on[i - 1] { (x[i] * x[i - 1].conj()).arg() * k } else { 0.0 }).collect()
}

fn boxcar(x: &[f32], len: usize) -> Vec<f32> {
    let len = len.max(1);
    let mut sum = 0.0f64;
    (0..x.len())
        .map(|i| {
            sum += x[i] as f64;
            if i >= len {
                sum -= x[i - len] as f64;
            }
            (sum / len as f64) as f32
        })
        .collect()
}

/// Places where `pattern` (one value per symbol, `sps` samples apart) is seen in `d`,
/// whatever its scale, offset or polarity.
fn find_pattern(d: &[f32], sps: usize, pattern: &[f32], threshold: f32) -> Vec<usize> {
    let n = pattern.len();
    if d.len() <= n * sps {
        return Vec::new();
    }
    let mean = pattern.iter().sum::<f32>() / n as f32;
    let p: Vec<f32> = pattern.iter().map(|v| v - mean).collect();
    let pp: f32 = p.iter().map(|v| v * v).sum();
    let mut hits: Vec<(usize, f32)> = Vec::new();
    for s in 0..d.len() - (n - 1) * sps {
        let (mut sx, mut sxx, mut sxp) = (0.0f32, 0.0f32, 0.0f32);
        for (k, pk) in p.iter().enumerate() {
            let v = d[s + k * sps];
            sx += v;
            sxx += v * v;
            sxp += v * pk;
        }
        let var = sxx - sx * sx / n as f32;
        // Symbols of real systems deviate by hundreds of hertz.
        if var < n as f32 * 100.0 * 100.0 {
            continue;
        }
        let r = sxp.abs() / (var * pp).sqrt();
        if r >= threshold {
            match hits.last_mut() {
                Some(h) if s - h.0 < sps * 2 => {
                    if r > h.1 {
                        *h = (s, r);
                    }
                }
                _ => hits.push((s, r)),
            }
        }
    }
    hits.into_iter().map(|h| h.0).collect()
}

/// Whether the places keep a beat of `period` samples: most of the periods in the
/// `length` samples on the air have one at the same moment. Short words also turn up by
/// chance in data and speech, but not in step.
fn in_step(hits: &[usize], period: usize, length: usize) -> bool {
    let best = hits
        .iter()
        .map(|&a| {
            let near = |b: usize| {
                let d = (b + period - a % period) % period;
                d <= 1 || d >= period - 1
            };
            hits.iter().filter(|&&b| near(b)).count()
        })
        .max()
        .unwrap_or(0);
    best >= 4 && best * 10 >= length / period * 6
}

/// Four-level symbols of a hex string: 01 = +3, 00 = +1, 10 = −1, 11 = −3.
fn dibits(hex: &str) -> Vec<f32> {
    hex.chars()
        .flat_map(|c| {
            let v = c.to_digit(16).unwrap_or(0);
            [v >> 2, v & 3]
        })
        .map(|d| [1.0, 3.0, -1.0, -3.0][d as usize])
        .collect()
}

fn bits(text: &str) -> Vec<f32> {
    text.chars().map(|c| if c == '1' { 1.0 } else { -1.0 }).collect()
}

fn hex_bits(hex: &str) -> Vec<f32> {
    hex.chars().flat_map(|c| bits(&format!("{:04b}", c.to_digit(16).unwrap_or(0)))).collect()
}

/// A system recognised by its synchronisation word.
struct Sync {
    kind: Kind,
    baud: f64,
    /// Half of the channel to look in (Hz).
    half: f64,
    patterns: Vec<Vec<f32>>,
    /// Short words must come back after this many symbols to count.
    period: Option<usize>,
}

fn sync_words() -> Vec<Sync> {
    let sync = |kind, baud, half, patterns, period| Sync { kind, baud, half, patterns, period };
    // AIS: training bits and the start flag as they are sent, a change of tone for every 0.
    let mut level = 1.0;
    let ais = "0101010101010101".chars().chain("01111110".chars()).map(|b| {
        if b == '0' {
            level = -level;
        }
        level
    });
    let ais: Vec<f32> = ais.collect();
    vec![
        // Base voice and data, handset voice and data; each voice word is a data word inverted.
        sync(Kind::Dmr, 4800.0, 6.5e3, vec![dibits("755FD7DF75F7"), dibits("7F7D5DD57DFD"), dibits("5D577F7757FF"), dibits("7DFFD5F55D5F")], None),
        sync(Kind::P25, 4800.0, 6.5e3, vec![dibits("5575F5FF77FF")], None),
        sync(Kind::Ysf, 4800.0, 6.5e3, vec![dibits("D471C9634D")], None),
        sync(Kind::DStar, 4800.0, 4e3, vec![bits("101010101011010001101000"), bits("1010101010101010111011001010000")], None),
        sync(Kind::Dpmr, 2400.0, 3.4e3, vec![dibits("57FF5F75D577")], None),
        sync(Kind::Nxdn, 2400.0, 3.4e3, vec![dibits("CDF59")], Some(192)),
        sync(Kind::Nxdn, 4800.0, 6.5e3, vec![dibits("CDF59")], Some(192)),
        sync(Kind::M17, 4800.0, 5.5e3, vec![dibits("FF5D")], Some(192)),
        sync(Kind::Radiosonde, 4800.0, 5.5e3, vec![bits("0000100001101101010100111000100001000100011010010100100000011111")], None),
        sync(Kind::Pocsag, 1200.0, 8e3, vec![hex_bits("7CD215D8")], None),
        sync(Kind::Pocsag, 512.0, 8e3, vec![hex_bits("7CD215D8")], None),
        sync(Kind::Pocsag, 2400.0, 8e3, vec![hex_bits("7CD215D8")], None),
        sync(Kind::Ais, 9600.0, 9e3, vec![ais], None),
    ]
}

fn find_sync(cap: &Capture, hz: f64) -> Option<Kind> {
    for s in sync_words() {
        if s.kind == Kind::Ais && !(156.0e6..163.0e6).contains(&cap.rf(hz)) {
            continue;
        }
        let sps = (38_400.0 / s.baud).ceil();
        let rate = s.baud * sps;
        let x = cap.channel(hz, rate, s.half);
        let on = active(&x, sps as usize);
        let d = boxcar(&discriminate(&x, &on, rate), (sps as usize / 2).max(2));
        for p in &s.patterns {
            // A short word is let through easily, as its beat is checked too.
            let hits = find_pattern(&d, sps as usize, p, if s.period.is_some() || p.len() >= 24 { 0.90 } else { 0.92 });
            let found = match s.period {
                Some(symbols) => in_step(&hits, symbols * sps as usize, on.iter().filter(|v| **v).count()),
                None => !hits.is_empty(),
            };
            // A pager's or voice's sound may hold the word by chance, but not on symbols that
            // follow one another at the system's exact rate.
            if found {
                let steps: Vec<f32> = d.windows(3).map(|w| (w[2] - w[0]) * (w[2] - w[0])).collect();
                if line_at(cap, &steps, rate, s.baud) > if s.kind == Kind::Ais { 25.0 } else { 60.0 } {
                    return Some(s.kind);
                }
            }
        }
    }
    None
}

/// Strongest line in the spectrum of `y` between `from` and `to` Hz: its frequency and how
/// far it stands over the median there (power ratio).
fn line(cap: &Capture, y: &[f32], rate: f64, from: f64, to: f64) -> (f64, f64) {
    let n = smooth_size(y.len());
    if n < 256 {
        return (0.0, 0.0);
    }
    let mean = y[..n].iter().sum::<f32>() / n as f32;
    let mut buf: Vec<C32> = y[..n].iter().map(|v| C32::new(v - mean, 0.0)).collect();
    cap.planner.borrow_mut().plan_fft_forward(n).process(&mut buf);
    let bin = rate / n as f64;
    let (a, b) = (((from / bin) as usize).max(2), ((to / bin) as usize).min(n / 2 - 1));
    if b < a + 32 {
        return (0.0, 0.0);
    }
    let p: Vec<f64> = buf[a..=b].iter().map(|z| z.norm_sqr() as f64).collect();
    let top = (0..p.len()).max_by(|&i, &j| p[i].total_cmp(&p[j])).unwrap_or(0);
    ((a + top) as f64 * bin, p[top] / percentile(&p, 0.5).max(1e-30))
}

/// How far a line at `hz` in the spectrum of `y` stands over its neighbourhood.
fn line_at(cap: &Capture, y: &[f32], rate: f64, hz: f64) -> f64 {
    let (f, ratio) = line(cap, y, rate, hz * 0.9, hz * 1.1);
    if (f - hz).abs() <= hz * 5e-4 + 2.0 * rate / y.len() as f64 { ratio } else { 0.0 }
}

/// Root-raised-cosine gain at `f` Hz.
fn rrc(f: f64, baud: f64, beta: f64) -> f64 {
    let x = f.abs() / baud;
    let (a, b) = ((1.0 - beta) / 2.0, (1.0 + beta) / 2.0);
    if x <= a { 1.0 } else if x >= b { 0.0 } else { (0.5 + 0.5 * (PI * (x - a) / beta).cos()).sqrt() }
}

/// Whether the signal is differential PSK of `order` phases at `baud`: the amplitude
/// pulses at the symbol rate, and the phase steps, multiplied out, all agree.
fn is_dpsk(cap: &Capture, hz: f64, baud: f64, beta: f64, order: i32) -> bool {
    const SPS: usize = 4;
    let rate = baud * SPS as f64;
    let x = cap.shaped(hz, rate, baud * (1.0 + beta) / 2.0, |f| rrc(f, baud, beta));
    let on = active(&x, SPS * 4);
    // Best sampling instant: where the phase steps agree best.
    let agreement = |phase: usize| {
        let (mut sum, mut count) = (Complex::<f64>::default(), 0usize);
        let mut i = phase + SPS;
        while i < x.len() {
            if on[i] && on[i - SPS] {
                let d = x[i] * x[i - SPS].conj();
                let u = Complex::new(d.re as f64, d.im as f64) / (d.norm() as f64).max(1e-30);
                sum += u.powi(order);
                count += 1;
            }
            i += SPS;
        }
        if count < 100 { 0.0 } else { sum.norm() / count as f64 * (count as f64 / (count as f64 + 300.0)) }
    };
    let scores: Vec<f64> = (0..SPS).map(agreement).collect();
    let best = scores.iter().copied().fold(0.0, f64::max);
    let worst = scores.iter().copied().fold(1.0, f64::min);
    // A steady carrier agrees at every instant; symbols only in the middle of each.
    best > 0.35 && worst < best * 0.6
}

/// Audio-frequency data on an FM or AM carrier: two tones around a middle at 1200 Bd or
/// so. Returns the share of the time spent close to either tone.
fn two_tones(audio: &[f32], rate: f64, low: f64, high: f64) -> f64 {
    let middle = (low + high) / 2.0;
    let half = (high - low) / 2.0;
    // Down to the middle between the tones, then the instantaneous frequency.
    let base: Vec<C32> = audio
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let a = -2.0 * PI * middle * i as f64 / rate;
            C32::new(a.cos() as f32, a.sin() as f32) * v
        })
        .collect();
    let len = (rate / middle / 1.0).round() as usize;
    let re = boxcar(&base.iter().map(|z| z.re).collect::<Vec<_>>(), len);
    let im = boxcar(&base.iter().map(|z| z.im).collect::<Vec<_>>(), len);
    let z: Vec<C32> = re.iter().zip(&im).map(|(&a, &b)| C32::new(a, b)).collect();
    let on = active(&z, len);
    let f = boxcar(&discriminate(&z, &on, rate), len / 2);
    let (mut lo, mut hi, mut all) = (0usize, 0usize, 0usize);
    for (v, on) in f.iter().zip(&on) {
        if *on {
            all += 1;
            let v = *v as f64;
            if (v + half).abs() < half * 0.4 {
                lo += 1;
            } else if (v - half).abs() < half * 0.4 {
                hi += 1;
            }
        }
    }
    // Both tones must be used; the flags before a packet hold one seven times as long.
    if all < (rate * 0.05) as usize || lo.min(hi) * 14 < lo.max(hi) { 0.0 } else { (lo + hi) as f64 / all as f64 }
}

/// LoRa: chirps sweeping the whole channel. Multiplied by the opposite chirp, those of
/// the preamble turn into the same steady tone again and again.
fn is_lora(cap: &Capture, hz: f64, bandwidth: f64) -> bool {
    let x = cap.channel(hz, bandwidth, bandwidth * 0.55);
    (7..=12).any(|sf| {
        let n = 1usize << sf;
        let fft = cap.planner.borrow_mut().plan_fft_forward(n);
        let chirp: Vec<C32> = (0..n)
            .map(|i| {
                let a = -PI * (i * i) as f64 / n as f64 + PI * i as f64;
                C32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let (mut run, mut last) = (0, usize::MAX);
        for w in x.chunks_exact(n) {
            let mut buf: Vec<C32> = w.iter().zip(&chirp).map(|(a, b)| a * b).collect();
            fft.process(&mut buf);
            let total: f32 = buf.iter().map(|z| z.norm_sqr()).sum();
            let top = (0..n).max_by(|&i, &j| buf[i].norm_sqr().total_cmp(&buf[j].norm_sqr())).unwrap_or(0);
            let near: f32 = [n - 1, 0, 1].iter().map(|o| buf[(top + o) % n].norm_sqr()).sum();
            let same = last != usize::MAX && [0, 1, n - 1].contains(&((top + n - last) % n));
            run = if near > total * 0.5 && same { run + 1 } else { 0 };
            last = top;
            if run >= 4 {
                return true;
            }
        }
        false
    })
}

/// Names the signal seen near `hz` (receiver frequency), about `width_hz` wide. None if
/// it is not on the air during the capture.
pub fn identify(cap: &Capture, hz: f64, width_hz: f64) -> Option<Identity> {
    let (lo, hi, snr) = outline(cap, hz, width_hz)?;
    let (center, width) = ((lo + hi) / 2.0, hi - lo);
    let rf = cap.rf(center);
    let mhz = rf / 1e6;
    let result = |kind, certain, baud| Some(Identity { kind, certain, lo_hz: lo, hi_hz: hi, snr_db: 10.0 * (snr as f32).log10(), baud });
    let hint = bandplan::hint(rf);

    // Broadcast FM: constant amplitude, and the 19 kHz stereo pilot in the sound.
    if hint == Some(Mode::Wfm) {
        // On the channel, not on whichever fragment of the station was seen.
        let channel = Mode::Wfm.round_to_channel(rf) - cap.lo_hz;
        let rate = 240e3;
        let x = cap.channel(channel, rate, 100e3);
        let on = active(&x, 32);
        let d = discriminate(&x, &on, rate);
        let pilot = line_at(cap, &d, rate, 19e3) > 100.0;
        if pilot || width > 30e3 {
            return Some(Identity { kind: Kind::FmBroadcast, certain: pilot, lo_hz: channel - 90e3, hi_hz: channel + 90e3, snr_db: 10.0 * (snr as f32).log10(), baud: None });
        }
    }

    // FT8 and FT4 have their agreed places.
    for (kind, dials) in [(Kind::Ft8, DIALS), (Kind::Ft4, FT4_DIALS)] {
        if width < 3.2e3 && dials.iter().any(|d| lo >= d.0 - cap.lo_hz && hi <= d.0 - cap.lo_hz + 3.1e3) {
            return result(kind, false, None);
        }
    }

    // Short-range devices: LoRa chirps, on-off keyed remotes and sensors.
    let ism = (433.0..434.9).contains(&mhz) || (863.0..870.5).contains(&mhz) || (314.5..315.5).contains(&mhz);
    if ism && width > 30e3 {
        for bw in [125e3, 250e3] {
            if width < bw * 1.6 && cap.holds(center - bw * 0.6, center + bw * 0.6) && is_lora(cap, center, bw) {
                return result(Kind::LoRa, true, None);
            }
        }
    }

    if width > 32e3 {
        return wide(cap, center, width, mhz).map_or_else(|| result(Kind::Unknown, false, None), |(kind, certain, baud)| result(kind, certain, baud));
    }

    // Nothing narrow is sent in the mobile networks' bands: pieces of something wider.
    if cellular(mhz) {
        return result(Kind::Unknown, false, None);
    }

    // Narrow channels.
    let broadcast = hint == Some(Mode::Wfm);
    if width > 1.5e3 && mhz > 25.0 && !broadcast {
        if let Some(kind) = find_sync(cap, center) {
            return result(kind, true, None);
        }
        if width > 9e3 {
            if is_dpsk(cap, center, 18e3, 0.35, 4) {
                return result(Kind::Tetra, true, None);
            }
            if (136.0..137.1).contains(&mhz) && is_dpsk(cap, center, 10.5e3, 0.6, 8) {
                return result(Kind::Vdl2, true, None);
            }
        }
    }
    // Packet radio: two tones in the sound of an FM channel. Taken wider than it looks,
    // as the flags before a packet fill only part of its width.
    if (3e3..20e3).contains(&width) && mhz > 25.0 && !broadcast {
        let rate = 48e3;
        let x = cap.channel(center, rate, 9e3);
        let on = active(&x, 24);
        let sound = discriminate(&x, &on, rate);
        if evenness(&x, &on, 48) < 0.2 + 0.7 / (snr as f32).sqrt() && two_tones(&boxcar(&sound, 6), rate, 1200.0, 2200.0) > 0.6 {
            return result(Kind::Packet, true, None);
        }
    }
    let rate = if width < 2.5e3 { 12e3 } else if width < 14e3 { 48e3 } else { 96e3 };
    let x = cap.channel(center, rate, (width * 0.6).max(200.0));
    let on = active(&x, (rate / 2e3) as usize);
    let cv = evenness(&x, &on, (rate / 1e3) as usize);
    let constant = cv < 0.15 + 0.7 / (snr as f32).sqrt();
    let duty = on.iter().filter(|v| **v).count() as f64 / on.len().max(1) as f64;

    if ism && duty < 0.85 {
        // Pulses between 0.1 and 5 ms long.
        let (mut runs, mut len) = (0usize, 0usize);
        let mut total = 0usize;
        for &v in &on {
            if v {
                len += 1;
            } else if len > 0 {
                let ms = len as f64 / rate * 1e3;
                total += 1;
                runs += usize::from((0.1..5.0).contains(&ms));
                len = 0;
            }
        }
        if runs >= 12 && runs * 10 >= total * 8 {
            return result(Kind::Ook, false, None);
        }
    }

    if constant && width > 2.5e3 && !broadcast {
        let d = discriminate(&x, &on, rate);
        // Data: the tone changes come at multiples of one symbol time.
        let smooth = boxcar(&d, ((rate / width) as usize).max(2));
        let steps: Vec<f32> = smooth.windows(3).map(|w| (w[2] - w[0]) * (w[2] - w[0])).collect();
        let top = steps.iter().copied().fold(0.0f32, f32::max);
        let steps: Vec<f32> = steps.iter().map(|v| v.min(top * 0.3)).collect();
        let (baud, ratio) = line(cap, &steps, rate, 900.0, (width * 1.3).min(rate * 0.45));
        if ratio > 400.0 {
            return result(Kind::Fsk, true, Some(baud));
        }
    }
    if (129.0..137.0).contains(&mhz) && !constant {
        let envelope: Vec<f32> = x.iter().map(|z| z.norm()).collect();
        let mean = envelope.iter().sum::<f32>() / envelope.len() as f32;
        let audio: Vec<f32> = envelope.iter().zip(&on).map(|(v, on)| if *on { v - mean } else { 0.0 }).collect();
        if two_tones(&audio, rate, 1200.0, 2400.0) > 0.6 {
            return result(Kind::Acars, true, None);
        }
    }

    // Analogue and narrow keyed modes: the same measurements a click makes.
    // Rates at which the 0.4 s that `measure` needs is a round number of spectra.
    let rate: f64 = if width < 4e3 { 20_480.0 } else { 81_920.0 };
    let half = (rate * 0.49).min(center - cap.edges().0).min(cap.edges().1 - center);
    let x = cap.channel(center, rate, half);
    let Some(c) = classify::classify_samples(&x, rate, rf, width, None) else { return result(Kind::Unknown, false, None) };
    let bare = c.reasons.contains(&Reason::NarrowCarrier) && !c.reasons.contains(&Reason::Keyed);
    let (kind, certain) = match c.mode {
        _ if bare && width > 1.2e3 && hint == Some(Mode::Am) => (Kind::Am, false),
        _ if bare => (Kind::Carrier, true),
        // A station in a quiet moment, its pilot too weak to see.
        _ if broadcast => if constant { (Kind::FmBroadcast, false) } else { (Kind::Unknown, false) },
        Mode::Nfm if constant => (Kind::Nfm, true),
        Mode::Am if c.confidence >= 0.8 && (mhz < 30.0 || (108.0..144.0).contains(&mhz) || (225.0..400.0).contains(&mhz)) => (Kind::Am, true),
        Mode::Cw if keyed_modes(mhz) => (Kind::Cw, c.confidence >= 0.8),
        Mode::Rtty if keyed_modes(mhz) => (Kind::Rtty, true),
        Mode::Psk if keyed_modes(mhz) => (Kind::Psk31, true),
        // Speech without a carrier has no mark of its own; only where it is customary.
        Mode::Usb | Mode::Lsb if width > 1.2e3 && matches!(hint, Some(Mode::Usb | Mode::Lsb)) => (Kind::Ssb, false),
        _ => (Kind::Unknown, false),
    };
    result(kind, certain, None)
}

/// Where Morse, RTTY and PSK31 are really sent: short wave and the amateur bands. A
/// flickering spur elsewhere can look like any of them.
fn keyed_modes(mhz: f64) -> bool {
    mhz < 30.0 || [(50.0, 54.0), (144.0, 148.0), (430.0, 440.0), (1240.0, 1300.0), (2300.0, 2450.0), (10_368.0, 10_370.0), (10_489.0, 10_500.0)].iter().any(|b| (b.0..b.1).contains(&mhz))
}

/// Downlinks of the mobile telephone networks.
fn cellular(mhz: f64) -> bool {
    mhz > 690.0 && !(862.0..921.0).contains(&mhz) && !(2300.0..2400.0).contains(&mhz) && allotted(Kind::Lte, mhz)
}

/// Signals wider than a voice channel that are not broadcast FM.
fn wide(cap: &Capture, center: f64, width: f64, mhz: f64) -> Option<(Kind, bool, Option<f64>)> {
    let gsm_band = (921.0..960.0).contains(&mhz) || (1805.0..1880.0).contains(&mhz);
    if width > cap.rate * 0.45 {
        return None;
    }
    // Symbol clock in the amplitude: phase- or amplitude-modulated data.
    let rate = (width * 3.0).min(cap.rate * 0.95);
    let x = cap.channel(center, rate, width * 0.7);
    let on = active(&x, 64);
    let power: Vec<f32> = x.iter().zip(&on).map(|(z, on)| if *on { z.norm_sqr() } else { 0.0 }).collect();
    let mean = power.iter().sum::<f32>() / power.len() as f32;
    let capped: Vec<f32> = power.iter().map(|v| v.min(4.0 * mean)).collect();
    let (baud, ratio) = line(cap, &capped, rate, width * 0.5, (width * 1.1).min(rate * 0.49));
    if ratio > 400.0 && !cellular(mhz) {
        return Some((Kind::PskQam, true, Some(baud)));
    }
    let d = discriminate(&x, &on, rate);
    let steps: Vec<f32> = d.windows(2).map(|w| (w[1] - w[0]).abs()).collect();
    let (baud, ratio) = line(cap, &steps, rate, width * 0.15, (width * 1.1).min(rate * 0.49));
    if ratio > 400.0 && !cellular(mhz) {
        return Some((Kind::Fsk, true, Some(baud)));
    }
    (gsm_band && (120e3..320e3).contains(&width)).then_some((Kind::Gsm, false, None))
}

/// Systems that fill megahertz of band, or whose marks lie on a known raster: found on
/// their own, as such signals can hide the noise floor a spectrum search needs.
pub fn identify_wide(cap: &Capture) -> Vec<Identity> {
    let mut found = ofdm(cap);
    found.extend(gsm(cap));
    found.extend(adsb(cap));
    found
}

/// Whether a wide system is used at all around `mhz`. A chance resemblance in the
/// interference of an empty band must not pass for one.
fn allotted(kind: Kind, mhz: f64) -> bool {
    let within = |bands: &[(f64, f64)]| bands.iter().any(|b| (b.0..b.1).contains(&mhz));
    match kind {
        Kind::Dab => within(&[(174.0, 240.0), (1452.0, 1492.0)]),
        Kind::DvbT => within(&[(174.0, 230.0), (470.0, 862.0)]),
        Kind::Umts => within(&[(869.0, 894.0), (925.0, 960.0), (1930.0, 1990.0), (2110.0, 2170.0)]),
        // Mobile bands reach from 450 MHz up, broadcasting and radio navigation aside.
        Kind::Lte | Kind::Nr => within(&[(450.0, 470.0), (617.0, 960.0), (1427.0, 1518.0), (1710.0, 2200.0), (2300.0, 2400.0), (2496.0, 2690.0), (3300.0, 4200.0), (4400.0, 5000.0)]),
        _ => true,
    }
}

/// OFDM systems repeat the end of every symbol before it, so the signal resembles itself
/// one useful symbol time later; UMTS and 5G likewise have marks of their own. Looked for
/// in slices of the band, neighbours of the same kind are joined.
fn ofdm(cap: &Capture) -> Vec<Identity> {
    const SLICE: f64 = 500e3;
    const STEP: f64 = 25.0;
    // (kind, time to the copy in seconds, least resemblance)
    const LAGS: &[(Kind, f64, f64)] = &[
        (Kind::Dab, 1e-3, 0.06),
        (Kind::Lte, 1.0 / 15e3, 0.02),
        (Kind::Nr, 1.0 / 30e3, 0.02),
        (Kind::DvbT, 896e-6, 0.015),
        (Kind::DvbT, 224e-6, 0.015),
        (Kind::DvbT, 1792e-6, 0.015),
        (Kind::DvbT, 3584e-6, 0.015),
        // The same pilot in every 10 ms frame.
        (Kind::Umts, 10e-3, 0.04),
    ];
    let (from, to) = cap.edges();
    let slices = ((to - from) / SLICE) as usize;
    let mut kinds: Vec<Option<Kind>> = Vec::new();
    let mut levels = Vec::new();
    for s in 0..slices {
        let lo = from + s as f64 * SLICE;
        let mut p = cap.power(lo, lo + SLICE, STEP);
        // Carriers standing out would resemble themselves at any time.
        let cut = percentile(&p, 0.5) * 6.0;
        for v in &mut p {
            *v = v.min(cut);
        }
        let total: f64 = p.iter().sum::<f64>().max(1e-30);
        levels.push(total / p.len() as f64);
        let resemblance = |lag: f64| {
            let turn = Complex::from_polar(1.0, 2.0 * PI * STEP * lag);
            let mut w = Complex::new(1.0, 0.0);
            let mut sum = Complex::<f64>::default();
            for v in &p {
                sum += w * *v;
                w *= turn;
            }
            sum.norm() / total
        };
        let best = LAGS
            .iter()
            .filter(|(kind, ..)| allotted(*kind, cap.rf(lo + SLICE / 2.0) / 1e6))
            .map(|&(kind, lag, least)| {
                let aside = [0.90, 0.93, 0.96, 1.04, 1.07, 1.10].map(|k| resemblance(lag * k)).into_iter().fold(0.0, f64::max);
                (kind, resemblance(lag) - 1.5 * aside, least)
            })
            .filter(|(_, r, least)| r > least)
            .map(|(kind, ..)| kind)
            .next();
        kinds.push(best);
    }
    let floor = percentile(&levels, 0.1).max(1e-30);
    let mut found: Vec<Identity> = Vec::new();
    let mut s = 0;
    while s < slices {
        let Some(kind) = kinds[s] else {
            s += 1;
            continue;
        };
        let start = s;
        let mut end = s;
        // A slice in between may have failed; a step in level is another transmitter.
        while s < slices && s <= end + 2 {
            if kinds[s] == Some(kind) {
                if (levels[s] / levels[end]).log10().abs() > 1.0 {
                    break;
                }
                end = s;
            }
            s += 1;
        }
        s = end + 1;
        let least = match kind {
            Kind::Dab => 2,
            Kind::Umts => 4,
            Kind::DvbT => 6,
            _ => 2,
        };
        if end + 1 - start < least {
            continue;
        }
        let level = levels[start..=end].iter().sum::<f64>() / (end + 1 - start) as f64;
        found.push(Identity {
            kind,
            certain: true,
            lo_hz: from + start as f64 * SLICE,
            hi_hz: from + (end + 1) as f64 * SLICE,
            snr_db: 10.0 * (level / floor).log10() as f32,
            baud: None,
        });
    }
    // LTE's pilots return every 10 ms as well: UMTS is told by its 3.84 million chips a
    // second, looked for wherever anything was found.
    let mut umts: Vec<(f64, f64)> = Vec::new();
    let rate = (cap.rate * 0.96).min(12e6);
    if rate > 8e6 {
        let mut hz = from + 2.5e6;
        while hz <= to - 2.5e6 {
            let here = |i: &Identity| (i.lo_hz - 1e6..i.hi_hz + 1e6).contains(&hz);
            if allotted(Kind::Umts, cap.rf(hz) / 1e6) && found.iter().any(here) {
                let power: Vec<f32> = cap.channel(hz, rate, 2.6e6).iter().map(|z| z.norm_sqr()).collect();
                let chips = line_at(cap, &power, rate, 3.84e6);
                match umts.last_mut() {
                    _ if chips < 60.0 => {}
                    Some(last) if hz - last.0 < 4e6 => {
                        if chips > last.1 {
                            *last = (hz, chips);
                        }
                    }
                    _ => umts.push((hz, chips)),
                }
            }
            hz += SLICE;
        }
    }
    for i in found.iter_mut().filter(|i| i.kind == Kind::Umts) {
        (i.kind, i.certain) = (Kind::Lte, false);
    }
    for (hz, _) in umts {
        let (lo, hi) = (hz - 2.4e6, hz + 2.4e6);
        let snr_db = found.iter().filter(|i| i.hi_hz > lo && i.lo_hz < hi).map(|i| i.snr_db).fold(0.0, f32::max);
        // What was found there before keeps only the parts outside.
        found = found
            .iter()
            .flat_map(|i| [Identity { hi_hz: i.hi_hz.min(lo), ..i.clone() }, Identity { lo_hz: i.lo_hz.max(hi), ..i.clone() }])
            .filter(|i| i.width_hz() >= 1.4e6)
            .collect();
        found.push(Identity { kind: Kind::Umts, certain: true, lo_hz: lo, hi_hz: hi, snr_db, baud: None });
    }
    found.sort_by(|a, b| a.lo_hz.total_cmp(&b.lo_hz));
    let mut joined: Vec<Identity> = Vec::new();
    for i in found {
        match joined.last_mut() {
            Some(last) if last.kind == i.kind && i.lo_hz - last.hi_hz < 1.5e6 && (i.snr_db - last.snr_db).abs() < 10.0 => {
                last.hi_hz = i.hi_hz;
                last.certain |= i.certain;
                last.snr_db = last.snr_db.max(i.snr_db);
            }
            _ => joined.push(i),
        }
    }
    joined
}

/// GSM: base stations send a plain tone, a quarter of the bit rate above the carrier, for
/// one time slot in every tenth frame.
fn gsm(cap: &Capture) -> Vec<Identity> {
    const BITS: f64 = 1_625_000.0 / 6.0;
    const FRAME: f64 = 1250.0;
    let mut found = Vec::new();
    let (from, to) = cap.edges();
    let first = ((cap.rf(from) + 100e3) / 200e3).ceil() as i64;
    let last = ((cap.rf(to) - 100e3) / 200e3).floor() as i64;
    for k in first..=last {
        let rf = k as f64 * 200e3;
        if !((925e6..=960e6).contains(&rf) || (1805e6..=1880e6).contains(&rf)) {
            continue;
        }
        let hz = rf - cap.lo_hz;
        let x = cap.channel(hz, BITS, 100e3);
        const LEN: usize = 120;
        let step: Vec<C32> = x.windows(2).map(|w| w[1] * w[0].conj()).collect();
        let (mut sum, mut power) = (Complex::<f64>::default(), 0.0f64);
        let mut hits: Vec<usize> = Vec::new();
        for i in 0..step.len() {
            let z = |j: usize| Complex::new(step[j].re as f64, step[j].im as f64);
            sum += z(i);
            power += z(i).norm();
            if i >= LEN {
                sum -= z(i - LEN);
                power -= z(i - LEN).norm();
                // The angle leaves the receiver's crystal ±10 kHz.
                if sum.norm() > 0.93 * power && (sum.arg() - PI / 2.0).abs() < 0.25 && hits.last().is_none_or(|h| i - h > 1000) {
                    hits.push(i);
                }
            }
        }
        // Ten frames apart, or eleven over the end of a multiframe.
        let regular = hits.windows(2).filter(|w| [10.0, 11.0].iter().any(|k| ((w[1] - w[0]) as f64 - k * FRAME).abs() < 25.0)).count();
        if regular >= 2 {
            let p = cap.power(hz - 100e3, hz + 100e3, 1e3);
            let floor = percentile(&cap.power(from, to, 10e3), 0.05).max(1e-30);
            let level = p.iter().sum::<f64>() / p.len() as f64;
            found.push(Identity { kind: Kind::Gsm, certain: true, lo_hz: hz - 100e3, hi_hz: hz + 100e3, snr_db: 10.0 * (level / floor).log10() as f32, baud: None });
        }
    }
    found
}

/// Aircraft position reports on 1090 MHz: pulses with a fixed preamble and a checksum.
fn adsb(cap: &Capture) -> Vec<Identity> {
    let hz = 1090e6 - cap.lo_hz;
    if !cap.holds(hz - 1e6, hz + 1e6) {
        return Vec::new();
    }
    const SPS: usize = 2;
    let x = cap.channel(hz, 4e6, 1.6e6);
    let m: Vec<f32> = x.iter().map(|z| z.norm_sqr()).collect();
    // Two samples per half-microsecond chip at 4 MS/s.
    let chip = |s: usize, k: usize| m[s + k * SPS] + m[s + k * SPS + 1];
    const CHIPS: usize = 16 + 224;
    let mut s = 0;
    while s + CHIPS * SPS + 2 < m.len() {
        let high = [0, 2, 7, 9].map(|k| chip(s, k)).into_iter().fold(f32::INFINITY, f32::min);
        let low = [1, 3, 4, 5, 6, 8, 10, 11, 12, 13, 14, 15].map(|k| chip(s, k)).into_iter().fold(0.0, f32::max);
        if high > 2.0 * low {
            let mut crc = 0u32;
            let mut kind = 0u32;
            for bit in 0..112 {
                let one = chip(s, 16 + 2 * bit) > chip(s, 17 + 2 * bit);
                if bit < 5 {
                    kind = kind << 1 | u32::from(one);
                }
                let out = crc >> 23 & 1;
                crc = (crc << 1 | u32::from(one)) & 0xFF_FFFF;
                if out == 1 {
                    crc ^= 0xFF_F409;
                }
            }
            if crc == 0 && matches!(kind, 17 | 18) {
                return vec![Identity { kind: Kind::AdsB, certain: true, lo_hz: hz - 1e6, hi_hz: hz + 1e6, snr_db: 10.0 * (high / low.max(1e-30)).log10(), baud: None }];
            }
        }
        s += 1;
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 2.4e6;

    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn gauss(&mut self) -> f64 {
            (-2.0 * self.next().max(1e-12).ln()).sqrt() * (2.0 * PI * self.next()).cos()
        }
        fn pick(&mut self, of: &[f32]) -> f32 {
            of[(self.next() * of.len() as f64) as usize]
        }
    }

    /// `seconds` of noise with `signal(t)` on it; `density`: noise power in 1 Hz.
    fn band(seconds: f64, rate: f64, density: f64, mut signal: impl FnMut(f64) -> Complex<f64>) -> Vec<C32> {
        let mut rng = Rng(0x1234_5678_9abc);
        let level = (density * rate / 2.0).sqrt();
        (0..(seconds * rate) as usize)
            .map(|i| {
                let z = signal(i as f64 / rate) + Complex::new(rng.gauss(), rng.gauss()) * level;
                C32::new(z.re as f32, z.im as f32)
            })
            .collect()
    }

    /// FM with one of `symbols` at a time at `baud`, ±1 deviating by `unit` Hz.
    fn fsk(symbols: Vec<f32>, baud: f64, unit: f64, offset: f64) -> impl FnMut(f64) -> Complex<f64> {
        let (mut phase, mut last, mut smooth) = (0.0, 0.0, 0.0);
        move |t| {
            let v = symbols.get((t * baud) as usize).copied().unwrap_or(0.0) as f64;
            let dt = t - last;
            last = t;
            smooth += (v - smooth) * (dt * baud * 6.0).min(1.0);
            phase += 2.0 * PI * (smooth * unit + offset) * dt;
            Complex::from_polar(1.0, phase)
        }
    }

    fn named(samples: Vec<C32>, rate: f64, center: f64, offset: f64, width: f64) -> Option<Identity> {
        identify(&Capture::new(samples, rate, center, 0.0), center + offset, width)
    }

    /// Random symbols with `word` put in every `period`.
    fn frames(word: &[f32], period: usize, count: usize, of: &[f32]) -> Vec<f32> {
        let mut rng = Rng(99);
        (0..count).map(|i| if i % period < word.len() { word[i % period] } else { rng.pick(of) }).collect()
    }

    #[test]
    fn sync_words_name_the_system() {
        const FOUR: [f32; 4] = [-3.0, -1.0, 1.0, 3.0];
        const TWO: [f32; 2] = [-1.0, 1.0];
        let cases: Vec<(Kind, Vec<f32>, usize, f64, f64, &[f32], f64)> = vec![
            (Kind::Dmr, dibits("DFF57D75DF5D"), 144, 4800.0, 648.0, &FOUR, 439.1e6),
            (Kind::P25, dibits("5575F5FF77FF"), 864, 4800.0, 600.0, &FOUR, 450.1e6),
            (Kind::Ysf, dibits("D471C9634D"), 480, 4800.0, 900.0, &FOUR, 439.1e6),
            (Kind::Nxdn, dibits("CDF59"), 192, 2400.0, 350.0, &FOUR, 450.1e6),
            (Kind::Dpmr, dibits("57FF5F75D577"), 480, 2400.0, 350.0, &FOUR, 446.1e6),
            (Kind::M17, dibits("FF5D"), 192, 4800.0, 800.0, &FOUR, 439.1e6),
            (Kind::DStar, bits("101010101011010001101000"), 2016, 4800.0, 1200.0, &TWO, 439.1e6),
            (Kind::Pocsag, hex_bits("7CD215D8"), 544, 1200.0, 4500.0, &TWO, 466.1e6),
            (Kind::Radiosonde, bits("0000100001101101010100111000100001000100011010010100100000011111"), 2400, 4800.0, 2400.0, &TWO, 403.1e6),
        ];
        for (kind, word, period, baud, unit, of, center) in cases {
            let symbols = frames(&word, period, (baud * 1.2) as usize, of);
            // 700 Hz off tune, about 17 dB in the channel.
            let samples = band(1.1, RATE, 1.6e-6, fsk(symbols, baud, unit, 200_700.0));
            let got = named(samples, RATE, center, 200e3, 10e3).expect("signal");
            assert_eq!((got.kind, got.certain), (kind, true), "{got:?}");
        }
    }

    #[test]
    fn unknown_data_and_voice_are_not_given_a_system() {
        let mut rng = Rng(5);
        let symbols: Vec<f32> = (0..9000).map(|_| rng.pick(&[-1.0, 1.0])).collect();
        let got = named(band(1.0, RATE, 1e-6, fsk(symbols, 6000.0, 2500.0, 200e3)), RATE, 450.1e6, 200e3, 12e3).unwrap();
        assert_eq!(got.kind, Kind::Fsk, "{got:?}");
        assert!((got.baud.unwrap() - 6000.0).abs() < 20.0, "{got:?}");

        // A voice: harmonics of a moving pitch, in FM.
        let mut phase = 0.0;
        let mut last = 0.0;
        let voice = |t: f64| (1..12).map(|k| (2.0 * PI * k as f64 * (130.0 * t + 1.5 * (3.0 * t).sin())).sin() / k as f64).sum::<f64>() * (0.6 + 0.4 * (9.0 * t).sin());
        let samples = band(1.0, RATE, 1e-6, |t| {
            phase += 2.0 * PI * (voice(t) * 1800.0 + 200e3) * (t - last);
            last = t;
            Complex::from_polar(1.0, phase)
        });
        let got = named(samples, RATE, 145.3e6, 200e3, 10e3).unwrap();
        assert_eq!(got.kind, Kind::Nfm, "{got:?}");

        let am = band(1.0, RATE, 1e-6, |t| Complex::from_polar(1.0 + 0.35 * voice(t).clamp(-2.0, 2.0), 2.0 * PI * 200e3 * t));
        let got = named(am, RATE, 124.8e6, 200e3, 6e3).unwrap();
        assert_eq!(got.kind, Kind::Am, "{got:?}");

        let carrier = band(1.0, RATE, 1e-6, |t| Complex::from_polar(0.3, 2.0 * PI * 200e3 * t));
        assert_eq!(named(carrier, RATE, 450.1e6, 200e3, 2e3).unwrap().kind, Kind::Carrier);
        // Noise alone, and a hump of filtered noise.
        assert_eq!(named(band(0.5, RATE, 1e-6, |_| Complex::default()), RATE, 450.1e6, 200e3, 10e3), None);
        let mut rng = Rng(77);
        let mut z = Complex::<f64>::default();
        let hump = band(1.0, RATE, 1e-7, |t| {
            z += (Complex::new(rng.gauss(), rng.gauss()) - z) * 0.02;
            z * Complex::from_polar(20.0, 2.0 * PI * 200e3 * t)
        });
        assert_eq!(named(hump, RATE, 450.1e6, 200e3, 15e3).unwrap().kind, Kind::Unknown);
    }

    #[test]
    fn phase_modulated_channels() {
        // π/4-DQPSK at 18 kBd, shaped by a raised cosine over 8 symbols.
        let mut rng = Rng(3);
        let mut angle = 0.0f64;
        let symbols: Vec<Complex<f64>> = (0..24_000)
            .map(|_| {
                angle += PI / 4.0 * rng.pick(&[1.0, 3.0, -1.0, -3.0]) as f64;
                Complex::from_polar(1.0, angle)
            })
            .collect();
        let pulse = |x: f64, beta: f64| {
            let sinc = if x.abs() < 1e-9 { 1.0 } else { (PI * x).sin() / (PI * x) };
            let d = 1.0 - (2.0 * beta * x).powi(2);
            if d.abs() < 1e-6 { sinc * PI / 4.0 } else { sinc * (PI * beta * x).cos() / d }
        };
        let rate = 1.2e6;
        let shaped = |t: f64, baud: f64| {
            let p = t * baud;
            let k = p as i64;
            (k - 3..=k + 4).filter_map(|i| symbols.get(i as usize).map(|s| s * pulse(p - i as f64, 0.35))).sum::<Complex<f64>>()
        };
        let tetra = band(1.0, rate, 1e-6, |t| shaped(t, 18e3) * Complex::from_polar(1.0, 2.0 * PI * 200_400.0 * t));
        let got = named(tetra, rate, 390.1e6, 200e3, 22e3).unwrap();
        assert_eq!((got.kind, got.certain), (Kind::Tetra, true), "{got:?}");
        // The same at another rate and wider: a data carrier, with its rate.
        let other = band(0.3, rate, 1e-7, |t| shaped(t, 66e3) * Complex::from_polar(1.0, 2.0 * PI * 200e3 * t));
        let got = named(other, rate, 350.1e6, 200e3, 70e3).unwrap();
        assert_eq!(got.kind, Kind::PskQam, "{got:?}");
        assert!((got.baud.unwrap() - 66e3).abs() < 100.0, "{got:?}");
    }

    /// OFDM of `carriers` around the middle; `size` is the useful time in samples.
    fn ofdm_signal(count: usize, size: usize, prefix: usize, carriers: usize) -> Vec<C32> {
        let mut rng = Rng(11);
        let fft = FftPlanner::new().plan_fft_inverse(size);
        let mut out = Vec::new();
        while out.len() < count {
            let mut buf = vec![C32::default(); size];
            for k in 1..=carriers / 2 {
                for i in [k, size - k] {
                    buf[i] = C32::new(rng.pick(&[-1.0, 1.0]), rng.pick(&[-1.0, 1.0]));
                }
            }
            fft.process(&mut buf);
            out.extend_from_slice(&buf[size - prefix..]);
            out.extend_from_slice(&buf);
        }
        let mean = out.iter().map(|z| z.norm_sqr()).sum::<f32>() / out.len() as f32;
        let level = (mean * 0.05).sqrt();
        out.iter().map(|z| z + C32::new(rng.gauss() as f32, rng.gauss() as f32) * level).collect()
    }

    #[test]
    fn wide_systems_by_their_repetition() {
        // LTE of 5 MHz in 7.68 MS/s; DAB in 2.048 MS/s; DVB-T 8K in 64/7 MS/s.
        let cases = [(Kind::Lte, 800e6, 7.68e6, 512, 36, 300), (Kind::Dab, 225e6, 2.048e6, 2048, 504, 1536), (Kind::DvbT, 600e6, 64e6 / 7.0, 8192, 1024, 6816)];
        for (kind, center, rate, size, prefix, carriers) in cases {
            let samples = ofdm_signal((rate * 0.3) as usize, size, prefix, carriers);
            let got = identify_wide(&Capture::new(samples, rate, center, 0.0));
            assert_eq!(got.iter().map(|i| i.kind).collect::<Vec<_>>(), [kind], "{got:?}");
        }
        assert!(identify_wide(&Capture::new(band(0.4, RATE, 1e-6, |_| Complex::default()), RATE, 947e6, 0.0)).is_empty());
    }

    #[test]
    fn gsm_by_its_tone_bursts() {
        const BITS: f64 = 1_625_000.0 / 6.0;
        let mut rng = Rng(8);
        let data: Vec<f64> = (0..200_000).map(|_| rng.pick(&[-1.0, 1.0]) as f64).collect();
        let (mut phase, mut last) = (0.0, 0.0);
        let samples = band(0.5, RATE, 1e-7, |t| {
            let bit = (t * BITS) as usize;
            // Slot 0 of every tenth frame is the plain tone.
            let tone = bit / 1250 % 51 % 10 == 0 && bit % 1250 < 148;
            let v = if tone { 1.0 } else { data[bit] };
            phase += 2.0 * PI * (v * BITS / 4.0 + 403e3) * (t - last);
            last = t;
            Complex::from_polar(1.0, phase)
        });
        let got = identify_wide(&Capture::new(samples, RATE, 947e6, 0.0));
        assert_eq!(got.len(), 1, "{got:?}");
        assert_eq!(got[0].kind, Kind::Gsm);
        assert!((got[0].center_hz() - 947.4e6).abs() < 1.0);
    }

    #[test]
    fn lora_and_remotes() {
        // Up-chirps of SF 9 at 125 kHz: eight for the preamble, then data.
        let mut rng = Rng(21);
        let shift: Vec<f64> = (0..400).map(|i| if i % 60 < 8 { 0.0 } else { rng.next() }).collect();
        let (mut phase, mut last) = (0.0, 0.0);
        let lora = band(0.8, 1.2e6, 1e-7, |t| {
            let p = t * 125e3 / 512.0;
            let f = ((p.fract() + shift[p as usize]).fract() - 0.5) * 125e3;
            phase += 2.0 * PI * (f + 201e3) * (t - last);
            last = t;
            Complex::from_polar(1.0, phase)
        });
        let got = named(lora, 1.2e6, 868.1e6, 200e3, 120e3).unwrap();
        assert_eq!((got.kind, got.certain), (Kind::LoRa, true), "{got:?}");
        let mut rng = Rng(22);
        let keys: Vec<bool> = (0..4000).map(|i| i % 4 == 0 || (i % 4 < 3 && rng.next() > 0.5)).collect();
        let ook = band(0.8, 1.2e6, 1e-7, |t| if keys[(t / 400e-6) as usize] { Complex::from_polar(1.0, 2.0 * PI * 200e3 * t) } else { Complex::default() });
        let got = named(ook, 1.2e6, 433.72e6, 200e3, 6e3).unwrap();
        assert_eq!(got.kind, Kind::Ook, "{got:?}");
    }

    #[test]
    fn packet_radio() {
        let sound = crate::aprs::tests::sound(&crate::aprs::tests::example(), 1.2e6, 1.0);
        // The whole packet, and only the flags before it (heard on 144.8 MHz for 0.7 s).
        for (seconds, start) in [(0.9, 0.1), (0.45, 0.2)] {
            let mut phase = 0.0;
            // 2 kHz off tune.
            let samples = band(seconds, 1.2e6, 2e-6, |t| match sound.get(((t - start) * 1.2e6).max(0.0) as usize).filter(|_| t > start) {
                Some(&v) => {
                    phase += 2.0 * PI * (v as f64 * 3e3 + 202e3) / 1.2e6;
                    Complex::from_polar(1.0, phase)
                }
                None => Complex::default(),
            });
            let got = named(samples, 1.2e6, 144.6e6, 200e3, 12e3).unwrap();
            assert_eq!((got.kind, got.certain), (Kind::Packet, true), "{got:?}");
        }
    }

    #[test]
    fn aircraft_report() {
        // A published example message.
        let hex = "8D4840D6202CC371C32CE0576098";
        let chips: Vec<u8> = [1u8, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0]
            .into_iter()
            .chain(hex_bits(hex).into_iter().flat_map(|b| if b > 0.0 { [1, 0] } else { [0, 1] }))
            .collect();
        let samples = band(0.05, 4e6, 1e-9, |t| {
            let k = ((t - 0.01) * 2e6 + 1e-3).floor();
            Complex::new(if k >= 0.0 { chips.get(k as usize).copied().unwrap_or(0) as f64 } else { 0.0 }, 0.0)
        });
        let got = identify_wide(&Capture::new(samples, 4e6, 1090e6, 0.0));
        assert_eq!(got.iter().map(|i| i.kind).collect::<Vec<_>>(), [Kind::AdsB]);
    }
}
