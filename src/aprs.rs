//! APRS: packets of 1200 Bd AFSK (1200/2200 Hz) on an FM channel, decoded in the
//! background like FT8, independently of the listening frequency.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::demod::{Chain, ChainConfig, Mode};
use crate::source::Block;

/// Usual APRS frequencies (Hz).
pub const CHANNELS: &[(f64, &str)] = &[(144.8e6, "Europe"), (145.825e6, "ISS"), (144.39e6, "N. America"), (145.175e6, "Australia"), (144.64e6, "China")];
/// Width of the FM channel.
pub const CHANNEL_WIDTH_HZ: f64 = 12.5e3;

const BAUD: f64 = 1200.0;
const MARK_HZ: f64 = 1200.0;
const SPACE_HZ: f64 = 2200.0;
const AUDIO_RATE: f64 = 48e3;
/// Relative weights of the two tones tried side by side: transmitters and receivers with
/// and without emphasis make one of them several times the stronger.
const WEIGHTS: [f32; 9] = [0.35, 0.5, 0.7, 0.85, 1.0, 1.2, 1.5, 2.0, 2.8];
/// Pull of a tone change on the bit clock.
const CLOCK_PULL: f64 = 0.3;
/// The same frame found by another slicer within this time is the same transmission.
const SAME_S: f64 = 1.0;
const KEEP_PACKETS: usize = 500;

/// Frame check of AX.25; 0xF0B8 over a whole intact frame.
fn crc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xFFFF, |c, &b| (0..8).fold(c ^ b as u16, |c, _| if c & 1 == 1 { c >> 1 ^ 0x8408 } else { c >> 1 }))
}

/// Strength of one tone over the last bit or so.
struct Tone {
    window: Vec<(f32, f32)>,
}

impl Tone {
    fn new(hz: f64, len: usize) -> Self {
        let shape = |i: usize| 0.6 - 0.4 * (2.0 * PI * (i as f64 + 0.5) / len as f64).cos();
        let mut w: Vec<(f64, f64, f64)> = (0..len)
            .map(|i| {
                let a = 2.0 * PI * hz * i as f64 / AUDIO_RATE;
                (shape(i), a.cos(), a.sin())
            })
            .collect();
        let total: f64 = w.iter().map(|x| x.0).sum();
        // No answer to a constant: a transmitter off frequency shifts the sound's zero.
        let (c, s) = w.iter().fold((0.0, 0.0), |m, x| (m.0 + x.0 * x.1, m.1 + x.0 * x.2));
        for x in &mut w {
            (x.1, x.2) = (x.0 * (x.1 - c / total), x.0 * (x.2 - s / total));
        }
        Self { window: w.iter().map(|x| (x.1 as f32, x.2 as f32)).collect() }
    }

    fn strength(&self, audio: &[f32]) -> f32 {
        let (mut c, mut s) = (0.0, 0.0);
        for (v, w) in audio.iter().zip(&self.window) {
            c += v * w.0;
            s += v * w.1;
        }
        c.hypot(s)
    }
}

/// One decision level: bit clock, NRZI and HDLC framing.
#[derive(Default)]
struct Slicer {
    weight: f32,
    level: bool,
    clock: f64,
    last: bool,
    /// The last eight bits, for the flags.
    recent: u8,
    ones: u32,
    inside: bool,
    bits: Vec<bool>,
}

impl Slicer {
    fn push(&mut self, level: bool) -> Option<Vec<u8>> {
        let step = BAUD / AUDIO_RATE;
        if level != self.level {
            self.level = level;
            // Changes belong at the turn of the clock, bits are read half-way.
            let error = if self.clock > 0.5 { self.clock - 1.0 } else { self.clock };
            self.clock -= error * CLOCK_PULL;
        }
        let before = self.clock;
        self.clock += step;
        let read = before < 0.5 && self.clock >= 0.5;
        if self.clock >= 1.0 {
            self.clock -= 1.0;
        }
        if !read {
            return None;
        }
        let bit = level == self.last;
        self.last = level;
        self.bit(bit)
    }

    fn bit(&mut self, bit: bool) -> Option<Vec<u8>> {
        self.recent = self.recent >> 1 | if bit { 0x80 } else { 0 };
        if self.recent == 0x7E {
            // The flag's first seven bits were taken for data.
            let whole = self.bits.len().checked_sub(7).filter(|n| self.inside && n % 8 == 0 && *n >= 17 * 8);
            let frame = whole.map(|n| self.bits[..n].chunks(8).map(|b| b.iter().rev().fold(0u8, |v, &x| v << 1 | u8::from(x))).collect::<Vec<u8>>());
            self.bits.clear();
            (self.inside, self.ones) = (true, 0);
            return frame.filter(|f| crc(f) == 0xF0B8);
        }
        if bit {
            self.ones += 1;
            if self.ones > 6 || self.bits.len() > 400 * 8 {
                self.inside = false;
            }
        } else {
            let stuffed = self.ones == 5;
            self.ones = 0;
            if stuffed {
                return None;
            }
        }
        if self.inside {
            self.bits.push(bit);
        }
        None
    }
}

/// FM-demodulated sound (48 kHz) to frames, their check sum still at the end.
pub struct Modem {
    tones: Vec<(Tone, Tone)>,
    slicers: Vec<Vec<Slicer>>,
    audio: Vec<f32>,
    position: u64,
    recent: VecDeque<(u64, Vec<u8>)>,
}

impl Default for Modem {
    fn default() -> Self {
        let lengths = [30usize, 40, 52];
        Self {
            tones: lengths.iter().map(|&n| (Tone::new(MARK_HZ, n), Tone::new(SPACE_HZ, n))).collect(),
            slicers: lengths.iter().map(|_| WEIGHTS.iter().map(|&weight| Slicer { weight, ..Default::default() }).collect()).collect(),
            audio: Vec::new(),
            position: 0,
            recent: VecDeque::new(),
        }
    }
}

impl Modem {
    const LONGEST: usize = 52;

    pub fn push(&mut self, audio: &[f32]) -> Vec<Vec<u8>> {
        self.audio.extend_from_slice(audio);
        let mut found = Vec::new();
        let count = self.audio.len().saturating_sub(Self::LONGEST);
        for i in 0..count {
            self.position += 1;
            for ((mark, space), slicers) in self.tones.iter().zip(&mut self.slicers) {
                let from = i + (Self::LONGEST - mark.window.len()) / 2;
                let sound = &self.audio[from..from + mark.window.len()];
                let (m, s) = (mark.strength(sound), space.strength(sound));
                for slicer in slicers {
                    let Some(frame) = slicer.push(m > slicer.weight * s) else { continue };
                    let now = self.position;
                    self.recent.retain(|r| ((now - r.0) as f64) < SAME_S * AUDIO_RATE);
                    if !self.recent.iter().any(|r| r.1 == frame) {
                        self.recent.push_back((now, frame.clone()));
                        found.push(frame);
                    }
                }
            }
        }
        self.audio.drain(..count);
        found
    }
}

/// A decoded packet.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Packet {
    /// Arrival (Unix seconds, UTC).
    pub time: u64,
    pub from: String,
    pub to: String,
    /// Relays, a star after those that already sent it on.
    pub path: Vec<String>,
    /// Object or item reported, or the addressee of a message.
    pub about: Option<String>,
    /// Latitude and longitude (degrees, north and east positive).
    pub position: Option<(f64, f64)>,
    /// Speed (km/h) and course (degrees).
    pub motion: Option<(f64, f64)>,
    pub text: String,
    /// The information part as sent.
    pub raw: String,
}

/// Readable text of bytes from the air.
fn printable(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).chars().filter(|c| !c.is_control()).collect::<String>().trim().to_string()
}

fn number(bytes: &[u8]) -> Option<f64> {
    // Blanked digits stand for a position given only roughly.
    let s: String = bytes.iter().map(|&b| if b == b' ' { '0' } else { b as char }).collect();
    s.bytes().all(|b| b.is_ascii_digit() || b == b'.').then(|| s.parse().ok()).flatten()
}

/// Position at the start of `b`, plain or compressed: place and length used.
fn position(b: &[u8]) -> Option<((f64, f64), usize)> {
    if b.first()?.is_ascii_digit() || b[0] == b' ' {
        let b = b.get(..19)?;
        let lat = number(&b[0..2])? + number(&b[2..7])? / 60.0;
        let lon = number(&b[9..12])? + number(&b[12..17])? / 60.0;
        let lat = match b[7] {
            b'N' => lat,
            b'S' => -lat,
            _ => return None,
        };
        let lon = match b[17] {
            b'E' => lon,
            b'W' => -lon,
            _ => return None,
        };
        return (lat.abs() <= 90.0 && lon.abs() <= 180.0).then_some(((lat, lon), 19));
    }
    let b = b.get(..13)?;
    if !(matches!(b[0], b'/' | b'\\') || b[0].is_ascii_alphabetic()) || !b[1..9].iter().all(|c| (33..=123).contains(c)) {
        return None;
    }
    let value = |d: &[u8]| d.iter().fold(0.0, |v, &c| v * 91.0 + (c - 33) as f64);
    Some(((90.0 - value(&b[1..5]) / 380_926.0, -180.0 + value(&b[5..9]) / 190_463.0), 13))
}

/// Mic-E: the latitude hides in the destination call, the rest in the first bytes.
fn mic_e(to: &str, b: &[u8]) -> Option<((f64, f64), (f64, f64), usize)> {
    let d: Vec<u8> = to.bytes().take_while(|&c| c != b'-').collect();
    if d.len() != 6 || b.len() < 9 || b[1..7].iter().any(|&c| c < 28) {
        return None;
    }
    let digit = |c: u8| match c {
        b'0'..=b'9' => Some((c - b'0') as f64),
        b'A'..=b'J' => Some((c - b'A') as f64),
        b'P'..=b'Y' => Some((c - b'P') as f64),
        b'K' | b'L' | b'Z' => Some(0.0),
        _ => None,
    };
    let v: Vec<f64> = d.iter().map(|&c| digit(c)).collect::<Option<_>>()?;
    let high = |i: usize| (b'P'..=b'Z').contains(&d[i]);
    let lat = v[0] * 10.0 + v[1] + (v[2] * 10.0 + v[3] + v[4] / 10.0 + v[5] / 100.0) / 60.0;
    let n = |i: usize| (b[i] - 28) as f64;
    let mut degrees = n(1) + if high(4) { 100.0 } else { 0.0 };
    if (180.0..190.0).contains(&degrees) {
        degrees -= 80.0;
    } else if (190.0..200.0).contains(&degrees) {
        degrees -= 190.0;
    }
    let minutes = if n(2) >= 60.0 { n(2) - 60.0 } else { n(2) };
    let lon = degrees + (minutes + n(3) / 100.0) / 60.0;
    if lat > 90.0 || lon > 180.0 {
        return None;
    }
    let mut knots = n(4) * 10.0 + (n(5) / 10.0).floor();
    let mut course = n(5) % 10.0 * 100.0 + n(6);
    if knots >= 800.0 {
        knots -= 800.0;
    }
    if course >= 400.0 {
        course -= 400.0;
    }
    Some(((if high(3) { lat } else { -lat }, if high(5) { -lon } else { lon }), (knots * 1.852, course), 9))
}

/// Takes a frame (with its check sum) apart. None if it is not an APRS packet.
pub fn parse(frame: &[u8], time: u64) -> Option<Packet> {
    let body = frame.get(..frame.len().checked_sub(2)?)?;
    let addresses = body.chunks_exact(7).position(|a| a[6] & 1 == 1)? + 1;
    if !(2..=10).contains(&addresses) || body.get(addresses * 7..addresses * 7 + 2)? != [0x03, 0xF0] {
        return None;
    }
    let call = |k: usize| {
        let a = &body[k * 7..k * 7 + 7];
        let name = a[..6].iter().map(|&c| (c >> 1) as char).collect::<String>().trim_end().to_string();
        let ssid = a[6] >> 1 & 15;
        let star = if k >= 2 && a[6] & 0x80 != 0 { "*" } else { "" };
        if ssid == 0 { format!("{name}{star}") } else { format!("{name}-{ssid}{star}") }
    };
    let info = &body[addresses * 7 + 2..];
    let mut p = Packet { time, from: call(1), to: call(0), path: (2..addresses).map(call).collect(), raw: printable(info), ..Default::default() };
    let mut rest = info;
    let place = |p: &mut Packet, b: &mut &[u8]| {
        if let Some((at, used)) = position(b) {
            p.position = Some(at);
            *b = &b[used..];
            // Course and speed right after a plain position.
            if used == 19 && b.len() >= 7 && b[3] == b'/' {
                if let (Some(course), Some(knots)) = (number(&b[..3]), number(&b[4..7])) {
                    p.motion = Some((knots * 1.852, course));
                    *b = &b[7..];
                }
            }
        }
    };
    match info.first() {
        Some(b'!' | b'=') => {
            rest = &info[1..];
            place(&mut p, &mut rest);
        }
        Some(b'/' | b'@') if info.len() > 8 => {
            rest = &info[8..];
            place(&mut p, &mut rest);
        }
        Some(b';') if info.len() > 18 => {
            p.about = Some(printable(&info[1..10]));
            rest = &info[18..];
            place(&mut p, &mut rest);
        }
        Some(b')') => {
            if let Some(end) = info.iter().take(11).position(|&c| c == b'!' || c == b'_') {
                p.about = Some(printable(&info[1..end]));
                rest = &info[end + 1..];
                place(&mut p, &mut rest);
            }
        }
        Some(b':') if info.len() > 11 && info[10] == b':' => {
            p.about = Some(printable(&info[1..10]));
            rest = &info[11..];
        }
        Some(b'>') => rest = &info[1..],
        Some(b'`' | b'\'') => {
            if let Some((at, motion, used)) = mic_e(&p.to, info) {
                (p.position, p.motion) = (Some(at), Some(motion).filter(|m| m.0 > 0.0));
                rest = &info[used..];
            }
        }
        _ => {}
    }
    // Some send a few characters of their own first: a "!" among the first 40 still
    // starts a position.
    if p.position.is_none() && p.about.is_none() {
        if let Some(k) = info.iter().take(40).position(|&c| c == b'!').filter(|&k| k > 0 && position(&info[k + 1..]).is_some()) {
            rest = &info[k + 1..];
            place(&mut p, &mut rest);
        }
    }
    p.text = printable(rest);
    Some(p)
}

/// Maidenhead locator of a position, six characters.
pub fn locator((lat, lon): (f64, f64)) -> String {
    let (x, y) = (((lon + 180.0) / 20.0).clamp(0.0, 17.9999), ((lat + 90.0) / 10.0).clamp(0.0, 17.9999));
    let letter = |v: f64, base: u8| (base + v as u8) as char;
    let (sx, sy) = (x.fract() * 10.0, y.fract() * 10.0);
    format!("{}{}{}{}{}{}", letter(x, b'A'), letter(y, b'A'), sx as u8, sy as u8, letter(sx.fract() * 24.0, b'a'), letter(sy.fract() * 24.0, b'a'))
}

/// Shared between the UI and the decoder.
#[derive(Clone, Default)]
pub struct Aprs {
    /// Channel in the receiver's own frequencies (Hz); None switches decoding off.
    channel: Arc<Mutex<Option<f64>>>,
    packets: Arc<Mutex<Vec<Packet>>>,
}

impl Aprs {
    pub fn set_channel(&self, hz: Option<f64>) {
        *self.channel.lock().unwrap() = hz;
    }

    pub fn packets(&self) -> Vec<Packet> {
        self.packets.lock().unwrap().clone()
    }

    pub fn clear(&self) {
        self.packets.lock().unwrap().clear();
    }

    /// Runs until the source stops.
    pub fn spawn(&self, blocks: Receiver<Block>) {
        let me = self.clone();
        thread::Builder::new().name("aprs".into()).spawn(move || run(blocks, me)).expect("aprs thread");
    }
}

fn run(blocks: Receiver<Block>, me: Aprs) {
    let mut state: Option<(f64, Chain, Modem)> = None;
    let mut audio = Vec::new();
    loop {
        let block = match blocks.recv_timeout(Duration::from_millis(500)) {
            Ok(b) => b,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => return,
        };
        let channel = *me.channel.lock().unwrap();
        let Some(hz) = channel.filter(|hz| (hz - block.center_hz).abs() < block.sample_rate / 2.0 - CHANNEL_WIDTH_HZ) else {
            state = None;
            continue;
        };
        let config = ChainConfig { mode: Mode::Nfm, bandwidth: CHANNEL_WIDTH_HZ, input_rate: block.sample_rate, audio_rate: AUDIO_RATE };
        if state.as_ref().is_none_or(|s| s.0 != hz || s.1.config != config) {
            state = Some((hz, Chain::new(config), Modem::default()));
        }
        let (_, chain, modem) = state.as_mut().expect("state");
        audio.clear();
        chain.process(&block.samples, hz - block.center_hz, 1.0, None, &mut audio);
        for frame in modem.push(&audio) {
            let now = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
            let Some(packet) = parse(&frame, now) else { continue };
            let mut packets = me.packets.lock().unwrap();
            packets.push(packet);
            let excess = packets.len().saturating_sub(KEEP_PACKETS);
            packets.drain(..excess);
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    fn frame(from: &str, to: &str, path: &[&str], info: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        let calls: Vec<&str> = [to, from].into_iter().chain(path.iter().copied()).collect();
        for (i, c) in calls.iter().enumerate() {
            let used = c.ends_with('*');
            let (name, ssid) = c.trim_end_matches('*').split_once('-').unwrap_or((c.trim_end_matches('*'), "0"));
            out.extend(format!("{name:<6}").bytes().map(|b| b << 1));
            out.push(0x60 | ssid.parse::<u8>().unwrap() << 1 | u8::from(i + 1 == calls.len()) | if used { 0x80 } else { 0 });
        }
        out.extend([0x03, 0xF0]);
        out.extend(info);
        let sum = !crc(&out);
        out.extend(sum.to_le_bytes());
        out
    }

    /// The sound of a frame, `space` times as strong on the upper tone.
    pub fn sound(frame: &[u8], rate: f64, space: f64) -> Vec<f32> {
        let mut bits: Vec<bool> = Vec::new();
        let flag = [false, true, true, true, true, true, true, false];
        (0..40).for_each(|_| bits.extend(flag));
        let mut ones = 0;
        for b in frame.iter().flat_map(|v| (0..8).map(move |i| v >> i & 1 == 1)) {
            bits.push(b);
            ones = if b { ones + 1 } else { 0 };
            if ones == 5 {
                bits.push(false);
                ones = 0;
            }
        }
        (0..3).for_each(|_| bits.extend(flag));
        let (mut high, mut phase, mut last) = (false, 0.0f64, usize::MAX);
        (0..(bits.len() as f64 * rate / BAUD) as usize)
            .map(|i| {
                let k = (i as f64 * BAUD / rate) as usize;
                if k != last {
                    last = k;
                    high ^= !bits[k];
                }
                phase += 2.0 * PI * if high { SPACE_HZ } else { MARK_HZ } / rate;
                (phase.sin() * if high { space } else { 1.0 }) as f32
            })
            .collect()
    }

    pub fn example() -> Vec<u8> {
        frame("SV5ABC-7", "APRS", &["TA4XYZ*", "WIDE2-1"], b"!3608.48N/02934.52E#Test 13.4V \x7e\x7e\xff\xff")
    }

    #[test]
    fn packets_from_sound() {
        // Both tones even, and one three times the other; noise about 14 dB down and a
        // zero shifted by a transmitter off frequency.
        for space in [0.33, 1.0, 3.0] {
            let mut seed = 7u32;
            let audio: Vec<f32> = sound(&example(), AUDIO_RATE, space)
                .into_iter()
                .map(|v| {
                    seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    v + 0.4 + ((seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 0.5
                })
                .collect();
            let mut modem = Modem::default();
            let found: Vec<Vec<u8>> = audio.chunks(700).flat_map(|c| modem.push(c)).collect();
            assert_eq!(found, [example()], "space {space}");
        }
    }

    #[test]
    fn noise_gives_no_packets() {
        let mut seed = 3u32;
        let noise: Vec<f32> = (0..480_000)
            .map(|_| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5
            })
            .collect();
        assert!(Modem::default().push(&noise).is_empty());
    }

    #[test]
    fn contents() {
        let p = parse(&example(), 5).unwrap();
        assert_eq!((p.from.as_str(), p.to.as_str(), p.path.as_slice()), ("SV5ABC-7", "APRS", ["TA4XYZ*".to_string(), "WIDE2-1".to_string()].as_slice()));
        let (lat, lon) = p.position.unwrap();
        assert!((lat - 36.14133).abs() < 1e-4 && (lon - 29.57533).abs() < 1e-4);
        assert!(p.text.starts_with("Test 13.4V"), "{}", p.text);
        assert_eq!(locator((lat, lon)), "KM46sd");

        let info = |to: &str, info: &[u8]| parse(&frame("N0CALL", to, &[], info), 0).unwrap();
        let near = |p: &Packet, lat: f64, lon: f64| {
            let q = p.position.unwrap();
            (q.0 - lat).abs() < 1e-3 && (q.1 - lon).abs() < 1e-3
        };
        // Examples of the APRS specification.
        let p = info("APRS", b"@092345z4903.50N/07201.75W>088/036Test");
        assert!(near(&p, 49.0583, -72.0292));
        assert_eq!((p.motion.map(|m| (m.0.round(), m.1)), p.text.as_str()), (Some((67.0, 88.0)), "Test"));
        assert!(near(&info("APRS", b"=/5L!!<*e7>7P[Hello"), 49.5, -72.75));
        let p = info("S32U6T", b"`(_fn\"Oj/Hi");
        assert!(near(&p, 33.4273, -12.1290), "{:?}", p.position);
        assert_eq!(p.motion.map(|m| ((m.0 / 1.852).round(), m.1)), Some((20.0, 251.0)));
        assert!(near(&info("APRS", b"\r!4903.50N/07201.75W>x"), 49.0583, -72.0292));
        let p = info("APRS", b":WU2Z     :Testing{003");
        assert_eq!((p.about.as_deref(), p.text.as_str()), (Some("WU2Z"), "Testing{003"));
        let p = info("APRS", b";LEADER   *092345z4903.50N/07201.75W>Lead");
        assert_eq!((p.about.as_deref(), p.text.as_str()), (Some("LEADER"), "Lead"));
        assert!(near(&p, 49.0583, -72.0292));
        // Damaged and odd contents must not stop the program.
        for bad in [&b""[..], b"!", b"!49", b";", b"`", b":", b"/", b")abc", b"!\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff\xff"] {
            assert_eq!(info("APRS", bad).position, None);
        }
        assert_eq!(parse(&[1], 0), None);
    }

    /// Decodes a recording (48 kHz, f32): `SEDIR_AUDIO=x.f32 cargo test --release --lib recorded_packets -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn recorded_packets() {
        let bytes = std::fs::read(std::env::var_os("SEDIR_AUDIO").expect("SEDIR_AUDIO")).unwrap();
        let audio: Vec<f32> = bytes.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
        let started = std::time::Instant::now();
        let found = Modem::default().push(&audio);
        println!("{} packets in {:.1} s of sound, {:.2} s", found.len(), audio.len() as f64 / AUDIO_RATE, started.elapsed().as_secs_f64());
        for f in found {
            println!("{:?}", parse(&f, 0));
        }
    }
}
