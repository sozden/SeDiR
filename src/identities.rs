//! Kinds of the signals in view: a background thread takes a short capture of the band
//! every few seconds, names what it finds (see `identify`) and keeps the answers for the
//! window.

use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::identify::{Capture, Identity, Kind, identify, identify_wide};
use crate::source::Block;

/// Length of a capture: up to 2 s (keyed and slow data modes need time) while it stays
/// under this many samples.
const MAX_SAMPLES: f64 = 6e6;
const MAX_SECONDS: f64 = 2.0;
/// …but never shorter than the analogue modes' measurements need.
const MIN_SECONDS: f64 = 0.42;

/// Samples of one capture at `rate`.
fn capture_len(rate: f64) -> f64 {
    (rate * MAX_SECONDS).min(MAX_SAMPLES).max(rate * MIN_SECONDS)
}
/// Rest between two captures; at least as long as the analysis took.
const PAUSE: Duration = Duration::from_millis(1500);
/// Answers are kept this long after the signal was last heard (stations pause), and a
/// system once recognised by its marks outweighs vaguer answers meanwhile.
const KEEP: Duration = Duration::from_secs(45);
/// An unknown signal is shown once found this many times.
const UNKNOWN_AFTER: u32 = 2;

struct Entry {
    identity: Identity,
    seen: Instant,
    times: u32,
}

#[derive(Default)]
struct Inner {
    enabled: bool,
    lo_hz: f64,
    /// Signals on the spectrum: centre and width.
    targets: Vec<(f64, f64)>,
    entries: Vec<Entry>,
}

/// Shared between the UI and the scanner. All frequencies are the receiver's own.
#[derive(Clone, Default)]
pub struct Identities(Arc<Mutex<Inner>>);

fn overlap(a: &Identity, b: &Identity) -> bool {
    let reach = a.width_hz().max(b.width_hz()) / 2.0;
    (a.center_hz() - b.center_hz()).abs() < reach
}

impl Identities {
    pub fn new(enabled: bool) -> Self {
        let s = Self::default();
        s.0.lock().unwrap().enabled = enabled;
        s
    }

    pub fn set_enabled(&self, on: bool) {
        let mut inner = self.0.lock().unwrap();
        inner.enabled = on;
        if !on {
            inner.entries.clear();
        }
    }

    /// Signals (centre, width) seen on the spectrum now, and the converter offset.
    pub fn set_targets(&self, targets: Vec<(f64, f64)>, lo_hz: f64) {
        let mut inner = self.0.lock().unwrap();
        inner.targets = targets;
        // Another converter: the same receiver frequency is another band now.
        if (inner.lo_hz - lo_hz).abs() > 1e6 {
            inner.entries.clear();
        }
        inner.lo_hz = lo_hz;
    }

    /// Everything known at the moment, narrowest first.
    pub fn list(&self) -> Vec<Identity> {
        let inner = self.0.lock().unwrap();
        let mut out: Vec<Identity> = inner
            .entries
            .iter()
            .filter(|e| e.seen.elapsed() < KEEP && (e.identity.kind != Kind::Unknown || e.times >= UNKNOWN_AFTER))
            .map(|e| e.identity.clone())
            .collect();
        out.sort_by(|a, b| a.width_hz().total_cmp(&b.width_hz()));
        out
    }

    fn record(&self, new: Identity) {
        let mut inner = self.0.lock().unwrap();
        inner.entries.retain(|e| e.seen.elapsed() < KEEP);
        let now = Instant::now();
        let rank = |i: &Identity| (i.kind != Kind::Unknown, i.certain);
        // A wide system takes the place of the pieces it was seen as before.
        let old = inner.entries.iter().position(|e| overlap(&e.identity, &new));
        let Some(old) = old else {
            inner.entries.push(Entry { identity: new, seen: now, times: 1 });
            return;
        };
        let entry = &mut inner.entries[old];
        entry.seen = now;
        entry.times += 1;
        if rank(&new) >= rank(&entry.identity) {
            if new.kind != entry.identity.kind {
                entry.times = 1;
            }
            entry.identity = new.clone();
        }
        let kept = entry.identity.clone();
        let mut k = 0;
        inner.entries.retain(|e| {
            k += 1;
            k - 1 == old || !overlap(&e.identity, &kept)
        });
    }

    /// Works in the background until the source stops.
    pub fn spawn(&self, blocks: Receiver<Block>) {
        let me = self.clone();
        thread::Builder::new().name("identify".into()).spawn(move || scan(blocks, me)).expect("identify thread");
    }
}

/// Everything found in one capture.
pub fn survey(cap: &Capture, targets: &[(f64, f64)]) -> Vec<Identity> {
    let mut found = identify_wide(cap);
    let wide = found.len();
    for &(hz, width) in targets {
        // Pieces of a system already named, or of a signal just measured.
        if found.iter().enumerate().any(|(i, f)| (f.lo_hz..f.hi_hz).contains(&hz) && (i < wide || f.width_hz() >= width * 0.5)) {
            continue;
        }
        // Seen on the spectrum, but too weak or too brief to measure: unknown.
        let unmeasured = || Identity { kind: Kind::Unknown, certain: false, lo_hz: hz - width / 2.0, hi_hz: hz + width / 2.0, snr_db: 0.0, baud: None };
        let identity = identify(cap, hz, width).unwrap_or_else(unmeasured);
        if !found.iter().any(|f| overlap(f, &identity)) {
            found.push(identity);
        }
    }
    join_unknown(found)
}

/// Several unknown signals side by side are most likely pieces of one.
fn join_unknown(found: Vec<Identity>) -> Vec<Identity> {
    let (mut unknown, mut out): (Vec<_>, Vec<_>) = found.into_iter().partition(|i| i.kind == Kind::Unknown);
    unknown.sort_by(|a, b| a.lo_hz.total_cmp(&b.lo_hz));
    let mut groups: Vec<Vec<Identity>> = Vec::new();
    for i in unknown {
        match groups.last_mut() {
            Some(g) if i.lo_hz - g[g.len() - 1].hi_hz < 100e3 => g.push(i),
            _ => groups.push(vec![i]),
        }
    }
    for g in groups {
        if g.len() < 3 {
            out.extend(g);
        } else {
            let snr_db = g.iter().map(|i| i.snr_db).fold(f32::MIN, f32::max);
            out.push(Identity { lo_hz: g[0].lo_hz, hi_hz: g[g.len() - 1].hi_hz, snr_db, ..g[0].clone() });
        }
    }
    out
}

fn scan(blocks: Receiver<Block>, me: Identities) {
    let mut resume = Instant::now();
    let mut capture: Vec<Block> = Vec::new();
    let mut count = 0usize;
    loop {
        let block = match blocks.recv_timeout(Duration::from_millis(500)) {
            Ok(b) => b,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => return,
        };
        if !me.0.lock().unwrap().enabled || Instant::now() < resume {
            capture.clear();
            count = 0;
            continue;
        }
        if capture.first().is_some_and(|b| b.center_hz != block.center_hz || b.sample_rate != block.sample_rate) {
            capture.clear();
            count = 0;
        }
        count += block.samples.len();
        let (rate, center) = (block.sample_rate, block.center_hz);
        capture.push(block);
        if (count as f64) < capture_len(rate) {
            continue;
        }
        let mut samples = Vec::with_capacity(count);
        for b in capture.drain(..) {
            samples.extend_from_slice(&b.samples);
        }
        count = 0;
        let started = Instant::now();
        let (targets, lo) = {
            let inner = me.0.lock().unwrap();
            (inner.targets.clone(), inner.lo_hz)
        };
        for identity in survey(&Capture::new(samples, rate, center, lo), &targets) {
            me.record(identity);
        }
        // What queued up meanwhile has a gap after it.
        while blocks.try_recv().is_ok() {}
        resume = Instant::now() + PAUSE.max(started.elapsed());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(kind: Kind, certain: bool, center: f64, width: f64) -> Identity {
        Identity { kind, certain, lo_hz: center - width / 2.0, hi_hz: center + width / 2.0, snr_db: 20.0, baud: None }
    }

    #[test]
    fn clear_answers_outweigh_vague_ones() {
        let s = Identities::new(true);
        s.record(found(Kind::Unknown, false, 439.1e6, 9e3));
        assert!(s.list().is_empty(), "one look is not enough to call it unknown");
        s.record(found(Kind::Unknown, false, 439.1e6, 9e3));
        assert_eq!(s.list()[0].kind, Kind::Unknown);
        s.record(found(Kind::Dmr, true, 439.1001e6, 8e3));
        s.record(found(Kind::Unknown, false, 439.1e6, 9e3));
        s.record(found(Kind::Nfm, false, 439.1e6, 9e3));
        assert_eq!(s.list().iter().map(|i| i.kind).collect::<Vec<_>>(), [Kind::Dmr]);
        // Neighbours stay apart; a wide system swallows its pieces.
        s.record(found(Kind::Nfm, true, 439.125e6, 9e3));
        assert_eq!(s.list().len(), 2);
        s.record(found(Kind::Lte, true, 439.0e6, 5e6));
        assert_eq!(s.list().iter().map(|i| i.kind).collect::<Vec<_>>(), [Kind::Lte]);
    }

    /// Surveys real bands:
    /// `SEDIR_SOURCE=ip:192.168.1.28 SEDIR_RATE=10e6 SEDIR_FREQS=98e6,947e6 cargo test --release --lib live_survey -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn live_survey() {
        use crate::detect;
        use crate::device::{DeviceInfo, DeviceKind};
        use crate::dsp::Spectrum;
        use crate::radio::Tuning;
        use crate::source::{Command, View, spawn};
        let args = std::env::var("SEDIR_SOURCE").expect("SEDIR_SOURCE");
        let number = |s: &str| s.trim().parse::<f64>().expect("number");
        let rate = number(&std::env::var("SEDIR_RATE").unwrap_or("10e6".into()));
        let freqs: Vec<f64> = std::env::var("SEDIR_FREQS").expect("SEDIR_FREQS").split(',').map(number).collect();
        let gain = std::env::var("SEDIR_GAIN").map_or(50.0, |g| number(&g));
        let kind = if args.starts_with("ip:") { DeviceKind::LibreSdr } else { DeviceKind::RtlSdr };
        let device = DeviceInfo { label: args.clone(), args, kind };
        let handle = spawn(device, Tuning { center_hz: freqs[0], sample_rate: rate, gain: Some(gain) }, View::full(rate), || {});
        let (tx, rx) = std::sync::mpsc::sync_channel(64);
        handle.commands.send(Command::Subscribe(1, tx)).unwrap();
        for f in freqs {
            handle.commands.send(Command::Tune(f)).unwrap();
            let mut samples = Vec::new();
            let begun = Instant::now();
            while (samples.len() as f64) < capture_len(rate) && begun.elapsed() < Duration::from_secs(12) {
                let Ok(b) = rx.recv_timeout(Duration::from_secs(8)) else { break };
                if (b.center_hz - f).abs() < 1.0 && begun.elapsed() > Duration::from_millis(700) {
                    samples.extend_from_slice(&b.samples);
                }
            }
            let mut spectrum = Spectrum::new(4096);
            spectrum.push(&samples);
            let Some(db) = spectrum.take() else { continue };
            let signals = detect::find(&db, f - rate / 2.0, f + rate / 2.0, 6.0);
            let targets: Vec<(f64, f64)> = signals.iter().map(|s| (s.center_hz, s.bandwidth_hz)).collect();
            let started = Instant::now();
            let found = survey(&Capture::new(samples, rate, f, 0.0), &targets);
            println!("== {:.1} MHz: {} signals, {} named in {:.1} s", f / 1e6, signals.len(), found.len(), started.elapsed().as_secs_f64());
            for i in found {
                println!("  {:>11.4} MHz {:>8.1} kHz {:>4.0} dB  {:?}{} {}", i.center_hz() / 1e6, i.width_hz() / 1e3, i.snr_db, i.kind, if i.certain { "" } else { " ?" }, i.baud.map_or(String::new(), |b| format!("{b:.0} Bd")));
            }
        }
    }
}
