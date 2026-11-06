//! Icom IC-7300 over its USB CI-V port: dial frequency, sideband and the spectrum scope.
//!
//! SeDiR only receives. No transmit or PTT command is ever sent, and the serial port's
//! RTS and DTR lines (which the radio can be set to transmit or key CW on) are held off.
//!
//! One connection per port is shared: the IC-7300 as a receiver and the frequency
//! link to another receiver use the same one.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex, Weak};
use std::thread;
use std::time::{Duration, Instant};

use crate::civ::{self, Parser, ScopeAssembler, ScopeSweep, cmd};
use crate::demod::Mode;
use crate::serial::{self, Port};

pub const MODEL: &str = "IC-7300";
/// Receive range (Hz).
pub const RANGE_HZ: (f64, f64) = (30e3, 74.8e6);
/// The radio's USB sound device has this in its name.
pub const AUDIO_NAME: &str = "USB Audio CODEC";
/// Scope widths offered (full width, Hz): the IC-7300's Â±2.5 kHz to Â±500 kHz.
pub const SPANS_HZ: [f64; 8] = [5e3, 10e3, 20e3, 50e3, 100e3, 200e3, 500e3, 1e6];
/// Scope width used first.
pub const DEFAULT_SPAN_HZ: f64 = 200e3;
/// Speeds tried when looking for the radio, the most likely first.
const BAUDS: [u32; 6] = [115_200, 19_200, 9_600, 38_400, 57_600, 4_800];
/// How long to wait for an answer at one speed.
const PROBE_WAIT: Duration = Duration::from_millis(250);
/// The dial and the mode are read this often (also works with CI-V Transceive off).
const POLL: Duration = Duration::from_millis(250);
/// After SeDiR sets the dial, readings this fresh may still show the old one.
const SET_HOLD: Duration = Duration::from_millis(600);

/// The radio's sideband.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sideband {
    Upper,
    Lower,
}

/// Modes SeDiR can listen to through the radio's SSB audio.
pub fn supports(mode: Mode) -> bool {
    matches!(mode, Mode::Usb | Mode::Lsb | Mode::Cw | Mode::Rtty | Mode::Psk)
}

/// Sideband the radio is set to for listening in `mode`.
pub fn sideband(mode: Mode) -> Sideband {
    if mode == Mode::Lsb { Sideband::Lower } else { Sideband::Upper }
}

/// Audio pitch the listened signal is placed at: CW and the data modes at 1 kHz, SSB
/// with its suppressed carrier on the dial.
pub fn audio_offset(mode: Mode) -> f64 {
    match mode {
        Mode::Cw | Mode::Rtty | Mode::Psk => 1000.0,
        _ => 0.0,
    }
}

/// The radio's dial for listening at `hz` in `mode`.
pub fn dial_for(hz: f64, mode: Mode) -> f64 {
    (hz - audio_offset(mode)).round()
}

/// Where a radio was found: "civ:COM22:115200:94" in a device's arguments.
#[derive(Clone, Debug, PartialEq)]
pub struct RigPort {
    pub path: String,
    pub baud: u32,
    pub addr: u8,
}

impl RigPort {
    pub fn args(&self) -> String {
        format!("civ:{}:{}:{:02X}", self.path, self.baud, self.addr)
    }

    pub fn from_args(args: &str) -> Option<Self> {
        let rest = args.strip_prefix("civ:")?;
        let mut parts = rest.rsplitn(3, ':');
        let addr = u8::from_str_radix(parts.next()?, 16).ok()?;
        let baud = parts.next()?.parse().ok()?;
        let path = parts.next()?.to_string();
        Some(Self { path, baud, addr })
    }

    /// Short port name for labels.
    pub fn short(&self) -> &str {
        self.path.rsplit('/').next().unwrap_or(&self.path)
    }
}

/// What is known about the radio.
#[derive(Clone, Copy, Debug, Default)]
pub struct RigState {
    pub dial_hz: Option<f64>,
    pub sideband: Option<Sideband>,
    /// Last answer of any kind.
    pub last_reply: Option<Instant>,
    /// Last complete scope sweep.
    pub last_sweep: Option<Instant>,
    /// The port failed (unplugged): the connection is dead.
    pub lost: bool,
}

struct Shared {
    addr: u8,
    state: Mutex<RigState>,
    set_at: Mutex<Option<Instant>>,
    scope: Mutex<Option<Sender<ScopeSweep>>>,
    /// Commands waiting: the radio drops commands that arrive while it is still busy
    /// with one, so they go one at a time, each after the answer to the one before.
    queue: Mutex<VecDeque<Vec<u8>>>,
    stop: AtomicBool,
}

impl Shared {
    /// Queues a command; a newer one with the same command bytes replaces one still waiting
    /// (dragging the dial sends only the latest frequency).
    fn send(&self, body: &[u8]) -> Result<(), String> {
        if self.state.lock().unwrap().lost {
            return Err("the radio's port closed".into());
        }
        let key = command_key(body);
        let mut q = self.queue.lock().unwrap();
        match q.iter_mut().find(|b| command_key(b) == key) {
            Some(waiting) => *waiting = body.to_vec(),
            None => q.push_back(body.to_vec()),
        }
        Ok(())
    }
}

/// The command and, for scope commands, the sub-command.
fn command_key(body: &[u8]) -> &[u8] {
    let n = if body.first() == Some(&cmd::SCOPE) { 2 } else { 1 };
    &body[..n.min(body.len())]
}

/// Longest wait for an answer before the next command goes anyway.
const ANSWER_WAIT: Duration = Duration::from_millis(150);

/// An open connection; closed when the last holder drops it.
pub struct Rig {
    shared: Arc<Shared>,
    pub port: RigPort,
}

impl Drop for Rig {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::Relaxed);
    }
}

static OPEN: Mutex<Vec<(String, Weak<Rig>)>> = Mutex::new(Vec::new());

fn open_rig(path: &str) -> Option<Arc<Rig>> {
    OPEN.lock().unwrap().iter().find(|(p, _)| p == path).and_then(|(_, w)| w.upgrade()).filter(|r| !r.state().lost)
}

/// The connection to the radio at `port`, opened if needed.
pub fn connect(port: &RigPort) -> Result<Arc<Rig>, String> {
    let mut open = OPEN.lock().unwrap();
    open.retain(|(_, w)| w.strong_count() > 0);
    if let Some(rig) = open.iter().find(|(p, _)| *p == port.path).and_then(|(_, w)| w.upgrade()).filter(|r| !r.state().lost) {
        return Ok(rig);
    }
    let serial = serial::open(&port.path, port.baud).map_err(|e| format!("{}: {e}", port.path))?;
    let shared = Arc::new(Shared {
        addr: port.addr,
        state: Mutex::new(RigState::default()),
        set_at: Mutex::new(None),
        scope: Mutex::new(None),
        queue: Mutex::new(VecDeque::new()),
        stop: AtomicBool::new(false),
    });
    let s = shared.clone();
    thread::Builder::new().name("rig".into()).spawn(move || run(serial, s)).map_err(|e| e.to_string())?;
    let rig = Arc::new(Rig { shared, port: port.clone() });
    open.push((port.path.clone(), Arc::downgrade(&rig)));
    Ok(rig)
}

impl Rig {
    pub fn state(&self) -> RigState {
        *self.shared.state.lock().unwrap()
    }

    /// Whether the dial was set by SeDiR so recently that readings may still lag.
    pub fn settling(&self) -> bool {
        self.shared.set_at.lock().unwrap().is_some_and(|t| t.elapsed() < SET_HOLD)
    }

    /// Tunes the dial (Hz), if inside the radio's range.
    pub fn set_frequency(&self, hz: f64) -> Result<(), String> {
        if !(RANGE_HZ.0..=RANGE_HZ.1).contains(&hz) {
            return Ok(());
        }
        *self.shared.set_at.lock().unwrap() = Some(Instant::now());
        self.shared.state.lock().unwrap().dial_hz = Some(hz.round());
        let mut body = vec![cmd::SET_FREQ];
        body.extend(civ::to_bcd(hz.round() as u64));
        self.shared.send(&body)
    }

    /// Sets the sideband (with filter 1) unless the radio is already on it; its data
    /// mode, if on, is left as it is.
    pub fn set_sideband(&self, sideband: Sideband) -> Result<(), String> {
        if self.state().sideband == Some(sideband) {
            return Ok(());
        }
        self.shared.state.lock().unwrap().sideband = Some(sideband);
        let mode = if sideband == Sideband::Lower { cmd::LSB } else { cmd::USB };
        self.shared.send(&[cmd::SET_MODE, mode, cmd::FIL1])
    }

    /// Starts the scope's waveform output, centred on the dial, `span_hz` wide; sweeps go
    /// to `sink`.
    pub fn start_scope(&self, span_hz: f64, sink: Sender<ScopeSweep>) -> Result<(), String> {
        *self.shared.scope.lock().unwrap() = Some(sink);
        self.shared.send(&[cmd::SCOPE, cmd::SCOPE_ON, 0x01])?;
        self.shared.send(&[cmd::SCOPE, cmd::SCOPE_OUTPUT, 0x01])?;
        self.shared.send(&[cmd::SCOPE, cmd::SCOPE_MODE, 0x00, 0x00])?;
        self.set_span(span_hz)
    }

    /// Full width of the scope in centre mode (Hz).
    pub fn set_span(&self, span_hz: f64) -> Result<(), String> {
        let mut body = vec![cmd::SCOPE, cmd::SCOPE_SPAN, 0x00];
        body.extend(civ::to_bcd((span_hz / 2.0).round() as u64));
        self.shared.send(&body)
    }

    /// Stops the waveform output (the radio's own scope stays on).
    pub fn stop_scope(&self) {
        *self.shared.scope.lock().unwrap() = None;
        let _ = self.shared.send(&[cmd::SCOPE, cmd::SCOPE_OUTPUT, 0x00]);
    }
}

/// With SEDIR_RIG_LOG set to a file name, the link to the radio is written there
/// (for finding faults).
pub fn log(message: impl FnOnce() -> String) {
    let Some(path) = std::env::var_os("SEDIR_RIG_LOG") else { return };
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    let t = START.get_or_init(Instant::now).elapsed().as_secs_f64();
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        use std::io::Write;
        let _ = writeln!(f, "{t:9.3} {}", message());
    }
}

/// Reads the radio: answers and reports update the state, scope sweeps go to the sink.
fn run(mut port: Port, shared: Arc<Shared>) {
    let mut parser = Parser::default();
    let mut scope = ScopeAssembler::default();
    let mut frames = Vec::new();
    let mut buf = [0u8; 2048];
    let mut last_poll: Option<Instant> = None;
    let mut polls = 0u32;
    // The command waiting for its answer, and when it went.
    let mut waiting: Option<(Vec<u8>, Instant)> = None;
    while !shared.stop.load(Ordering::Relaxed) {
        if last_poll.is_none_or(|t| t.elapsed() >= POLL) {
            last_poll = Some(Instant::now());
            let _ = shared.send(&[cmd::READ_FREQ]);
            if polls % 4 == 0 {
                let _ = shared.send(&[cmd::READ_MODE]);
            }
            polls += 1;
        }
        if waiting.as_ref().is_none_or(|(_, at)| at.elapsed() >= ANSWER_WAIT) {
            waiting = None;
            if let Some(body) = shared.queue.lock().unwrap().pop_front() {
                if port.write_all(&civ::frame(shared.addr, &body)).is_err() {
                    shared.state.lock().unwrap().lost = true;
                    return;
                }
                if body[0] != cmd::READ_FREQ && body[0] != cmd::READ_MODE {
                    log(|| format!("rig send {body:02X?}"));
                }
                waiting = Some((body, Instant::now()));
            }
        }
        let n = match port.read(&mut buf) {
            Ok(n) => n,
            Err(_) => {
                shared.state.lock().unwrap().lost = true;
                return;
            }
        };
        frames.clear();
        parser.push(&buf[..n], &mut frames);
        for f in &frames {
            // Only the radio's answers and broadcasts; an echo of our own frames is skipped.
            if f.from != shared.addr || !(f.to == civ::CONTROLLER || f.to == civ::BROADCAST) {
                continue;
            }
            // An acknowledgement, a refusal or the reply to the command sent frees the line
            // (scope data and broadcasts come unasked).
            let answers = |sent: &[u8]| match f.body.first() {
                Some(&cmd::OK) => true,
                Some(&cmd::NG) => {
                    log(|| "rig NG".into());
                    true
                }
                _ => f.to == civ::CONTROLLER && command_key(&f.body) == command_key(sent) && f.body.get(1) != Some(&cmd::SCOPE_DATA),
            };
            if waiting.as_ref().is_some_and(|(sent, _)| answers(sent)) {
                waiting = None;
            }
            let now = Instant::now();
            let mut state = shared.state.lock().unwrap();
            state.last_reply = Some(now);
            match f.body.as_slice() {
                [cmd::FREQ_REPORT | cmd::READ_FREQ, digits @ ..] if digits.len() >= 5 => {
                    let settling = shared.set_at.lock().unwrap().is_some_and(|t| t.elapsed() < SET_HOLD);
                    if let Some(hz) = civ::from_bcd(&digits[..5]) {
                        if state.dial_hz != Some(hz as f64) {
                            log(|| format!("rig read {hz} (cmd {:02X}, to {:02X}){}", f.body[0], f.to, if settling { " ignored" } else { "" }));
                        }
                        if !settling {
                            state.dial_hz = Some(hz as f64);
                        }
                    }
                }
                [cmd::MODE_REPORT | cmd::READ_MODE, mode, ..] => {
                    state.sideband = match *mode {
                        cmd::LSB => Some(Sideband::Lower),
                        cmd::USB => Some(Sideband::Upper),
                        _ => None,
                    };
                }
                [cmd::SCOPE, cmd::SCOPE_DATA, data @ ..] => {
                    if let Some(sweep) = scope.push(data) {
                        state.last_sweep = Some(now);
                        drop(state);
                        if let Some(sink) = shared.scope.lock().unwrap().as_ref() {
                            let _ = sink.send(sweep);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    // Closing: what is still queued (e.g. scope output off) goes out first.
    let left: Vec<Vec<u8>> = shared.queue.lock().unwrap().drain(..).filter(|b| !b.starts_with(&[cmd::READ_FREQ]) && !b.starts_with(&[cmd::READ_MODE])).collect();
    for body in left {
        let _ = port.write_all(&civ::frame(shared.addr, &body));
        thread::sleep(Duration::from_millis(60));
    }
}

/// Looks for an IC-7300 on `path`, trying the usual speeds. A port SeDiR already has
/// open is reported as it is.
pub fn probe(path: &str) -> Option<RigPort> {
    if let Some(rig) = open_rig(path) {
        return Some(rig.port.clone());
    }
    for baud in BAUDS {
        // Busy (another program has it) or gone: no use trying other speeds.
        let mut port = serial::open(path, baud).ok()?;
        port.write_all(&civ::frame(civ::IC7300, &[cmd::READ_FREQ])).ok()?;
        let started = Instant::now();
        let mut parser = Parser::default();
        let mut frames = Vec::new();
        let mut buf = [0u8; 256];
        while started.elapsed() < PROBE_WAIT {
            let n = port.read(&mut buf).ok()?;
            parser.push(&buf[..n], &mut frames);
            if frames.iter().any(|f| f.from == civ::IC7300 && f.to == civ::CONTROLLER && f.body.first() == Some(&cmd::READ_FREQ)) {
                return Some(RigPort { path: path.to_string(), baud, addr: civ::IC7300 });
            }
        }
    }
    None
}

/// IC-7300s on the serial ports that may belong to a radio.
pub fn discover() -> Vec<RigPort> {
    serial::radio_ports().into_iter().filter_map(|(path, _)| probe(&path)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn port_arguments_round_trip() {
        let p = RigPort { path: "COM22".into(), baud: 115_200, addr: 0x94 };
        assert_eq!(p.args(), "civ:COM22:115200:94");
        assert_eq!(RigPort::from_args(&p.args()), Some(p));
        let p = RigPort { path: "/dev/ttyUSB0".into(), baud: 19_200, addr: 0x94 };
        assert_eq!(RigPort::from_args(&p.args()), Some(p.clone()));
        assert_eq!(p.short(), "ttyUSB0");
        assert_eq!(RigPort::from_args("ip:192.168.2.1"), None);
    }

    #[test]
    fn dial_puts_the_signal_in_the_audio() {
        assert_eq!(dial_for(14_074_000.0, Mode::Usb), 14_074_000.0);
        assert_eq!(dial_for(7_030_000.0, Mode::Cw), 7_029_000.0);
        assert_eq!(dial_for(14_080_000.0, Mode::Rtty), 14_079_000.0);
        assert_eq!(sideband(Mode::Lsb), Sideband::Lower);
        assert!(!supports(Mode::Wfm));
    }

    /// Tunes the radio twice with the scope running and prints what it reports:
    /// `cargo test --lib live_tune -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn live_tune() {
        let Some(port) = discover().into_iter().next() else { return };
        let rig = connect(&port).expect("connect");
        let (tx, _rx) = std::sync::mpsc::channel();
        rig.start_scope(200e3, tx).unwrap();
        thread::sleep(Duration::from_millis(800));
        println!("start {:?}", rig.state().dial_hz);
        for hz in [14_075_140.0, 14_078_022.0, 14_074_000.0] {
            rig.set_frequency(hz).unwrap();
            rig.set_sideband(Sideband::Upper).unwrap();
            for _ in 0..6 {
                thread::sleep(Duration::from_millis(300));
                println!("  set {hz}: read {:?} settling {}", rig.state().dial_hz, rig.settling());
            }
        }
        rig.stop_scope();
    }

    /// Prints the radio's raw answers to the scope commands:
    /// `SEDIR_RIG=COM22 cargo test --lib raw_scope -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn raw_scope() {
        let Ok(path) = std::env::var("SEDIR_RIG") else { return };
        let mut port = serial::open(&path, 115_200).unwrap();
        let mut parser = Parser::default();
        let mut frames = Vec::new();
        let mut buf = [0u8; 2048];
        for body in [&[0x27u8, 0x10][..], &[0x27, 0x11], &[0x27, 0x10, 0x01], &[0x27, 0x11, 0x01], &[0x27, 0x14, 0x00], &[0x27, 0x15, 0x00]] {
            port.write_all(&civ::frame(civ::IC7300, body)).unwrap();
            let t = Instant::now();
            while t.elapsed() < Duration::from_millis(300) {
                let n = port.read(&mut buf).unwrap();
                parser.push(&buf[..n], &mut frames);
            }
            println!("sent {body:02X?}");
            for f in frames.drain(..).take(4) {
                println!("  {:02X} <- {:02X}: {:02X?}", f.to, f.from, &f.body[..f.body.len().min(20)]);
            }
        }
        let t = Instant::now();
        let mut count = 0;
        while t.elapsed() < Duration::from_secs(2) {
            let n = port.read(&mut buf).unwrap();
            parser.push(&buf[..n], &mut frames);
        }
        for f in frames.drain(..) {
            if count < 3 {
                println!("  {:02X} <- {:02X}: {:02X?}", f.to, f.from, &f.body[..f.body.len().min(20)]);
            }
            count += 1;
        }
        println!("{count} frames in 2 s");
        port.write_all(&civ::frame(civ::IC7300, &[0x27, 0x11, 0x00])).unwrap();
    }

    /// Finds the radio and prints what it reports for a few seconds:
    /// `cargo test --lib live_rig -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn live_rig() {
        let ports = serial::radio_ports();
        println!("ports: {ports:?}");
        let found = discover();
        println!("found: {found:?}");
        let Some(port) = found.first() else { return };
        let rig = connect(port).expect("connect");
        let (tx, rx) = std::sync::mpsc::channel();
        rig.start_scope(100e3, tx).unwrap();
        let started = Instant::now();
        let mut sweeps = 0;
        while started.elapsed() < Duration::from_secs(4) {
            if let Ok(s) = rx.recv_timeout(Duration::from_millis(200)) {
                if sweeps == 0 {
                    let max = s.levels.iter().max().unwrap();
                    println!("sweep {:.0}â€“{:.0} Hz, {} points, max {max}", s.lo_hz, s.hi_hz, s.levels.len());
                }
                sweeps += 1;
            }
        }
        rig.stop_scope();
        println!("{:?}, {sweeps} sweeps in 4 s", rig.state());
    }
}
