//! Icom CI-V protocol: framing, BCD frequencies and the spectrum scope's waveform data.
//!
//! A frame is `FE FE <to> <from> <command…> FD`. Frequencies are 5 bytes of BCD, least
//! significant pair first (14 074 000 Hz → 00 40 07 14 00).

pub const PREAMBLE: u8 = 0xFE;
pub const END: u8 = 0xFD;
/// Address SeDiR answers to (the usual controller address).
pub const CONTROLLER: u8 = 0xE0;
/// Transceive broadcasts go to this address.
pub const BROADCAST: u8 = 0x00;
/// Default CI-V address of the IC-7300.
pub const IC7300: u8 = 0x94;

/// Scope levels run from 0 to this.
pub const SCOPE_MAX_LEVEL: u8 = 160;

/// Commands used. None of them transmits.
pub mod cmd {
    pub const FREQ_REPORT: u8 = 0x00;
    pub const MODE_REPORT: u8 = 0x01;
    pub const READ_FREQ: u8 = 0x03;
    pub const READ_MODE: u8 = 0x04;
    pub const SET_FREQ: u8 = 0x05;
    pub const SET_MODE: u8 = 0x06;
    pub const SCOPE: u8 = 0x27;
    pub const OK: u8 = 0xFB;
    pub const NG: u8 = 0xFA;
    /// Scope sub-commands.
    pub const SCOPE_DATA: u8 = 0x00;
    pub const SCOPE_ON: u8 = 0x10;
    pub const SCOPE_OUTPUT: u8 = 0x11;
    pub const SCOPE_MODE: u8 = 0x14;
    pub const SCOPE_SPAN: u8 = 0x15;
    /// Operating modes.
    pub const LSB: u8 = 0x00;
    pub const USB: u8 = 0x01;
    pub const FIL1: u8 = 0x01;
}

/// A frame to send to `to`.
pub fn frame(to: u8, body: &[u8]) -> Vec<u8> {
    let mut f = vec![PREAMBLE, PREAMBLE, to, CONTROLLER];
    f.extend_from_slice(body);
    f.push(END);
    f
}

/// A frame received.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub to: u8,
    pub from: u8,
    /// Command, sub-command and data.
    pub body: Vec<u8>,
}

/// Cuts a byte stream into frames; a frame split between reads is completed later.
#[derive(Default)]
pub struct Parser {
    buf: Vec<u8>,
}

/// More than this without an end byte is noise (a scope frame is ~70 bytes).
const MAX_FRAME: usize = 1024;

impl Parser {
    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<Frame>) {
        self.buf.extend_from_slice(bytes);
        loop {
            let Some(start) = self.buf.windows(2).position(|w| w == [PREAMBLE, PREAMBLE]) else {
                // Keep a lone preamble byte at the end: its pair may come next.
                let keep = usize::from(self.buf.last() == Some(&PREAMBLE));
                let len = self.buf.len();
                self.buf.drain(..len - keep);
                return;
            };
            self.buf.drain(..start);
            let Some(end) = self.buf.iter().position(|&b| b == END) else {
                if self.buf.len() > MAX_FRAME {
                    self.buf.clear();
                }
                return;
            };
            let raw: Vec<u8> = self.buf.drain(..=end).collect();
            let inner = &raw[raw.iter().position(|&b| b != PREAMBLE).unwrap_or(raw.len() - 1)..raw.len() - 1];
            // A preamble inside means the start of this frame was lost; 0xFC is a collision.
            if inner.len() >= 3 && !inner.contains(&PREAMBLE) && !inner.contains(&0xFC) {
                out.push(Frame { to: inner[0], from: inner[1], body: inner[2..].to_vec() });
            }
        }
    }
}

/// Hz as 5 bytes of BCD, least significant first.
pub fn to_bcd(value: u64) -> [u8; 5] {
    let mut v = value;
    let mut out = [0u8; 5];
    for b in &mut out {
        let lo = (v % 10) as u8;
        v /= 10;
        let hi = (v % 10) as u8;
        v /= 10;
        *b = (hi << 4) | lo;
    }
    out
}

/// BCD bytes, least significant first; None if a digit is not decimal.
pub fn from_bcd(bytes: &[u8]) -> Option<u64> {
    let mut v = 0u64;
    for &b in bytes.iter().rev() {
        let (hi, lo) = (b >> 4, b & 0x0F);
        if hi > 9 || lo > 9 {
            return None;
        }
        v = v * 100 + (hi * 10 + lo) as u64;
    }
    Some(v)
}

/// One full sweep of the scope.
#[derive(Clone, Debug, PartialEq)]
pub struct ScopeSweep {
    /// Frequencies of the left and right edges (Hz).
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Centre mode (the scope follows the dial) rather than fixed edges.
    pub centred: bool,
    /// Levels from 0 to `SCOPE_MAX_LEVEL`, left to right.
    pub levels: Vec<u8>,
}

/// Puts a sweep together from its numbered pieces (`27 00` frames). Over USB the
/// IC-7300 sends 11: the first gives the edges, the others 50 levels each (475 in all).
#[derive(Default)]
pub struct ScopeAssembler {
    edges: Option<(f64, f64, bool)>,
    levels: Vec<u8>,
    next: u8,
}

impl ScopeAssembler {
    /// `data` follows the `27 00` command: scope (main/sub), piece number, piece count,
    /// then the piece. Returns the sweep when its last piece arrives.
    pub fn push(&mut self, data: &[u8]) -> Option<ScopeSweep> {
        let (&seq, &count) = (data.get(1)?, data.get(2)?);
        let (seq, count) = (from_bcd(&[seq])? as u8, from_bcd(&[count])? as u8);
        let rest = &data[3..];
        if seq == 1 {
            // Mode, 5 bytes frequency, 5 bytes span or upper edge, out-of-range flag.
            if rest.len() < 12 {
                self.edges = None;
                return None;
            }
            let (f1, f2) = (from_bcd(&rest[1..6])? as f64, from_bcd(&rest[6..11])? as f64);
            // 0 centre, 1 fixed, 2 scroll-centre, 3 scroll-fixed.
            let centred = matches!(rest[0], 0 | 2);
            self.edges = Some(if centred { (f1 - f2, f1 + f2, true) } else { (f1, f2, false) });
            self.levels.clear();
            self.levels.extend_from_slice(&rest[12..]);
        } else if self.edges.is_some() && seq == self.next {
            self.levels.extend_from_slice(rest);
        } else {
            self.edges = None;
            return None;
        }
        self.next = seq + 1;
        if seq < count {
            return None;
        }
        let (lo_hz, hi_hz, centred) = self.edges.take()?;
        (hi_hz > lo_hz && !self.levels.is_empty()).then(|| ScopeSweep { lo_hz, hi_hz, centred, levels: std::mem::take(&mut self.levels) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bcd_round_trip() {
        assert_eq!(to_bcd(14_074_000), [0x00, 0x40, 0x07, 0x14, 0x00]);
        assert_eq!(from_bcd(&[0x00, 0x40, 0x07, 0x14, 0x00]), Some(14_074_000));
        assert_eq!(from_bcd(&to_bcd(1_234_567_890)), Some(1_234_567_890));
        assert_eq!(from_bcd(&[0x1A]), None);
    }

    #[test]
    fn parser_cuts_frames_across_reads() {
        let mut p = Parser::default();
        let mut out = Vec::new();
        let f = frame(IC7300, &[cmd::READ_FREQ]);
        assert_eq!(f, [0xFE, 0xFE, 0x94, 0xE0, 0x03, 0xFD]);
        // A reply split in two, with noise before it and a doubled preamble.
        let reply = [0x55, 0xFE, 0xFE, 0xFE, 0xE0, 0x94, 0x03, 0x00, 0x40, 0x07, 0x14, 0x00, 0xFD];
        p.push(&reply[..5], &mut out);
        assert!(out.is_empty());
        p.push(&reply[5..], &mut out);
        assert_eq!(out, [Frame { to: 0xE0, from: 0x94, body: vec![0x03, 0x00, 0x40, 0x07, 0x14, 0x00] }]);
        // A frame whose start was lost is dropped, the next one kept.
        out.clear();
        p.push(&[0x07, 0x14, 0xFD, 0xFE, 0xFE, 0x00, 0x94, 0x01, 0x01, 0x01, 0xFD], &mut out);
        assert_eq!(out, [Frame { to: 0x00, from: 0x94, body: vec![0x01, 0x01, 0x01] }]);
    }

    /// Pieces as the IC-7300 sends them in centre mode: ±50 kHz around 14.100 MHz.
    #[test]
    fn scope_sweep_is_assembled() {
        let mut a = ScopeAssembler::default();
        let mut first = vec![0x00, 0x01, 0x11, 0x00];
        first.extend(to_bcd(14_100_000));
        first.extend(to_bcd(50_000));
        first.push(0x00);
        assert_eq!(a.push(&first), None);
        let mut sweep = None;
        for seq in 2..=11u8 {
            let n = if seq == 11 { 25 } else { 50 };
            let mut piece = vec![0x00, ((seq / 10) << 4) | (seq % 10), 0x11];
            piece.extend(std::iter::repeat_n(seq * 10, n));
            sweep = a.push(&piece);
            if seq < 11 {
                assert_eq!(sweep, None);
            }
        }
        let s = sweep.expect("sweep");
        assert_eq!((s.lo_hz, s.hi_hz, s.centred), (14_050_000.0, 14_150_000.0, true));
        assert_eq!(s.levels.len(), 475);
        assert_eq!((s.levels[0], s.levels[474]), (20, 110));
        // A missing piece drops the sweep.
        assert_eq!(a.push(&first), None);
        assert_eq!(a.push(&[0x00, 0x03, 0x11, 1, 2, 3]), None);
        assert_eq!(a.push(&[0x00, 0x11, 0x11, 1, 2, 3]), None);
    }
}
