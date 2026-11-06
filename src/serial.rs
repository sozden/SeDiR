//! A minimal serial port, enough for a radio's CAT link: 8N1 at a given speed, short
//! read timeouts, and the RTS and DTR lines held off (radios can be set to transmit or
//! key CW on them). Also lists the ports that may belong to a radio.

use std::fs::File;
use std::io::{self, Read, Write};

/// An open port. Reads return `Ok(0)` when nothing arrived within a few tens of ms.
pub struct Port {
    file: File,
}

impl Port {
    pub fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.file.read(buf)
    }

    pub fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.file.write_all(bytes)?;
        self.file.flush()
    }

    /// A second handle on the same port, so one thread can read while another writes.
    pub fn try_clone(&self) -> io::Result<Port> {
        Ok(Port { file: self.file.try_clone()? })
    }
}

pub use imp::{open, radio_ports};

#[cfg(windows)]
mod imp {
    use std::ffi::c_void;
    use std::fs::OpenOptions;
    use std::io;
    use std::os::windows::fs::OpenOptionsExt;
    use std::os::windows::io::AsRawHandle;

    use super::Port;

    #[repr(C)]
    #[derive(Default)]
    struct Dcb {
        dcb_length: u32,
        baud_rate: u32,
        /// fBinary, fParity, flow control, fDtrControl, fRtsControl… as bits.
        flags: u32,
        w_reserved: u16,
        xon_lim: u16,
        xoff_lim: u16,
        byte_size: u8,
        parity: u8,
        stop_bits: u8,
        xon_char: i8,
        xoff_char: i8,
        error_char: i8,
        eof_char: i8,
        evt_char: i8,
        w_reserved1: u16,
    }

    #[repr(C)]
    struct CommTimeouts {
        read_interval: u32,
        read_total_multiplier: u32,
        read_total_constant: u32,
        write_total_multiplier: u32,
        write_total_constant: u32,
    }

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetCommState(h: *mut c_void, dcb: *mut Dcb) -> i32;
        fn SetCommState(h: *mut c_void, dcb: *const Dcb) -> i32;
        fn SetCommTimeouts(h: *mut c_void, t: *const CommTimeouts) -> i32;
        fn EscapeCommFunction(h: *mut c_void, func: u32) -> i32;
        fn PurgeComm(h: *mut c_void, flags: u32) -> i32;
        fn QueryDosDeviceW(name: *const u16, target: *mut u16, max: u32) -> u32;
    }

    const CLRRTS: u32 = 4;
    const CLRDTR: u32 = 6;
    /// PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR.
    const PURGE_ALL: u32 = 0x0F;
    /// Only fBinary: no parity, no flow control, DTR and RTS disabled (held low).
    const FLAGS_BINARY: u32 = 1;

    fn check(ok: i32) -> io::Result<()> {
        if ok != 0 { Ok(()) } else { Err(io::Error::last_os_error()) }
    }

    /// `name` is e.g. "COM22".
    pub fn open(name: &str, baud: u32) -> io::Result<Port> {
        let file = OpenOptions::new().read(true).write(true).share_mode(0).open(format!(r"\\.\{name}"))?;
        let h = file.as_raw_handle() as *mut c_void;
        // SAFETY: `h` is the open port's handle; the structures are laid out as in winbase.h.
        unsafe {
            let mut dcb = Dcb { dcb_length: std::mem::size_of::<Dcb>() as u32, ..Default::default() };
            check(GetCommState(h, &mut dcb))?;
            dcb.baud_rate = baud;
            dcb.flags = FLAGS_BINARY;
            dcb.byte_size = 8;
            dcb.parity = 0;
            dcb.stop_bits = 0;
            check(SetCommState(h, &dcb))?;
            // Return what has arrived at once, otherwise after 20 ms.
            let t = CommTimeouts {
                read_interval: u32::MAX,
                read_total_multiplier: u32::MAX,
                read_total_constant: 20,
                write_total_multiplier: 0,
                write_total_constant: 500,
            };
            check(SetCommTimeouts(h, &t))?;
            check(EscapeCommFunction(h, CLRRTS))?;
            check(EscapeCommFunction(h, CLRDTR))?;
            PurgeComm(h, PURGE_ALL);
        }
        Ok(Port { file })
    }

    /// Serial ports of Silicon Labs CP210x bridges (the IC-7300 and other Icom radios use
    /// one), as (name, description).
    pub fn radio_ports() -> Vec<(String, String)> {
        let mut buf = vec![0u16; 1 << 18];
        // SAFETY: the buffer holds `len` u16s; a null name lists every DOS device name.
        let n = unsafe { QueryDosDeviceW(std::ptr::null(), buf.as_mut_ptr(), buf.len() as u32) } as usize;
        let names: Vec<String> = buf[..n].split(|&c| c == 0).filter(|s| !s.is_empty()).map(String::from_utf16_lossy).collect();
        let mut ports: Vec<(String, String)> = names
            .into_iter()
            .filter(|n| n.starts_with("COM") && n[3..].chars().all(|c| c.is_ascii_digit()))
            .filter_map(|name| {
                let wide: Vec<u16> = name.encode_utf16().chain([0]).collect();
                let mut target = vec![0u16; 1024];
                // SAFETY: as above, for one name.
                let n = unsafe { QueryDosDeviceW(wide.as_ptr(), target.as_mut_ptr(), target.len() as u32) } as usize;
                let target = String::from_utf16_lossy(&target[..n]).trim_end_matches('\0').to_string();
                target.contains("Silabser").then_some((name, target))
            })
            .collect();
        ports.sort_by_key(|(n, _)| n[3..].parse::<u32>().unwrap_or(0));
        ports
    }
}

#[cfg(target_os = "linux")]
mod imp {
    use std::fs::OpenOptions;
    use std::io;
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;

    use super::Port;

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct Termios {
        iflag: u32,
        oflag: u32,
        cflag: u32,
        lflag: u32,
        line: u8,
        cc: [u8; 32],
        ispeed: u32,
        ospeed: u32,
    }

    unsafe extern "C" {
        fn tcgetattr(fd: i32, t: *mut Termios) -> i32;
        fn tcsetattr(fd: i32, action: i32, t: *const Termios) -> i32;
        fn cfmakeraw(t: *mut Termios);
        fn cfsetspeed(t: *mut Termios, speed: u32) -> i32;
        fn tcflush(fd: i32, queue: i32) -> i32;
        fn fcntl(fd: i32, cmd: i32, ...) -> i32;
        fn ioctl(fd: i32, request: u64, ...) -> i32;
    }

    const O_NOCTTY: i32 = 0o400;
    const O_NONBLOCK: i32 = 0o4000;
    const F_GETFL: i32 = 3;
    const F_SETFL: i32 = 4;
    const CREAD: u32 = 0o200;
    const HUPCL: u32 = 0o2000;
    const CLOCAL: u32 = 0o4000;
    const CRTSCTS: u32 = 0o20000000000;
    const VTIME: usize = 5;
    const VMIN: usize = 6;
    const TCSANOW: i32 = 0;
    const TCIOFLUSH: i32 = 2;
    const TIOCMBIC: u64 = 0x5417;
    const TIOCM_DTR: i32 = 0x002;
    const TIOCM_RTS: i32 = 0x004;

    fn speed(baud: u32) -> io::Result<u32> {
        Ok(match baud {
            4800 => 0o14,
            9600 => 0o15,
            19200 => 0o16,
            38400 => 0o17,
            57600 => 0o10001,
            115200 => 0o10002,
            _ => return Err(io::Error::new(io::ErrorKind::InvalidInput, "unsupported speed")),
        })
    }

    fn check(r: i32) -> io::Result<()> {
        if r >= 0 { Ok(()) } else { Err(io::Error::last_os_error()) }
    }

    /// `name` is a device path, e.g. "/dev/ttyUSB0".
    pub fn open(name: &str, baud: u32) -> io::Result<Port> {
        let file = OpenOptions::new().read(true).write(true).custom_flags(O_NOCTTY | O_NONBLOCK).open(name)?;
        let fd = file.as_raw_fd();
        // SAFETY: `fd` is the open port; Termios is glibc's struct termios on Linux.
        unsafe {
            // Lower RTS and DTR first: some radios key the transmitter on them.
            check(ioctl(fd, TIOCMBIC, &(TIOCM_DTR | TIOCM_RTS) as *const i32))?;
            let mut t: Termios = std::mem::zeroed();
            check(tcgetattr(fd, &mut t))?;
            cfmakeraw(&mut t);
            t.cflag |= CLOCAL | CREAD;
            t.cflag &= !(HUPCL | CRTSCTS);
            t.cc[VMIN] = 0;
            t.cc[VTIME] = 1;
            check(cfsetspeed(&mut t, speed(baud)?))?;
            check(tcsetattr(fd, TCSANOW, &t))?;
            check(ioctl(fd, TIOCMBIC, &(TIOCM_DTR | TIOCM_RTS) as *const i32))?;
            // Blocking again, with the 0.1 s read timeout set above.
            let flags = fcntl(fd, F_GETFL);
            check(fcntl(fd, F_SETFL, flags & !O_NONBLOCK))?;
            tcflush(fd, TCIOFLUSH);
        }
        Ok(Port { file })
    }

    /// Serial ports whose USB name shows an Icom radio or a CP210x bridge, as
    /// (device path, name).
    pub fn radio_ports() -> Vec<(String, String)> {
        let Ok(entries) = std::fs::read_dir("/dev/serial/by-id") else { return Vec::new() };
        let mut ports: Vec<(String, String)> = entries
            .filter_map(|e| e.ok())
            .filter_map(|e| {
                let name = e.file_name().to_string_lossy().to_string();
                let wanted = name.contains("IC-") || name.contains("CP210") || name.contains("Silicon_Labs");
                let path = std::fs::canonicalize(e.path()).ok()?;
                wanted.then(|| (path.to_string_lossy().to_string(), name))
            })
            .collect();
        ports.sort();
        ports
    }
}

#[cfg(not(any(windows, target_os = "linux")))]
mod imp {
    use super::Port;

    pub fn open(_name: &str, _baud: u32) -> std::io::Result<Port> {
        Err(std::io::Error::new(std::io::ErrorKind::Unsupported, "serial ports are not supported here"))
    }

    pub fn radio_ports() -> Vec<(String, String)> {
        Vec::new()
    }
}
