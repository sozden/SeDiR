//! The main window.

use std::sync::mpsc::{self, Receiver};

use eframe::egui::{
    self, Align2, Color32, ColorImage, CornerRadius, FontId, Mesh, Pos2, Rect, RichText, Sense, Shape, Stroke, TextureHandle,
    TextureOptions, pos2, vec2,
};

use sedir::aprs::{self, Aprs};
use sedir::audio::{self, AudioBuffer, AudioOutput, OutputDevice, Volume};
use sedir::bandplan;
use sedir::beacon::{self, BeaconStatus, QO100_BEACON_HZ, SharedBeacon};
use sedir::classify::{self, Classification, Reason};
use sedir::demod::Mode;
use sedir::detect::{self, Signal};
use sedir::device::{self, DeviceInfo, DeviceKind, FreqCheck, Limits};
use sedir::freq;
use sedir::identify::{Identity, Kind};
use sedir::identities::Identities;
use sedir::ft8::worker::{DIALS, FT4_DIALS, Ft8, Ft8Message, dials};
use sedir::ft8::{FT4, FT8};
use sedir::listen::{ListenSettings, Listener};
use sedir::radio::Tuning;
use sedir::rds::RdsInfo;
use sedir::rig::{self, Rig, RigPort, Sideband};
use sedir::source::{self, Command, Event, Frame, Handle, Stats, View};
use sedir::stations::Stations;

use crate::i18n::{Lang, Strings, fill};
use crate::settings::Settings;
use crate::ui::palette::*;
use crate::ui::{
    Icon, apply_theme, badge, brand, chip, colormap, divider, dot, freq_tuner, icon_button, level_bar, medium, metric, row, section, semi, slider, toggle,
    wheel_steps,
};

const WATERFALL_WIDTH: usize = 2048;
const WATERFALL_ROWS: usize = 400;
/// Weight of a new spectrum frame in the displayed (smoothed) one.
const SMOOTHING: f32 = 0.4;
/// Signals are searched every this many frames.
const SCAN_EVERY_FRAMES: u32 = 6;
/// Used until the user picks a frequency (2 m amateur band).
const DEFAULT_FREQUENCY: f64 = 145_500_000.0;
const DEFAULT_THRESHOLD_DB: f32 = 8.0;
/// Mouse wheel steps offered for the listening frequency (Hz).
const STEPS: [f64; 12] = [1.0, 10.0, 100.0, 500.0, 1e3, 2.5e3, 5e3, 6.25e3, 10e3, 12.5e3, 25e3, 100e3];
/// Narrowest visible band offered (Hz).
const MIN_SPAN: f64 = 5e3;
/// Window width (points) from which the settings are laid out in two columns.
const WIDE_WINDOW: f32 = 1700.0;
/// The stream falls short below this share of the sample rate…
const STREAM_SHORT: f64 = 0.95;
/// …for this many one-second reports in a row: then the band is narrowed.
const STREAM_SHORT_REPORTS: u32 = 4;
/// Narrowest window (points) that still leaves the spectrum some room beside two columns.
const TWO_COLUMNS_MIN: f32 = 1250.0;
/// Window width (points) from which FT8/FT4 messages go beside the spectrum by default.
const FT_RIGHT_MIN: f32 = 1800.0;
/// Audio pitch (Hz) a clicked signal is put at while a radio's sound is measured.
const RIG_MEASURE_PITCH_HZ: f64 = 1500.0;
/// Half the part of the radio's audio band (3 kHz filter) used for measuring, around it.
const RIG_MEASURE_BAND_HZ: f64 = 1250.0;
const ZOOM_STEP: f32 = 0.1;
const ZOOM_RANGE: (f32, f32) = (0.7, 2.5);
/// Subscriber id of the listening thread at the source.
const LISTEN_ID: u32 = 1;
/// Blocks the listening thread may have queued (~0.6 s).
const LISTEN_QUEUE: usize = 32;
/// Subscriber id of the station name scanner.
const SCAN_ID: u32 = 2;
/// Subscriber id of a mode recognition job.
const CLASSIFY_ID: u32 = 3;
/// Subscriber id of the beacon tracker.
const BEACON_ID: u32 = 4;
/// Subscriber ids of the FT8 and FT4 decoders.
const FT_IDS: [u32; 2] = [5, 6];
/// The one naming the signals in view.
const IDENTIFY_ID: u32 = 7;
/// The APRS decoder.
const APRS_ID: u32 = 8;
/// Audio range of FT8/FT4 above the dial frequency (Hz), shaded on the spectrum.
const FT8_AUDIO_HZ: (f64, f64) = (100.0, 3100.0);

/// One of the slot decoders (FT8, FT4) with its switch and dial frequency.
struct FtDecoder {
    worker: Ft8,
    on: bool,
    /// Dial frequency (radio frequency, Hz).
    dial_hz: f64,
}

impl FtDecoder {
    fn name(&self) -> &'static str {
        self.worker.protocol.name
    }
}
/// Converter LO of a QO-100 LNB: the beacon can be followed with it.
const QO100_LO_HZ: f64 = 9_750e6;
/// QO-100 narrow-band transponder (Hz, from just below the lower beacon).
const QO100_NB_HZ: (f64, f64) = (10_489.495e6, 10_490.000e6);
/// How far below the transponder the receiver is centred, keeping its DC spike out.
const QO100_DC_GAP_HZ: f64 = 50e3;
/// Signals at least this wide and this far above the noise, inside the FM broadcast
/// bands (OIRT 65.8–74 MHz included), are searched for RDS.
const FM_MIN_WIDTH_HZ: f64 = 50e3;
const FM_MIN_SNR_DB: f32 = 12.0;
const FM_BANDS_HZ: (f64, f64) = (64e6, 110e6);
const LOGO_PIXELS: usize = 128;
const DEFAULT_VOLUME: f32 = 60.0;

#[derive(Clone, Copy, PartialEq)]
struct FrameInfo {
    center_hz: f64,
    sample_rate: f64,
    lo_hz: f64,
    hi_hz: f64,
    bin_hz: f64,
    points: usize,
}

pub struct SedirApp {
    lang: Lang,
    /// Text size is chosen (saved, or picked from the screen size on the first frames).
    zoom_ready: bool,
    /// Stream reports in a row that fell short of the sample rate.
    short_stats: u32,
    /// Shown under the band choice after it was narrowed because the stream fell short.
    rate_note: Option<String>,
    /// Height (points) the settings cards took last frame, all columns together.
    cards_height: f32,
    settings: Settings,

    devices: Vec<DeviceInfo>,
    discovery: Option<Receiver<Vec<DeviceInfo>>>,
    device_index: usize,
    limits: Limits,
    driver_model: String,
    network_entry: String,

    handle: Option<Handle>,
    opened: bool,
    error: Option<String>,
    stats: Stats,

    /// Receiver centre and listening frequency, as radio frequencies (before the converter).
    center_hz: f64,
    vfo_hz: f64,
    /// Local oscillator of a converter in front of the receiver (LNB, up-converter):
    /// radio frequency = receiver frequency + this. 0 without one; negative for an
    /// up-converter.
    lo_hz: f64,
    /// Error of that LO (Hz), measured on a beacon or set by hand: the effective LO is
    /// `lo_hz + correction_hz`.
    correction_hz: f64,
    beacon_lock: bool,
    beacon: Option<SharedBeacon>,
    /// FT8 and FT4.
    ft: [FtDecoder; 2],
    aprs: Aprs,
    aprs_on: bool,
    /// APRS channel (radio frequency, Hz).
    aprs_hz: f64,
    sample_rate: f64,
    gain_db: f64,
    auto_gain: bool,
    view: View,
    step_hz: f64,
    threshold_db: f32,
    entry: String,
    entry_note: Option<(String, Color32)>,

    frame: Option<FrameInfo>,
    smoothed: Vec<f32>,
    range: (f32, f32),
    waterfall: ColorImage,
    waterfall_tex: Option<TextureHandle>,
    signals: Vec<Signal>,
    frames_since_scan: u32,

    mode: Mode,
    bandwidth_hz: f64,
    squelch_on: bool,
    squelch_db: f32,
    listener: Listener,
    stations: Stations,
    find_names: bool,
    identities: Identities,
    identify: bool,
    /// What the signals in view are, by the last frame (receiver frequencies).
    kinds: Vec<Identity>,
    rds: Option<RdsInfo>,
    auto_mode: bool,
    /// Recognition in progress.
    classifying: Option<Receiver<Option<Classification>>>,
    /// Last result: Some(Some) recognised, Some(None) failed.
    classification: Option<Option<Classification>>,

    audio_buffer: AudioBuffer,
    volume: Volume,
    volume_pct: f32,
    muted: bool,
    audio_devices: Vec<OutputDevice>,
    audio_device: Option<String>,
    audio: Option<AudioOutput>,
    audio_error: Option<String>,

    logo_tex: TextureHandle,

    /// Connection to a transceiver: the receiver itself, or one linked to another receiver.
    rig: Option<std::sync::Arc<Rig>>,
    /// Link a transceiver's dial to the listening frequency of the SDR in use.
    rig_sync: bool,
    /// What SeDiR last set on the radio, and what it last saw there (dial, sideband).
    rig_sent: Option<(f64, Sideband)>,
    rig_seen: Option<(f64, Option<Sideband>)>,
    rig_error: Option<String>,
    /// Samples per second of the stream when not the band shown (a radio's sound).
    stream_rate: Option<f64>,
    /// When the receiver opened, and when the last spectrum frame came.
    opened_at: Option<std::time::Instant>,
    last_frame_at: Option<std::time::Instant>,
}

impl SedirApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        apply_theme(&cc.egui_ctx);
        // A dark title bar, whatever the system's own setting.
        cc.egui_ctx.send_viewport_cmd(egui::ViewportCommand::SetTheme(egui::SystemTheme::Dark));
        let settings = Settings::load();
        if let Some(z) = settings.zoom {
            cc.egui_ctx.set_zoom_factor(z.clamp(ZOOM_RANGE.0, ZOOM_RANGE.1));
        }
        let center = settings.frequency_hz.unwrap_or(DEFAULT_FREQUENCY);
        let limits = DeviceKind::Other.limits();
        let mode = settings.mode.as_deref().and_then(Mode::from_name).unwrap_or(Mode::Nfm);
        let volume_pct = settings.volume.unwrap_or(DEFAULT_VOLUME);
        let logo = ColorImage::from_rgba_unmultiplied([LOGO_PIXELS, LOGO_PIXELS], &crate::logo::rgba(LOGO_PIXELS, false));
        let find_names = settings.find_names.unwrap_or(true);
        let identify = settings.identify.unwrap_or(true);
        let lo_hz = settings.lo_hz.unwrap_or(0.0);
        let correction_hz = settings.correction_hz.unwrap_or(0.0);
        let beacon_lock = settings.beacon_lock.unwrap_or(true);
        let auto_mode = settings.auto_mode.unwrap_or(true);
        let mut app = Self {
            aprs: Aprs::default(),
            aprs_on: settings.aprs_on.unwrap_or(false),
            aprs_hz: settings.aprs_hz.unwrap_or(aprs::CHANNELS[0].0),
            ft: [
                FtDecoder {
                    worker: Ft8::new(&FT8),
                    on: settings.ft8_on.unwrap_or(false),
                    dial_hz: settings.ft8_dial_hz.unwrap_or(DIALS[0].0),
                },
                FtDecoder {
                    worker: Ft8::new(&FT4),
                    on: settings.ft4_on.unwrap_or(false),
                    dial_hz: settings.ft4_dial_hz.unwrap_or(FT4_DIALS[0].0),
                },
            ],
            correction_hz,
            beacon_lock,
            beacon: None,
            auto_mode,
            classifying: None,
            classification: None,
            stations: Stations::new(find_names),
            find_names,
            identities: Identities::new(identify),
            identify,
            kinds: Vec::new(),
            rds: None,
            mode,
            bandwidth_hz: mode.default_bandwidth(),
            squelch_on: false,
            squelch_db: -60.0,
            listener: Listener::new(ListenSettings {
                frequency_hz: center,
                mode,
                bandwidth_hz: mode.default_bandwidth(),
                squelch_db: None,
                audio_rate: 48_000.0,
            }),
            audio_buffer: AudioBuffer::default(),
            volume: Volume::new(volume_gain(volume_pct)),
            volume_pct,
            muted: false,
            audio_devices: audio::output_devices(),
            audio_device: settings.audio_device.clone(),
            audio: None,
            audio_error: None,
            logo_tex: cc.egui_ctx.load_texture("logo", logo, TextureOptions::LINEAR),
            lang: settings.lang.unwrap_or_else(Lang::from_system),
            zoom_ready: settings.zoom.is_some(),
            short_stats: 0,
            rate_note: None,
            cards_height: 0.0,
            threshold_db: settings.threshold_db.unwrap_or(DEFAULT_THRESHOLD_DB),
            settings,
            devices: Vec::new(),
            discovery: None,
            device_index: 0,
            sample_rate: limits.max_rate,
            limits,
            driver_model: String::new(),
            network_entry: String::new(),
            handle: None,
            opened: false,
            error: None,
            stats: Stats::default(),
            center_hz: center,
            vfo_hz: center,
            lo_hz,
            gain_db: 30.0,
            auto_gain: false,
            view: View::full(2.4e6),
            step_hz: mode.default_step(),
            entry: String::new(),
            entry_note: None,
            frame: None,
            smoothed: Vec::new(),
            range: (-110.0, -30.0),
            waterfall: ColorImage::new([WATERFALL_WIDTH, WATERFALL_ROWS], vec![DEEP; WATERFALL_WIDTH * WATERFALL_ROWS]),
            waterfall_tex: None,
            signals: Vec::new(),
            frames_since_scan: 0,
            rig: None,
            rig_sync: false,
            rig_sent: None,
            rig_seen: None,
            rig_error: None,
            stream_rate: None,
            opened_at: None,
            last_frame_at: None,
        };
        app.rig_sync = app.settings.rig_sync.unwrap_or(false);
        app.discover(&cc.egui_ctx);
        app
    }

    fn t(&self) -> &'static Strings {
        self.lang.strings()
    }

    // ---- Devices ----

    /// Searches for receivers in the background.
    fn discover(&mut self, ctx: &egui::Context) {
        let (tx, rx) = mpsc::channel();
        let network = self.settings.network_devices.clone();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(device::discover(&network));
            ctx.request_repaint();
        });
        self.discovery = Some(rx);
    }

    fn poll_discovery(&mut self) {
        let Some(found) = self.discovery.as_ref().and_then(|rx| rx.try_recv().ok()) else { return };
        self.discovery = None;
        self.devices = found;
        let index = self
            .settings
            .device
            .as_ref()
            .and_then(|args| self.devices.iter().position(|d| &d.args == args))
            .unwrap_or(0);
        if !self.devices.is_empty() {
            self.select_device(index);
        }
    }

    fn device(&self) -> Option<&DeviceInfo> {
        self.devices.get(self.device_index)
    }

    /// The receiver is a transceiver (spectrum from its scope, sound from its receiver).
    fn is_rig(&self) -> bool {
        self.device().is_some_and(|d| d.kind.is_rig())
    }

    /// A transceiver that can be linked to the SDR in use.
    fn linkable_rig(&self) -> Option<&DeviceInfo> {
        if self.is_rig() { None } else { self.devices.iter().find(|d| d.kind.is_rig()) }
    }

    /// Keeps the connection to a transceiver while it is the running receiver or linked,
    /// follows its dial and sideband when they are changed on the radio, and sets them
    /// from the listening frequency and mode otherwise. The radio's dial is taken first.
    fn update_rig(&mut self) {
        let receiver = self.is_rig() && self.handle.is_some();
        let device = if receiver { self.device() } else if self.rig_sync { self.linkable_rig() } else { None };
        let port = device.and_then(|d| RigPort::from_args(&d.args));
        match (&port, &self.rig) {
            (None, Some(_)) => {
                self.rig = None;
                (self.rig_sent, self.rig_seen) = (None, None);
            }
            (Some(p), current) if current.as_ref().is_none_or(|r| r.port.path != p.path || r.state().lost) => match rig::connect(p) {
                Ok(r) => {
                    self.rig = Some(r);
                    (self.rig_sent, self.rig_seen, self.rig_error) = (None, None, None);
                }
                Err(e) => {
                    self.rig = None;
                    self.rig_error = Some(e);
                    if !receiver {
                        self.rig_sync = false;
                    }
                }
            },
            _ => {}
        }
        let Some(radio) = self.rig.clone() else { return };
        // The radio works in the receiver's frequencies when it is the receiver.
        let lo = if receiver { self.lo() } else { 0.0 };
        let state = radio.state();
        if radio.settling() {
            return;
        }
        let Some(dial) = state.dial_hz else { return };
        let seen = (dial, state.sideband);
        if self.rig_seen != Some(seen) {
            self.rig_seen = Some(seen);
            let ours = self.rig_sent.is_some_and(|(d, sb)| d == dial && Some(sb) == state.sideband);
            rig::log(|| format!("app seen {seen:?} sent {:?} vfo {} ours {ours}", self.rig_sent, self.vfo_hz));
            if !ours {
                // Changed on the radio: SeDiR follows.
                match state.sideband {
                    Some(Sideband::Lower) if self.mode != Mode::Lsb => self.set_mode(Mode::Lsb),
                    Some(Sideband::Upper) if rig::sideband(self.mode) == Sideband::Lower || (receiver && !rig::supports(self.mode)) => {
                        self.set_mode(Mode::Usb)
                    }
                    _ => {}
                }
                self.rig_sent = Some((dial, rig::sideband(self.mode)));
                let hz = dial + rig::audio_offset(self.mode) + lo;
                if receiver {
                    self.vfo_hz = hz;
                    self.center_hz = dial + lo;
                    self.entry_note = None;
                } else {
                    self.set_vfo(hz);
                }
                return;
            }
        }
        let target = (rig::dial_for(self.vfo_hz - lo, self.mode), rig::sideband(self.mode));
        let reachable = (rig::RANGE_HZ.0..=rig::RANGE_HZ.1).contains(&target.0);
        if reachable && self.rig_sent != Some(target) {
            rig::log(|| format!("app push {target:?} (sent {:?})", self.rig_sent));
            let result = radio.set_frequency(target.0).and_then(|_| radio.set_sideband(target.1));
            self.rig_error = result.err();
            self.rig_sent = Some(target);
            self.rig_seen = Some((target.0, Some(target.1)));
            if receiver {
                self.center_hz = target.0 + lo;
            }
        }
    }

    /// Takes the nominal limits of the device and opens the widest band it carries.
    fn select_device(&mut self, index: usize) {
        self.device_index = index;
        let Some(kind) = self.device().map(|d| d.kind) else { return };
        self.limits = kind.limits();
        self.driver_model.clear();
        // The widest band, unless a narrower one was kept for this device.
        let kept = self.device().and_then(|d| self.settings.device_rate(&d.args));
        self.sample_rate = kept.map_or(self.limits.max_rate, |r| self.limits.nearest_rate(r));
        self.rate_note = None;
        self.gain_db = kind.default_gain();
        self.auto_gain = false;
        self.view = View::full(self.sample_rate);
        self.entry_note = self.frequency_note(self.vfo_hz).err().or_else(|| self.frequency_note(self.vfo_hz).ok().flatten());
    }

    /// Whether the radio frequency `hz` can be received (after the converter, if any): Ok
    /// with an optional caution, or Err with the reason. The range is given in radio
    /// frequencies too.
    fn frequency_note(&self, hz: f64) -> Result<Option<(String, Color32)>, (String, Color32)> {
        let t = self.t();
        let name = self.device().map_or(DeviceKind::Other.name(), |d| d.kind.name());
        let (lo, hi) = (freq::short(self.limits.min_hz + self.lo()), freq::short(self.limits.max_hz + self.lo()));
        match self.limits.check(hz - self.lo()) {
            FreqCheck::Ok => Ok(None),
            FreqCheck::Weak => {
                let below = freq::short(self.limits.weak_below_hz.unwrap_or(0.0));
                Ok(Some((fill(t.weak_range, &[&name, &freq::short(hz), &below]), WARN)))
            }
            FreqCheck::TooLow => Err((fill(t.too_low, &[&freq::short(hz), &name, &lo, &hi]), BAD)),
            FreqCheck::TooHigh => Err((fill(t.too_high, &[&freq::short(hz), &name, &lo, &hi]), BAD)),
        }
    }

    /// Leaves a frequency this receiver cannot get (one kept from another receiver) for one
    /// it can, and says so. False if there was no need.
    fn enter_range(&mut self) -> bool {
        let old = self.vfo_hz;
        let hz = (self.limits.nearest_start(old - self.lo()) + self.lo()).round();
        if self.is_rig() || self.frequency_note(old).is_ok() || self.frequency_note(hz).is_err() {
            return false;
        }
        if let Some(mode) = bandplan::hint(hz) {
            self.set_mode(mode);
        }
        self.vfo_hz = hz;
        self.centre_on(hz);
        let name = self.device().map_or(DeviceKind::Other.name(), |d| d.kind.name());
        self.entry_note = Some((fill(self.t().moved_in_range, &[&name, &freq::short(old), &freq::short(hz)]), WARN));
        true
    }

    fn add_network_device(&mut self, ctx: &egui::Context) {
        let address = self.network_entry.trim().to_string();
        if address.is_empty() {
            return;
        }
        if !self.settings.network_devices.contains(&address) {
            self.settings.network_devices.push(address);
            self.settings.save();
        }
        self.network_entry.clear();
        self.discover(ctx);
    }

    // ---- Running ----

    fn gain(&self) -> Option<f64> {
        (!self.auto_gain).then_some(self.gain_db)
    }

    fn send(&self, cmd: Command) {
        if let Some(h) = &self.handle {
            let _ = h.commands.send(cmd);
        }
    }

    fn start(&mut self, ctx: &egui::Context) {
        let Some(device) = self.device().cloned() else { return };
        if device.kind.is_rig() {
            // A radio starts where its dial is; SeDiR takes that over once it is read.
            self.view = View::full(self.sample_rate);
            (self.rig_sent, self.rig_seen) = (None, None);
            if !rig::supports(self.mode) {
                self.set_mode(Mode::Usb);
            }
        } else {
            self.enter_range();
            if let Err(note) = self.frequency_note(self.center_hz) {
                self.entry_note = Some(note);
                return;
            }
            // A centre saved inside the QO-100 transponder moves clear of it; the view stays.
            let centre = self.dc_free_centre(self.center_hz);
            let view_centre = self.center_hz + self.view.offset_hz;
            self.center_hz = centre;
            self.view = View { offset_hz: view_centre - centre, span_hz: self.view.span_hz }.clamped(self.sample_rate);
        }
        let tuning = Tuning { center_hz: self.center_hz - self.lo(), sample_rate: self.sample_rate, gain: self.gain() };
        let ctx = ctx.clone();
        self.handle = Some(source::spawn(device.clone(), tuning, self.view, move || ctx.request_repaint()));
        let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
        self.send(Command::Subscribe(LISTEN_ID, tx));
        self.sync_listener();
        self.listener.spawn(rx, self.audio_buffer.clone(), self.stations.clone());
        let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
        self.send(Command::Subscribe(SCAN_ID, tx));
        self.stations.spawn_scanner(rx);
        self.kinds.clear();
        // A radio passes on only a voice channel, too little to tell systems apart.
        if !self.is_rig() {
            let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
            self.send(Command::Subscribe(IDENTIFY_ID, tx));
            self.identities.spawn(rx);
        }
        if !self.is_rig() {
            let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
            self.send(Command::Subscribe(APRS_ID, tx));
            self.aprs.spawn(rx);
        }
        for k in 0..self.ft.len() {
            let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
            self.send(Command::Subscribe(FT_IDS[k], tx));
            self.ft[k].worker.spawn(rx);
        }
        if self.audio.is_none() {
            self.open_audio();
        }
        self.opened = false;
        self.error = None;
        self.short_stats = 0;
        self.stats = Stats::default();
        self.frame = None;
        self.stream_rate = None;
        self.opened_at = None;
        self.last_frame_at = None;
        self.settings.device = Some(device.args);
        self.settings.frequency_hz = Some(self.vfo_hz);
        self.settings.save();
    }

    fn stop(&mut self) {
        self.handle = None;
        self.beacon = None;
        self.opened = false;
        self.stats = Stats::default();
        self.audio_buffer.clear();
    }

    // ---- Listening and sound ----

    /// Opens the chosen playback device; the demodulator follows its sample rate.
    fn open_audio(&mut self) {
        self.audio = None;
        self.audio_buffer.clear();
        match audio::open(self.audio_device.as_deref(), self.audio_buffer.clone(), self.volume.clone()) {
            Ok(out) => {
                self.audio_error = None;
                let rate = out.sample_rate as f64;
                self.listener.update(|s| s.audio_rate = rate);
                self.audio = Some(out);
            }
            Err(e) => self.audio_error = Some(e),
        }
    }

    fn apply_volume(&self) {
        self.volume.set(if self.muted { 0.0 } else { volume_gain(self.volume_pct) });
    }

    fn set_mode(&mut self, mode: Mode) {
        if mode == self.mode || (self.is_rig() && !rig::supports(mode)) {
            return;
        }
        self.mode = mode;
        self.bandwidth_hz = mode.default_bandwidth();
        self.step_hz = mode.default_step();
        self.settings.mode = Some(mode.name().to_string());
        self.settings.save();
    }

    /// Effective converter LO: nominal plus the measured or set error.
    fn lo(&self) -> f64 {
        // Without a converter there is no oscillator to correct (a correction measured on
        // QO-100 is kept for when the LNB is chosen again, but not applied).
        if self.lo_hz == 0.0 { 0.0 } else { self.lo_hz + self.correction_hz }
    }

    /// Takes a new LO correction. The receiver stays where it is, so the signal being
    /// listened to stays; only the radio frequencies shown move to their true values.
    fn apply_correction(&mut self, correction: f64) {
        let shift = correction - self.correction_hz;
        self.correction_hz = correction;
        self.center_hz += shift;
        self.vfo_hz += shift;
        // Kept so the next start begins close; saved only on real changes.
        if (self.settings.correction_hz.unwrap_or(0.0) - correction).abs() > 20.0 {
            self.settings.correction_hz = Some(correction);
            self.settings.save();
        }
    }

    /// Follows the QO-100 beacon while running with the QO-100 LNB and the lock on.
    fn update_beacon_tracker(&mut self) {
        let wanted = self.beacon_lock && self.lo_hz == QO100_LO_HZ && self.handle.is_some();
        if wanted && self.beacon.is_none() {
            let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
            self.send(Command::Subscribe(BEACON_ID, tx));
            self.beacon = Some(beacon::spawn(rx, QO100_BEACON_HZ, self.lo_hz, self.correction_hz));
        } else if !wanted && self.beacon.is_some() {
            self.send(Command::Unsubscribe(BEACON_ID));
            self.beacon = None;
        }
        // Carried along the measured drift every frame: the correction changes smoothly,
        // so FT8 tones and the listened signal stay put between measurements.
        let measured = self.beacon.as_ref().and_then(|b| b.lock().unwrap().correction_at(std::time::Instant::now()));
        if let Some(c) = measured {
            if (c - self.correction_hz).abs() > 0.05 {
                self.apply_correction(c);
            }
        }
    }

    /// Changes the converter LO. The receiver stays tuned where it is; the radio
    /// frequencies shown move with the LO.
    fn set_converter(&mut self, lo: f64) {
        let before = self.lo();
        self.lo_hz = lo;
        let shift = self.lo() - before;
        // A tracker follows one LO; it starts again for the new one.
        if self.beacon.take().is_some() {
            self.send(Command::Unsubscribe(BEACON_ID));
        }
        self.center_hz += shift;
        self.vfo_hz += shift;
        self.frame = None;
        self.signals.clear();
        self.classification = None;
        self.settings.lo_hz = Some(lo);
        self.settings.frequency_hz = Some(self.vfo_hz);
        self.settings.save();
    }

    /// A click on the spectrum at `hz`, on `signal` if one was found there. With automatic
    /// mode the signal is measured and the result applied when it arrives; otherwise the
    /// current mode is kept.
    fn select_at(&mut self, hz: f64, signal: Option<Signal>) {
        if self.auto_mode && self.handle.is_some() {
            let target = signal.map_or(hz, |s| s.center_hz);
            if self.is_rig() {
                // A radio hears only its audio passband (about 0.1-3 kHz from the dial): the
                // dial goes so that the signal sits in its middle while it is measured.
                let dial = if rig::sideband(self.mode) == Sideband::Lower { target + RIG_MEASURE_PITCH_HZ } else { target - RIG_MEASURE_PITCH_HZ };
                self.set_vfo(dial + rig::audio_offset(self.mode));
            } else {
                self.set_vfo(target);
            }
            let (tx, rx) = mpsc::sync_channel(LISTEN_QUEUE);
            // Replaces a job still running: its channel closes and it stops.
            self.send(Command::Subscribe(CLASSIFY_ID, tx));
            let width = signal.map_or(3e3, |s| s.bandwidth_hz);
            // The radio's sound holds only its filter's band, around the signal as placed above.
            let passband = self.is_rig().then_some((-RIG_MEASURE_BAND_HZ, RIG_MEASURE_BAND_HZ));
            self.classifying = Some(classify::spawn_job(rx, target - self.lo(), width, self.lo(), passband));
            self.classification = None;
        } else {
            let hz = match signal {
                Some(s) if self.mode.snaps_to_center() => self.mode.round_to_channel(s.center_hz),
                _ => hz,
            };
            self.set_vfo(hz);
        }
    }

    fn poll_classification(&mut self) {
        let Some(result) = self.classifying.as_ref().and_then(|rx| rx.try_recv().ok()) else { return };
        self.classifying = None;
        self.send(Command::Unsubscribe(CLASSIFY_ID));
        if let Some(c) = &result {
            // Through a transceiver only the SSB-based modes can be heard.
            self.set_mode(if self.is_rig() && !rig::supports(c.mode) { Mode::Usb } else { c.mode });
            let (lo, hi) = c.mode.bandwidth_range();
            self.bandwidth_hz = c.bandwidth_hz.clamp(lo, hi);
            self.set_vfo(c.frequency_hz);
        }
        self.classification = Some(result);
    }

    /// Hands the current listening settings to the demodulator thread.
    fn sync_listener(&self) {
        let squelch = self.squelch_on.then_some(self.squelch_db);
        let (frequency, mode, bandwidth) = (self.vfo_hz - self.lo(), self.mode, self.bandwidth_hz);
        self.listener.update(|s| {
            s.frequency_hz = frequency;
            s.mode = mode;
            s.bandwidth_hz = bandwidth;
            s.squelch_db = squelch;
        });
    }

    fn poll_events(&mut self) {
        let Some(handle) = &self.handle else { return };
        let events: Vec<Event> = handle.events.try_iter().collect();
        for event in events {
            match event {
                Event::Opened(driver) => {
                    self.opened = true;
                    self.opened_at = Some(std::time::Instant::now());
                    self.stream_rate = driver.stream_rate;
                    self.driver_model = driver.model;
                    let kind = self.device().map_or(DeviceKind::Other, |d| d.kind);
                    // The HackRF driver reports the synthesiser's range (to 7.25 GHz), wider than the
                    // receiver is specified for; its nominal range is kept.
                    let frequency = if kind == DeviceKind::HackRf { None } else { driver.frequency_range };
                    self.limits.refine(frequency, driver.rate_range);
                    let rate = self.limits.nearest_rate(self.sample_rate);
                    if rate != self.sample_rate {
                        self.set_sample_rate(rate);
                    }
                }
                Event::Frame(frame) => self.push_frame(frame),
                Event::Stats(s) => {
                    self.stats = s;
                    self.check_stream();
                }
                Event::Error(e) => {
                    self.error = Some(e);
                    self.handle = None;
                    self.opened = false;
                }
            }
        }
    }

    /// When fewer samples arrive than the band needs for several seconds running (the
    /// link to the device is too slow: a Pluto on 100 Mbit Ethernet, a busy USB bus), the
    /// band is narrowed to one the measured stream carries, and kept for the device.
    /// Gaps in the sound go with it.
    fn check_stream(&mut self) {
        // A radio's sound has its own fixed rate; its band is the scope's.
        if !self.opened || self.stats.measured_rate <= 0.0 || self.stream_rate.is_some() {
            return;
        }
        if self.stats.measured_rate >= self.sample_rate * STREAM_SHORT {
            self.short_stats = 0;
            return;
        }
        self.short_stats += 1;
        if self.short_stats < STREAM_SHORT_REPORTS {
            return;
        }
        let measured = self.stats.measured_rate;
        let lower = self.limits.rates.iter().copied().filter(|&r| r < self.sample_rate * 0.99);
        // The widest that fits in what arrives with some room, else just the next step down.
        let fits = lower.clone().filter(|&r| r <= measured * 0.9).fold(None, |m: Option<f64>, r| Some(m.map_or(r, |m| m.max(r))));
        let Some(rate) = fits.or_else(|| lower.fold(None, |m: Option<f64>, r| Some(m.map_or(r, |m| m.max(r))))) else { return };
        let t = self.t();
        self.rate_note = Some(fill(t.rate_lowered, &[&freq::rate(measured), &freq::rate(rate)]));
        self.set_sample_rate(rate);
        self.keep_rate();
    }

    /// Remembers the current band for the selected device.
    fn keep_rate(&mut self) {
        if let Some(args) = self.device().map(|d| d.args.clone()) {
            self.settings.set_device_rate(&args, self.sample_rate);
            self.settings.save();
        }
    }

    fn set_sample_rate(&mut self, rate: f64) {
        self.short_stats = 0;
        self.sample_rate = rate;
        // Zoom is kept as a fraction, so the same part of the band stays in view.
        let full = self.view.span_hz >= self.frame.map_or(self.view.span_hz, |f| f.sample_rate) * 0.999;
        self.view = if full { View::full(rate) } else { self.view.clamped(rate) };
        self.send(Command::SampleRate(rate));
        self.send(Command::View(self.view));
    }

    /// Visible band (Hz, absolute).
    fn view_range(&self) -> (f64, f64) {
        let c = self.center_hz + self.view.offset_hz;
        (c - self.view.span_hz / 2.0, c + self.view.span_hz / 2.0)
    }

    fn set_view(&mut self, view: View) {
        // A radio's scope is shown whole; it moves with the dial.
        self.view = if self.is_rig() { View::full(self.sample_rate) } else { view.clamped(self.sample_rate) };
        self.send(Command::View(self.view));
    }

    /// Tunes the receiver's centre. Refused (with a note) outside the device's range.
    fn retune(&mut self, hz: f64) -> bool {
        match self.frequency_note(hz) {
            Err(note) => {
                self.entry_note = Some(note);
                false
            }
            Ok(note) => {
                self.entry_note = note;
                self.center_hz = hz.round();
                self.send(Command::Tune(self.center_hz - self.lo()));
                true
            }
        }
    }

    /// Receiver centre for showing `hz` in the middle of the view. Usually `hz` itself;
    /// on QO-100 the centre goes just below the narrow-band transponder, so the receiver's
    /// DC spike (and the notch that removes it) stays out of the signals, as long as the
    /// whole transponder still fits in the band.
    fn dc_free_centre(&self, hz: f64) -> f64 {
        let in_transponder = (QO100_NB_HZ.0..=QO100_NB_HZ.1).contains(&hz);
        let centre = QO100_NB_HZ.0 - QO100_DC_GAP_HZ;
        let fits = centre + self.sample_rate * 0.45 >= QO100_NB_HZ.1;
        if self.lo_hz == QO100_LO_HZ && in_transponder && fits { centre } else { hz }
    }

    /// Brings `hz` to the middle of the view, retuning the receiver (to a centre clear of
    /// the transponder on QO-100). False when refused.
    fn centre_on(&mut self, hz: f64) -> bool {
        if self.is_rig() {
            // The scope is centred on the dial anyway.
            let ok = self.frequency_note(hz).is_ok();
            self.set_vfo(hz);
            return ok;
        }
        let centre = self.dc_free_centre(hz);
        let ok = self.retune(centre);
        if ok {
            self.set_view(View { offset_hz: hz - self.center_hz, span_hz: self.view.span_hz });
        }
        ok
    }

    /// Moves the listening frequency; the view follows, inside the received band when
    /// possible, otherwise by retuning.
    fn set_vfo(&mut self, hz: f64) {
        let hz = hz.max(0.0).round();
        if let Err(note) = self.frequency_note(hz) {
            // From a frequency the receiver cannot get, every small step would be refused.
            if !self.enter_range() {
                self.entry_note = Some(note);
            }
            return;
        }
        self.vfo_hz = hz;
        if self.is_rig() {
            // The radio's dial follows (see update_rig), and its scope with it.
            rig::log(|| format!("app set_vfo {hz} mode {:?}", self.mode));
            self.entry_note = None;
            self.center_hz = rig::dial_for(hz - self.lo(), self.mode) + self.lo();
            return;
        }
        let (lo, hi) = self.view_range();
        if (lo..=hi).contains(&hz) {
            return;
        }
        let room = self.sample_rate / 2.0 - self.view.span_hz / 2.0;
        let offset = hz - self.center_hz;
        if offset.abs() <= room {
            self.set_view(View { offset_hz: offset, span_hz: self.view.span_hz });
        } else {
            self.centre_on(hz);
        }
    }

    /// Frequency typed in the entry field: centre the band on it and listen there.
    fn submit_entry(&mut self) {
        let t = self.t();
        let Some(hz) = freq::parse(&self.entry) else {
            self.entry_note = Some((fill(t.bad_number, &[&self.entry.trim()]), BAD));
            return;
        };
        if self.centre_on(hz.round()) {
            self.vfo_hz = hz.round();
            self.entry.clear();
            self.settings.frequency_hz = Some(self.vfo_hz);
            self.settings.save();
        }
    }

    // ---- Spectrum data ----

    fn push_frame(&mut self, frame: Frame) {
        self.last_frame_at = Some(std::time::Instant::now());
        // A radio's scope width may also be changed on the radio itself.
        if self.is_rig() && (frame.sample_rate - self.sample_rate).abs() > 1.0 {
            self.sample_rate = frame.sample_rate;
            self.view = View::full(frame.sample_rate);
        }
        // The source works in the receiver's own frequencies; the window in radio frequencies.
        let info = FrameInfo {
            center_hz: frame.center_hz + self.lo(),
            sample_rate: frame.sample_rate,
            lo_hz: frame.lo_hz + self.lo(),
            hi_hz: frame.hi_hz + self.lo(),
            bin_hz: frame.bin_hz,
            points: frame.db.len(),
        };
        let previous = self.frame.replace(info);
        let same_scale = previous.is_some_and(|p| {
            p.points == info.points && ((p.hi_hz - p.lo_hz) - (info.hi_hz - info.lo_hz)).abs() < info.bin_hz
        });
        let moved = previous.map_or(0.0, |p| info.lo_hz - p.lo_hz);
        if !same_scale || self.smoothed.len() != frame.db.len() {
            self.smoothed = frame.db.clone();
            self.waterfall.pixels.fill(DEEP);
        } else if moved.abs() > info.bin_hz / 2.0 {
            // Panned: shift the history instead of blurring it into the new position.
            let step = (info.hi_hz - info.lo_hz) / info.points as f64;
            let shift = (moved / step).round() as isize;
            shift_values(&mut self.smoothed, shift, frame.db.as_slice());
            let wf_shift = (moved / (info.hi_hz - info.lo_hz) * WATERFALL_WIDTH as f64).round() as isize;
            for row in self.waterfall.pixels.chunks_exact_mut(WATERFALL_WIDTH) {
                shift_row(row, wf_shift, DEEP);
            }
        } else {
            for (s, v) in self.smoothed.iter_mut().zip(&frame.db) {
                *s += SMOOTHING * (v - *s);
            }
        }

        // Track the display range slowly from the noise floor and the peak.
        let mut sorted = self.smoothed.clone();
        sorted.sort_by(f32::total_cmp);
        let floor = sorted[sorted.len() / 10] - 8.0;
        let top = (sorted[sorted.len() - 1] + 8.0).max(floor + 30.0);
        if previous.is_none() {
            self.range = (floor, top);
        } else {
            self.range.0 += 0.08 * (floor - self.range.0);
            self.range.1 += 0.08 * (top - self.range.1);
        }

        // Scroll the waterfall down one row and write the new row at the top.
        self.waterfall.pixels.copy_within(0..WATERFALL_WIDTH * (WATERFALL_ROWS - 1), WATERFALL_WIDTH);
        let (lo, hi) = self.range;
        let n = frame.db.len();
        for (x, px) in self.waterfall.pixels[..WATERFALL_WIDTH].iter_mut().enumerate() {
            let a = x * n / WATERFALL_WIDTH;
            let b = ((x + 1) * n / WATERFALL_WIDTH).max(a + 1).min(n);
            let v = frame.db[a..b].iter().copied().fold(f32::NEG_INFINITY, f32::max);
            *px = colormap((v - lo) / (hi - lo));
        }
        if let Some(tex) = &mut self.waterfall_tex {
            tex.set(self.waterfall.clone(), TextureOptions::LINEAR);
        }

        self.frames_since_scan += 1;
        if self.frames_since_scan >= SCAN_EVERY_FRAMES {
            self.frames_since_scan = 0;
            self.signals = detect::find(&self.smoothed, info.lo_hz, info.hi_hz, self.threshold_db);
            // FM stations, strongest first, for the RDS name scanner.
            let mut fm: Vec<&Signal> = self
                .signals
                .iter()
                .filter(|s| s.bandwidth_hz >= FM_MIN_WIDTH_HZ && s.snr_db >= FM_MIN_SNR_DB)
                .filter(|s| (FM_BANDS_HZ.0..=FM_BANDS_HZ.1).contains(&s.center_hz))
                .collect();
            fm.sort_by(|a, b| b.snr_db.total_cmp(&a.snr_db));
            // The scanner and the name store work in the receiver's frequencies.
            self.stations.set_targets(fm.iter().map(|s| s.center_hz - self.lo()).collect());
            self.identities.set_targets(self.signals.iter().map(|s| (s.center_hz - self.lo(), s.bandwidth_hz)).collect(), self.lo());
            self.kinds = self.identities.list();
            self.kinds.retain(|i| i.hi_hz > frame.lo_hz && i.lo_hz < frame.hi_hz);
        }
    }

    /// The signal under `hz`, allowing `slack` Hz around its edges.
    fn signal_at(&self, hz: f64, slack: f64) -> Option<Signal> {
        self.signals.iter().copied().find(|s| (hz - s.center_hz).abs() <= s.bandwidth_hz / 2.0 + slack)
    }

    // ---- Header ----

    fn header(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        // A narrow window keeps the frequency and Start; the rest goes first.
        let width = ui.available_width();
        ui.horizontal(|ui| {
            ui.add(egui::Image::new(&self.logo_tex).fit_to_exact_size(vec2(44.0, 44.0)));
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                brand(ui, 25.0);
                if width > 1000.0 {
                    ui.label(RichText::new(t.app_subtitle).size(12.0).color(MUTED));
                }
            });
            ui.add_space(10.0);
            divider(ui, 40.0);
            ui.add_space(10.0);
            let mut hz = self.vfo_hz;
            if freq_tuner(ui, &mut hz, if width > 1000.0 { 34.0 } else { 26.0 }) {
                self.set_vfo(hz);
            }
            ui.add_space(6.0);
            ui.label(RichText::new(self.mode.name()).font(semi(20.0)).color(AMBER));
            if width > 1150.0 {
                ui.add_space(10.0);
                divider(ui, 40.0);
                ui.add_space(10.0);
                let level = if self.opened { format!("{:.0} dBFS", self.listener.level_db()) } else { "–".into() };
                metric(ui, t.level_label, &level, TEXT);
                let signal = self.signal_at(self.vfo_hz, 0.0).filter(|_| self.opened);
                metric(ui, t.snr_label, &signal.map_or("–".into(), |s| format!("{:.0} dB", s.snr_db)), signal.map_or(MUTED, |s| snr_color(s.snr_db)));
                metric(ui, t.width_label, &signal.map_or("–".into(), |s| freq::width(s.bandwidth_hz)), TEXT);
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let running = self.handle.is_some();
                let (icon, text, plate) = if running { (Icon::Stop, t.stop, None) } else { (Icon::Play, t.start, Some(ACCENT)) };
                let button = ui.add_enabled_ui(running || self.device().is_some(), |ui| icon_button(ui, icon, text, plate, vec2(116.0, 36.0)));
                if button.inner.clicked() {
                    if running {
                        self.stop();
                    } else {
                        self.start(ui.ctx());
                    }
                }
                ui.add_space(8.0);
                let before = self.lang;
                egui::ComboBox::from_id_salt("language")
                    .width(88.0)
                    .selected_text(self.lang.native_name())
                    .show_ui(ui, |ui| {
                        for l in Lang::ALL {
                            ui.selectable_value(&mut self.lang, l, l.native_name());
                        }
                    })
                    .response
                    .on_hover_text(t.language);
                if self.lang != before {
                    self.settings.lang = Some(self.lang);
                    self.settings.save();
                }
                if width <= 1000.0 {
                    return;
                }
                // Text size (also Ctrl + / Ctrl − / Ctrl 0); right to left, so A+ first.
                ui.add_space(4.0);
                ui.spacing_mut().item_spacing.x = 3.0;
                let zoom = ui.ctx().zoom_factor();
                for (label, size, step) in [("A+", 15.0, ZOOM_STEP), ("A−", 12.0, -ZOOM_STEP)] {
                    let button = egui::Button::new(RichText::new(label).size(size)).min_size(vec2(32.0, 26.0));
                    if ui.add(button).on_hover_text(fill(t.zoom_tooltip, &[&format!("{:.0}", zoom * 100.0)])).clicked() {
                        ui.ctx().set_zoom_factor((zoom + step).clamp(ZOOM_RANGE.0, ZOOM_RANGE.1));
                    }
                }
            });
        });
    }

    // ---- Left panel ----

    /// Sections `cards` (indices into receiver, frequency, listen, audio, digital, view).
    /// Returns the height the cards took.
    fn sidebar(&mut self, ui: &mut egui::Ui, cards: &[usize]) -> f32 {
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            let t = self.t();
            let top = ui.cursor().top();
            for &i in cards {
                match i {
                    0 => section(ui, t.card_receiver, |ui| self.receiver_card(ui)),
                    1 => section(ui, t.card_frequency, |ui| self.frequency_card(ui)),
                    2 => section(ui, t.card_listen, |ui| self.listen_card(ui)),
                    3 => section(ui, t.card_audio, |ui| self.audio_card(ui)),
                    4 => section(ui, t.card_digital, |ui| self.digital_card(ui)),
                    _ => section(ui, t.card_view, |ui| self.view_card(ui)),
                }
            }
            ui.cursor().top() - top
        })
        .inner
    }

    fn listen_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        let mut mode = self.mode;
        let rig = self.is_rig();
        const COLUMNS: usize = 4;
        const GAP: f32 = 4.0;
        let cell = (ui.available_width() - GAP * (COLUMNS - 1) as f32) / COLUMNS as f32;
        egui::Grid::new("modes").spacing(vec2(GAP, GAP)).min_col_width(cell).show(ui, |ui| {
            for (i, m) in Mode::ALL.into_iter().enumerate() {
                let selected = mode == m;
                let text = RichText::new(m.name()).font(semi(13.0)).color(if selected { DEEP } else { TEXT });
                let button = egui::Button::new(text).min_size(vec2(cell, 28.0));
                let button = if selected { button.fill(ACCENT) } else { button };
                let usable = !rig || rig::supports(m);
                if ui.add_enabled(usable, button).on_disabled_hover_text(t.rig_mode_unsupported).clicked() {
                    mode = m;
                }
                if i % COLUMNS == COLUMNS - 1 {
                    ui.end_row();
                }
            }
        });
        self.set_mode(mode);
        if toggle(ui, &mut self.auto_mode, t.auto_mode).on_hover_text(t.auto_mode_tooltip).changed() {
            self.settings.auto_mode = Some(self.auto_mode);
            self.settings.save();
        }
        if self.classifying.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(RichText::new(t.recognising).size(12.0).color(MUTED));
            });
        } else if let Some(result) = &self.classification {
            let text = match result {
                Some(c) => {
                    let why = c.reasons.iter().map(|r| reason_text(*r, t)).collect::<Vec<_>>().join(", ");
                    fill(t.recognised, &[&c.mode.name(), &format!("{:.0}", c.confidence * 100.0), &why])
                }
                None => t.not_recognised.to_string(),
            };
            ui.label(RichText::new(text).size(12.0).color(if result.is_some() { ACCENT } else { WARN }));
        }
        let (lo, hi) = self.mode.bandwidth_range();
        let mut khz = self.bandwidth_hz / 1e3;
        row(ui, t.filter, None, |ui| {
            let step = if hi <= 4e3 { 0.05 } else { 0.5 };
            if slider(ui, egui::Slider::new(&mut khz, lo / 1e3..=hi / 1e3).step_by(step).suffix(" kHz")).changed() {
                self.bandwidth_hz = khz * 1e3;
            }
        });
        toggle(ui, &mut self.squelch_on, t.squelch).on_hover_text(t.squelch_tooltip);
        if self.squelch_on {
            row(ui, t.squelch_level, None, |ui| {
                slider(ui, egui::Slider::new(&mut self.squelch_db, -120.0..=0.0).step_by(1.0).fixed_decimals(0).suffix(" dB"));
            });
        }
        if self.handle.is_some() {
            row(ui, t.level_label, None, |ui| level_bar(ui, self.listener.level_db(), self.squelch_on.then_some(self.squelch_db)));
        }
    }

    fn save_ft(&mut self, k: usize) {
        let (on, dial) = (Some(self.ft[k].on), Some(self.ft[k].dial_hz));
        if k == 0 {
            (self.settings.ft8_on, self.settings.ft8_dial_hz) = (on, dial);
        } else {
            (self.settings.ft4_on, self.settings.ft4_dial_hz) = (on, dial);
        }
        self.settings.save();
    }

    fn digital_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        for k in 0..self.ft.len() {
            if k > 0 {
                ui.add_space(6.0);
            }
            let name = self.ft[k].name();
            let slot = format!("{}", self.ft[k].worker.protocol.slot_s);
            if toggle(ui, &mut self.ft[k].on, &fill(t.ft8_decode, &[&name])).on_hover_text(fill(t.ft8_tooltip, &[&slot])).changed() {
                self.save_ft(k);
            }
            let list = dials(self.ft[k].worker.protocol);
            let old = self.ft[k].dial_hz;
            let mut dial = old;
            row(ui, t.ft8_dial, None, |ui| {
                let current = list.iter().find(|d| d.0 == old).map_or_else(|| "…".to_string(), |d| d.1.to_string());
                const MHZ_WIDTH: f32 = 116.0;
                let width = ui.available_width() - MHZ_WIDTH - ui.spacing().item_spacing.x;
                egui::ComboBox::from_id_salt(("ft_dial", k)).width(width).selected_text(current).show_ui(ui, |ui| {
                    for &(hz, name) in list {
                        ui.selectable_value(&mut dial, hz, format!("{name} · {}", freq::short(hz)));
                    }
                });
                let mut mhz = dial / 1e6;
                let edit = egui::DragValue::new(&mut mhz).speed(0.001).max_decimals(4).suffix(" MHz");
                if ui.add_sized(vec2(ui.available_width(), 26.0), edit).changed() {
                    dial = (mhz * 1e6).round();
                }
            });
            if dial != old {
                self.ft[k].dial_hz = dial;
                self.ft[k].worker.clear();
                self.save_ft(k);
            }
            row(ui, "", None, |ui| {
                if ui.add_sized(vec2(ui.available_width(), 26.0), egui::Button::new(t.ft8_listen)).clicked() {
                    self.set_mode(Mode::Usb);
                    self.bandwidth_hz = 2.8e3;
                    self.set_vfo(dial);
                }
            });
            if self.ft[k].on && self.opened {
                let half = self.sample_rate / 2.0;
                // Through a radio only the 3 kHz above its dial is heard.
                let inside = if self.is_rig() {
                    (self.ft[k].dial_hz - self.center_hz).abs() < 500.0
                } else {
                    (self.center_hz - half..self.center_hz + half).contains(&self.ft[k].dial_hz)
                };
                if !inside {
                    ui.label(RichText::new(t.ft8_outside).size(12.0).color(WARN));
                }
            }
        }
        ui.add_space(6.0);
        self.aprs_settings(ui);
    }

    fn save_aprs(&mut self) {
        (self.settings.aprs_on, self.settings.aprs_hz) = (Some(self.aprs_on), Some(self.aprs_hz));
        self.settings.save();
    }

    fn aprs_settings(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        if toggle(ui, &mut self.aprs_on, t.aprs_decode).on_hover_text(t.aprs_tooltip).changed() {
            self.save_aprs();
        }
        let mut hz = self.aprs_hz;
        row(ui, t.aprs_channel, None, |ui| {
            let names = || aprs::CHANNELS.iter().map(|c| c.0).zip(t.aprs_channels);
            let current = names().find(|c| c.0 == hz).map_or("…", |c| c.1);
            const MHZ_WIDTH: f32 = 116.0;
            let width = ui.available_width() - MHZ_WIDTH - ui.spacing().item_spacing.x;
            egui::ComboBox::from_id_salt("aprs_channel").width(width).truncate().selected_text(current).show_ui(ui, |ui| {
                for (value, name) in names() {
                    ui.selectable_value(&mut hz, value, format!("{name} · {}", freq::short(value)));
                }
            });
            let mut mhz = hz / 1e6;
            let edit = egui::DragValue::new(&mut mhz).speed(0.0125).max_decimals(4).suffix(" MHz");
            if ui.add_sized(vec2(ui.available_width(), 26.0), edit).changed() {
                hz = (mhz * 1e6).round();
            }
        });
        if hz != self.aprs_hz {
            self.aprs_hz = hz;
            self.save_aprs();
        }
        row(ui, "", None, |ui| {
            if ui.add_sized(vec2(ui.available_width(), 26.0), egui::Button::new(t.aprs_listen)).clicked() {
                self.set_mode(Mode::Nfm);
                self.bandwidth_hz = aprs::CHANNEL_WIDTH_HZ;
                self.set_vfo(hz);
            }
        });
        if self.aprs_on && self.opened {
            let note = if self.is_rig() { Some(t.aprs_rig) } else { (!self.aprs_inside()).then_some(t.aprs_outside) };
            if let Some(note) = note {
                ui.label(RichText::new(note).size(12.0).color(WARN));
            }
        }
    }

    /// Whether the APRS channel lies in the received band.
    fn aprs_inside(&self) -> bool {
        (self.aprs_hz - self.center_hz).abs() < self.sample_rate / 2.0 - aprs::CHANNEL_WIDTH_HZ
    }

    /// Decoded APRS packets, newest at the bottom.
    fn aprs_panel(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        let packets = self.aprs.packets();
        ui.horizontal(|ui| {
            badge(ui, "APRS", ACCENT).on_hover_text(t.aprs_tooltip);
            ui.label(RichText::new(mhz_text(self.aprs_hz)).font(medium(13.0)).color(TEXT));
            let text = if packets.is_empty() { t.aprs_waiting.to_string() } else { fill(t.aprs_count, &[&packets.len()]) };
            ui.label(RichText::new(text).size(12.0).color(MUTED));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.add(egui::Button::new(RichText::new(t.ft8_clear).size(12.5)).min_size(vec2(0.0, 24.0))).clicked() {
                    self.aprs.clear();
                }
            });
        });
        egui::ScrollArea::both().auto_shrink([false, false]).stick_to_bottom(true).show(ui, |ui| {
            egui::Grid::new("aprs_packets").num_columns(4).spacing(vec2(14.0, 0.0)).min_row_height(16.0).striped(true).show(ui, |ui| {
                for h in ["UTC", t.aprs_from, t.aprs_place, t.aprs_text] {
                    ui.label(RichText::new(h).size(12.0).color(MUTED));
                }
                ui.end_row();
                for p in &packets {
                    let mono = |s: String, color: Color32| RichText::new(s).size(13.0).monospace().color(color);
                    let path = if p.path.is_empty() { "–".to_string() } else { p.path.join(", ") };
                    let details = format!("{}\n{}", fill(t.aprs_via, &[&p.to, &path]), p.raw);
                    ui.label(mono(utc_hms(p.time), MUTED));
                    ui.label(mono(p.from.clone(), GOOD)).on_hover_text(&details);
                    let place = p.position.map_or("–".into(), |at| format!("{} {}", aprs::locator(at), degrees(at)));
                    ui.label(mono(place, if p.position.is_some() { TEXT } else { MUTED }));
                    let mut text = p.about.as_ref().map_or(String::new(), |a| format!("[{a}] "));
                    text += &p.text;
                    if let Some((speed, course)) = p.motion {
                        text += &format!(" · {speed:.0} km/h {course:.0}°");
                    }
                    ui.label(mono(text, TEXT)).on_hover_text(&details);
                    ui.end_row();
                }
            });
        });
    }

    /// Status line of one slot decoder above the message list.
    fn ft_status(&mut self, ui: &mut egui::Ui, k: usize) {
        let t = self.t();
        let d = &self.ft[k];
        let p = d.worker.protocol;
        let status = d.worker.status();
        // Wraps in the narrow column beside the spectrum.
        ui.horizontal_wrapped(|ui| {
            badge(ui, p.name, ft_color(k)).on_hover_text(fill(t.ft8_tooltip, &[&format!("{}", p.slot_s)]));
            ui.label(RichText::new(mhz_text(d.dial_hz)).font(medium(13.0)).color(TEXT));
            let text = match status.last_slot {
                Some(slot) => {
                    let mut s = fill(t.ft8_last, &[&utc_hms(slot), &status.last_count]);
                    if status.coverage_s < p.decode_at_s - 0.5 {
                        s += &format!(" · {}", fill(t.ft8_partial, &[&format!("{:.1}", status.coverage_s)]));
                    }
                    s
                }
                None => t.ft8_waiting.to_string(),
            };
            ui.label(RichText::new(text).size(12.0).color(MUTED));
            if status.delay_s != 0.0 {
                ui.label(RichText::new(fill(t.ft8_delay, &[&format!("{:+.2}", status.delay_s)])).size(12.0).color(MUTED))
                    .on_hover_text(t.ft8_delay_tooltip);
            }
            // Seconds left in the current slot.
            let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
            let left = p.slot_s - now % p.slot_s;
            ui.label(RichText::new(format!("{left:>4.1}\u{a0}s")).size(12.0).color(MUTED));
        });
    }

    /// Filters, the panel's place and Clear.
    fn ft_toolbar(&mut self, ui: &mut egui::Ui, right: bool) {
        let t = self.t();
        ui.horizontal(|ui| {
            let mut cq = self.settings.ft_cq_only.unwrap_or(false);
            let mut last = self.settings.ft_last_slot.unwrap_or(false);
            let mut changed = chip(ui, &mut cq, t.ft_cq_only, t.ft_cq_only_tooltip);
            changed |= chip(ui, &mut last, t.ft_last_slot, t.ft_last_slot_tooltip);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let (icon, tip) = if right { (Icon::DockBottom, t.ft_to_bottom) } else { (Icon::DockRight, t.ft_to_right) };
                if icon_button(ui, icon, "", None, vec2(30.0, 24.0)).on_hover_text(tip).clicked() {
                    self.settings.ft_right = Some(!right);
                    changed = true;
                }
                if ui.add(egui::Button::new(RichText::new(t.ft8_clear).size(12.5)).min_size(vec2(0.0, 24.0))).clicked() {
                    for d in &self.ft {
                        d.worker.clear();
                    }
                }
            });
            if changed {
                self.settings.ft_cq_only = Some(cq);
                self.settings.ft_last_slot = Some(last);
                self.settings.save();
            }
        });
    }

    /// Decoded FT8 and FT4 messages together, newest at the bottom, a line before each slot.
    fn ft8_panel(&mut self, ui: &mut egui::Ui, right: bool) {
        let t = self.t();
        for k in 0..self.ft.len() {
            if self.ft[k].on {
                self.ft_status(ui, k);
            }
        }
        self.ft_toolbar(ui, right);
        let mut messages: Vec<Ft8Message> = self.ft.iter().filter(|d| d.on).flat_map(|d| d.worker.messages()).collect();
        // By slot start; FT8 and FT4 slots interleave. Stable, so each slot keeps its order.
        messages.sort_by_key(|m| m.slot);
        let latest = |mode: &str| messages.iter().rev().find(|m| m.mode == mode).map(|m| m.slot);
        let latest = [latest(FT8.name), latest(FT4.name)];
        let cq_only = self.settings.ft_cq_only.unwrap_or(false);
        let last_only = self.settings.ft_last_slot.unwrap_or(false);
        messages.retain(|m| {
            let fresh = Some(m.slot) == latest[usize::from(m.mode == FT4.name)];
            (!cq_only || m.text.starts_with("CQ ")) && (!last_only || fresh)
        });
        // The slot lines name the mode, so it has no column of its own.
        let heads = ["UTC", "dB", "DT", "Hz", t.ft8_message];
        egui::ScrollArea::vertical().max_height(ui.available_height()).auto_shrink([false, false]).stick_to_bottom(true).show(ui, |ui| {
            egui::Grid::new("ft8_messages").num_columns(heads.len()).spacing(vec2(14.0, 0.0)).min_row_height(16.0).striped(true).show(ui, |ui| {
                for h in heads {
                    ui.label(RichText::new(h).size(12.0).color(MUTED));
                }
                ui.end_row();
                let mut slot = None;
                for m in &messages {
                    let k = usize::from(m.mode == FT4.name);
                    if slot != Some((m.slot, m.mode)) {
                        slot = Some((m.slot, m.mode));
                        slot_line(ui, heads.len(), ft_color(k), &format!("{} {}", m.mode, utc_hms(m.slot)));
                    }
                    let fresh = Some(m.slot) == latest[k];
                    let color = if m.text.starts_with("CQ ") { GOOD } else if fresh { TEXT } else { MUTED };
                    let mono = |s: String| RichText::new(s).size(13.0).monospace().color(color);
                    ui.label(mono(utc_hms(m.slot)));
                    ui.label(mono(format!("{:+3.0}", m.snr_db)));
                    ui.label(mono(format!("{:+.1}", m.dt_s)));
                    ui.label(mono(format!("{:4.0}", m.audio_hz)));
                    ui.label(mono(m.text.clone()));
                    ui.end_row();
                }
            });
        });
    }

    fn audio_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        let current = self
            .audio_device
            .as_ref()
            .and_then(|id| self.audio_devices.iter().find(|d| &d.id == id))
            .map_or(t.system_default.to_string(), |d| d.name.clone());
        let mut choice = self.audio_device.clone();
        row(ui, t.output, None, |ui| {
            let refresh = combo_with_refresh(ui, t.refresh_audio, |ui| {
                egui::ComboBox::from_id_salt("audio_device").width(ui.available_width()).truncate().selected_text(current).show_ui(ui, |ui| {
                    ui.selectable_value(&mut choice, None, t.system_default);
                    for d in &self.audio_devices {
                        ui.selectable_value(&mut choice, Some(d.id.clone()), &d.name);
                    }
                });
            });
            if refresh {
                self.audio_devices = audio::output_devices();
            }
        });
        if choice != self.audio_device {
            self.audio_device = choice;
            self.settings.audio_device = self.audio_device.clone();
            self.settings.save();
            if self.audio.is_some() || self.handle.is_some() {
                self.open_audio();
            }
        }
        row(ui, t.volume, None, |ui| {
            let slider = slider(ui, egui::Slider::new(&mut self.volume_pct, 0.0..=100.0).step_by(1.0).fixed_decimals(0).suffix(" %"));
            if slider.changed() {
                self.apply_volume();
            }
            if slider.drag_stopped() || slider.lost_focus() {
                self.settings.volume = Some(self.volume_pct);
                self.settings.save();
            }
        });
        if toggle(ui, &mut self.muted, t.mute).changed() {
            self.apply_volume();
        }
        if let Some(out) = &self.audio {
            ui.label(RichText::new(format!("{} · {} kHz", out.name, out.sample_rate as f64 / 1e3)).size(12.0).color(MUTED));
        }
        if let Some(e) = &self.audio_error {
            ui.label(RichText::new(fill(t.audio_error, &[e])).size(12.0).color(BAD));
        }
    }

    fn receiver_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        let running = self.handle.is_some();
        if self.discovery.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(RichText::new(t.searching).color(MUTED));
            });
        } else if self.devices.is_empty() {
            ui.label(RichText::new(t.no_device).color(WARN));
            ui.label(RichText::new(t.no_device_help).size(12.0).color(MUTED));
        } else {
            let mut index = self.device_index;
            let mut search = false;
            ui.add_enabled_ui(!running, |ui| {
                search = combo_with_refresh(ui, t.search_again, |ui| {
                    egui::ComboBox::from_id_salt("device")
                        .width(ui.available_width())
                        .truncate()
                        .selected_text(self.devices[index].label.clone())
                        .show_ui(ui, |ui| {
                            for (i, d) in self.devices.iter().enumerate() {
                                ui.selectable_value(&mut index, i, &d.label);
                            }
                        });
                });
            });
            if index != self.device_index {
                self.select_device(index);
                self.enter_range();
            }
            if search {
                self.discover(ui.ctx());
            }
            let khz = |hz: f64| (hz / 1e3).round() * 1e3;
            let range = format!("{}: {} – {}", t.range, freq::short(khz(self.limits.min_hz)), freq::short(khz(self.limits.max_hz)));
            ui.label(RichText::new(range).size(12.0).color(MUTED));
            // Unless the list already names it.
            if !self.driver_model.is_empty() && !self.devices[self.device_index].label.contains(&self.driver_model) {
                ui.label(RichText::new(&self.driver_model).size(12.0).color(MUTED));
            }
        }
        if self.devices.is_empty() && self.discovery.is_none() && icon_button(ui, Icon::Refresh, t.search_again, None, vec2(0.0, 28.0)).clicked() {
            self.discover(ui.ctx());
        }

        if self.device().is_some() {
            let rig = self.is_rig();
            let (label, tip) = if rig { (t.rig_span, t.rig_span_tooltip) } else { (t.bandwidth, t.bandwidth_tooltip) };
            let mut rate = self.sample_rate;
            // A scope width reads ±half, as on the radio.
            let text = |r: f64| if rig { format!("± {}", freq::short(r / 2.0)) } else { freq::rate(r) };
            row(ui, label, Some(tip), |ui| {
                egui::ComboBox::from_id_salt("rate").width(ui.available_width()).selected_text(text(rate)).show_ui(ui, |ui| {
                    for &r in &self.limits.rates {
                        let label = if r == self.limits.max_rate { format!("{}  ★", text(r)) } else { text(r) };
                        ui.selectable_value(&mut rate, r, label);
                    }
                });
            });
            if rate != self.sample_rate {
                self.set_sample_rate(rate);
                self.keep_rate();
                self.rate_note = None;
            }
            if let Some(note) = &self.rate_note {
                ui.label(RichText::new(note).size(12.0).color(WARN));
            }

            if rig {
                self.rig_status(ui);
            } else {
                if self.limits.auto_gain && toggle(ui, &mut self.auto_gain, t.auto_gain).changed() {
                    self.send(Command::Gain(self.gain()));
                }
                row(ui, t.gain, None, |ui| {
                    let (lo, hi) = self.limits.gain;
                    let gain = egui::Slider::new(&mut self.gain_db, lo..=hi).step_by(1.0).fixed_decimals(0).suffix(" dB");
                    if ui.add_enabled_ui(!self.auto_gain, |ui| slider(ui, gain)).inner.changed() {
                        self.send(Command::Gain(self.gain()));
                    }
                });
            }
        }

        // A transceiver beside the SDR: its dial can follow.
        if let Some(name) = self.linkable_rig().map(|d| d.kind.name()) {
            if toggle(ui, &mut self.rig_sync, &fill(t.rig_sync, &[&name])).on_hover_text(t.rig_sync_tooltip).changed() {
                self.settings.rig_sync = Some(self.rig_sync);
                self.settings.save();
            }
            if self.rig_sync {
                self.rig_status(ui);
            }
        }

        ui.label(RichText::new(t.network_device).color(MUTED));
        ui.horizontal(|ui| {
            let edit = field(&mut self.network_entry).hint_text(t.network_hint).desired_width(ui.available_width() - ENTRY_BUTTON - 8.0);
            let response = ui.add_enabled(!running, edit);
            let enter = response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.add_enabled(!running, egui::Button::new(t.add).min_size(vec2(ENTRY_BUTTON, 26.0))).clicked() || enter {
                self.add_network_device(ui.ctx());
            }
        });
    }

    /// The linked or receiving transceiver: its dial, and what is wrong if anything.
    fn rig_status(&self, ui: &mut egui::Ui) {
        let t = self.t();
        let model = rig::MODEL;
        if let Some(e) = &self.rig_error {
            ui.label(RichText::new(fill(t.error, &[e])).size(12.0).color(BAD));
            return;
        }
        let Some(radio) = &self.rig else { return };
        let state = radio.state();
        if let Some(dial) = state.dial_hz {
            let side = match state.sideband {
                Some(Sideband::Lower) => " LSB",
                Some(Sideband::Upper) => " USB",
                None => "",
            };
            ui.label(RichText::new(fill(t.rig_dial, &[&model, &format!("{}{side}", mhz_text(dial))])).size(12.0).color(MUTED));
        }
        // Outside the radio's range (linked to an SDR elsewhere): it stays where it is.
        let lo = if self.is_rig() { self.lo() } else { 0.0 };
        let dial = rig::dial_for(self.vfo_hz - lo, self.mode);
        if !(rig::RANGE_HZ.0..=rig::RANGE_HZ.1).contains(&dial) {
            ui.label(RichText::new(fill(t.rig_out_of_range, &[&model])).size(12.0).color(WARN));
        }
        // Receiving, but no sweeps a few seconds after opening: the radio's CI-V settings.
        let since = |at: Option<std::time::Instant>| at.map_or(f64::INFINITY, |a| a.elapsed().as_secs_f64());
        if self.is_rig() && self.opened && since(self.opened_at) > 3.0 && since(self.last_frame_at) > 3.0 {
            ui.label(RichText::new(fill(t.rig_no_scope, &[&model])).size(12.0).color(WARN));
        }
    }

    fn frequency_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        ui.horizontal(|ui| {
            let edit = field(&mut self.entry).hint_text(t.freq_hint).desired_width(ui.available_width() - ENTRY_BUTTON - 8.0);
            let response = ui.add(edit).on_hover_text(t.freq_entry_tooltip);
            let enter = response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.add(egui::Button::new(t.tune).min_size(vec2(ENTRY_BUTTON, 26.0))).clicked() || enter {
                self.submit_entry();
            }
        });
        if let Some((note, color)) = &self.entry_note {
            ui.label(RichText::new(note).size(12.0).color(*color));
        }
        let mut lo = self.lo_hz;
        row(ui, t.converter, Some(t.converter_tooltip), |ui| {
            let presets = [(0.0, t.converter_none), (9_750e6, t.converter_qo100), (-125e6, t.converter_upconverter)];
            let current = presets.iter().find(|p| p.0 == lo).map_or_else(|| freq::short(lo.abs()), |p| p.1.to_string());
            egui::ComboBox::from_id_salt("converter").width(ui.available_width()).truncate().selected_text(current).show_ui(ui, |ui| {
                for (value, name) in presets {
                    ui.selectable_value(&mut lo, value, name);
                }
            });
        });
        row(ui, t.converter_lo, Some(t.converter_tooltip), |ui| {
            let mut mhz = lo / 1e6;
            let edit = egui::DragValue::new(&mut mhz).speed(1.0).suffix(" MHz").max_decimals(3);
            if ui.add_sized(vec2(ui.available_width(), 26.0), edit).changed() {
                lo = mhz * 1e6;
            }
        });
        if lo != self.lo_hz {
            self.set_converter(lo);
        }
        if self.lo_hz != 0.0 {
            row(ui, t.correction, Some(t.correction_tooltip), |ui| {
                let mut khz = self.correction_hz / 1e3;
                let locked = self.beacon_lock && self.lo_hz == QO100_LO_HZ;
                let edit = egui::DragValue::new(&mut khz).speed(0.01).suffix(" kHz").max_decimals(3);
                let size = vec2(ui.available_width(), 26.0);
                if ui.add_enabled_ui(!locked, |ui| ui.add_sized(size, edit)).inner.changed() {
                    self.apply_correction(khz * 1e3);
                    self.settings.correction_hz = Some(self.correction_hz);
                    self.settings.save();
                }
            });
        }
        if self.lo_hz == QO100_LO_HZ {
            if toggle(ui, &mut self.beacon_lock, t.beacon_lock).on_hover_text(t.beacon_tooltip).changed() {
                self.settings.beacon_lock = Some(self.beacon_lock);
                self.settings.save();
            }
            if let Some(b) = &self.beacon {
                let (text, color) = match b.lock().unwrap().status {
                    BeaconStatus::Searching => (t.beacon_searching.to_string(), MUTED),
                    BeaconStatus::Locked { snr_db } => (fill(t.beacon_locked, &[&format!("{snr_db:.0}")]), GOOD),
                    BeaconStatus::NotFound => (t.beacon_not_found.to_string(), WARN),
                    BeaconStatus::OutsideBand => (t.beacon_outside.to_string(), WARN),
                };
                ui.label(RichText::new(text).size(12.0).color(color));
            }
        }
        row(ui, t.step, None, |ui| {
            let width = ui.available_width() - ENTRY_BUTTON - 8.0;
            egui::ComboBox::from_id_salt("step").width(width).selected_text(freq::short(self.step_hz)).show_ui(ui, |ui| {
                for s in STEPS {
                    ui.selectable_value(&mut self.step_hz, s, freq::short(s));
                }
            });
            if ui.add(egui::Button::new(t.center).min_size(vec2(ENTRY_BUTTON, 26.0))).clicked() {
                self.centre_on(self.vfo_hz);
            }
        });
    }

    fn view_card(&mut self, ui: &mut egui::Ui) {
        let t = self.t();
        // A radio's scope width is chosen in the receiver card.
        if !self.is_rig() {
            let full = self.view.span_hz >= self.sample_rate * 0.999;
            let label = if full { format!("{} ({})", t.full_span, freq::short(self.sample_rate)) } else { freq::short(self.view.span_hz) };
            let mut span = self.view.span_hz;
            row(ui, t.span, None, |ui| {
                egui::ComboBox::from_id_salt("span").width(ui.available_width()).selected_text(label).show_ui(ui, |ui| {
                    let mut s = self.sample_rate;
                    let mut first = true;
                    while s >= MIN_SPAN {
                        let text = if first { format!("{} ({})", t.full_span, freq::short(s)) } else { freq::short(s) };
                        ui.selectable_value(&mut span, s, text);
                        s /= 2.0;
                        first = false;
                    }
                });
            });
            if span != self.view.span_hz {
                self.zoom_to(span, self.vfo_hz);
            }
        }
        row(ui, t.threshold, Some(t.threshold_tooltip), |ui| {
            if slider(ui, egui::Slider::new(&mut self.threshold_db, 3.0..=25.0).step_by(1.0).fixed_decimals(0).suffix(" dB")).changed() {
                self.settings.threshold_db = Some(self.threshold_db);
                self.settings.save();
            }
        });
        if toggle(ui, &mut self.find_names, t.find_names).on_hover_text(t.find_names_tooltip).changed() {
            self.stations.set_enabled(self.find_names);
            self.settings.find_names = Some(self.find_names);
            self.settings.save();
        }
        if toggle(ui, &mut self.identify, t.identify).on_hover_text(t.identify_tooltip).changed() {
            self.identities.set_enabled(self.identify);
            self.kinds.clear();
            self.settings.identify = Some(self.identify);
            self.settings.save();
        }
        if let Some(f) = self.frame {
            row(ui, t.resolution, None, |ui| {
                ui.label(freq::short(f.bin_hz.round().max(1.0)));
            });
        }
    }

    /// Shows `span` Hz around `anchor` (kept at the same place when possible).
    fn zoom_to(&mut self, span: f64, anchor: f64) {
        let (lo, hi) = self.view_range();
        let k = span / self.view.span_hz;
        let anchor = anchor.clamp(lo, hi);
        let center = anchor - (anchor - (lo + hi) / 2.0) * k;
        self.set_view(View { offset_hz: center - self.center_hz, span_hz: span });
    }

    // ---- Central area ----

    fn central(&mut self, ui: &mut egui::Ui) {
        let area = ui.available_rect_before_wrap();
        ui.allocate_rect(area, Sense::hover());
        let strip = Rect::from_min_size(area.min, vec2(area.width(), 38.0));
        let spec = Rect::from_min_max(pos2(area.left(), strip.bottom()), area.max);
        self.signal_strip(ui, strip.shrink2(vec2(12.0, 0.0)));
        self.spectrum(ui, spec);
    }

    /// What the signal at `hz` (radio frequency) is, if known.
    fn kind_at(&self, hz: f64, width_hz: f64) -> Option<&Identity> {
        let hz = hz - self.lo();
        // The narrowest that holds it: they are sorted so.
        self.kinds.iter().find(|i| (hz - i.center_hz()).abs() <= (i.width_hz() / 2.0).max(width_hz / 2.0).max(100.0))
    }

    /// The signals for the strip with their kinds. Pieces of one wide signal are shown as
    /// that signal, and wide signals too even to stand out as peaks are added.
    fn strip_signals(&self) -> Vec<(Signal, Option<&Identity>)> {
        let mut out: Vec<(Signal, Option<&Identity>)> = Vec::new();
        let whole = |i: &Identity, peak_db: f32| Signal { center_hz: i.center_hz() + self.lo(), bandwidth_hz: i.width_hz(), peak_db, snr_db: i.snr_db };
        for s in &self.signals {
            match self.kind_at(s.center_hz, s.bandwidth_hz) {
                Some(i) if i.width_hz() > 100e3 => {
                    if !out.iter().any(|(_, k)| k.is_some_and(|k| std::ptr::eq(k, i))) {
                        out.push((whole(i, s.peak_db), Some(i)));
                    }
                }
                kind => out.push((*s, kind)),
            }
        }
        for i in self.kinds.iter().filter(|i| i.width_hz() > 100e3) {
            if !out.iter().any(|(_, k)| k.is_some_and(|k| std::ptr::eq(k, i))) {
                out.push((whole(i, f32::MIN), Some(i)));
            }
        }
        out
    }

    fn signal_strip(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let t = self.t();
        let mut picked = None;
        ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
            egui::ScrollArea::horizontal().auto_shrink([false, true]).show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.spacing_mut().item_spacing.x = 5.0;
                    ui.label(RichText::new(t.signals_label).font(semi(13.0)).color(TEXT));
                    ui.add_space(4.0);
                    if self.signals.is_empty() {
                        ui.label(RichText::new(t.signals_none).size(12.5).color(MUTED));
                    }
                    let lo = self.lo();
                    for (s, kind) in self.strip_signals() {
                        let selected = (self.vfo_hz - s.center_hz).abs() <= s.bandwidth_hz / 2.0;
                        let mut job = egui::text::LayoutJob::default();
                        let mut add = |text: &str, font: FontId, color: Color32| {
                            let gap = if job.is_empty() { 0.0 } else { 7.0 };
                            job.append(text, gap, egui::TextFormat { font_id: font, color, valign: egui::Align::Center, ..Default::default() });
                        };
                        if let Some(name) = self.stations.name_near(s.center_hz - lo) {
                            add(&name, semi(12.5), TEXT);
                        }
                        if let Some(i) = kind {
                            add(&kind_text(t, i), semi(12.0), if i.certain { ACCENT } else { MUTED });
                        }
                        add(&format!("{:.3}", s.center_hz / 1e6), medium(12.5), if selected { AMBER } else { TEXT });
                        add(&freq::width(s.bandwidth_hz), FontId::proportional(12.0), MUTED);
                        add(&format!("{:.0} dB", s.snr_db), FontId::proportional(12.0), MUTED);
                        let (fill, line) = if selected { (AMBER.gamma_multiply(0.14), AMBER.gamma_multiply(0.7)) } else { (PANEL, BORDER) };
                        let button = egui::Button::new(job).fill(fill).stroke(Stroke::new(1.0, line)).min_size(vec2(0.0, 24.0));
                        let tooltip = match kind {
                            Some(i) if i.certain => format!("{}\n{}", t.kind_certain, t.signal_tooltip),
                            Some(i) if i.kind != Kind::Unknown => format!("{}\n{}", t.kind_guess, t.signal_tooltip),
                            _ => t.signal_tooltip.to_string(),
                        };
                        if ui.add(button).on_hover_text(tooltip).clicked() {
                            picked = Some(s.center_hz);
                        }
                    }
                });
            });
        });
        if let Some(hz) = picked {
            let signal = self.signal_at(hz, 0.0);
            self.select_at(hz, signal);
        }
    }

    fn spectrum(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let tex = self
            .waterfall_tex
            .get_or_insert_with(|| ui.ctx().load_texture("waterfall", self.waterfall.clone(), TextureOptions::LINEAR))
            .clone();
        let response = ui.interact(rect, ui.id().with("spectrum"), Sense::click_and_drag()).on_hover_text_at_pointer(self.t().spectrum_help);
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, CornerRadius::ZERO, DEEP);
        painter.hline(rect.x_range(), rect.top() + 0.5, Stroke::new(1.0, BORDER));

        let full = Rect::from_min_max(rect.min + vec2(0.0, 1.0), rect.max);
        let spec_rect = Rect::from_min_size(full.min, vec2(full.width(), full.height() * 0.45));
        let axis_h = 24.0;
        let wf_rect = Rect::from_min_max(pos2(full.left(), spec_rect.bottom() + axis_h), full.max);
        painter.image(tex.id(), wf_rect, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);

        // Everything is drawn against the band of the last frame.
        let (lo_hz, hi_hz) = self.frame.map_or_else(|| self.view_range(), |f| (f.lo_hz, f.hi_hz));
        let width_hz = (hi_hz - lo_hz).max(1.0);
        let x_of = |hz: f64| full.left() + ((hz - lo_hz) / width_hz) as f32 * full.width();
        let hz_of = |x: f32| lo_hz + ((x - full.left()) / full.width()) as f64 * width_hz;
        let hz_per_px = width_hz / full.width().max(1.0) as f64;

        // dB grid.
        let (lo, hi) = self.range;
        let y_of = |db: f32| spec_rect.bottom() - (db - lo) / (hi - lo) * spec_rect.height();
        let grid = Color32::from_rgb(27, 31, 35);
        let mut levels = Vec::new();
        let mut db = (lo / 10.0).ceil() * 10.0;
        while db < hi {
            let y = y_of(db);
            painter.line_segment([pos2(spec_rect.left(), y), pos2(spec_rect.right(), y)], Stroke::new(1.0, grid));
            levels.push((y, db));
            db += 10.0;
        }

        // Frequency axis: a 1-2-5 step leaving at least ~100 pixels between ticks.
        let min_step = hz_per_px * 100.0;
        let step = nice_step(min_step);
        let axis = Rect::from_min_max(pos2(full.left(), spec_rect.bottom()), pos2(full.right(), wf_rect.top()));
        painter.rect_filled(axis, CornerRadius::ZERO, PANEL);
        let mut f = (lo_hz / step).ceil() * step;
        while f <= hi_hz {
            let x = x_of(f);
            painter.line_segment([pos2(x, spec_rect.top()), pos2(x, spec_rect.bottom())], Stroke::new(1.0, grid));
            painter.text(pos2(x, axis.center().y), Align2::CENTER_CENTER, axis_label(f, step), FontId::proportional(12.0), MUTED);
            painter.vline(x, axis.top()..=axis.top() + 4.0, Stroke::new(1.0, MUTED));
            f += step;
        }

        // Signals found.
        for s in &self.signals {
            let half = (s.bandwidth_hz / 2.0).max(hz_per_px);
            let band = Rect::from_x_y_ranges(x_of(s.center_hz - half)..=x_of(s.center_hz + half), spec_rect.y_range());
            painter.rect_filled(band, CornerRadius::ZERO, Color32::from_white_alpha(6));
            let tick = Rect::from_x_y_ranges(band.x_range(), spec_rect.top()..=spec_rect.top() + 2.0);
            painter.rect_filled(tick, CornerRadius::ZERO, SPECTRUM.gamma_multiply(0.7));
        }

        // Spectrum: gradient fill below, line on top.
        if self.smoothed.len() > 1 {
            let n = self.smoothed.len();
            let points: Vec<Pos2> = self
                .smoothed
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    let x = spec_rect.left() + (i as f32 + 0.5) / n as f32 * spec_rect.width();
                    pos2(x, y_of(v).clamp(spec_rect.top(), spec_rect.bottom()))
                })
                .collect();
            let mut mesh = Mesh::default();
            for p in &points {
                let k = 1.0 - (p.y - spec_rect.top()) / spec_rect.height();
                mesh.colored_vertex(*p, SPECTRUM.gamma_multiply(0.10 + 0.30 * k));
                mesh.colored_vertex(pos2(p.x, spec_rect.bottom()), SPECTRUM.gamma_multiply(0.02));
            }
            for i in 0..n as u32 - 1 {
                let a = 2 * i;
                mesh.add_triangle(a, a + 1, a + 2);
                mesh.add_triangle(a + 1, a + 3, a + 2);
            }
            painter.add(Shape::mesh(mesh));
            painter.add(Shape::line(points, Stroke::new(1.2, SPECTRUM)));
        }

        // Levels of the grid, over the trace on a dark plate.
        for (y, db) in levels {
            if y < spec_rect.top() + 12.0 || y > spec_rect.bottom() - 10.0 {
                continue;
            }
            let galley = painter.layout_no_wrap(format!("{db:.0}"), FontId::proportional(11.0), MUTED);
            let r = Rect::from_min_size(pos2(spec_rect.left() + 4.0, y - galley.size().y / 2.0), galley.size() + vec2(8.0, 0.0));
            painter.rect_filled(r, CornerRadius::same(2), DEEP.gamma_multiply(0.85));
            painter.galley(r.min + vec2(4.0, 0.0), galley, MUTED);
        }

        // Station names above their peaks, strongest first; a label that would overlap one
        // already drawn moves up a row, or is left out.
        let mut placed: Vec<Rect> = Vec::new();
        let mut named: Vec<(&Signal, f64, String)> = Vec::new();
        for s in &self.signals {
            let Some((station, name)) = self.stations.station_near(s.center_hz - self.lo()) else { continue };
            // One label per station, on its strongest signal.
            match named.iter_mut().find(|(_, f, _)| *f == station) {
                Some(entry) if entry.0.snr_db < s.snr_db => entry.0 = s,
                Some(_) => {}
                None => named.push((s, station, name)),
            }
        }
        named.sort_by(|a, b| b.0.snr_db.total_cmp(&a.0.snr_db));
        for (s, _, name) in named {
            let x = x_of(s.center_hz);
            if !(full.left()..=full.right()).contains(&x) {
                continue;
            }
            // The station listened to is amber, like everything tuned.
            let tuned = (self.vfo_hz - s.center_hz).abs() <= s.bandwidth_hz / 2.0;
            let (plate, ink) = if tuned { (AMBER, DEEP) } else { (CONTROL_HOVER, TEXT) };
            let galley = painter.layout_no_wrap(name, semi(12.0), ink);
            let size = galley.size() + vec2(10.0, 4.0);
            let peak_y = y_of(s.peak_db).clamp(spec_rect.top() + 40.0, spec_rect.bottom());
            let spot = (0..3).map(|row| {
                let bottom = peak_y - 6.0 - row as f32 * (size.y + 3.0);
                Rect::from_min_size(pos2((x - size.x / 2.0).clamp(full.left() + 2.0, full.right() - size.x - 2.0), bottom - size.y), size)
            });
            if let Some(r) = spot.into_iter().find(|r| r.top() >= spec_rect.top() + 30.0 && !placed.iter().any(|p| p.expand(2.0).intersects(*r))) {
                painter.rect_filled(r, CornerRadius::same(3), plate);
                painter.galley(r.min + vec2(5.0, 2.0), galley, ink);
                placed.push(r);
            }
        }

        // What the other signals are, below the names' rank; a line spans the wide ones.
        let mut kinds: Vec<&Identity> = self.kinds.iter().filter(|i| i.kind != Kind::FmBroadcast || self.stations.name_near(i.center_hz()).is_none()).collect();
        kinds.sort_by(|a, b| (b.kind != Kind::Unknown, b.certain).cmp(&(a.kind != Kind::Unknown, a.certain)).then(b.snr_db.total_cmp(&a.snr_db)));
        for i in kinds {
            let (a, b) = (x_of(i.lo_hz + self.lo()).max(full.left()), x_of(i.hi_hz + self.lo()).min(full.right()));
            if b <= a {
                continue;
            }
            // Over the highest point of its stretch.
            let points = self.smoothed.len();
            let index = |x: f32| (((x - full.left()) / full.width() * points as f32) as usize).min(points.saturating_sub(1));
            let peak = self.smoothed.get(index(a)..=index(b)).map_or(lo, |p| p.iter().copied().fold(f32::MIN, f32::max));
            let peak_y = y_of(peak).clamp(spec_rect.top() + 40.0, spec_rect.bottom());
            let ink = if i.certain { TEXT } else { MUTED };
            let galley = painter.layout_no_wrap(kind_text(self.t(), i), medium(11.5), ink);
            let size = galley.size() + vec2(8.0, 3.0);
            let x = ((a + b) / 2.0 - size.x / 2.0).clamp(full.left() + 2.0, (full.right() - size.x - 2.0).max(full.left() + 2.0));
            let spot = (0..4).map(|row| Rect::from_min_size(pos2(x, peak_y - 8.0 - row as f32 * (size.y + 3.0) - size.y), size));
            if let Some(r) = spot.into_iter().find(|r| r.top() >= spec_rect.top() + 30.0 && !placed.iter().any(|p| p.expand(2.0).intersects(*r))) {
                if b - a > size.x {
                    painter.hline(a..=b, r.bottom() + 2.0, Stroke::new(1.0, ink.gamma_multiply(0.7)));
                }
                painter.rect_filled(r, CornerRadius::same(3), PANEL.gamma_multiply(0.92));
                painter.galley(r.min + vec2(4.0, 1.5), galley, ink);
                placed.push(r);
            }
        }

        // The FT8/FT4 bands (audio 100–3100 Hz above the dial).
        // Decoders on the same dial (FT8 and FT4 on QO-100) share one band: stacked
        // bars and one label, "FT8 / FT4".
        let on: Vec<usize> = (0..self.ft.len()).filter(|&k| self.ft[k].on).collect();
        for (i, &k) in on.iter().enumerate() {
            let dial = self.ft[k].dial_hz;
            if on[..i].iter().any(|&j| self.ft[j].dial_hz == dial) {
                continue;
            }
            let group: Vec<usize> = on[i..].iter().copied().filter(|&j| self.ft[j].dial_hz == dial).collect();
            let (a, b) = (x_of(dial + FT8_AUDIO_HZ.0), x_of(dial + FT8_AUDIO_HZ.1));
            if b > full.left() && a < full.right() {
                let x = a.max(full.left())..=b.min(full.right());
                let h = 6.0 / group.len() as f32;
                for (n, &j) in group.iter().enumerate() {
                    let top = spec_rect.bottom() - 6.0 + n as f32 * h;
                    painter.rect_filled(Rect::from_x_y_ranges(x.clone(), top..=top + h), CornerRadius::ZERO, ft_color(j).gamma_multiply(0.7));
                }
                let mut pos = pos2(a.max(full.left()) + 3.0, spec_rect.bottom() - 8.0);
                for (n, &j) in group.iter().enumerate() {
                    if n > 0 {
                        pos.x = painter.text(pos, Align2::LEFT_BOTTOM, " / ", FontId::proportional(11.0), MUTED).right();
                    }
                    pos.x = painter.text(pos, Align2::LEFT_BOTTOM, self.ft[j].name(), semi(11.0), ft_color(j)).right();
                }
            }
        }

        if self.aprs_on {
            let (a, b) = (x_of(self.aprs_hz - aprs::CHANNEL_WIDTH_HZ / 2.0), x_of(self.aprs_hz + aprs::CHANNEL_WIDTH_HZ / 2.0));
            if b > full.left() && a < full.right() {
                let x = a.max(full.left())..=b.max(a + 3.0).min(full.right());
                painter.rect_filled(Rect::from_x_y_ranges(x, spec_rect.bottom() - 6.0..=spec_rect.bottom()), CornerRadius::ZERO, ACCENT.gamma_multiply(0.7));
                painter.text(pos2(a.max(full.left()) + 3.0, spec_rect.bottom() - 8.0), Align2::LEFT_BOTTOM, "APRS", semi(11.0), ACCENT);
            }
        }

        // Band the demodulator hears.
        let (plo, phi) = self.mode.passband(self.bandwidth_hz);
        let (ax, bx) = (x_of(self.vfo_hz + plo), x_of(self.vfo_hz + phi).max(x_of(self.vfo_hz + plo) + 2.0));
        let pass = Rect::from_x_y_ranges(ax..=bx, spec_rect.top()..=wf_rect.bottom());
        painter.rect_filled(pass, CornerRadius::ZERO, AMBER.gamma_multiply(0.13));
        for x in [ax, bx] {
            painter.line_segment([pos2(x, spec_rect.top()), pos2(x, spec_rect.bottom())], Stroke::new(1.0, AMBER.gamma_multiply(0.5)));
        }

        // Listening frequency.
        let vx = x_of(self.vfo_hz);
        if (full.left()..=full.right()).contains(&vx) {
            painter.line_segment([pos2(vx, spec_rect.top()), pos2(vx, wf_rect.bottom())], Stroke::new(1.5, AMBER));
            let galley = painter.layout_no_wrap(mhz_text(self.vfo_hz), semi(12.0), DEEP);
            let x = (vx - galley.size().x / 2.0 - 6.0).clamp(full.left() + 2.0, full.right() - galley.size().x - 14.0);
            let tag = Rect::from_min_size(pos2(x, spec_rect.top() + 6.0), galley.size() + vec2(12.0, 4.0));
            painter.rect_filled(tag, CornerRadius::same(3), AMBER);
            painter.galley(tag.min + vec2(6.0, 2.0), galley, DEEP);
        }

        // Frequency under the mouse cursor.
        if let Some(pos) = response.hover_pos() {
            painter.line_segment([pos2(pos.x, spec_rect.top()), pos2(pos.x, wf_rect.bottom())], Stroke::new(1.0, Color32::from_white_alpha(60)));
            let label = format!("{} MHz", mhz_text(hz_of(pos.x)));
            let galley = painter.layout_no_wrap(label, medium(12.5), TEXT);
            let at = pos2((pos.x + 10.0).min(spec_rect.right() - galley.size().x - 12.0), spec_rect.top() + 34.0);
            let bg = Rect::from_min_size(at - vec2(6.0, 3.0), galley.size() + vec2(12.0, 6.0));
            painter.rect_filled(bg, CornerRadius::same(4), Color32::from_black_alpha(190));
            painter.galley(at, galley, TEXT);
        }

        if self.handle.is_none() {
            return;
        }
        // Dragging moves the visible band: inside the received band while zoomed, by retuning otherwise.
        if response.dragged() && response.drag_delta().x != 0.0 && self.is_rig() {
            // Dragging a radio's scope turns its dial, as its own knob would.
            let shift = -(response.drag_delta().x as f64) * hz_per_px;
            self.set_vfo((self.vfo_hz + shift).round());
        } else if response.dragged() && response.drag_delta().x != 0.0 {
            let shift = -(response.drag_delta().x as f64) * hz_per_px;
            let wanted = self.view.offset_hz + shift;
            let room = (self.sample_rate - self.view.span_hz) / 2.0;
            if wanted.abs() <= room {
                self.set_view(View { offset_hz: wanted, span_hz: self.view.span_hz });
            } else {
                let excess = wanted - wanted.clamp(-room, room);
                self.retune(self.center_hz + excess);
                self.set_view(View { offset_hz: wanted.clamp(-room, room), span_hz: self.view.span_hz });
            }
        }
        if response.hovered() {
            let zoom = ui.input(|i| i.zoom_delta());
            let ctrl = ui.input(|i| i.modifiers.command);
            if zoom != 1.0 {
                let anchor = response.hover_pos().map_or(self.vfo_hz, |p| hz_of(p.x));
                let span = (self.view.span_hz / zoom as f64).clamp(MIN_SPAN, self.sample_rate);
                self.zoom_to(span, anchor);
            } else if !ctrl {
                let (steps, shift) = wheel_steps(ui);
                if steps != 0 {
                    let step = if shift { self.step_hz * 10.0 } else { self.step_hz };
                    self.set_vfo(((self.vfo_hz / step).round() + steps as f64) * step);
                }
            }
        }
        if let Some(pos) = response.interact_pointer_pos() {
            if response.clicked() || response.double_clicked() {
                let hz = hz_of(pos.x);
                let signal = self.signal_at(hz, 3.0 * hz_per_px);
                self.select_at(hz, signal);
                if response.double_clicked() {
                    self.centre_on(self.vfo_hz);
                }
            }
        }
    }

    /// RDS of the station listened to: name, programme type, traffic flags, clock, radio text.
    fn rds_bar(&self, ui: &mut egui::Ui) {
        let t = self.t();
        ui.horizontal(|ui| {
            let synced = self.rds.as_ref().is_some_and(|r| r.synced);
            badge(ui, "RDS", if synced { ACCENT } else { MUTED });
            let Some(r) = self.rds.as_ref().filter(|r| r.pi.is_some()) else {
                ui.label(RichText::new(t.rds_searching).size(12.0).color(MUTED));
                return;
            };
            ui.label(RichText::new(r.ps.trim()).font(semi(19.0)).color(AMBER));
            if let Some(pi) = r.pi {
                ui.label(RichText::new(format!("PI {pi:04X}")).size(12.5).color(MUTED));
            }
            if let Some(pty) = r.pty.filter(|&p| p > 0) {
                ui.label(RichText::new(t.pty[pty as usize & 31]).size(13.0).color(TEXT));
            }
            let flag = |ui: &mut egui::Ui, on: bool, text: &str| {
                ui.label(RichText::new(text).font(semi(12.0)).color(if on { WARN } else { MUTED.gamma_multiply(0.6) }))
                    .on_hover_text(t.traffic_tooltip);
            };
            flag(ui, r.tp, "TP");
            flag(ui, r.ta, "TA");
            if let Some(c) = r.clock {
                ui.label(RichText::new(format!("{} {}", t.clock, c.local_hm())).size(12.5).color(TEXT));
            }
            if !r.af.is_empty() {
                let list = r.af.iter().map(|f| format!("{:.1}", f / 1e6)).collect::<Vec<_>>().join("  ");
                ui.label(RichText::new(format!("AF {}", r.af.len())).size(12.5).color(MUTED)).on_hover_text(format!("{}\n{list}", t.af_tooltip));
            }
            ui.add_space(8.0);
            ui.label(RichText::new(&r.radio_text).size(14.0).color(TEXT));
        });
    }

    /// Text decoded from the CW signal listened to, with its speed and a key light.
    fn cw_bar(&self, ui: &mut egui::Ui) {
        let t = self.t();
        let info = self.listener.cw().unwrap_or_default();
        ui.horizontal(|ui| {
            badge(ui, "CW", if info.signal { ACCENT } else { MUTED }).on_hover_text(t.cw_tooltip);
            dot(ui, if info.key_down { AMBER } else { MUTED.gamma_multiply(0.4) });
            if info.signal {
                ui.label(RichText::new(format!("{:.0} WPM", info.wpm)).size(12.5).color(MUTED));
            }
            if info.text.is_empty() {
                ui.label(RichText::new(t.cw_waiting).size(12.0).color(MUTED));
            } else {
                // The latest text, right-aligned so new letters stay in view.
                let width = ui.available_width();
                let chars = (width / 9.5) as usize;
                let shown: String = info.text.chars().rev().take(chars).collect::<Vec<_>>().into_iter().rev().collect();
                ui.label(RichText::new(shown).size(16.0).monospace().color(TEXT));
            }
        });
    }

    /// Text decoded from the RTTY or PSK31 signal listened to.
    fn data_bar(&self, ui: &mut egui::Ui) {
        let t = self.t();
        let info = self.listener.data().unwrap_or_default();
        ui.horizontal(|ui| {
            badge(ui, self.mode.name(), if info.signal { ACCENT } else { MUTED }).on_hover_text(if self.mode == Mode::Rtty { t.rtty_tooltip } else { t.psk_tooltip });
            if !info.detail.is_empty() {
                ui.label(RichText::new(&info.detail).size(12.5).color(MUTED));
            }
            if info.text.is_empty() {
                ui.label(RichText::new(t.data_waiting).size(12.0).color(MUTED));
            } else {
                let width = ui.available_width();
                let chars = (width / 9.5) as usize;
                let shown: String = info.text.chars().rev().take(chars).collect::<Vec<_>>().into_iter().rev().collect();
                ui.label(RichText::new(shown).size(16.0).monospace().color(TEXT));
            }
        });
    }

    fn status_bar(&self, ui: &mut egui::Ui) {
        let t = self.t();
        ui.horizontal(|ui| {
            let label = self.device().map_or("", |d| d.label.as_str());
            let (color, text) = if let Some(e) = &self.error {
                (BAD, fill(t.error, &[e]))
            } else if self.handle.is_none() {
                (MUTED, t.stopped.to_string())
            } else if !self.opened {
                (WARN, fill(t.opening, &[&label]))
            } else if self.is_rig() {
                let span = format!("± {}", freq::short(self.sample_rate / 2.0));
                (GOOD, fill(t.rig_running, &[&rig::MODEL, &freq::short(self.center_hz), &span]))
            } else {
                let kind = self.device().map_or("", |d| d.kind.name());
                (GOOD, fill(t.running, &[&kind, &freq::rate(self.sample_rate), &freq::short(self.center_hz)]))
            };
            dot(ui, color);
            ui.label(RichText::new(text).size(12.0).color(if self.error.is_some() { BAD } else { MUTED }));
            if self.opened && self.stats.measured_rate > 0.0 {
                let expected = self.stream_rate.unwrap_or(self.sample_rate);
                let percent = (self.stats.measured_rate / expected * 100.0).min(100.0);
                let c = if percent >= 98.0 { GOOD } else if percent >= 90.0 { WARN } else { BAD };
                divider(ui, 14.0);
                ui.label(RichText::new(fill(t.stream, &[&freq::rate(self.stats.measured_rate), &format!("{percent:.0}")])).size(12.0).color(c))
                    .on_hover_text(t.stream_tooltip);
                let lost = self.stats.overflows + self.stats.dropped_blocks;
                if lost > 0 {
                    ui.label(RichText::new(fill(t.lost, &[&lost])).size(12.0).color(WARN));
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
                let clock = utc_hms(secs);
                ui.label(RichText::new(format!("{}:{}:{} UTC", &clock[..2], &clock[2..4], &clock[4..])).font(medium(12.5)).color(TEXT));
                divider(ui, 14.0);
                ui.label(RichText::new("GPL-3.0").size(12.0).color(MUTED));
                divider(ui, 14.0);
                ui.label(RichText::new("yAtölye").font(semi(12.5)).color(AMBER));
                divider(ui, 14.0);
                ui.label(RichText::new(format!("SeDiR {}", env!("CARGO_PKG_VERSION"))).size(12.0).color(MUTED));
            });
        });
    }
}

impl eframe::App for SedirApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if !self.zoom_ready {
            // First start: a text size to suit the screen, once its size is known.
            let screen = ui.input(|i| {
                let v = i.viewport();
                v.monitor_size.zip(v.native_pixels_per_point).map(|(size, native)| size * i.pixels_per_point() / native)
            });
            if let Some(screen) = screen {
                ui.ctx().set_zoom_factor(default_zoom(screen.y));
                self.zoom_ready = true;
            } else if ui.ctx().cumulative_frame_nr() > 10 {
                self.zoom_ready = true;
            } else {
                ui.ctx().request_repaint();
            }
        } else {
            // Keeps the text size, whether set with the buttons or Ctrl +/−.
            let zoom = (ui.ctx().zoom_factor() * 100.0).round() / 100.0;
            if self.settings.zoom != Some(zoom) {
                self.settings.zoom = Some(zoom);
                self.settings.save();
            }
        }
        self.poll_discovery();
        self.poll_events();
        self.poll_classification();
        self.update_beacon_tracker();
        self.update_rig();
        self.sync_listener();
        // The FT8/FT4 decoders work in the receiver's own frequencies.
        let lo = self.lo();
        for d in &self.ft {
            d.worker.set_dial((d.on && self.opened).then(|| d.dial_hz - lo));
        }
        self.aprs.set_channel((self.aprs_on && self.opened).then(|| self.aprs_hz - lo));
        if self.handle.is_some() {
            // Keeps the signal meter moving between spectrum frames.
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
        } else {
            // The clock in the status bar.
            ui.ctx().request_repaint_after(std::time::Duration::from_secs(1));
        }

        let bar = egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 8));
        egui::Panel::top("header").frame(bar).show(ui, |ui| self.header(ui));
        egui::Panel::bottom("status")
            .frame(egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 4)))
            .show(ui, |ui| self.status_bar(ui));
        // The settings run the full height beside the spectrum. In two columns when the
        // window is wide, or when one column would not fit in its height and there is
        // room beside the spectrum; otherwise one column that scrolls.
        let side = egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 5));
        let width = ui.available_width();
        let overflows = self.cards_height > ui.available_height() - 20.0;
        if width >= WIDE_WINDOW || (overflows && width >= TWO_COLUMNS_MIN) {
            let a = egui::Panel::left("sidebar_a").resizable(true).default_size(320.0).size_range(290.0..=440.0).frame(side)
                .show(ui, |ui| self.sidebar(ui, &[0, 1, 5]));
            let b = egui::Panel::left("sidebar_b").resizable(true).default_size(320.0).size_range(290.0..=440.0).frame(side)
                .show(ui, |ui| self.sidebar(ui, &[2, 3, 4]));
            self.cards_height = a.inner + b.inner;
        } else {
            self.cards_height = egui::Panel::left("sidebar").resizable(true).default_size(320.0).size_range(290.0..=440.0).frame(side)
                .show(ui, |ui| self.sidebar(ui, &[0, 1, 2, 3, 4, 5]))
                .inner;
        }
        self.rds = if self.mode == Mode::Wfm && self.opened { self.listener.rds() } else { None };
        if self.mode == Mode::Wfm && self.opened {
            egui::Panel::bottom("rds")
                .frame(egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 6)))
                .show(ui, |ui| self.rds_bar(ui));
        }
        if self.ft.iter().any(|d| d.on) && self.opened {
            // Beside the spectrum, full height, or below it; drag the inner edge to resize.
            let frame = egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 6));
            if self.settings.ft_right.unwrap_or(width >= FT_RIGHT_MIN) {
                egui::Panel::right("ft8_side")
                    .resizable(true)
                    .default_size(480.0)
                    .size_range(340.0..=900.0)
                    .frame(frame)
                    .show(ui, |ui| self.ft8_panel(ui, true));
            } else {
                egui::Panel::bottom("ft8")
                    .resizable(true)
                    .default_size(230.0)
                    .size_range(110.0..=700.0)
                    .frame(frame)
                    .show(ui, |ui| self.ft8_panel(ui, false));
            }
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(250));
        }
        if self.aprs_on && self.opened && !self.is_rig() {
            egui::Panel::bottom("aprs")
                .resizable(true)
                .default_size(150.0)
                .size_range(80.0..=600.0)
                .frame(egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 6)))
                .show(ui, |ui| self.aprs_panel(ui));
        }
        if self.mode == Mode::Cw && self.opened {
            egui::Panel::bottom("cw")
                .frame(egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 6)))
                .show(ui, |ui| self.cw_bar(ui));
        }
        if self.mode.is_data() && self.opened {
            egui::Panel::bottom("data")
                .frame(egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(14, 6)))
                .show(ui, |ui| self.data_bar(ui));
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        }
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(BG))
            .show(ui, |ui| self.central(ui));
    }
}

fn reason_text(r: Reason, t: &Strings) -> &'static str {
    let i = match r {
        Reason::Wide => 0,
        Reason::ConstantEnvelope => 1,
        Reason::CarrierAndSidebands => 2,
        Reason::VoiceAboveCarrier => 3,
        Reason::VoiceBelowCarrier => 4,
        Reason::NarrowCarrier => 5,
        Reason::Keyed => 6,
        Reason::BandPlan => 7,
        Reason::VoicePitch => 8,
        Reason::TonePair => 9,
        Reason::SymbolRate => 10,
    };
    t.reasons[i]
}

/// Width of the buttons after a text field.
const ENTRY_BUTTON: f32 = 64.0;

/// A drop-down with a refresh button after it. The button is placed first, from the
/// right, so a long name is cut to what is left instead of widening the panel.
fn combo_with_refresh(ui: &mut egui::Ui, tooltip: &str, combo: impl FnOnce(&mut egui::Ui)) -> bool {
    let size = vec2(ui.available_width(), 26.0);
    ui.allocate_ui_with_layout(size, egui::Layout::right_to_left(egui::Align::Center), |ui| {
        let clicked = icon_button(ui, Icon::Refresh, "", None, vec2(30.0, 26.0)).on_hover_text(tooltip).clicked();
        combo(ui);
        clicked
    })
    .inner
}

/// A one-line text field as tall as the buttons beside it.
fn field(text: &mut String) -> egui::TextEdit<'_> {
    egui::TextEdit::singleline(text).min_size(vec2(0.0, 26.0)).vertical_align(egui::Align::Center)
}

/// Text size for a screen `height` points tall (after the system's own display
/// scaling): egui's size up to full HD, larger on taller screens (1440 → 125 %),
/// never smaller, since laptops are already scaled up by the system.
fn default_zoom(height: f32) -> f32 {
    ((height / 1150.0).clamp(1.0, 1.5) * 20.0).round() / 20.0
}

/// Volume percent to a gain factor (squared, which sounds closer to even steps).
fn volume_gain(percent: f32) -> f32 {
    let v = percent / 100.0;
    v * v * 1.5
}

/// Badge and band colour of slot decoder `k` (FT8, FT4).
fn ft_color(k: usize) -> Color32 {
    if k == 0 { ACCENT } else { AMBER }
}

/// A grid row that starts a slot: its name, then a thin line to the right edge.
fn slot_line(ui: &mut egui::Ui, columns: usize, color: Color32, text: &str) {
    let label = ui.label(RichText::new(text).font(semi(11.0)).color(color));
    let y = label.rect.center().y;
    let right = ui.clip_rect().right() - 4.0;
    if right > label.rect.right() + 8.0 {
        ui.painter().hline(label.rect.right() + 6.0..=right, y, egui::Stroke::new(1.0, color.gamma_multiply(0.35)));
    }
    for _ in 1..columns {
        ui.label("");
    }
    ui.end_row();
}

/// Latitude and longitude, e.g. "36.1413°N 29.5753°E".
fn degrees((lat, lon): (f64, f64)) -> String {
    let side = |v: f64, plus: char, minus: char| format!("{:.4}°{}", v.abs(), if v < 0.0 { minus } else { plus });
    format!("{} {}", side(lat, 'N', 'S'), side(lon, 'E', 'W'))
}

/// Unix seconds → "HHMMSS" (UTC), as FT8 programs show slot times.
fn utc_hms(secs: u64) -> String {
    let s = secs % 86_400;
    format!("{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// 145_500_000 → "145.500 000".
fn mhz_text(hz: f64) -> String {
    let hz = hz.max(0.0).round() as u64;
    format!("{}.{:03} {:03}", hz / 1_000_000, hz / 1000 % 1000, hz % 1000)
}

/// Smallest 1-2-5 step (Hz) not below `min`.
fn nice_step(min: f64) -> f64 {
    let mut scale = 1.0;
    loop {
        for m in [1.0, 2.0, 5.0] {
            if m * scale >= min {
                return m * scale;
            }
        }
        scale *= 10.0;
    }
}

/// Axis label with as many decimals (in MHz) as the tick step needs.
fn axis_label(hz: f64, step: f64) -> String {
    let decimals = if step >= 1e6 { 0 } else if step >= 1e5 { 1 } else if step >= 1e4 { 2 } else if step >= 1e3 { 3 } else if step >= 100.0 { 4 } else { 6 };
    format!("{:.*}", decimals, hz / 1e6)
}

fn snr_color(snr: f32) -> Color32 {
    if snr >= 20.0 {
        GOOD
    } else if snr >= 10.0 {
        WARN
    } else {
        BAD
    }
}

/// Moves values by `shift` places towards lower indices (the band moved up by that many
/// points); places uncovered are taken from `fresh`.
fn shift_values(values: &mut [f32], shift: isize, fresh: &[f32]) {
    let n = values.len() as isize;
    let old = values.to_vec();
    for (i, v) in values.iter_mut().enumerate() {
        let src = i as isize + shift;
        *v = if (0..n).contains(&src) { old[src as usize] } else { fresh[i] };
    }
}

fn shift_row(row: &mut [Color32], shift: isize, empty: Color32) {
    let n = row.len() as isize;
    if shift.abs() >= n {
        row.fill(empty);
    } else if shift > 0 {
        row.copy_within(shift as usize.., 0);
        row[(n - shift) as usize..].fill(empty);
    } else if shift < 0 {
        let s = (-shift) as usize;
        row.copy_within(..(n as usize - s), s);
        row[..s].fill(empty);
    }
}

/// Name of what a signal is; a question mark says it is a guess.
fn kind_text(t: &Strings, i: &Identity) -> String {
    let name = t.kinds[i.kind as usize];
    match i.baud {
        Some(baud) => format!("{name} {baud:.0} Bd"),
        None if i.certain || i.kind == Kind::Unknown => name.to_string(),
        None => format!("{name}?"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_zoom_follows_screen_height() {
        // Laptop at 150 % (1080 → 720 points), full HD, 1440p / ultrawide, 4K at 100 %.
        assert_eq!(default_zoom(720.0), 1.0);
        assert_eq!(default_zoom(1080.0), 1.0);
        assert_eq!(default_zoom(1440.0), 1.25);
        assert_eq!(default_zoom(2160.0), 1.5);
    }

    #[test]
    fn formats_and_steps() {
        assert_eq!(mhz_text(145_500_000.0), "145.500 000");
        assert_eq!(mhz_text(7_074_250.0), "7.074 250");
        assert_eq!(degrees((36.14133, -29.5753)), "36.1413°N 29.5753°W");
        assert_eq!(nice_step(130_000.0), 200_000.0);
        assert_eq!(nice_step(0.7), 1.0);
        assert_eq!(axis_label(145.25e6, 2.5e5), "145.2");
    }

    #[test]
    fn shifting_keeps_history_aligned() {
        let mut row = [1, 2, 3, 4].map(|v| Color32::from_gray(v));
        shift_row(&mut row, 1, Color32::BLACK);
        assert_eq!(row, [2, 3, 4, 0].map(|v| Color32::from_gray(v)));
        let mut v = [1.0, 2.0, 3.0];
        shift_values(&mut v, -1, &[9.0, 9.0, 9.0]);
        assert_eq!(v, [9.0, 1.0, 2.0]);
    }
}
