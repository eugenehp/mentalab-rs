//! Explore Pro (8, 16, 32 and 64 channels) over Bluetooth LE or USB — or
//! explorepy's mock device or CSV replay — as Mentalab's explorepy 4.6
//! drives it.
//!
//! [`ExplorePro`] is explorepy's `Explore`: connect (the device streams at
//! once; the session waits up to 16 s for its info packet, sets the device
//! clock when asked and leaves impedance mode), commands that wait for the
//! device's receipt and status, impedance measurement, filters, markers,
//! recording to CSV / BDF+ ([`crate::record`]), LSL outlets (`rlsl-*` features),
//! debug metrics, link-stability tracking and the device settings
//! ([`crate::settings`]: one TOML file, `mentalab.toml` in Documents by
//! default) —
//! all on explorepy's stream processor ([`crate::processor`]), whose topics
//! can be subscribed to directly.
//!
//! It is also a [`Board`]: rows in a fixed layout (raw EXG in µV, the
//! packet counter, device and host time; orientation with the quaternion;
//! environment), under this crate's own board ids.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::bin::{convert_bin, ConvertOptions};
use crate::bluetooth;
pub use crate::bluetooth::Sighting;
use crate::core::{timestamp, Board, Buffers, Error, InputParams, Result};
use crate::debug::{Debug, DebugSettings};
use crate::descr::{BoardDescr, Preset};
use crate::explorepy::{
    host_timestamp, Command, DeviceInfo, Frame, LocalTime, MarkerKind, Packet, Reader,
};
use crate::filters::FilterType;
use crate::mock::{CsvClient, MockBtServer};
use crate::processor::{local_clock, Message, StreamProcessor, Subscription, Topic};
use crate::record::{
    create_exg_recorder, create_marker_recorder, create_meta_recorder, create_orn_recorder,
    mask_channels, FileRecorder, FileType, Record,
};
use crate::settings::{py_float_repr, SettingsManager};
use crate::usb::Usb;

/// The Explore Pro's GATT service.
pub const SERVICE: uuid::Uuid = uuid::uuid!("fffe0001-b5a3-f393-e0a9-e50e24dcca9e");
/// Commands are written here (without response).
pub const WRITE_CHAR: uuid::Uuid = uuid::uuid!("fffe0002-b5a3-f393-e0a9-e50e24dcca9e");
/// The packet stream is notified here.
pub const NOTIFY_CHAR: uuid::Uuid = uuid::uuid!("fffe0003-b5a3-f393-e0a9-e50e24dcca9e");

/// How long a command waits for the device's receipt, then its status
/// (explorepy: ten one-second polls each).
const COMMAND_TIMEOUT: Duration = Duration::from_secs(10);
/// How long connect waits for the info packet (explorepy 4.6: 32 × 0.5 s).
const INFO_TIMEOUT: Duration = Duration::from_secs(16);
/// explorepy's default recording / LSL duration: three hours.
const DEFAULT_DURATION: Duration = Duration::from_secs(3 * 60 * 60);

macro_rules! descr {
    ($name:literal, $n:literal, [$($ch:literal),*]) => {
        &[
            (
                Preset::Default,
                BoardDescr {
                    name: $name,
                    sampling_rate: 250,
                    num_rows: $n + 4,
                    timestamp_channel: $n + 2,
                    marker_channel: $n + 3,
                    package_num_channel: Some(0),
                    battery_channel: None,
                    eeg_channels: &[$($ch),*],
                    emg_channels: &[$($ch),*],
                    ecg_channels: &[$($ch),*],
                    eog_channels: &[],
                    eda_channels: &[],
                    ppg_channels: &[],
                    accel_channels: &[],
                    rotation_channels: &[],
                    gyro_channels: &[],
                    magnetometer_channels: &[],
                    temperature_channels: &[],
                    resistance_channels: &[],
                    analog_channels: &[],
                    optical_channels: &[],
                    // The device timestamp.
                    other_channels: &[$n + 1],
                    eeg_names: None,
                },
            ),
            (
                Preset::Auxiliary,
                BoardDescr {
                    name: $name,
                    sampling_rate: 20,
                    num_rows: 17,
                    timestamp_channel: 15,
                    marker_channel: 16,
                    package_num_channel: Some(0),
                    battery_channel: None,
                    eeg_channels: &[],
                    emg_channels: &[],
                    ecg_channels: &[],
                    eog_channels: &[],
                    eda_channels: &[],
                    ppg_channels: &[],
                    accel_channels: &[1, 2, 3],
                    gyro_channels: &[4, 5, 6],
                    magnetometer_channels: &[7, 8, 9],
                    // The quaternion (w, x, y, z), 0 from version 1 packets.
                    rotation_channels: &[10, 11, 12, 13],
                    temperature_channels: &[],
                    resistance_channels: &[],
                    analog_channels: &[],
                    optical_channels: &[],
                    other_channels: &[14],
                    eeg_names: None,
                },
            ),
            (
                Preset::Ancillary,
                BoardDescr {
                    name: $name,
                    sampling_rate: 1,
                    num_rows: 8,
                    timestamp_channel: 6,
                    marker_channel: 7,
                    package_num_channel: Some(0),
                    // Percent.
                    battery_channel: Some(2),
                    eeg_channels: &[],
                    emg_channels: &[],
                    ecg_channels: &[],
                    eog_channels: &[],
                    eda_channels: &[],
                    ppg_channels: &[],
                    accel_channels: &[],
                    rotation_channels: &[],
                    gyro_channels: &[],
                    magnetometer_channels: &[],
                    temperature_channels: &[1],
                    resistance_channels: &[],
                    analog_channels: &[],
                    optical_channels: &[],
                    // Light (lux), battery (V), the device timestamp.
                    other_channels: &[3, 4, 5],
                    eeg_names: None,
                },
            ),
        ]
    };
}

/// `ExplorePro8`'s presets.
pub static EXPLORE_PRO_8: &[(Preset, BoardDescr)] =
    descr!("ExplorePro8", 8, [1, 2, 3, 4, 5, 6, 7, 8]);
/// `ExplorePro16`'s presets.
pub static EXPLORE_PRO_16: &[(Preset, BoardDescr)] = descr!(
    "ExplorePro16",
    16,
    [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]
);
/// `ExplorePro32`'s presets.
pub static EXPLORE_PRO_32: &[(Preset, BoardDescr)] = descr!(
    "ExplorePro32",
    32,
    [
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
        26, 27, 28, 29, 30, 31, 32
    ]
);

/// `ExplorePro64`'s presets.
pub static EXPLORE_PRO_64: &[(Preset, BoardDescr)] = descr!(
    "ExplorePro64",
    64,
    [
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
        26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48,
        49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64
    ]
);

/// Which Explore Pro.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExploreProBoard {
    Ch8,
    Ch16,
    Ch32,
    Ch64,
}

impl ExploreProBoard {
    /// This crate's id for the board.
    pub fn board_id(self) -> i32 {
        1000 + self.channels() as i32
    }

    pub fn channels(self) -> usize {
        match self {
            Self::Ch8 => 8,
            Self::Ch16 => 16,
            Self::Ch32 => 32,
            Self::Ch64 => 64,
        }
    }

    pub fn presets(self) -> &'static [(Preset, BoardDescr)] {
        match self {
            Self::Ch8 => EXPLORE_PRO_8,
            Self::Ch16 => EXPLORE_PRO_16,
            Self::Ch32 => EXPLORE_PRO_32,
            Self::Ch64 => EXPLORE_PRO_64,
        }
    }

    /// The board with `channels` EXG channels.
    pub fn for_channels(channels: usize) -> Option<Self> {
        match channels {
            8 => Some(Self::Ch8),
            16 => Some(Self::Ch16),
            32 => Some(Self::Ch32),
            64 => Some(Self::Ch64),
            _ => None,
        }
    }
}

/// How the device is reached (explorepy's `bt_interface`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Transport {
    /// Bluetooth LE (`ble`).
    Ble,
    /// USB serial (`usb`).
    Usb,
    /// explorepy's simulated 8-channel device (`mock`).
    Mock,
    /// Replays an ExG CSV recording (`csv`).
    Csv(PathBuf),
}

/// A marker from the device or the host.
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    pub kind: MarkerKind,
    /// explorepy's label: `pb_3`, `in_5`, `out_5`, `sw_<text>`, `lsl_<text>`.
    pub label: String,
    /// Device time, seconds.
    pub device_time: f64,
    /// Host time (Unix seconds) it was seen.
    pub host_time: f64,
    /// The trigger's sender, for triggers.
    pub mac: Option<u16>,
}

/// `record_data`'s options.
#[derive(Debug, Clone)]
pub struct RecordOptions {
    pub file_type: FileType,
    pub overwrite: bool,
    /// Three hours when `None`.
    pub duration: Option<Duration>,
    /// Channel names; else `ch<n>` for the channels of the ADC mask.
    pub channel_names: Option<Vec<String>>,
    /// Also record impedances (`<name>_Impedance.csv`, CSV only); impedance
    /// measurement must be running.
    pub imp_mode: bool,
    /// [`Topic::RawExg`] (default) or [`Topic::FilteredExg`].
    pub topic: Topic,
    /// Return only when the recording ends.
    pub block: bool,
}

impl Default for RecordOptions {
    fn default() -> Self {
        Self {
            file_type: FileType::Csv,
            overwrite: false,
            duration: None,
            channel_names: None,
            imp_mode: false,
            topic: Topic::RawExg,
            block: false,
        }
    }
}

struct Recording {
    subs: Vec<Subscription>,
    exg: Arc<Mutex<FileRecorder>>,
    orn: Arc<Mutex<FileRecorder>>,
    marker: Option<Arc<Mutex<FileRecorder>>>,
    imp_csv: Option<Arc<Mutex<std::io::BufWriter<std::fs::File>>>>,
    start: f64,
    initial_count: u64,
    done: Arc<(Mutex<bool>, std::sync::Condvar)>,
}

/// A running timer that calls `stop` unless cancelled.
fn timer(
    duration: Duration,
    done: Arc<(Mutex<bool>, std::sync::Condvar)>,
    stop: impl FnOnce() + Send + 'static,
) {
    std::thread::spawn(move || {
        let (m, cv) = &*done;
        let g = m.lock().expect("timer");
        let (g, res) = cv
            .wait_timeout_while(g, duration, |cancelled| !*cancelled)
            .expect("timer");
        let cancelled = *g;
        drop(g);
        if !cancelled && res.timed_out() {
            stop();
        }
    });
}

fn cancel(done: &Arc<(Mutex<bool>, std::sync::Condvar)>) {
    *done.0.lock().expect("timer") = true;
    done.1.notify_all();
}

enum Link {
    Ble {
        le: Box<bluetooth::Le>,
        task: tokio::task::JoinHandle<()>,
    },
    Usb(Usb),
    Mock {
        server: Arc<Mutex<MockBtServer>>,
        stop: Arc<AtomicBool>,
        thread: Option<JoinHandle<()>>,
    },
    Csv {
        client: Arc<Mutex<CsvClient>>,
        stop: Arc<AtomicBool>,
        thread: Option<JoinHandle<()>>,
    },
}

/// What the reader does with each packet: board rows, then the processor.
#[derive(Clone)]
struct Sink {
    processor: Arc<StreamProcessor>,
    /// The board and its buffers (replaced when [`ExplorePro::auto`] learns
    /// the channel count).
    target: Arc<Mutex<(ExploreProBoard, Buffers)>>,
    streaming: Arc<AtomicBool>,
}

impl Sink {
    fn frame(&self, frame: Frame) {
        if self.streaming.load(Ordering::SeqCst) {
            self.rows(&frame);
        }
        self.processor.process(frame);
    }

    fn rows(&self, frame: &Frame) {
        let (board, buffers) = self.target.lock().expect("target").clone();
        let now = timestamp();
        let counter = f64::from(frame.counter);
        match &frame.packet {
            Packet::Exg(exg) => {
                let d = &board.presets()[0].1;
                for sample in 0..exg.samples() {
                    let mut row = vec![0.0; d.num_rows];
                    row[0] = counter;
                    for (c, &ch) in d.eeg_channels.iter().enumerate() {
                        if let Some(v) = exg.data.get(c).and_then(|r| r.get(sample)) {
                            row[ch] = *v;
                        }
                    }
                    row[d.other_channels[0]] = frame.timestamp;
                    row[d.timestamp_channel] = now;
                    buffers.push_package(&mut row, Preset::Default);
                }
            }
            Packet::Orientation(o) => {
                let mut row = vec![0.0; 17];
                row[0] = counter;
                row[1..4].copy_from_slice(&o.acc);
                row[4..7].copy_from_slice(&o.gyro);
                row[7..10].copy_from_slice(&o.mag);
                if let Some(q) = o.quat {
                    row[10..14].copy_from_slice(&q);
                }
                row[14] = frame.timestamp;
                row[15] = now;
                buffers.push_package(&mut row, Preset::Auxiliary);
            }
            Packet::Environment(e) => {
                let mut row = [
                    counter,
                    e.temperature,
                    e.battery_percentage,
                    e.light,
                    e.battery,
                    frame.timestamp,
                    now,
                    0.0,
                ];
                buffers.push_package(&mut row, Preset::Ancillary);
            }
            _ => {}
        }
    }

    fn bytes(&self, reader: &mut Reader, chunk: &[u8]) {
        let frames = reader.push(chunk);
        for raw in reader.raw.drain(..) {
            self.processor.process_bin(raw);
        }
        for f in frames {
            self.frame(f);
        }
    }
}

#[cfg(feature = "lsl")]
struct Lsl {
    subs: Vec<Subscription>,
    done: Arc<(Mutex<bool>, std::sync::Condvar)>,
}

/// An Explore Pro: explorepy's `Explore`, and a [`Board`].
///
/// Which device: `params.serial_number` is its name (`Explore_XXXX`; needed
/// over USB, matched as explorepy matches it); over Bluetooth LE
/// `params.mac_address` may give its platform id instead (the settings then
/// go under `Explore_` + its last four hex digits, as explorepy names them),
/// and with neither the first device named `Explore_…` is taken.
/// `params.timeout` is the scan / connect timeout in seconds (10 by default).
pub struct ExplorePro {
    board: ExploreProBoard,
    auto_board: bool,
    target: Arc<Mutex<(ExploreProBoard, Buffers)>>,
    transport: Transport,
    params: InputParams,
    buffers: Buffers,
    rt: tokio::runtime::Runtime,
    processor: Arc<StreamProcessor>,
    streaming: Arc<AtomicBool>,
    link: Option<Link>,
    device_name: String,
    settings_file: Option<PathBuf>,
    debug: Option<Arc<Mutex<Debug>>>,
    events: Arc<Mutex<VecDeque<Event>>>,
    impedances: Arc<Mutex<Option<Vec<f64>>>>,
    recording: Arc<Mutex<Option<Recording>>>,
    last_rec_stat: Arc<Mutex<f64>>,
    #[cfg(feature = "lsl")]
    lsl: Arc<Mutex<Option<Lsl>>>,
}

impl ExplorePro {
    pub fn new(board: ExploreProBoard, transport: Transport, params: InputParams) -> Self {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("tokio runtime");
        let buffers = Buffers::new(board.presets());
        Self {
            board,
            auto_board: false,
            target: Arc::new(Mutex::new((board, buffers.clone()))),
            transport,
            params,
            buffers,
            rt,
            processor: Arc::new(StreamProcessor::new("Explore", true, false)),
            streaming: Arc::new(AtomicBool::new(false)),
            link: None,
            device_name: String::new(),
            settings_file: None,
            debug: None,
            events: Arc::default(),
            impedances: Arc::default(),
            recording: Arc::default(),
            last_rec_stat: Arc::default(),
            #[cfg(feature = "lsl")]
            lsl: Arc::default(),
        }
    }

    /// An Explore Pro of whatever channel count the device reports, as
    /// explorepy connects (the board is known once prepared).
    pub fn auto(transport: Transport, params: InputParams) -> Self {
        let mut pro = Self::new(ExploreProBoard::Ch8, transport, params);
        pro.auto_board = true;
        pro
    }

    /// Keeps the device's settings in `file` rather than the default
    /// (`$MENTALAB_SETTINGS`, else `mentalab.toml` in Documents). Set before
    /// preparing.
    pub fn set_settings_file(&mut self, file: impl Into<PathBuf>) {
        self.settings_file = Some(file.into());
    }

    /// Debug metrics on every packet (explorepy's `Explore(debug=True)`); set
    /// before preparing. They print to the console unless told not to.
    pub fn enable_debug(&mut self, settings: DebugSettings, print_to_console: bool) {
        self.debug = Some(Arc::new(Mutex::new(Debug::new(
            100,
            settings,
            print_to_console,
        ))));
    }

    /// The debug monitor, when enabled.
    pub fn debug(&self) -> Option<Arc<Mutex<Debug>>> {
        self.debug.clone()
    }

    pub fn board(&self) -> ExploreProBoard {
        self.board
    }

    /// The device's name (`Explore_XXXX`), once connected.
    pub fn device_name(&self) -> &str {
        &self.device_name
    }

    /// The stream processor: subscribe to its topics for packets as they
    /// arrive.
    pub fn stream_processor(&self) -> &Arc<StreamProcessor> {
        &self.processor
    }

    fn timeout(&self) -> Duration {
        Duration::from_secs(if self.params.timeout > 0 {
            self.params.timeout as u64
        } else {
            10
        })
    }

    /// The Explore devices in Bluetooth LE range (named `Explore_…`).
    pub fn scan(window: Duration) -> Result<Vec<Sighting>> {
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("runtime");
        rt.block_on(async {
            bluetooth::ready()
                .await
                .map_err(|e| Error::UnableToOpenPort(format!("{e:#}")))?;
            let (_, seen) = bluetooth::le_scan(window, |_| false)
                .await
                .map_err(|e| Error::General(format!("{e:#}")))?;
            Ok(seen
                .into_iter()
                .filter(|s| s.name.as_deref().is_some_and(|n| n.starts_with("Explore_")))
                .collect())
        })
    }

    /// `convert_bin`, without a device.
    pub fn convert_bin(bin_file: &Path, opts: ConvertOptions) -> Result<Vec<PathBuf>> {
        convert_bin(bin_file, opts)
    }

    pub fn device_info(&self) -> Option<DeviceInfo> {
        self.processor.device_info()
    }

    /// The device's settings file.
    pub fn settings(&self) -> SettingsManager {
        self.processor.settings()
    }

    /// Whether the device said it is disconnecting.
    pub fn device_disconnected(&self) -> bool {
        self.processor.disconnected()
    }

    /// The markers since the last call.
    pub fn take_events(&self) -> Vec<Event> {
        self.events.lock().expect("events").drain(..).collect()
    }

    /// The latest impedances (one per channel), while measuring.
    pub fn impedances(&self) -> Option<Vec<f64>> {
        self.impedances.lock().expect("imp").clone()
    }

    /// `is_measuring_imp`.
    pub fn is_measuring_imp(&self) -> bool {
        self.processor.is_imp_running()
    }

    /// `is_bt_link_unstable`.
    pub fn is_bt_link_unstable(&self) -> bool {
        self.processor.is_connection_unstable()
    }

    /// `is_explore_plus_device`: the info packet names a PCB.
    pub fn is_explore_plus_device(&self) -> bool {
        self.device_info().is_some_and(|i| i.board_id.is_some())
    }

    /// Whether the link is up (USB, mock and CSV: whether open).
    pub fn is_connected(&self) -> bool {
        match &self.link {
            Some(Link::Ble { le, .. }) => le.connected(),
            Some(_) => true,
            None => false,
        }
    }

    fn send(&self, bytes: &[u8]) -> Result<()> {
        match self.link.as_ref().ok_or(Error::BoardNotCreated)? {
            Link::Ble { le, .. } => self
                .rt
                .block_on(le.write(bytes))
                .map_err(|e| Error::BoardWrite(format!("{e:#}"))),
            Link::Usb(u) => u.send(bytes),
            Link::Mock { server, .. } => {
                server.lock().expect("mock").write(bytes);
                Ok(())
            }
            Link::Csv { client, .. } => {
                client.lock().expect("csv").send(bytes);
                Ok(())
            }
        }
    }

    /// Sends `cmd` and waits for the device's receipt, then its status, for
    /// its opcode (`configure_device` / `change_setting`). `Ok(false)` when
    /// either does not come.
    pub fn configure(&self, cmd: &Command) -> Result<bool> {
        if self.link.is_none() {
            return Err(Error::BoardNotReady(
                "No Explore device is connected!".into(),
            ));
        }
        self.processor.start_cmd_window();
        self.processor.clear_command_state();
        self.send(&cmd.encode())?;
        let op = cmd.opcode;
        let acked = self
            .processor
            .wait_for(COMMAND_TIMEOUT, |v| (v.ack == Some(op)).then_some(()))
            .is_some();
        if !acked {
            log::warn!("no receipt for command {op:#04x}");
            return Ok(false);
        }
        Ok(self
            .processor
            .wait_for(COMMAND_TIMEOUT, |v| v.status.filter(|(o, _)| *o == op))
            .is_some())
    }

    /// 250, 500, 1000, 2000, 4000, 8000 or 16000 Hz; kept in the settings,
    /// and the filters rebuilt for it.
    pub fn set_sampling_rate(&mut self, rate: u32) -> Result<bool> {
        let cmd = Command::set_sampling_rate(rate).ok_or_else(|| {
            Error::InvalidArguments(
                "Sampling rate must be 250, 500, 2000, 4000, 8000 or 16000.".into(),
            )
        })?;
        if self.configure(&cmd)? {
            self.settings().set_sampling_rate(rate)?;
            self.processor.rebuild_filters(f64::from(rate));
            return Ok(true);
        }
        Ok(false)
    }

    /// The internal test signal on the channels of `mask` (a bit string, `0111`).
    pub fn activate_test_signal(&self, mask: &str) -> Result<bool> {
        let m = u8::from_str_radix(mask, 2)
            .map_err(|_| Error::InvalidArguments("Input must be bytes or binary string!".into()))?;
        self.configure(&Command::test_signal(m))
    }

    pub fn format_memory(&self) -> Result<bool> {
        self.configure(&Command::memory_format())
    }

    /// `reset_soft`: the device drops the link; the session is released.
    pub fn reset_soft(&mut self) -> Result<bool> {
        if self.configure(&Command::soft_reset())? {
            self.release_session()?;
            return Ok(true);
        }
        Ok(false)
    }

    /// `set_binary_time`: the device clock for its recordings.
    pub fn set_binary_time(&self) -> Result<bool> {
        match Command::binary_time(LocalTime::now()) {
            Some(cmd) => {
                let ok = self.configure(&cmd)?;
                if ok {
                    log::info!("Device set to current time.");
                }
                Ok(ok)
            }
            None => {
                log::error!("Error on setting the binary file time: Unsupported year");
                Ok(false)
            }
        }
    }

    /// `send_timestamp`: the host's local wall-clock time.
    pub fn send_host_timestamp(&self) -> Result<()> {
        let t = LocalTime::now();
        let secs = (timestamp() as i64 + t.utc_offset).max(0) as u64;
        self.send(&host_timestamp(secs))
    }

    /// `set_channels`: the virtual channel mask in the settings (bit string,
    /// channel 1 last). Recording and LSL keep only its channels.
    pub fn set_channels(&self, mask: &str) -> Result<()> {
        self.settings().set_adc_mask(mask)
    }

    /// `get_channel_mask`.
    pub fn channel_mask(&self) -> Option<Vec<u8>> {
        self.settings().get_adc_mask()
    }

    /// `imp_initialize`: the device must run at 250 Hz and have sent its
    /// calibration. `notch_freq` is the mains frequency, unless a notch
    /// filter is set; `calibration` measures nothing (calibration mode).
    pub fn start_impedance(&self, notch_freq: f64, calibration: bool) -> Result<()> {
        self.processor.check_imp_rate()?;
        log::info!("Starting impedance measurement mode...");
        if !self.configure(&Command::impedance_enable())? {
            return Err(Error::General(
                "Device configuration process failed!".into(),
            ));
        }
        self.processor.imp_started(notch_freq, calibration);
        Ok(())
    }

    /// `disable_imp`.
    pub fn stop_impedance(&self) -> Result<bool> {
        let ok = self.configure(&Command::impedance_disable())?;
        if ok {
            self.processor.imp_stopped();
        } else {
            log::warn!(
                "Couldn't disable impedance measurement mode. Please restart your device manually."
            );
        }
        Ok(ok)
    }

    /// `add_filter`: on the filtered stream.
    pub fn add_filter(&self, kind: FilterType) -> Result<()> {
        self.processor.add_filter(kind)
    }

    pub fn remove_filters(&self) {
        self.processor.remove_filters();
    }

    /// `set_marker`: a software marker (or, with `software` false, an
    /// external one), at `time` on the device clock or now.
    pub fn set_marker(&self, code: &str, time: Option<f64>, software: bool) -> Result<()> {
        self.processor.set_marker(code, time, software)
    }

    /// `send_8_bit_trigger`, over USB.
    pub fn send_8_bit_trigger(value: u32) -> Result<()> {
        crate::usb::send_8_bit_trigger(value)
    }

    /// `acquire`: prints the raw ExG for `duration` (3 h by default).
    pub fn acquire(&self, duration: Option<Duration>) -> Result<()> {
        self.check_connection()?;
        let sub = self.processor.subscribe(Topic::RawExg, |m| {
            if let Message::Exg(p) = m {
                let last: Vec<String> = p
                    .data
                    .iter()
                    .map(|r| r.last().map_or(String::new(), |v| py_float_repr(*v)))
                    .collect();
                println!("EEG: [{}]", last.join(" "));
            }
        });
        std::thread::sleep(duration.unwrap_or(DEFAULT_DURATION));
        self.processor.unsubscribe(sub);
        Ok(())
    }

    fn check_connection(&self) -> Result<()> {
        if self.link.is_none() {
            return Err(Error::BoardNotReady(
                "Explore device is not connected. Please connect the device first.".into(),
            ));
        }
        Ok(())
    }

    // ── Recording ────────────────────────────────────────────────────────────

    /// `record_data`: `<file_name>_ExG`, `_ORN` (and for CSV `_Marker`,
    /// `_Meta`, and with `imp_mode` `_Impedance`) until `duration` or
    /// [`ExplorePro::stop_recording`].
    pub fn record_data(&self, file_name: &str, opts: RecordOptions) -> Result<()> {
        self.check_connection()?;
        if file_name.contains(['<', '>', '{', '}', '[', ']', '~', '`', '*', '%']) {
            return Err(Error::InvalidArguments(
                "Invalid character in file name".into(),
            ));
        }
        let imp_running = self.processor.is_imp_running();
        if opts.imp_mode {
            if !imp_running {
                return Err(Error::InvalidArguments(
                    "Impedance measurement not running!".into(),
                ));
            }
            if opts.file_type == FileType::Edf {
                return Err(Error::InvalidArguments(
                    "edf is not a supported file extension for recording impedance!".into(),
                ));
            }
        }
        let duration = opts.duration.unwrap_or_else(|| {
            log::warn!(
                "Duration has not been set by the user. The duration is 3 hours by default."
            );
            DEFAULT_DURATION
        });
        let info = self
            .device_info()
            .ok_or_else(|| Error::BoardNotReady("no device info".into()))?;
        let settings = self.settings();
        let mask = settings
            .get_adc_mask()
            .unwrap_or_else(|| info.adc_mask.clone());
        let name = &self.device_name;
        let fs = info.sampling_rate;
        let exg = create_exg_recorder(
            &format!("{file_name}_ExG"),
            opts.file_type,
            &mask,
            fs,
            opts.overwrite,
            opts.channel_names.as_deref(),
            false,
            name,
        )?;
        let orn = create_orn_recorder(
            &format!("{file_name}_ORN"),
            opts.file_type,
            opts.overwrite,
            info.orientation_channel_count(),
            false,
            name,
        )?;
        let (marker, imp_csv) = if opts.file_type == FileType::Csv {
            let m = create_marker_recorder(&format!("{file_name}_Marker"), opts.overwrite, false)?;
            let imp_freq = opts.imp_mode.then_some(crate::processor::IMP_SIGNAL_FREQ);
            let mut meta = create_meta_recorder(
                &format!("{file_name}_Meta"),
                fs,
                &mask,
                name,
                opts.overwrite,
                false,
                imp_freq,
                imp_running,
            )?;
            meta.write_meta()?;
            meta.stop()?;
            let imp_csv = if opts.imp_mode {
                let f = std::fs::File::create(format!("{file_name}_Impedance.csv"))
                    .map_err(|e| Error::General(e.to_string()))?;
                let mut w = std::io::BufWriter::new(f);
                let labels: Vec<String> = match &opts.channel_names {
                    Some(n) => n.clone(),
                    None => mask_channels(&mask)
                        .iter()
                        .map(|i| format!("ch{}", i + 1))
                        .collect(),
                };
                use std::io::Write;
                write!(w, "TimeStamp,{}\r\n", labels.join(","))
                    .map_err(|e| Error::General(e.to_string()))?;
                Some(Arc::new(Mutex::new(w)))
            } else {
                None
            };
            (Some(Arc::new(Mutex::new(m))), imp_csv)
        } else {
            log::warn!("Markers' timing might not be precise in EDF files. We recommend recording in CSV format if you are setting markers during the recording.");
            (None, None)
        };
        let exg = Arc::new(Mutex::new(exg));
        let orn = Arc::new(Mutex::new(orn));
        let mut subs = Vec::new();
        let topic = if opts.imp_mode {
            Topic::RawExg
        } else {
            opts.topic
        };
        let e = Arc::clone(&exg);
        subs.push(self.processor.subscribe(topic, move |m| {
            if let Message::Exg(p) = m {
                if let Err(err) = e.lock().expect("exg").write_data(Record::Exg(p)) {
                    log::debug!("Value error on file write: {err}");
                }
            }
        }));
        let o = Arc::clone(&orn);
        subs.push(self.processor.subscribe(Topic::RawOrn, move |m| {
            if let Message::Orientation { timestamp, orn } = m {
                if let Err(err) = o.lock().expect("orn").write_data(Record::Orientation {
                    timestamp: *timestamp,
                    orn,
                }) {
                    log::debug!("orientation write: {err}");
                }
            }
        }));
        let target = marker.clone().unwrap_or_else(|| Arc::clone(&exg));
        subs.push(self.processor.subscribe(Topic::Marker, move |m| {
            if let Message::Marker(mk) = m {
                if let Err(err) = target.lock().expect("marker").set_marker(mk) {
                    log::debug!("marker write: {err}");
                }
            }
        }));
        if let Some(w) = imp_csv.clone() {
            subs.push(self.processor.subscribe(Topic::Imp, move |m| {
                if let Message::Imp { timestamp, values } = m {
                    use std::io::Write;
                    let cells: Vec<String> = std::iter::once(py_float_repr(*timestamp))
                        .chain(values.iter().map(|v| py_float_repr(v / 2.0)))
                        .collect();
                    let mut w = w.lock().expect("imp csv");
                    let _ = write!(w, "{}\r\n", cells.join(","));
                }
            }));
        }
        let done = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
        *self.recording.lock().expect("recording") = Some(Recording {
            subs,
            exg,
            orn,
            marker,
            imp_csv,
            start: local_clock(),
            initial_count: self.processor.packet_count(),
            done: Arc::clone(&done),
        });
        let (rec, processor, stat) = (
            Arc::clone(&self.recording),
            Arc::clone(&self.processor),
            Arc::clone(&self.last_rec_stat),
        );
        timer(duration, Arc::clone(&done), move || {
            let _ = Self::finish_recording(&rec, &processor, &stat);
        });
        log::info!("Recording...");
        if opts.block {
            let (m, cv) = &*done;
            let g = m.lock().expect("timer");
            let _g = cv.wait_while(g, |d| !*d).expect("timer");
        }
        Ok(())
    }

    fn finish_recording(
        rec: &Mutex<Option<Recording>>,
        processor: &StreamProcessor,
        stat: &Mutex<f64>,
    ) -> Result<()> {
        let Some(r) = rec.lock().expect("recording").take() else {
            log::debug!("Tried to stop recording while no recorder is running!");
            return Ok(());
        };
        for s in r.subs {
            processor.unsubscribe(s);
        }
        if let Some(w) = r.imp_csv {
            use std::io::Write;
            let _ = w.lock().expect("imp csv").flush();
        }
        r.exg.lock().expect("exg").stop()?;
        r.orn.lock().expect("orn").stop()?;
        if let Some(m) = r.marker {
            m.lock().expect("marker").stop()?;
        }
        cancel(&r.done);
        let rate = processor.device_info().map_or(0.0, |i| i.sampling_rate);
        let elapsed = local_clock() - r.start;
        if rate > 0.0 && elapsed > 0.0 {
            let s = (processor.packet_count() - r.initial_count) as f64 / (elapsed * rate);
            *stat.lock().expect("stat") = s.clamp(0.0, 1.0);
        }
        log::info!("Recording stopped.");
        Ok(())
    }

    /// `stop_recording`.
    pub fn stop_recording(&self) -> Result<()> {
        Self::finish_recording(&self.recording, &self.processor, &self.last_rec_stat)
    }

    pub fn is_recording(&self) -> bool {
        self.recording.lock().expect("recording").is_some()
    }

    /// `get_last_record_stat`: packets received over packets expected in the
    /// last recording, 0 to 1.
    pub fn last_record_stat(&self) -> f64 {
        *self.last_rec_stat.lock().expect("stat")
    }

    // ── LSL ──────────────────────────────────────────────────────────────────

    /// `push2lsl`: ExG (the topic's), orientation and marker outlets for
    /// `duration` (3 h by default).
    #[cfg(feature = "lsl")]
    pub fn push2lsl(&self, duration: Option<Duration>, block: bool, topic: Topic) -> Result<()> {
        self.check_connection()?;
        let duration = duration.unwrap_or_else(|| {
            log::warn!(
                "Duration has not been set by the user. The duration is 3 hours by default."
            );
            DEFAULT_DURATION
        });
        let info = self
            .device_info()
            .ok_or_else(|| Error::BoardNotReady("no device info".into()))?;
        let settings = self.settings();
        let mask = settings
            .get_adc_mask()
            .unwrap_or_else(|| info.adc_mask.clone());
        let names = settings.get_channel_names();
        let server = Arc::new(crate::lsl_server::LslServer::new(
            &self.device_name,
            &info,
            &mask,
            names.as_deref(),
        ));
        let mut subs = Vec::new();
        let s = Arc::clone(&server);
        subs.push(self.processor.subscribe(topic, move |m| {
            if let Message::Exg(p) = m {
                s.push_exg(p);
            }
        }));
        let s = Arc::clone(&server);
        subs.push(self.processor.subscribe(Topic::RawOrn, move |m| {
            if let Message::Orientation { orn, .. } = m {
                s.push_orn(orn);
            }
        }));
        let s = Arc::clone(&server);
        subs.push(self.processor.subscribe(Topic::Marker, move |m| {
            if let Message::Marker(mk) = m {
                s.push_marker(mk);
            }
        }));
        let done = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
        *self.lsl.lock().expect("lsl") = Some(Lsl {
            subs,
            done: Arc::clone(&done),
        });
        let (lsl, processor) = (Arc::clone(&self.lsl), Arc::clone(&self.processor));
        timer(duration, Arc::clone(&done), move || {
            Self::finish_lsl(&lsl, &processor)
        });
        if block {
            let (m, cv) = &*done;
            let g = m.lock().expect("timer");
            let _g = cv.wait_while(g, |d| !*d).expect("timer");
        }
        Ok(())
    }

    #[cfg(feature = "lsl")]
    fn finish_lsl(lsl: &Mutex<Option<Lsl>>, processor: &StreamProcessor) {
        if let Some(l) = lsl.lock().expect("lsl").take() {
            for s in l.subs {
                processor.unsubscribe(s);
            }
            cancel(&l.done);
            log::info!("Push2lsl has been stopped.");
        } else {
            log::debug!("Tried to stop LSL while no LSL server is running!");
        }
    }

    /// `stop_lsl`.
    #[cfg(feature = "lsl")]
    pub fn stop_lsl(&self) {
        Self::finish_lsl(&self.lsl, &self.processor);
    }

    #[cfg(feature = "lsl")]
    pub fn is_lsl_streaming(&self) -> bool {
        self.lsl.lock().expect("lsl").is_some()
    }

    // ── Connecting ───────────────────────────────────────────────────────────

    fn connect_ble(&mut self, timeout: Duration, sink: Sink) -> Result<(Link, Option<String>)> {
        let name = self.params.serial_number.clone();
        let id = self.params.mac_address.clone();
        let keep_raw = self.debug.is_some();
        self.rt.block_on(async move {
            bluetooth::ready().await.map_err(|e| Error::UnableToOpenPort(format!("{e:#}")))?;
            log::info!("Commencing device discovery: {name}");
            let (found, _) = bluetooth::le_scan(timeout, |s| {
                if !id.is_empty() {
                    s.id.eq_ignore_ascii_case(&id)
                } else if !name.is_empty() {
                    s.name.as_deref() == Some(name.as_str())
                } else {
                    s.name.as_deref().is_some_and(|n| n.starts_with("Explore_"))
                }
            })
            .await
            .map_err(|e| Error::General(format!("{e:#}")))?;
            let found = found.ok_or_else(|| {
                Error::BoardNotReady("Could not discover the device! Please make sure the device is on and in advertising mode.".into())
            })?;
            let (le, mut incoming) = bluetooth::le_connect(&found.id, WRITE_CHAR, NOTIFY_CHAR, timeout)
                .await
                .map_err(|e| Error::UnableToOpenPort(format!("{e:#}")))?;
            let task = tokio::spawn(async move {
                let mut reader = Reader::new();
                reader.keep_raw = keep_raw;
                while let Some(chunk) = incoming.next().await {
                    sink.bytes(&mut reader, &chunk);
                }
                log::info!("Explore pro disconnected, stopping streaming");
            });
            Ok((Link::Ble { le: Box::new(le), task }, found.name))
        })
    }

    fn connect_usb(&mut self, sink: Sink) -> Result<Link> {
        if self.params.serial_number.is_empty() {
            return Err(Error::InvalidArguments(
                "serial_number (the device name, Explore_XXXX) is needed over USB".into(),
            ));
        }
        let mut reader = Reader::new();
        reader.keep_raw = self.debug.is_some();
        let usb = Usb::connect(&self.params.serial_number, move |chunk| {
            sink.bytes(&mut reader, chunk)
        })?;
        Ok(Link::Usb(usb))
    }

    fn connect_mock(&mut self, sink: Sink) -> Link {
        let server = Arc::new(Mutex::new(MockBtServer::new()));
        server.lock().expect("mock").connect();
        let stop = Arc::new(AtomicBool::new(false));
        let (s, st) = (Arc::clone(&server), Arc::clone(&stop));
        let keep_raw = self.debug.is_some();
        let thread = std::thread::spawn(move || {
            let mut reader = Reader::new();
            reader.keep_raw = keep_raw;
            let mut n = 0u32;
            while !st.load(Ordering::SeqCst) {
                // Packet by packet, as explorepy's parser reads (a command's
                // answer replaces what the mock has queued, so a read must
                // not stop inside a packet).
                let packet = {
                    let mut m = s.lock().expect("mock");
                    let mut p = m.read(8);
                    if p.len() == 8 {
                        let len = usize::from(u16::from_le_bytes([p[2], p[3]]));
                        p.extend(m.read(len.saturating_sub(4)));
                    }
                    p
                };
                sink.bytes(&mut reader, &packet);
                n += 1;
                // About 270 packets a second.
                if n.is_multiple_of(27) {
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        });
        Link::Mock {
            server,
            stop,
            thread: Some(thread),
        }
    }

    fn connect_csv(&mut self, path: &Path, sink: Sink) -> Result<Link> {
        let name = if self.params.serial_number.is_empty() {
            "Explore_AAAA".to_string()
        } else {
            self.params.serial_number.clone()
        };
        let client = Arc::new(Mutex::new(CsvClient::open(path, &name)?));
        let stop = Arc::new(AtomicBool::new(false));
        let (c, st) = (Arc::clone(&client), Arc::clone(&stop));
        let thread = std::thread::spawn(move || {
            while !st.load(Ordering::SeqCst) {
                let frame = c.lock().expect("csv").read();
                match frame {
                    Some(f) => sink.frame(f),
                    None => break,
                }
            }
        });
        Ok(Link::Csv {
            client,
            stop,
            thread: Some(thread),
        })
    }
}

impl Board for ExplorePro {
    fn board_id(&self) -> i32 {
        self.board.board_id()
    }

    fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    fn is_prepared(&self) -> bool {
        self.link.is_some()
    }

    fn get_board_sampling_rate(&self, preset: Preset) -> Result<u32> {
        if preset == Preset::Default {
            if let Some(i) = self.device_info() {
                return Ok(i.sampling_rate as u32);
            }
        }
        self.descr(preset)
            .map(|d| d.sampling_rate)
            .ok_or_else(|| Error::InvalidArguments(format!("no preset {preset:?} for this board")))
    }

    /// `connect`.
    fn prepare_session(&mut self) -> Result<()> {
        if self.is_prepared() {
            return Err(Error::PortAlreadyOpen);
        }
        let mac = self.params.mac_address.clone();
        let mut name = self.params.serial_number.clone();
        if name.is_empty() && mac.len() >= 5 {
            name = format!(
                "Explore_{}{}",
                &mac[mac.len() - 5..mac.len() - 3],
                &mac[mac.len() - 2..]
            );
        }
        let usb = self.transport == Transport::Usb;
        let processor = Arc::new(StreamProcessor::new(
            if name.is_empty() { "Explore" } else { &name },
            true,
            usb,
        ));
        if let Some(f) = &self.settings_file {
            processor.set_settings_file(f);
        }
        self.processor = Arc::clone(&processor);
        let events = Arc::clone(&self.events);
        processor.subscribe(Topic::Marker, move |m| {
            if let Message::Marker(mk) = m {
                events.lock().expect("events").push_back(Event {
                    kind: mk.kind,
                    label: mk.label(),
                    device_time: mk.timestamp,
                    host_time: timestamp(),
                    mac: mk.mac,
                });
            }
        });
        let imp = Arc::clone(&self.impedances);
        processor.subscribe(Topic::Imp, move |m| {
            if let Message::Imp { values, .. } = m {
                *imp.lock().expect("imp") = Some(values.clone());
            }
        });
        if let Some(d) = &self.debug {
            let d = Arc::clone(d);
            processor.subscribe(Topic::PacketBin, move |m| {
                if let Message::PacketBin(raw) = m {
                    d.lock().expect("debug").process_bin(raw);
                }
            });
        }
        let sink = Sink {
            processor: Arc::clone(&processor),
            target: Arc::clone(&self.target),
            streaming: Arc::clone(&self.streaming),
        };
        log::info!("Connecting to {name} ...");
        let link = match self.transport.clone() {
            Transport::Ble => {
                let (link, found_name) = self.connect_ble(self.timeout(), sink)?;
                if name.is_empty() {
                    name = found_name.unwrap_or_else(|| "Explore".into());
                    processor.set_device_name(&name);
                }
                link
            }
            Transport::Usb => self.connect_usb(sink)?,
            Transport::Mock => self.connect_mock(sink),
            Transport::Csv(path) => self.connect_csv(&path, sink)?,
        };
        self.link = Some(link);
        self.device_name = name;
        let Some(info) = processor.wait_for(INFO_TIMEOUT, |v| v.device_info.clone()) else {
            let _ = self.release_session();
            return Err(Error::BoardNotReady(
                "Could not get info packet from the device".into(),
            ));
        };
        if let Some(n) = info.channel_count() {
            if self.auto_board {
                if let Some(b) = ExploreProBoard::for_channels(n) {
                    self.board = b;
                    self.buffers = Buffers::new(b.presets());
                    *self.target.lock().expect("target") = (b, self.buffers.clone());
                }
            } else if n != self.board.channels() {
                let _ = self.release_session();
                return Err(Error::BoardNotReady(format!(
                    "the device has {n} channels, not {}",
                    self.board.channels()
                )));
            }
        }
        if info.time_cmd {
            let _ = self.set_binary_time();
        }
        if info.is_imp_mode {
            let _ = self.stop_impedance();
        }
        log::info!(
            "Device Name: {}, Firmware Version: {}",
            self.device_name,
            info.firmware_version
        );
        Ok(())
    }

    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if !self.is_prepared() {
            return Err(Error::BoardNotCreated);
        }
        if self.streaming.load(Ordering::SeqCst) {
            return Err(Error::StreamAlreadyRunning);
        }
        self.buffers.prepare(buffer_size, streamer_params)?;
        self.streaming.store(true, Ordering::SeqCst);
        Ok(())
    }

    fn stop_stream(&mut self) -> Result<()> {
        if !self.streaming.swap(false, Ordering::SeqCst) {
            return Err(Error::StreamThreadNotRunning);
        }
        Ok(())
    }

    /// `disconnect`: stops LSL and recording, leaves impedance mode, closes
    /// the link.
    fn release_session(&mut self) -> Result<()> {
        self.streaming.store(false, Ordering::SeqCst);
        #[cfg(feature = "lsl")]
        self.stop_lsl();
        if self.is_recording() {
            let _ = self.stop_recording();
        }
        if self.link.is_some() && self.processor.is_imp_running() {
            let _ = self.stop_impedance();
        }
        match self.link.take() {
            Some(Link::Ble { le, task }) => {
                self.rt.block_on(le.close());
                task.abort();
            }
            Some(Link::Usb(mut u)) => u.disconnect(),
            Some(Link::Mock {
                server,
                stop,
                thread,
            }) => {
                stop.store(true, Ordering::SeqCst);
                if let Some(t) = thread {
                    let _ = t.join();
                }
                server.lock().expect("mock").close();
            }
            Some(Link::Csv { stop, thread, .. }) => {
                stop.store(true, Ordering::SeqCst);
                if let Some(t) = thread {
                    let _ = t.join();
                }
            }
            None => {}
        }
        self.buffers.free();
        Ok(())
    }

    /// `sampling_rate:<Hz>`, `test_signal:<mask>`, `format_memory`,
    /// `soft_reset`, `impedance:on[:<50|60>]`, `impedance:calibrate`,
    /// `impedance:off`, `binary_time`, `host_timestamp`, `marker:<label>`,
    /// `channel_mask:<bits>`, `filter:<lowpass|highpass|notch>:<Hz>`,
    /// `filter:bandpass:<lo>:<hi>`, `filter:clear`, `trigger:<0-255>` (USB).
    /// Answers `OK`, or `FAILED` when the device does not confirm.
    fn config_board(&mut self, config: &str) -> Result<String> {
        let answer = |ok: bool| Ok(if ok { "OK" } else { "FAILED" }.to_string());
        let mut parts = config.split(':').map(str::trim);
        let key = parts.next().unwrap_or("");
        let args: Vec<&str> = parts.collect();
        let num = |v: Option<&&str>| -> Result<f64> {
            v.and_then(|s| s.parse::<f64>().ok())
                .ok_or_else(|| Error::InvalidArguments(format!("bad value in {config}")))
        };
        match key {
            "sampling_rate" => {
                let r = num(args.first())? as u32;
                answer(self.set_sampling_rate(r)?)
            }
            "test_signal" => {
                answer(self.activate_test_signal(args.first().copied().unwrap_or(""))?)
            }
            "format_memory" => answer(self.format_memory()?),
            "soft_reset" => answer(self.reset_soft()?),
            "impedance" => match args.first().copied().unwrap_or("") {
                "on" => {
                    let freq = args
                        .get(1)
                        .map(|_| num(args.get(1)))
                        .transpose()?
                        .unwrap_or(50.0);
                    self.start_impedance(freq, false).and(answer(true))
                }
                "calibrate" => self.start_impedance(50.0, true).and(answer(true)),
                "off" => answer(self.stop_impedance()?),
                v => Err(Error::InvalidArguments(format!("impedance:{v}"))),
            },
            "binary_time" => answer(self.set_binary_time()?),
            "host_timestamp" => self.send_host_timestamp().and(answer(true)),
            "marker" => self
                .set_marker(args.first().copied().unwrap_or(""), None, true)
                .and(answer(true)),
            "channel_mask" => self
                .set_channels(args.first().copied().unwrap_or(""))
                .and(answer(true)),
            "filter" => {
                let kind = match args.first().copied().unwrap_or("") {
                    "lowpass" => FilterType::Lowpass(num(args.get(1))?),
                    "highpass" => FilterType::Highpass(num(args.get(1))?),
                    "notch" => FilterType::Notch(num(args.get(1))?),
                    "bandpass" => FilterType::Bandpass(num(args.get(1))?, num(args.get(2))?),
                    "clear" => {
                        self.remove_filters();
                        return answer(true);
                    }
                    v => return Err(Error::InvalidArguments(format!("filter:{v}"))),
                };
                self.add_filter(kind).and(answer(true))
            }
            "trigger" => {
                crate::usb::send_8_bit_trigger(num(args.first())? as u32).and(answer(true))
            }
            other => Err(Error::InvalidArguments(format!("unknown config {other}"))),
        }
    }
}

impl Drop for ExplorePro {
    fn drop(&mut self) {
        let _ = self.release_session();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("mentalab-pro-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn layouts() {
        for b in [
            ExploreProBoard::Ch8,
            ExploreProBoard::Ch16,
            ExploreProBoard::Ch32,
            ExploreProBoard::Ch64,
        ] {
            let d = &b.presets()[0].1;
            assert_eq!(d.eeg_channels.len(), b.channels());
            assert_eq!(d.num_rows, b.channels() + 4);
        }
    }

    #[test]
    fn csv_replay_records_and_answers_commands() {
        let dir = tmp("csv");
        let input = dir.join("in_ExG.csv");
        let mut text = String::from("TimeStamp,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8\n");
        for k in 0..50 {
            text += &format!("{},{}\n", 10.0 + f64::from(k) * 0.004, ["1.5"; 8].join(","));
        }
        std::fs::write(&input, text).unwrap();
        let mut pro = ExplorePro::new(
            ExploreProBoard::Ch8,
            Transport::Csv(input),
            InputParams {
                serial_number: "Explore_AAAQ".into(),
                ..Default::default()
            },
        );
        pro.set_settings_file(dir.join("settings.toml"));
        pro.prepare_session().unwrap();
        assert_eq!(pro.settings().get_channel_count(), Some(8));
        pro.start_stream(1000, "").unwrap();
        let base = dir.join("rec").display().to_string();
        pro.record_data(
            &base,
            RecordOptions {
                overwrite: true,
                ..Default::default()
            },
        )
        .unwrap();
        std::thread::sleep(Duration::from_millis(150));
        pro.set_marker("go", None, true).unwrap();
        assert!(pro.set_sampling_rate(500).unwrap());
        std::thread::sleep(Duration::from_millis(100));
        pro.stop_recording().unwrap();
        assert!(pro.get_board_data_count(Preset::Default).unwrap() > 5);
        let exg = std::fs::read_to_string(format!("{base}_ExG.csv")).unwrap();
        assert!(exg.starts_with("TimeStamp,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8\r\n"));
        assert!(exg.lines().count() > 5);
        let marker = std::fs::read_to_string(format!("{base}_Marker.csv")).unwrap();
        assert!(marker.contains(",sw_go\r\n"), "{marker}");
        assert_eq!(pro.take_events()[0].label, "sw_go");
        assert_eq!(pro.settings().get_sampling_rate(), Some(500));
        pro.release_session().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mock_device_connects_and_streams() {
        let dir = tmp("mock");
        let mut pro = ExplorePro::new(
            ExploreProBoard::Ch8,
            Transport::Mock,
            InputParams {
                serial_number: "Explore_MOCK".into(),
                ..Default::default()
            },
        );
        pro.set_settings_file(dir.join("settings.toml"));
        pro.prepare_session().unwrap();
        assert_eq!(
            pro.device_info().unwrap().board_id.as_deref(),
            Some("PCB_303_801_XXX")
        );
        pro.start_stream(10_000, "").unwrap();
        std::thread::sleep(Duration::from_millis(400));
        assert!(pro.get_board_data_count(Preset::Default).unwrap() > 0);
        assert!(pro.set_sampling_rate(500).unwrap());
        pro.release_session().unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }
}
