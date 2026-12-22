//! explorepy 4.6's `StreamProcessor`: takes decoded packets and publishes
//! them to subscribers by topic, the way explorepy does —
//!
//! - EXG goes out raw (`RawExg`: recording and LSL use it unfiltered), then
//!   through the impedance notch (while measuring) and the user's filters
//!   (`FilteredExg`);
//! - impedance mode: 16-packet impedances (`Imp`), the 62.5 Hz notch on the
//!   filtered stream, and calibration mode (no measurement, no notch);
//! - filters: low / high / band pass and notches, reset when impedance mode
//!   ends and rebuilt when the sampling rate changes;
//! - device info: kept, written to the device's settings while streaming
//!   live, published;
//! - Bluetooth stability tracking from the EXG packets' device time, ignored
//!   for two seconds after each command;
//! - the device-clock estimate software markers are stamped with.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use crate::explorepy::{
    DeviceInfo, Environment, Exg, Frame, ImpedanceMeter, MarkerKind, Orientation, Packet,
};
use crate::filters::{ExgFilter, FilterType};
use crate::settings::SettingsManager;

/// explorepy's topics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Topic {
    RawExg,
    FilteredExg,
    DeviceInfo,
    Marker,
    RawOrn,
    CmdAck,
    Env,
    CmdStatus,
    Imp,
    PacketBin,
}

/// The frequency of the signal the device injects in impedance mode.
pub const IMP_SIGNAL_FREQ: f64 = 62.5;
/// Impedance measurement only works at this rate.
pub const IMP_SAMPLING_RATE: f64 = 250.0;

/// An EXG packet: one row per channel, µV.
#[derive(Debug, Clone, PartialEq)]
pub struct ExgPacket {
    /// Device time of the first sample, s.
    pub timestamp: f64,
    pub data: Vec<Vec<f64>>,
}

/// A marker: from the device (push button, triggers) or the host (software,
/// external).
#[derive(Debug, Clone, PartialEq)]
pub struct MarkerPacket {
    pub timestamp: f64,
    pub kind: MarkerKind,
    /// The code without its prefix.
    pub code: String,
    /// The trigger's sender, for triggers.
    pub mac: Option<u16>,
}

impl MarkerPacket {
    /// explorepy's label: prefix and code (`pb_3`, `sw_go`).
    pub fn label(&self) -> String {
        format!("{}{}", self.kind.prefix(), self.code)
    }
}

/// What a subscriber receives.
#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    /// `RawExg` and `FilteredExg`.
    Exg(ExgPacket),
    Orientation {
        timestamp: f64,
        orn: Orientation,
    },
    Environment {
        timestamp: f64,
        env: Environment,
    },
    Marker(MarkerPacket),
    DeviceInfo {
        timestamp: f64,
        info: DeviceInfo,
    },
    CmdAck {
        opcode: u8,
    },
    CmdStatus {
        opcode: u8,
        status: u8,
    },
    /// Impedances, one per channel, with the first packet's time.
    Imp {
        timestamp: f64,
        values: Vec<f64>,
    },
    /// A packet's bytes (debug).
    PacketBin(Vec<u8>),
}

type Callback = Arc<dyn Fn(&Message) + Send + Sync>;

/// A subscription, for [`StreamProcessor::unsubscribe`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Subscription(Topic, u64);

#[derive(Debug, Default, Clone)]
struct Calibration {
    slope: Vec<f64>,
    offset: Vec<f64>,
    calibration: bool,
}

struct State {
    device_name: String,
    device_info: Option<DeviceInfo>,
    old_device_info: Option<DeviceInfo>,
    calib: Option<Calibration>,
    filters: Vec<ExgFilter>,
    imp_calculator: Option<ImpedanceMeter>,
    imp_mode: bool,
    notch: Option<ExgFilter>,
    last_packet_timestamp: f64,
    last_packet_rcv_time: f64,
    /// Live (`true`) or reading a file.
    bt_streaming: bool,
    usb: bool,
    instability: bool,
    last_bt_unstable_time: f64,
    last_exg_packet_time: f64,
    last_bt_drop_duration: Option<f64>,
    bt_drop_start_time: Option<f64>,
    cmd_window_until: Option<Instant>,
    packet_count: u64,
    ack: Option<u8>,
    status: Option<(u8, u8)>,
    disconnected: bool,
    settings_file: Option<std::path::PathBuf>,
}

/// Seconds on a monotonic clock (pylsl's `local_clock`).
pub fn local_clock() -> f64 {
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}

fn round(v: f64, decimals: i32) -> f64 {
    let m = 10f64.powi(decimals);
    (v * m).round_ties_even() / m
}

/// explorepy's stream processor. Shared (`Arc`) between the reader and the
/// caller.
pub struct StreamProcessor {
    state: Mutex<State>,
    cv: Condvar,
    subscribers: Mutex<BTreeMap<Topic, Vec<(u64, Callback)>>>,
    next_id: AtomicU64,
}

impl StreamProcessor {
    /// `device_name` keys the settings file; `live` is false when reading a
    /// recording; `usb` when the device is on USB.
    pub fn new(device_name: &str, live: bool, usb: bool) -> Self {
        Self {
            state: Mutex::new(State {
                device_name: device_name.to_string(),
                device_info: None,
                old_device_info: None,
                calib: None,
                filters: Vec::new(),
                imp_calculator: None,
                imp_mode: false,
                notch: None,
                last_packet_timestamp: 0.0,
                last_packet_rcv_time: 0.0,
                bt_streaming: live,
                usb,
                instability: false,
                last_bt_unstable_time: 0.0,
                last_exg_packet_time: 0.0,
                last_bt_drop_duration: None,
                bt_drop_start_time: None,
                cmd_window_until: None,
                packet_count: 0,
                ack: None,
                status: None,
                disconnected: false,
                settings_file: None,
            }),
            cv: Condvar::new(),
            subscribers: Mutex::new(BTreeMap::new()),
            next_id: AtomicU64::new(1),
        }
    }

    /// Keeps the device's settings in `file` instead of the default one
    /// ([`crate::settings::default_file`]).
    pub fn set_settings_file(&self, file: impl Into<std::path::PathBuf>) {
        self.state.lock().expect("state").settings_file = Some(file.into());
    }

    pub fn set_device_name(&self, name: &str) {
        self.state.lock().expect("state").device_name = name.to_string();
    }

    pub fn device_name(&self) -> String {
        self.state.lock().expect("state").device_name.clone()
    }

    /// The device's settings manager.
    pub fn settings(&self) -> SettingsManager {
        let s = self.state.lock().expect("state");
        match &s.settings_file {
            Some(f) => SettingsManager::in_file(f, &s.device_name),
            None => SettingsManager::new(&s.device_name),
        }
    }

    pub fn subscribe(
        &self,
        topic: Topic,
        f: impl Fn(&Message) + Send + Sync + 'static,
    ) -> Subscription {
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        self.subscribers
            .lock()
            .expect("subscribers")
            .entry(topic)
            .or_default()
            .push((id, Arc::new(f)));
        Subscription(topic, id)
    }

    pub fn unsubscribe(&self, sub: Subscription) {
        if let Some(v) = self
            .subscribers
            .lock()
            .expect("subscribers")
            .get_mut(&sub.0)
        {
            v.retain(|(id, _)| *id != sub.1);
        }
    }

    pub fn dispatch(&self, topic: Topic, msg: &Message) {
        let callbacks: Vec<Callback> = self
            .subscribers
            .lock()
            .expect("subscribers")
            .get(&topic)
            .map(|v| v.iter().map(|(_, f)| Arc::clone(f)).collect())
            .unwrap_or_default();
        for f in callbacks {
            f(msg);
        }
    }

    /// A packet's bytes, for the debug topic.
    pub fn process_bin(&self, raw: Vec<u8>) {
        self.dispatch(Topic::PacketBin, &Message::PacketBin(raw));
    }

    /// `process`: one decoded packet.
    pub fn process(&self, frame: Frame) {
        let received_time = local_clock();
        let ts = frame.timestamp;
        match frame.packet {
            Packet::Orientation(orn) => {
                self.dispatch(Topic::RawOrn, &Message::Orientation { timestamp: ts, orn })
            }
            Packet::Exg(exg) => self.process_exg(ts, exg, received_time),
            Packet::DeviceInfo(info) => {
                let (live, settings) = {
                    let mut s = self.state.lock().expect("state");
                    s.old_device_info = s.device_info.clone();
                    (
                        s.bt_streaming,
                        s.settings_file
                            .clone()
                            .map(|f| SettingsManager::in_file(f, &s.device_name)),
                    )
                };
                if live {
                    let m = settings.unwrap_or_else(|| SettingsManager::new(&self.device_name()));
                    if let Err(e) = m.update_device_settings(&info) {
                        log::warn!("settings: {e}");
                    }
                }
                self.state.lock().expect("state").device_info = Some(info.clone());
                self.cv.notify_all();
                self.dispatch(
                    Topic::DeviceInfo,
                    &Message::DeviceInfo {
                        timestamp: ts,
                        info,
                    },
                );
            }
            Packet::CommandReceived { opcode } => {
                self.state.lock().expect("state").ack = Some(opcode);
                self.cv.notify_all();
                self.dispatch(Topic::CmdAck, &Message::CmdAck { opcode });
            }
            Packet::CommandStatus { opcode, status } => {
                self.state.lock().expect("state").status = Some((opcode, status));
                self.cv.notify_all();
                self.dispatch(Topic::CmdStatus, &Message::CmdStatus { opcode, status });
            }
            Packet::Environment(env) => {
                self.dispatch(Topic::Env, &Message::Environment { timestamp: ts, env })
            }
            Packet::Marker { kind, code, mac } => self.dispatch(
                Topic::Marker,
                &Message::Marker(MarkerPacket {
                    timestamp: ts,
                    kind,
                    code: code.to_string(),
                    mac,
                }),
            ),
            Packet::Calibration { slope, offset } => {
                let mut s = self.state.lock().expect("state");
                let calibration = s.calib.as_ref().is_some_and(|c| c.calibration);
                s.calib = Some(Calibration {
                    slope,
                    offset,
                    calibration,
                });
            }
            Packet::Disconnect => {
                self.state.lock().expect("state").disconnected = true;
                self.cv.notify_all();
            }
            Packet::TimeStamp(_) | Packet::VersionInfo(_) => {}
        }
    }

    fn process_exg(&self, ts: f64, exg: Exg, received_time: f64) {
        let mut packet = ExgPacket {
            timestamp: ts,
            data: exg.data.clone(),
        };
        let (imp, raw_first) = {
            let mut s = self.state.lock().expect("state");
            s.last_exg_packet_time = local_clock();
            self.update_last_time_point(&mut s, ts, received_time);
            s.packet_count += 1;
            let calibration = s.calib.as_ref().is_some_and(|c| c.calibration);
            if s.imp_mode && s.imp_calculator.is_some() && s.notch.is_some() {
                let z = s.imp_calculator.as_mut().expect("meter").push(ts, &exg);
                (z, Some(calibration))
            } else {
                (None, None)
            }
        };
        if let Some((timestamp, values)) = imp {
            self.dispatch(Topic::Imp, &Message::Imp { timestamp, values });
        }
        self.dispatch(Topic::RawExg, &Message::Exg(packet.clone()));
        {
            let mut s = self.state.lock().expect("state");
            if raw_first == Some(false) {
                if let Some(n) = s.notch.as_mut() {
                    packet.data = n.apply(&packet.data);
                }
            }
            for f in s.filters.iter_mut() {
                if f.channels() < packet.data.len() {
                    log::info!("Got error on filter call: channel count");
                    continue;
                }
                packet.data = f.apply(&packet.data);
            }
        }
        self.dispatch(Topic::FilteredExg, &Message::Exg(packet));
    }

    fn update_last_time_point(&self, s: &mut State, ts: f64, received_time: f64) {
        if s.device_info.is_none() {
            return;
        }
        if s.bt_streaming || !s.usb {
            self.update_bt_stability_status(s, ts);
        }
        if ts > s.last_packet_timestamp {
            s.last_packet_timestamp = ts;
            s.last_packet_rcv_time = received_time;
        }
    }

    fn update_bt_stability_status(&self, s: &mut State, current: f64) {
        if s.cmd_window_until.is_some_and(|t| Instant::now() < t) {
            return;
        }
        let info = s.device_info.as_ref().expect("checked");
        let unstable = if info.board_id.is_some() {
            if s.last_packet_timestamp == 0.0 {
                return;
            }
            current - s.last_packet_timestamp >= round(2.0 * (1.0 / info.sampling_rate), 3)
        } else {
            current < s.last_packet_timestamp
        };
        let now = local_clock();
        if unstable {
            if !s.instability {
                s.bt_drop_start_time = Some(now);
                s.last_bt_drop_duration = None;
            }
            s.instability = true;
            s.last_bt_unstable_time = now;
        } else if s.instability {
            if let Some(start) = s.bt_drop_start_time {
                s.last_bt_drop_duration = Some(round(now - start, 3));
            }
            if now - s.last_bt_unstable_time > 0.3 {
                s.instability = false;
            }
        }
    }

    /// `is_connection_unstable` (always false on USB).
    pub fn is_connection_unstable(&self) -> bool {
        let mut s = self.state.lock().expect("state");
        if s.usb {
            return false;
        }
        let now = local_clock();
        // reset_bt_duration's 10 s timer, folded in.
        if let Some(start) = s.bt_drop_start_time {
            if !s.instability && round(now - start, 2) > 10.0 {
                s.bt_drop_start_time = None;
                s.last_bt_drop_duration = None;
            } else if now - s.last_exg_packet_time > 1.5 {
                s.last_bt_drop_duration = Some(round(now - start, 3));
            }
        }
        s.instability
    }

    /// How long the last link drop lasted, s.
    pub fn last_bt_drop_duration(&self) -> Option<f64> {
        self.state.lock().expect("state").last_bt_drop_duration
    }

    /// Stops stability tracking for two seconds (around a command).
    pub fn start_cmd_window(&self) {
        self.state.lock().expect("state").cmd_window_until =
            Some(Instant::now() + Duration::from_secs(2));
    }

    /// The device-clock estimate for a software marker.
    pub fn sw_marker_time(&self) -> f64 {
        let s = self.state.lock().expect("state");
        s.last_packet_timestamp + local_clock() - s.last_packet_rcv_time
    }

    /// `set_marker`: a software (or external) marker, published like the
    /// device's.
    pub fn set_marker(&self, code: &str, time: Option<f64>, software: bool) -> crate::Result<()> {
        let n = code.chars().count();
        if !(1..=20).contains(&n) {
            return Err(crate::Error::InvalidArguments(
                "Marker label length must be between 1 and 20 characters".into(),
            ));
        }
        let timestamp = time.unwrap_or_else(|| self.sw_marker_time());
        let code =
            String::from_utf8_lossy(&code.as_bytes()[..code.len().min(15)]).replace('\u{FFFD}', "");
        let kind = if software {
            MarkerKind::Software
        } else {
            MarkerKind::External
        };
        self.dispatch(
            Topic::Marker,
            &Message::Marker(MarkerPacket {
                timestamp,
                kind,
                code,
                mac: None,
            }),
        );
        Ok(())
    }

    pub fn device_info(&self) -> Option<DeviceInfo> {
        self.state.lock().expect("state").device_info.clone()
    }

    /// The device info before the latest one.
    pub fn old_device_info(&self) -> Option<DeviceInfo> {
        self.state.lock().expect("state").old_device_info.clone()
    }

    pub fn packet_count(&self) -> u64 {
        self.state.lock().expect("state").packet_count
    }

    pub fn disconnected(&self) -> bool {
        self.state.lock().expect("state").disconnected
    }

    pub fn has_calibration(&self) -> bool {
        self.state.lock().expect("state").calib.is_some()
    }

    /// Waits until `f` returns something, up to `timeout`.
    pub fn wait_for<T>(
        &self,
        timeout: Duration,
        mut f: impl FnMut(&ProcessorView) -> Option<T>,
    ) -> Option<T> {
        let deadline = Instant::now() + timeout;
        let mut s = self.state.lock().expect("state");
        loop {
            let view = ProcessorView {
                device_info: s.device_info.clone(),
                ack: s.ack,
                status: s.status,
                disconnected: s.disconnected,
            };
            if let Some(v) = f(&view) {
                return Some(v);
            }
            let left = deadline.checked_duration_since(Instant::now())?;
            s = self.cv.wait_timeout(s, left).expect("state").0;
        }
    }

    /// Forgets the last command receipt and status.
    pub fn clear_command_state(&self) {
        let mut s = self.state.lock().expect("state");
        s.ack = None;
        s.status = None;
    }

    // ── Filters ──────────────────────────────────────────────────────────────

    fn channel_count(&self) -> usize {
        let from_settings = self.settings().get_channel_count();
        from_settings
            .or_else(|| self.device_info().and_then(|i| i.channel_count()))
            .unwrap_or(8)
    }

    /// `add_filter`: for the device's channel count and current rate.
    pub fn add_filter(&self, kind: FilterType) -> crate::Result<()> {
        let rate = self
            .device_info()
            .map(|i| i.sampling_rate)
            .ok_or_else(|| crate::Error::BoardNotReady("No device info is available.".into()))?;
        log::info!("Adding a {kind:?} filter.");
        let f = ExgFilter::new(kind, rate, self.channel_count());
        self.state.lock().expect("state").filters.push(f);
        Ok(())
    }

    pub fn remove_filters(&self) {
        log::info!("Removing all filters.");
        self.state.lock().expect("state").filters.clear();
    }

    pub fn filters(&self) -> Vec<FilterType> {
        self.state
            .lock()
            .expect("state")
            .filters
            .iter()
            .map(|f| f.kind)
            .collect()
    }

    pub fn reset_filters(&self) {
        for f in self.state.lock().expect("state").filters.iter_mut() {
            f.reset();
        }
    }

    /// `rebuild_filters`: the same filters for `rate`, reset.
    pub fn rebuild_filters(&self, rate: f64) {
        let mut s = self.state.lock().expect("state");
        if s.filters.is_empty() {
            return;
        }
        log::info!(
            "Rebuilding {} filter(s) for a sampling rate of {rate} Hz.",
            s.filters.len()
        );
        s.filters = s.filters.iter().map(|f| f.rebuilt(rate)).collect();
    }

    /// The first notch filter's frequency (`get_power_line_freq`).
    pub fn power_line_freq(&self) -> Option<f64> {
        self.state
            .lock()
            .expect("state")
            .filters
            .iter()
            .find_map(|f| match f.kind {
                FilterType::Notch(freq) => Some(freq),
                _ => None,
            })
    }

    // ── Impedance ────────────────────────────────────────────────────────────

    /// Checks `imp_initialize`'s preconditions: the device must run at
    /// 250 Hz.
    pub fn check_imp_rate(&self) -> crate::Result<()> {
        let rate = self.device_info().map(|i| i.sampling_rate).unwrap_or(0.0);
        if rate != IMP_SAMPLING_RATE {
            return Err(crate::Error::InvalidArguments(format!(
                "Impedance measurement requires a sampling rate of {IMP_SAMPLING_RATE} Hz, current sampling rate is {rate} Hz. Please change it first."
            )));
        }
        Ok(())
    }

    /// The device confirmed impedance mode: start measuring (or only
    /// calibrating).
    pub fn imp_started(&self, notch_freq: f64, calibration: bool) {
        let channels = self.channel_count();
        let line = self.power_line_freq().unwrap_or(notch_freq);
        let mut s = self.state.lock().expect("state");
        let calib = s.calib.get_or_insert_with(Calibration::default);
        calib.calibration = calibration;
        let (slope, offset) = (calib.slope.clone(), calib.offset.clone());
        s.imp_calculator = Some(ImpedanceMeter::new(channels, line, slope, offset));
        s.imp_mode = true;
        if !calibration {
            s.notch = Some(ExgFilter::new(
                FilterType::NotchImp(IMP_SIGNAL_FREQ),
                IMP_SAMPLING_RATE,
                channels,
            ));
        }
    }

    /// The device left impedance mode (`disable_imp`'s success path).
    pub fn imp_stopped(&self) {
        let mut s = self.state.lock().expect("state");
        s.imp_mode = false;
        s.imp_calculator = None;
        s.notch = None;
        for f in s.filters.iter_mut() {
            f.reset();
        }
        log::info!("Impedance measurement mode has been disabled.");
    }

    pub fn is_imp_running(&self) -> bool {
        let s = self.state.lock().expect("state");
        s.imp_mode && s.imp_calculator.is_some()
    }
}

/// What [`StreamProcessor::wait_for`] looks at.
#[derive(Debug, Clone)]
pub struct ProcessorView {
    pub device_info: Option<DeviceInfo>,
    pub ack: Option<u8>,
    pub status: Option<(u8, u8)>,
    pub disconnected: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::explorepy::{pid, Reader, FLETCHER};

    fn frame(pid: u8, ts: u32, data: &[u8]) -> Frame {
        let mut v = vec![pid, 0];
        v.extend(((data.len() + 8) as u16).to_le_bytes());
        v.extend(ts.to_le_bytes());
        v.extend(data);
        v.extend(FLETCHER);
        Reader::new().push(&v).remove(0)
    }

    fn info_frame() -> Frame {
        let mut info = vec![0u8; 22];
        info[..15].copy_from_slice(b"PCB_303_801E_XX");
        info[16..18].copy_from_slice(&701u16.to_le_bytes());
        info[18] = 6;
        info[19] = 0xFF;
        info[20] = 1;
        info[21] = 0x22;
        frame(pid::INFO_BLE, 0, &info)
    }

    #[test]
    fn raw_then_filtered_and_markers() {
        let dir = std::env::temp_dir().join(format!("mentalab-proc-{}.toml", std::process::id()));
        let p = StreamProcessor::new("Explore_TEST", true, false);
        p.set_settings_file(&dir);
        p.process(info_frame());
        assert_eq!(p.settings().get_channel_count(), Some(8));
        let raw = Arc::new(Mutex::new(Vec::new()));
        let filt = Arc::new(Mutex::new(Vec::new()));
        let (r, f) = (Arc::clone(&raw), Arc::clone(&filt));
        p.subscribe(Topic::RawExg, move |m| r.lock().unwrap().push(m.clone()));
        p.subscribe(Topic::FilteredExg, move |m| {
            f.lock().unwrap().push(m.clone())
        });
        p.add_filter(FilterType::Highpass(1.0)).unwrap();
        let mut d = Vec::new();
        for ch in 0..8i32 {
            d.extend(&(ch * 1000 + 50_000).to_be_bytes()[1..]);
        }
        p.process(frame(pid::EEG98_BLE, 100_000, &d));
        let (Message::Exg(a), Message::Exg(b)) =
            (&raw.lock().unwrap()[0], &filt.lock().unwrap()[0])
        else {
            panic!()
        };
        assert_eq!(a.timestamp, 1.0);
        assert_ne!(a.data, b.data);
        let markers = Arc::new(Mutex::new(Vec::new()));
        let m = Arc::clone(&markers);
        p.subscribe(Topic::Marker, move |msg| {
            m.lock().unwrap().push(msg.clone())
        });
        p.set_marker("go", None, true).unwrap();
        let Message::Marker(mk) = &markers.lock().unwrap()[0] else {
            panic!()
        };
        assert_eq!(mk.label(), "sw_go");
        assert!(mk.timestamp >= 1.0);
        assert!(p.set_marker("", None, true).is_err());
        let _ = std::fs::remove_file(&dir);
    }

    #[test]
    fn stability_tracks_gaps() {
        let dir = std::env::temp_dir().join(format!("mentalab-stab-{}.toml", std::process::id()));
        let p = StreamProcessor::new("Explore_TEST", true, false);
        p.set_settings_file(&dir);
        p.process(info_frame());
        let d = vec![0u8; 24];
        p.process(frame(pid::EEG98_BLE, 100_000, &d));
        p.process(frame(pid::EEG98_BLE, 100_400, &d));
        assert!(!p.is_connection_unstable());
        // 10 ms later at 250 Hz: more than two samples missing.
        p.process(frame(pid::EEG98_BLE, 101_400, &d));
        assert!(p.is_connection_unstable());
        let _ = std::fs::remove_file(&dir);
    }
}
