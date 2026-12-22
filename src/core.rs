//! What every board shares: input parameters, errors, the per-preset ring
//! buffers with their marker queues, timestamps, and the byte casts the
//! drivers decode with.
//!
//! Data comes back one row per channel of the board descriptor (`num_rows`
//! of them), one column per sample. Rows can also be streamed out as they
//! arrive, with streamers (`file://`,
//! `streaming_board://`, `plotjuggler_udp://`, and with an `rlsl-*` feature
//! `lsl://`; see [`Board::add_streamer`]).

use std::collections::{BTreeMap, VecDeque};
use std::io::Write;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::descr::{BoardDescr, Preset};

/// The most samples a buffer holds: enough for one day at 250 Hz.
pub const MAX_CAPTURE_SAMPLES: usize = 86_400 * 250;

/// The default `start_stream` buffer size.
pub const DEFAULT_BUFFER_SIZE: usize = 450_000;

/// What a board is told about how to reach it.
///
/// Each board reads only the fields it needs; see its `new`.
#[derive(Debug, Clone, PartialEq)]
pub struct InputParams {
    pub serial_port: String,
    pub mac_address: String,
    pub ip_address: String,
    pub ip_address_aux: String,
    pub ip_address_anc: String,
    pub ip_port: i32,
    pub ip_port_aux: i32,
    pub ip_port_anc: i32,
    pub ip_protocol: i32,
    pub other_info: String,
    pub timeout: i32,
    pub serial_number: String,
    pub file: String,
    pub file_aux: String,
    pub file_anc: String,
    /// The board whose data a playback or streaming board carries
    /// ([`NO_BOARD`] when none).
    pub master_board: i32,
}

/// No master board.
pub const NO_BOARD: i32 = -100;

impl Default for InputParams {
    /// Everything empty or 0, `master_board` [`NO_BOARD`].
    fn default() -> Self {
        Self {
            serial_port: String::new(),
            mac_address: String::new(),
            ip_address: String::new(),
            ip_address_aux: String::new(),
            ip_address_anc: String::new(),
            ip_port: 0,
            ip_port_aux: 0,
            ip_port_anc: 0,
            ip_protocol: 0,
            other_info: String::new(),
            timeout: 0,
            serial_number: String::new(),
            file: String::new(),
            file_aux: String::new(),
            file_anc: String::new(),
            master_board: NO_BOARD,
        }
    }
}

/// What a board call fails with.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    #[error("port already open")]
    PortAlreadyOpen,
    #[error("unable to open port: {0}")]
    UnableToOpenPort(String),
    #[error("unable to set port settings: {0}")]
    SetPort(String),
    #[error("board write error: {0}")]
    BoardWrite(String),
    #[error("incommon data in the board's response: {0}")]
    IncommonData(String),
    #[error("board not ready: {0}")]
    BoardNotReady(String),
    #[error("stream is already running")]
    StreamAlreadyRunning,
    #[error("invalid buffer size")]
    InvalidBufferSize,
    #[error("stream thread is not running")]
    StreamThreadNotRunning,
    #[error("buffer is empty")]
    EmptyBuffer,
    #[error("invalid arguments: {0}")]
    InvalidArguments(String),
    #[error("unsupported board or operation: {0}")]
    Unsupported(String),
    #[error("board is not created and prepared")]
    BoardNotCreated,
    #[error("another board is created")]
    AnotherBoardCreated,
    #[error("general error: {0}")]
    General(String),
    #[error("sync timeout: {0}")]
    SyncTimeout(String),
}

pub type Result<T> = std::result::Result<T, Error>;

/// Seconds since the Unix epoch.
pub fn timestamp() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

// ── Buffers ──────────────────────────────────────────────────────────────────

#[derive(Debug)]
struct Ring {
    num_rows: usize,
    capacity: usize,
    samples: VecDeque<Vec<f64>>,
}

impl Ring {
    fn push(&mut self, package: &[f64]) {
        if self.samples.len() == self.capacity {
            self.samples.pop_front();
        }
        self.samples.push_back(package[..self.num_rows].to_vec());
    }
}

#[derive(Debug, Default)]
struct Inner {
    rings: BTreeMap<Preset, Ring>,
    markers: BTreeMap<Preset, VecDeque<f64>>,
    streamers: BTreeMap<Preset, Vec<Streamer>>,
}

/// The per-preset ring buffers and marker queues of a board, shared between
/// the caller and the board's reader thread.
#[derive(Debug, Clone)]
pub struct Buffers {
    descr: &'static [(Preset, BoardDescr)],
    inner: Arc<Mutex<Inner>>,
}

impl Buffers {
    pub fn new(descr: &'static [(Preset, BoardDescr)]) -> Self {
        Self {
            descr,
            inner: Arc::new(Mutex::new(Inner::default())),
        }
    }

    /// The descriptor for `preset`, if the board has that preset.
    pub fn descr(&self, preset: Preset) -> Option<&'static BoardDescr> {
        self.descr
            .iter()
            .find(|(p, _)| *p == preset)
            .map(|(_, d)| d)
    }

    fn descr_or_err(&self, preset: Preset) -> Result<&'static BoardDescr> {
        self.descr(preset)
            .ok_or_else(|| Error::InvalidArguments(format!("no preset {preset:?} for this board")))
    }

    /// `prepare_for_acquisition`: fresh buffers of `buffer_size` samples for
    /// every preset, empty marker queues, and — when `streamer_params` is not
    /// empty — a streamer for the default preset (added to any already there).
    pub fn prepare(&self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if buffer_size == 0 || buffer_size > MAX_CAPTURE_SAMPLES {
            return Err(Error::InvalidBufferSize);
        }
        {
            let mut inner = self.inner.lock().expect("buffers lock");
            inner.rings.clear();
            inner.markers.clear();
        }
        if !streamer_params.is_empty() {
            self.add_streamer(streamer_params, Preset::Default)?;
        }
        let mut inner = self.inner.lock().expect("buffers lock");
        for (preset, d) in self.descr {
            inner.rings.insert(
                *preset,
                Ring {
                    num_rows: d.num_rows,
                    capacity: buffer_size,
                    samples: VecDeque::new(),
                },
            );
            inner.markers.insert(*preset, VecDeque::new());
        }
        Ok(())
    }

    /// `free_packages`: drops the buffers, marker queues and streamers.
    pub fn free(&self) {
        let streamers = {
            let mut inner = self.inner.lock().expect("buffers lock");
            inner.rings.clear();
            inner.markers.clear();
            std::mem::take(&mut inner.streamers)
        };
        drop(streamers);
    }

    /// `push_package`: fills the marker channel from the preset's queue (or
    /// with 0.0), appends the row and hands it to the preset's streamers.
    /// Nothing happens for a preset whose buffer is not prepared.
    pub fn push_package(&self, package: &mut [f64], preset: Preset) {
        let Some(d) = self.descr(preset) else {
            return;
        };
        let mut inner = self.inner.lock().expect("buffers lock");
        if !inner.rings.contains_key(&preset) {
            return;
        }
        let marker = inner.markers.get_mut(&preset).and_then(VecDeque::pop_front);
        if let Some(slot) = package.get_mut(d.marker_channel) {
            *slot = marker.unwrap_or(0.0);
        }
        if let Some(ring) = inner.rings.get_mut(&preset) {
            ring.push(package);
        }
        if let Some(streamers) = inner.streamers.get_mut(&preset) {
            for streamer in streamers {
                streamer.stream_data(&package[..d.num_rows]);
            }
        }
    }

    /// `add_streamer`: starts streaming `preset`'s rows to
    /// `type://dest:mods` — `file://<path>:<w|w+|a|a+>`,
    /// `streaming_board://<multicast ip>:<port>` or
    /// `plotjuggler_udp://<ip>:<port>` or `lsl://<name>:<group>`.
    pub fn add_streamer(&self, streamer_params: &str, preset: Preset) -> Result<()> {
        let d = self.descr_or_err(preset)?;
        let (kind, dest, mods) = parse_streamer_params(streamer_params)?;
        let streamer = Streamer::new(&kind, &dest, &mods, d)?;
        let mut inner = self.inner.lock().expect("buffers lock");
        inner.streamers.entry(preset).or_default().push(streamer);
        Ok(())
    }

    /// `delete_streamer`: stops the streamer added with the same parameters.
    pub fn delete_streamer(&self, streamer_params: &str, preset: Preset) -> Result<()> {
        let removed = {
            let mut inner = self.inner.lock().expect("buffers lock");
            let streamers = inner
                .streamers
                .get_mut(&preset)
                .ok_or_else(|| Error::InvalidArguments("no such streaming preset".into()))?;
            let (kind, dest, mods) = parse_streamer_params(streamer_params)?;
            let i = streamers
                .iter()
                .position(|s| s.kind == kind && s.dest == dest && s.mods == mods)
                .ok_or_else(|| Error::InvalidArguments("no such streamer found".into()))?;
            streamers.remove(i)
        };
        drop(removed);
        log::info!("streamer {streamer_params} removed");
        Ok(())
    }

    /// `insert_marker`. 0 is the "no marker" value and is refused.
    pub fn insert_marker(&self, value: f64, preset: Preset) -> Result<()> {
        if value.abs() < f64::EPSILON {
            return Err(Error::InvalidArguments(
                "0 is a default value for marker, you can not use it".into(),
            ));
        }
        self.descr_or_err(preset)?;
        let mut inner = self.inner.lock().expect("buffers lock");
        let queue = inner
            .markers
            .get_mut(&preset)
            .ok_or_else(|| Error::InvalidArguments("invalid preset".into()))?;
        queue.push_back(value);
        Ok(())
    }

    /// `get_board_data_count`.
    pub fn count(&self, preset: Preset) -> Result<usize> {
        let inner = self.inner.lock().expect("buffers lock");
        inner
            .rings
            .get(&preset)
            .map(|r| r.samples.len())
            .ok_or_else(|| {
                Error::InvalidArguments("stream is not started or no such preset".into())
            })
    }

    /// `get_board_data`: removes and returns up to `count` of the oldest
    /// samples (all of them when `None`), as `num_rows` rows.
    pub fn take(&self, count: Option<usize>, preset: Preset) -> Result<Vec<Vec<f64>>> {
        let d = self.descr_or_err(preset)?;
        let mut inner = self.inner.lock().expect("buffers lock");
        let ring = inner.rings.get_mut(&preset).ok_or_else(|| {
            Error::InvalidArguments("stream is not started or no such preset".into())
        })?;
        let n = count.unwrap_or(ring.samples.len()).min(ring.samples.len());
        let samples: Vec<Vec<f64>> = ring.samples.drain(..n).collect();
        Ok(reshape(d.num_rows, &samples))
    }

    /// `get_current_board_data`: the newest `num_samples` (or fewer), left in
    /// the buffer, as `num_rows` rows.
    pub fn current(&self, num_samples: usize, preset: Preset) -> Result<Vec<Vec<f64>>> {
        let d = self.descr_or_err(preset)?;
        let inner = self.inner.lock().expect("buffers lock");
        let ring = inner.rings.get(&preset).ok_or_else(|| {
            Error::InvalidArguments("stream is not started or no such preset".into())
        })?;
        let skip = ring.samples.len().saturating_sub(num_samples);
        let samples: Vec<Vec<f64>> = ring.samples.iter().skip(skip).cloned().collect();
        Ok(reshape(d.num_rows, &samples))
    }
}

/// Sample-major to channel-major.
fn reshape(num_rows: usize, samples: &[Vec<f64>]) -> Vec<Vec<f64>> {
    (0..num_rows)
        .map(|row| samples.iter().map(|s| s[row]).collect())
        .collect()
}

// ── The board lifecycle ─────────────────────────────────────────────────────────

/// A board: prepare a session, start
/// streaming into the ring buffers, read them, stop, release.
///
/// Dropping a board releases its session.
pub trait Board {
    /// The board id.
    fn board_id(&self) -> i32;
    /// The buffers the reader thread fills.
    fn buffers(&self) -> &Buffers;
    /// Open the transport and get the device ready, without streaming.
    fn prepare_session(&mut self) -> Result<()>;
    /// Start streaming into fresh buffers of `buffer_size` samples per preset
    /// ([`DEFAULT_BUFFER_SIZE`] is the default). A non-empty
    /// `streamer_params` also streams the default preset there, as
    /// [`Board::add_streamer`].
    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()>;
    fn stop_stream(&mut self) -> Result<()>;
    fn release_session(&mut self) -> Result<()>;
    /// Send a board-specific command; returns the board's answer, if any.
    fn config_board(&mut self, config: &str) -> Result<String>;
    /// Whether `prepare_session` has succeeded and not been released.
    fn is_prepared(&self) -> bool;

    /// The row layout for `preset`.
    fn descr(&self, preset: Preset) -> Option<&'static BoardDescr> {
        self.buffers().descr(preset)
    }
    /// The sampling rate of `preset`: the descriptor's, unless the board
    /// knows better (a board whose rate is configurable reports the one set).
    fn get_board_sampling_rate(&self, preset: Preset) -> Result<u32> {
        self.descr(preset)
            .map(|d| d.sampling_rate)
            .ok_or_else(|| Error::InvalidArguments(format!("no preset {preset:?} for this board")))
    }
    /// Send raw bytes to the board. Few boards take them; prefer
    /// `config_board`.
    fn config_board_with_bytes(&mut self, _bytes: &[u8]) -> Result<()> {
        Err(Error::Unsupported("config_board_with_bytes".into()))
    }
    /// Also stream `preset`'s rows to `type://dest:mods`: `file://<path>:<w|w+|a|a+>` writes tab-separated rows,
    /// `streaming_board://<multicast ip>:<port>` sends batches of raw `f64`
    /// rows over UDP (`STREAMER_BATCH_SIZE`, 3 by default), and
    /// `plotjuggler_udp://<ip>:<port>` sends each row as PlotJuggler JSON,
    /// and (with an `rlsl-*` feature) `lsl://<name>:<group>` opens a Lab
    /// Streaming Layer outlet of a channel group — `eeg`, `emg`, `ecg`, `eog`,
    /// `eda`, `ppg`, `accel`, `gyro`, `magnetometer`, `rotation`,
    /// `temperature`, `resistance`, `analog`, `optical`, `other`, or `all` for the whole
    /// row — labelled from the board's layout, each sample stamped with its
    /// row's time on LSL's clock.
    /// Streamers last until deleted or the session is released.
    fn add_streamer(&self, streamer_params: &str, preset: Preset) -> Result<()> {
        self.buffers().add_streamer(streamer_params, preset)
    }
    /// Stop the streamer added with the same parameters.
    fn delete_streamer(&self, streamer_params: &str, preset: Preset) -> Result<()> {
        self.buffers().delete_streamer(streamer_params, preset)
    }
    /// Queue a marker for the next sample of `preset` (not 0).
    fn insert_marker(&self, value: f64, preset: Preset) -> Result<()> {
        self.buffers().insert_marker(value, preset)
    }
    /// Samples waiting in `preset`'s buffer.
    fn get_board_data_count(&self, preset: Preset) -> Result<usize> {
        self.buffers().count(preset)
    }
    /// Remove and return up to `count` of the oldest samples (all when `None`),
    /// one row per channel.
    fn get_board_data(&self, count: Option<usize>, preset: Preset) -> Result<Vec<Vec<f64>>> {
        self.buffers().take(count, preset)
    }
    /// The newest `num_samples`, left in the buffer, one row per channel.
    fn get_current_board_data(&self, num_samples: usize, preset: Preset) -> Result<Vec<Vec<f64>>> {
        self.buffers().current(num_samples, preset)
    }
}

// ── Streamers ───────────────────────────────────────────────────────────────────

/// `parse_streamer_params`: `type://dest:mods`, split at the first `://` and
/// the last `:`.
fn parse_streamer_params(params: &str) -> Result<(String, String, String)> {
    let bad =
        || Error::InvalidArguments("format is streamer_type://streamer_dest:streamer_args".into());
    if params.is_empty() {
        return Err(Error::InvalidArguments("invalid streamer params".into()));
    }
    let idx1 = params.find("://").ok_or_else(bad)?;
    let idx2 = params.rfind(':').ok_or_else(bad)?;
    if idx1 == idx2 {
        return Err(bad());
    }
    Ok((
        params[..idx1].to_string(),
        params[idx1 + 3..idx2].to_string(),
        params[idx2 + 1..].to_string(),
    ))
}

/// `std::stoi`: optional whitespace and sign, then at least one digit; the
/// rest of the string is ignored.
fn stoi(s: &str) -> Option<i32> {
    let t = s.trim_start();
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let end = digits.bytes().take_while(u8::is_ascii_digit).count();
    let v: i64 = digits[..end].parse().ok()?;
    i32::try_from(if neg { -v } else { v }).ok()
}

/// Rows per `streaming_board://` datagram: `STREAMER_BATCH_SIZE` when it is
/// 2..=99, else 3.
fn streamer_batch_size() -> usize {
    std::env::var("STREAMER_BATCH_SIZE")
        .ok()
        .and_then(|v| stoi(&v))
        .filter(|&n| n > 1 && n < 100)
        .map_or(3, |n| n as usize)
}

/// C's `%lf`: six decimals, `inf` / `nan` spelled C's way.
fn c_lf(v: f64) -> String {
    if v.is_nan() {
        if v.is_sign_negative() {
            "-nan".into()
        } else {
            "nan".into()
        }
    } else {
        format!("{v:.6}")
    }
}

/// nlohmann::json's number output: the shortest round-trip digits, `.0` on
/// integral values, exponent form outside 1e-5..1e15, `null` for non-finite.
pub fn json_number(v: f64) -> String {
    if !v.is_finite() {
        return "null".into();
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0.0".into()
        } else {
            "0.0".into()
        };
    }
    let sci = format!("{:e}", v.abs());
    let (mantissa, exp) = sci.split_once('e').expect("{:e} has an exponent");
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let k = digits.len() as i32;
    let n = exp.parse::<i32>().expect("exponent") + 1;
    let mut out = String::from(if v < 0.0 { "-" } else { "" });
    if k <= n && n <= 15 {
        out += &digits;
        out += &"0".repeat((n - k) as usize);
        out += ".0";
    } else if 0 < n && n <= 15 {
        out += &digits[..n as usize];
        out.push('.');
        out += &digits[n as usize..];
    } else if -4 < n && n <= 0 {
        out += "0.";
        out += &"0".repeat((-n) as usize);
        out += &digits;
    } else {
        out += &digits[..1];
        if k > 1 {
            out.push('.');
            out += &digits[1..];
        }
        let e = n - 1;
        out += &format!("e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs());
    }
    out
}

fn json_string(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out += "\\\"",
            '\\' => out += "\\\\",
            '\n' => out += "\\n",
            '\r' => out += "\\r",
            '\t' => out += "\\t",
            '\u{8}' => out += "\\b",
            '\u{c}' => out += "\\f",
            c if (c as u32) < 0x20 => out += &format!("\\u{:04x}", c as u32),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A JSON value of the PlotJuggler message, with nlohmann's sorted keys.
enum Json {
    Num(f64),
    Obj(BTreeMap<String, Json>),
}

impl Json {
    fn dump(&self, out: &mut String) {
        match self {
            Json::Num(v) => *out += &json_number(*v),
            Json::Obj(map) => {
                out.push('{');
                for (i, (k, v)) in map.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    *out += &json_string(k);
                    out.push(':');
                    v.dump(out);
                }
                out.push('}');
            }
        }
    }
}

/// The PlotJuggler message for one row: `{name: {prefix: {channel: value},
/// prefix: value}}`, built from the descriptor's `*_channels` and
/// `*_channel` keys.
fn plotjuggler_json(d: &BoardDescr, row: &[f64]) -> String {
    let lists: [(&str, &[usize]); 15] = [
        ("accel_channels", d.accel_channels),
        ("analog_channels", d.analog_channels),
        ("ecg_channels", d.ecg_channels),
        ("eda_channels", d.eda_channels),
        ("eeg_channels", d.eeg_channels),
        ("emg_channels", d.emg_channels),
        ("eog_channels", d.eog_channels),
        ("gyro_channels", d.gyro_channels),
        ("magnetometer_channels", d.magnetometer_channels),
        ("optical_channels", d.optical_channels),
        ("other_channels", d.other_channels),
        ("ppg_channels", d.ppg_channels),
        ("resistance_channels", d.resistance_channels),
        ("rotation_channels", d.rotation_channels),
        ("temperature_channels", d.temperature_channels),
    ];
    let singles = [
        ("battery_channel", d.battery_channel),
        ("marker_channel", Some(d.marker_channel)),
        ("package_num_channel", d.package_num_channel),
        ("timestamp_channel", Some(d.timestamp_channel)),
    ];
    let eeg_names: Option<Vec<&str>> = d.eeg_names.map(|n| n.split(',').collect());
    let len = row.len();
    let mut body = BTreeMap::new();
    for (key, values) in lists {
        // An absent key is an empty list here: the descriptors never list an
        // empty one.
        if values.is_empty() {
            continue;
        }
        let prefix = key.replacen("_channels", "", 1);
        let mut channels = BTreeMap::new();
        for (i, &v) in values.iter().enumerate() {
            let mut name = format!("channel {i}");
            if key == "accel_channels" && i < 3 {
                name = ["accel X", "accel Y", "accel Z"][i].into();
            }
            if key == "eeg_channels" {
                if let Some(n) = eeg_names.as_ref().and_then(|n| n.get(i)) {
                    name = (*n).into();
                }
            }
            if v < len {
                channels.insert(name, Json::Num(row[v]));
            }
        }
        body.insert(prefix, Json::Obj(channels));
    }
    for (key, pos) in singles {
        if let Some(pos) = pos {
            if pos < len {
                body.insert(key.replacen("_channel", "", 1), Json::Num(row[pos]));
            }
        }
    }
    let mut msg = BTreeMap::new();
    msg.insert(d.name.to_string(), Json::Obj(body));
    let mut out = String::new();
    Json::Obj(msg).dump(&mut out);
    out
}

/// A buffer in front of a sender thread: 1000 rows, the
/// oldest dropped when full.
#[derive(Default)]
struct Queue {
    rows: Mutex<VecDeque<Vec<f64>>>,
    cv: Condvar,
}

const QUEUE_ROWS: usize = 1000;

struct Sender {
    queue: Arc<Queue>,
    keep_alive: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Sender {
    /// Spawns `send(rows)` for every `batch` queued rows.
    fn spawn(batch: usize, mut send: impl FnMut(&[Vec<f64>]) + Send + 'static) -> Self {
        let queue = Arc::new(Queue::default());
        let keep_alive = Arc::new(AtomicBool::new(true));
        let (q, alive) = (Arc::clone(&queue), Arc::clone(&keep_alive));
        let thread = std::thread::spawn(move || {
            while alive.load(Ordering::SeqCst) {
                let rows: Vec<Vec<f64>> = {
                    let guard = q.rows.lock().expect("streamer lock");
                    let (mut guard, _) = q
                        .cv
                        .wait_timeout_while(guard, Duration::from_millis(10), |r| r.len() < batch)
                        .expect("streamer lock");
                    if guard.len() < batch {
                        continue;
                    }
                    guard.drain(..batch).collect()
                };
                send(&rows);
            }
        });
        Self {
            queue,
            keep_alive,
            thread: Some(thread),
        }
    }

    fn push(&self, row: &[f64]) {
        let mut rows = self.queue.rows.lock().expect("streamer lock");
        if rows.len() == QUEUE_ROWS {
            rows.pop_front();
        }
        rows.push_back(row.to_vec());
        self.queue.cv.notify_one();
    }
}

impl Drop for Sender {
    fn drop(&mut self) {
        self.keep_alive.store(false, Ordering::SeqCst);
        self.queue.cv.notify_all();
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A Lab Streaming Layer outlet for some rows of a preset.
#[cfg(feature = "lsl")]
struct LslSink {
    outlet: crate::lsl::Outlet,
    rows: Vec<usize>,
    timestamp_channel: usize,
}

/// One row of an LSL stream: its index in the board's row, label, unit and
/// type.
pub type LslRow = (usize, String, String, String);

/// The rows of a channel group (`eeg`, `accel`… or `all`), with the LSL
/// stream type, and each row's label, unit and type.
pub fn lsl_group(d: &BoardDescr, group: &str) -> Result<(String, Vec<LslRow>)> {
    let lists: [(&str, &str, &[usize], &str); 15] = [
        ("eeg", "EEG", d.eeg_channels, "microvolts"),
        ("emg", "EMG", d.emg_channels, "microvolts"),
        ("ecg", "ECG", d.ecg_channels, "microvolts"),
        ("eog", "EOG", d.eog_channels, "microvolts"),
        ("eda", "EDA", d.eda_channels, ""),
        ("ppg", "PPG", d.ppg_channels, ""),
        ("accel", "Accelerometer", d.accel_channels, ""),
        ("gyro", "Gyroscope", d.gyro_channels, ""),
        ("magnetometer", "Magnetometer", d.magnetometer_channels, ""),
        ("rotation", "Orientation", d.rotation_channels, ""),
        ("temperature", "Temperature", d.temperature_channels, ""),
        ("resistance", "Resistance", d.resistance_channels, ""),
        ("analog", "Analog", d.analog_channels, ""),
        ("optical", "Optical", d.optical_channels, ""),
        ("other", "Other", d.other_channels, ""),
    ];
    let eeg_names: Vec<&str> = d
        .eeg_names
        .map(|n| n.split(',').collect())
        .unwrap_or_default();
    let label = |key: &str, kind: &str, i: usize| {
        if key == "eeg" {
            if let Some(n) = eeg_names.get(i) {
                return (*n).to_string();
            }
        }
        if key == "accel" && i < 3 {
            return ["accel X", "accel Y", "accel Z"][i].to_string();
        }
        format!("{kind}{}", i + 1)
    };
    if group == "all" {
        let mut rows: Vec<LslRow> = Vec::new();
        for r in 0..d.num_rows {
            let role = if Some(r) == d.package_num_channel {
                Some((
                    "package_num".to_string(),
                    String::new(),
                    "PackageNum".to_string(),
                ))
            } else if r == d.timestamp_channel {
                Some((
                    "timestamp".to_string(),
                    "seconds".to_string(),
                    "Timestamp".to_string(),
                ))
            } else if r == d.marker_channel {
                Some(("marker".to_string(), String::new(), "Marker".to_string()))
            } else if Some(r) == d.battery_channel {
                Some((
                    "battery".to_string(),
                    "percent".to_string(),
                    "Battery".to_string(),
                ))
            } else {
                lists.iter().find_map(|(key, kind, list, unit)| {
                    list.iter()
                        .position(|&c| c == r)
                        .map(|i| (label(key, kind, i), unit.to_string(), kind.to_string()))
                })
            };
            let (l, u, k) =
                role.unwrap_or_else(|| (format!("row{r}"), String::new(), "Other".to_string()));
            rows.push((r, l, u, k));
        }
        return Ok((d.name.to_string(), rows));
    }
    let (key, kind, list, unit) = lists
        .iter()
        .find(|(key, ..)| *key == group)
        .ok_or_else(|| Error::InvalidArguments(format!("unknown channel group {group}")))?;
    if list.is_empty() {
        return Err(Error::InvalidArguments(format!(
            "this board has no {group} channels"
        )));
    }
    let rows = list
        .iter()
        .enumerate()
        .map(|(i, &r)| (r, label(key, kind, i), unit.to_string(), kind.to_string()))
        .collect();
    Ok((kind.to_string(), rows))
}

#[cfg(feature = "lsl")]
fn lsl_sink(name: &str, group: &str, d: &BoardDescr) -> Result<LslSink> {
    use crate::lsl::{Channel, Format, Outlet, StreamSpec};
    if name.is_empty() {
        return Err(Error::InvalidArguments(
            "an LSL stream needs a name: lsl://<name>:<group>".into(),
        ));
    }
    let (kind, rows) = lsl_group(d, group)?;
    let spec = StreamSpec {
        name: name.to_string(),
        kind,
        channel_count: rows.len() as u32,
        srate: f64::from(d.sampling_rate),
        format: Format::Double64,
        source_id: format!("{name}:{group}"),
        manufacturer: Some(d.name.to_string()),
        channels: rows
            .iter()
            .map(|(_, label, unit, kind)| Channel {
                label: label.clone(),
                unit: unit.clone(),
                kind: kind.clone(),
            })
            .collect(),
    };
    Ok(LslSink {
        outlet: Outlet::new(&spec),
        rows: rows.iter().map(|r| r.0).collect(),
        timestamp_channel: d.timestamp_channel,
    })
}

enum Sink {
    File(std::io::BufWriter<std::fs::File>),
    Udp(Sender),
    #[cfg(feature = "lsl")]
    Lsl(Box<LslSink>),
}

/// One streamer, identified by its `type`, `dest` and `mods`.
pub(crate) struct Streamer {
    kind: String,
    dest: String,
    mods: String,
    sink: Sink,
}

impl std::fmt::Debug for Streamer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Streamer({}://{}:{})", self.kind, self.dest, self.mods)
    }
}

fn udp_socket(ip: &str, port: i32, kind: &str) -> Result<(UdpSocket, SocketAddrV4)> {
    let ip: Ipv4Addr = ip
        .parse()
        .map_err(|_| Error::General(format!("failed to init {kind} socket: bad address {ip}")))?;
    let addr = SocketAddrV4::new(ip, port as u16);
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))
        .map_err(|e| Error::General(format!("failed to init {kind} socket: {e}")))?;
    let _ = socket.set_write_timeout(Some(Duration::from_secs(5)));
    let _ = socket.set_read_timeout(Some(Duration::from_secs(5)));
    Ok((socket, addr))
}

impl Streamer {
    fn new(kind: &str, dest: &str, mods: &str, d: &'static BoardDescr) -> Result<Self> {
        let port =
            || stoi(mods).ok_or_else(|| Error::InvalidArguments(format!("invalid port {mods}")));
        let (sink, mods) = match kind {
            "file" => {
                let mut o = std::fs::OpenOptions::new();
                match mods {
                    "w" | "w+" => o.write(true).create(true).truncate(true).read(mods == "w+"),
                    "a" | "a+" => o.append(true).create(true).read(mods == "a+"),
                    _ => return Err(Error::InvalidArguments(format!("invalid file mode {mods}"))),
                };
                let f = o
                    .open(dest)
                    .map_err(|e| Error::General(format!("unable to open {dest}: {e}")))?;
                (Sink::File(std::io::BufWriter::new(f)), mods.to_string())
            }
            "streaming_board" => {
                let port = port()?;
                let (socket, addr) = udp_socket(dest, port, "multicast")?;
                let batch = streamer_batch_size();
                let sender = Sender::spawn(batch, move |rows| {
                    let bytes: Vec<u8> = rows
                        .iter()
                        .flat_map(|r| r.iter().flat_map(|v| v.to_ne_bytes()))
                        .collect();
                    let _ = socket.send_to(&bytes, addr);
                });
                (Sink::Udp(sender), port.to_string())
            }
            "plotjuggler_udp" => {
                let port = port()?;
                let (socket, addr) = udp_socket(dest, port, "udp")?;
                let sender = Sender::spawn(1, move |rows| {
                    let _ = socket.send_to(plotjuggler_json(d, &rows[0]).as_bytes(), addr);
                });
                (Sink::Udp(sender), port.to_string())
            }
            #[cfg(feature = "lsl")]
            "lsl" => (
                Sink::Lsl(Box::new(lsl_sink(dest, mods, d)?)),
                mods.to_string(),
            ),
            #[cfg(not(feature = "lsl"))]
            "lsl" => {
                return Err(Error::Unsupported(
                    "lsl:// needs the crate built with an rlsl version feature (rlsl-013)".into(),
                ));
            }
            other => {
                return Err(Error::InvalidArguments(format!(
                    "unsupported streamer type {other}"
                )));
            }
        };
        Ok(Self {
            kind: kind.into(),
            dest: dest.into(),
            mods,
            sink,
        })
    }

    fn stream_data(&mut self, row: &[f64]) {
        match &mut self.sink {
            Sink::File(f) => {
                let line: Vec<String> = row.iter().map(|&v| c_lf(v)).collect();
                let _ = writeln!(f, "{}", line.join("\t"));
            }
            Sink::Udp(sender) => sender.push(row),
            #[cfg(feature = "lsl")]
            Sink::Lsl(l) => {
                let sample: Vec<f64> = l
                    .rows
                    .iter()
                    .map(|&r| row.get(r).copied().unwrap_or(0.0))
                    .collect();
                // The row's own time, on LSL's clock.
                let t = match row.get(l.timestamp_channel) {
                    Some(&ts) if ts > 0.0 => crate::lsl::local_clock() - (timestamp() - ts),
                    _ => 0.0,
                };
                l.outlet.push_f64(&sample, t);
            }
        }
    }
}

// ── Byte casts (`custom_cast.h`) ───────────────────────────────────────────────

/// Big-endian signed 24-bit.
pub fn cast_24bit_to_int32(b: &[u8]) -> i32 {
    let prefix: i32 = if b[0] > 127 { 255 } else { 0 };
    (prefix << 24) | ((b[0] as i32) << 16) | ((b[1] as i32) << 8) | b[2] as i32
}

/// Little-endian signed 24-bit.
pub fn cast_24bit_to_int32_swap_order(b: &[u8]) -> i32 {
    cast_24bit_to_int32(&[b[2], b[1], b[0]])
}

/// Big-endian signed 16-bit.
pub fn cast_16bit_to_int32(b: &[u8]) -> i32 {
    let prefix: i32 = if b[0] > 127 { 65535 } else { 0 };
    (prefix << 16) | ((b[0] as i32) << 8) | b[1] as i32
}

/// Little-endian signed 16-bit.
pub fn cast_16bit_to_int32_swap_order(b: &[u8]) -> i32 {
    cast_16bit_to_int32(&[b[1], b[0]])
}

/// Little-endian unsigned 16-bit.
pub fn cast_16bit_to_uint16_little_endian(b: &[u8]) -> u16 {
    u16::from(b[0]) | (u16::from(b[1]) << 8)
}

/// Little-endian signed 16-bit.
pub fn cast_16bit_to_int16_little_endian(b: &[u8]) -> i16 {
    cast_16bit_to_int32_swap_order(b) as i16
}

/// Little-endian unsigned 32-bit.
pub fn cast_32bit_to_uint32_little_endian(b: &[u8]) -> u32 {
    u32::from(b[0]) | (u32::from(b[1]) << 8) | (u32::from(b[2]) << 16) | (u32::from(b[3]) << 24)
}

/// Big-endian signed 13-bit.
pub fn cast_13bit_to_int32(b: &[u8]) -> i32 {
    let prefix: i32 = if b[0] > 0x0F {
        0xFFFF_E000_u32 as i32
    } else {
        0
    };
    prefix | ((b[0] as i32) << 8) | b[1] as i32
}

/// Big-endian signed 15-bit.
pub fn cast_15bit_to_int32(b: &[u8]) -> i32 {
    let prefix: i32 = if b[0] > 0x3F {
        0xFFFF_8000_u32 as i32
    } else {
        0
    };
    prefix | ((b[0] as i32) << 8) | b[1] as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_descr() -> &'static [(Preset, BoardDescr)] {
        static D: &[(Preset, BoardDescr)] = &[(
            Preset::Default,
            BoardDescr {
                name: "Test",
                sampling_rate: 250,
                num_rows: 6,
                timestamp_channel: 4,
                marker_channel: 5,
                package_num_channel: Some(0),
                battery_channel: None,
                eeg_channels: &[1, 2],
                emg_channels: &[],
                ecg_channels: &[],
                eog_channels: &[],
                eda_channels: &[],
                ppg_channels: &[],
                accel_channels: &[3],
                rotation_channels: &[],
                gyro_channels: &[],
                magnetometer_channels: &[],
                temperature_channels: &[],
                resistance_channels: &[],
                analog_channels: &[],
                optical_channels: &[],
                other_channels: &[],
                eeg_names: Some("Fz,Cz"),
            },
        )];
        D
    }

    #[test]
    fn streamer_params_split() {
        assert_eq!(
            parse_streamer_params("file://C:\\x.csv:w").unwrap(),
            ("file".into(), "C:\\x.csv".into(), "w".into())
        );
        assert_eq!(
            parse_streamer_params("streaming_board://225.1.1.1:6677").unwrap(),
            ("streaming_board".into(), "225.1.1.1".into(), "6677".into())
        );
        assert!(parse_streamer_params("file://x").is_err());
        assert!(parse_streamer_params("nope").is_err());
        assert!(parse_streamer_params("").is_err());
        assert_eq!(stoi(" 06789abc"), Some(6789));
        assert_eq!(stoi("x"), None);
    }

    #[test]
    fn numbers_print_like_nlohmann_json() {
        for (v, s) in [
            (1.0, "1.0"),
            (-2.5, "-2.5"),
            (0.001, "0.001"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (123456789012345.0, "123456789012345.0"),
            (1e15, "1e+15"),
            (1.5e300, "1.5e+300"),
            (0.1 + 0.2, "0.30000000000000004"),
            (f64::NAN, "null"),
        ] {
            assert_eq!(json_number(v), s, "{v}");
        }
        assert_eq!(c_lf(1.5), "1.500000");
        assert_eq!(c_lf(f64::INFINITY), "inf");
    }

    #[test]
    fn plotjuggler_message() {
        let d = &test_descr()[0].1;
        let msg = plotjuggler_json(d, &[7.0, 1.5, -2.0, 0.25, 100.0, 0.0]);
        assert_eq!(
            msg,
            r#"{"Test":{"accel":{"accel X":0.25},"eeg":{"Cz":-2.0,"Fz":1.5},"marker":0.0,"package_num":7.0,"timestamp":100.0}}"#
        );
    }

    #[test]
    fn file_streamer_writes_rows() {
        let path = std::env::temp_dir().join(format!("streamer-{}.csv", std::process::id()));
        let b = Buffers::new(test_descr());
        b.prepare(10, &format!("file://{}:w", path.display()))
            .unwrap();
        b.insert_marker(3.0, Preset::Default).unwrap();
        b.push_package(&mut [1.0, 2.0, 3.0, 4.0, 5.0, 0.0], Preset::Default);
        assert!(b
            .delete_streamer(&format!("file://{}:a", path.display()), Preset::Default)
            .is_err());
        b.delete_streamer(&format!("file://{}:w", path.display()), Preset::Default)
            .unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(
            text,
            "1.000000\t2.000000\t3.000000\t4.000000\t5.000000\t3.000000\n"
        );
        assert!(b.add_streamer("file://x:r", Preset::Default).is_err());
        assert!(b.add_streamer("ftp://x:1", Preset::Default).is_err());
    }

    #[test]
    fn multicast_streamer_sends_batches_of_raw_rows() {
        let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
        rx.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let port = rx.local_addr().unwrap().port();
        let b = Buffers::new(test_descr());
        b.prepare(10, "").unwrap();
        b.add_streamer(
            &format!("streaming_board://127.0.0.1:{port}"),
            Preset::Default,
        )
        .unwrap();
        for i in 0..3 {
            b.push_package(&mut [i as f64, 0.0, 0.0, 0.0, 0.0, 0.0], Preset::Default);
        }
        let mut buf = [0u8; 1024];
        let n = rx.recv(&mut buf).unwrap();
        assert_eq!(n, 3 * 6 * 8);
        let first: Vec<f64> = buf[..n]
            .chunks(8)
            .map(|c| f64::from_ne_bytes(c.try_into().unwrap()))
            .collect();
        assert_eq!((first[0], first[6], first[12]), (0.0, 1.0, 2.0));
        b.free();
    }

    #[test]
    fn lsl_groups_follow_the_layout() {
        let d = &test_descr()[0].1;
        let (kind, rows) = lsl_group(d, "eeg").unwrap();
        assert_eq!(kind, "EEG");
        assert_eq!(
            rows,
            vec![
                (1, "Fz".into(), "microvolts".into(), "EEG".into()),
                (2, "Cz".into(), "microvolts".into(), "EEG".into())
            ]
        );
        let (_, all) = lsl_group(d, "all").unwrap();
        let labels: Vec<&str> = all.iter().map(|r| r.1.as_str()).collect();
        assert_eq!(
            labels,
            ["package_num", "Fz", "Cz", "accel X", "timestamp", "marker"]
        );
        assert!(lsl_group(d, "ppg").is_err());
        assert!(lsl_group(d, "nope").is_err());
        #[cfg(not(feature = "lsl"))]
        assert!(Buffers::new(test_descr())
            .add_streamer("lsl://x:eeg", Preset::Default)
            .is_err());
    }

    #[test]
    fn casts_match_custom_cast_h() {
        assert_eq!(cast_24bit_to_int32(&[0xFF, 0xFF, 0xFF]), -1);
        assert_eq!(cast_24bit_to_int32(&[0x7F, 0xFF, 0xFF]), 8_388_607);
        assert_eq!(cast_24bit_to_int32(&[0x80, 0x00, 0x00]), -8_388_608);
        assert_eq!(
            cast_24bit_to_int32_swap_order(&[0x00, 0x00, 0x80]),
            -8_388_608
        );
        assert_eq!(cast_16bit_to_int32(&[0xFF, 0xFE]), -2);
        assert_eq!(cast_16bit_to_int32_swap_order(&[0xFE, 0xFF]), -2);
        assert_eq!(cast_16bit_to_uint16_little_endian(&[0x34, 0x12]), 0x1234);
        assert_eq!(cast_16bit_to_int16_little_endian(&[0xFF, 0xFF]), -1);
        assert_eq!(
            cast_32bit_to_uint32_little_endian(&[1, 0, 0, 0x80]),
            0x8000_0001
        );
        assert_eq!(cast_13bit_to_int32(&[0x1F, 0xFF]), -1);
        assert_eq!(cast_15bit_to_int32(&[0x7F, 0xFF]), -1);
    }
}
