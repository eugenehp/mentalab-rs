//! The Mentalab Explore / Explore+ driver.
//!
//! Bluetooth Classic, over RFCOMM (server channel 5 unless
//! `params.ip_port` says otherwise), through `crate::bluetooth` — the one
//! module that names a `webbluetooth` version. The device is
//! `params.mac_address`, or else the paired device whose name contains
//! `Explore`.
//!
//! Every packet is an 8-byte header — packet id, counter, payload size
//! (little-endian `u16`, counting a 4-byte timestamp that has moved into the
//! header), device timestamp — then the payload, which ends in the
//! "Fletcher" bytes `AF BE AD DE`:
//!
//! | Packet id | Payload | Preset |
//! |---|---|---|
//! | `0x90`, `0xD0` (eeg94), `0x92`, `0xD2` (eeg98), `0x96` (eeg98 plus), `0x94` (eeg32 plus) | 24-bit little-endian status + channels, 2.4 V reference | default |
//! | `0x3E` (eeg99), `0x1E` (eeg99s) | the same, 4.5 V reference | default |
//! | `0x0D` | 9 × `i16` LE: accel, gyro, magnetometer | auxiliary |
//! | `0x13` | temperature, light, battery | ancillary |

use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use crate::bluetooth::{self, Rfcomm};
use crate::core::{
    cast_16bit_to_int32_swap_order, cast_24bit_to_int32_swap_order, timestamp, Board, Buffers,
    Error, InputParams, Result,
};
use crate::descr::{self, BoardDescr, Preset};

/// The RFCOMM server channel Explore devices listen on.
pub const DEFAULT_CHANNEL: u8 = 5;
/// What a paired device's name has to contain to be picked automatically.
pub const NAME_SELECTOR: &str = "Explore";
/// How long `start_stream` waits for the first packet.
pub const FIRST_PACKET_TIMEOUT: Duration = Duration::from_secs(7);

const HEADER_SIZE: usize = 8;
const FLETCHER: [u8; 4] = [0xAF, 0xBE, 0xAD, 0xDE];

/// Which board of the family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExploreBoard {
    Explore4,
    Explore8,
    ExplorePlus8,
    ExplorePlus32,
}

impl ExploreBoard {
    pub fn board_id(self) -> i32 {
        match self {
            Self::Explore4 => descr::EXPLORE4CHANNELS_ID,
            Self::Explore8 => descr::EXPLORE8CHANNELS_ID,
            Self::ExplorePlus8 => descr::EXPLOREPLUS8CHANNELS_ID,
            Self::ExplorePlus32 => descr::EXPLOREPLUS32CHANNELS_ID,
        }
    }

    pub fn presets(self) -> &'static [(Preset, BoardDescr)] {
        match self {
            Self::Explore4 => descr::EXPLORE4CHANNELS,
            Self::Explore8 => descr::EXPLORE8CHANNELS,
            Self::ExplorePlus8 => descr::EXPLOREPLUS8CHANNELS,
            Self::ExplorePlus32 => descr::EXPLOREPLUS32CHANNELS,
        }
    }
}

/// A packet header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub pid: u8,
    pub counter: u8,
    pub payload_size: u16,
    pub timestamp: u32,
}

impl Header {
    pub fn parse(b: &[u8; HEADER_SIZE]) -> Self {
        Self {
            pid: b[0],
            counter: b[1],
            payload_size: u16::from_le_bytes([b[2], b[3]]),
            timestamp: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        }
    }
}

/// `(reference voltage, samples per packet)` for an EEG packet id.
pub fn eeg_format(pid: u8) -> Option<(f64, usize)> {
    Some(match pid {
        0x90 | 0xD0 => (2.4, 33),
        0x92 | 0xD2 | 0x96 => (2.4, 16),
        0x3E | 0x1E => (4.5, 16),
        0x94 => (2.4, 4),
        _ => return None,
    })
}

/// Battery voltage to percent, as Explorepy's table.
pub fn battery_percentage(battery: f64) -> f64 {
    if battery < 3.1 {
        1.0
    } else if battery < 3.5 {
        1.0 + (battery - 3.1) / 0.4 * 10.0
    } else if battery < 3.8 {
        10.0 + (battery - 3.5) / 0.3 * 40.0
    } else if battery < 3.9 {
        40.0 + (battery - 3.8) / 0.1 * 20.0
    } else if battery < 4.0 {
        60.0 + (battery - 3.9) / 0.1 * 15.0
    } else if battery < 4.1 {
        75.0 + (battery - 4.0) / 0.1 * 15.0
    } else if battery < 4.2 {
        90.0 + (battery - 4.1) / 0.1 * 10.0
    } else if battery > 4.2 {
        100.0
    } else {
        0.0
    }
}

fn checksum_ok(payload: &[u8]) -> bool {
    let ok = payload.len() >= 4 && payload[payload.len() - 4..] == FLETCHER;
    if !ok {
        log::warn!(
            "checksum failed, {:?}",
            &payload[payload.len().saturating_sub(4)..]
        );
    }
    ok
}

/// Splits the byte stream into packets and turns them into rows, with the
/// state kept between packets (the last EEG packet's time).
#[derive(Debug)]
pub struct Parser {
    presets: &'static [(Preset, BoardDescr)],
    pending: Vec<u8>,
    header: Option<Header>,
    last_eeg_timestamp: Option<f64>,
}

impl Parser {
    pub fn new(board: ExploreBoard) -> Self {
        Self {
            presets: board.presets(),
            pending: Vec::new(),
            header: None,
            last_eeg_timestamp: None,
        }
    }

    fn descr(&self, preset: Preset) -> &'static BoardDescr {
        &self
            .presets
            .iter()
            .find(|(p, _)| *p == preset)
            .expect("preset")
            .1
    }

    /// Feeds received bytes; returns the rows they complete, with their
    /// presets. `on_header` is told of every header (the first one ends
    /// `start_stream`'s wait). `now` is the arrival time.
    pub fn push(
        &mut self,
        bytes: &[u8],
        now: f64,
        mut on_header: impl FnMut(),
    ) -> Vec<(Preset, Vec<f64>)> {
        self.pending.extend_from_slice(bytes);
        let mut rows = Vec::new();
        loop {
            let header = match self.header {
                Some(h) => h,
                None => {
                    if self.pending.len() < HEADER_SIZE {
                        break;
                    }
                    let raw: [u8; HEADER_SIZE] =
                        self.pending[..HEADER_SIZE].try_into().expect("8 bytes");
                    self.pending.drain(..HEADER_SIZE);
                    on_header();
                    let mut h = Header::parse(&raw);
                    // The size counts the timestamp that moved into the header.
                    // Unsigned: below 4 it wraps (and the
                    // reader then collects that many bytes), and only exactly
                    // 4 is refused.
                    h.payload_size = h.payload_size.wrapping_sub(4);
                    if h.payload_size < 1 {
                        log::error!("negative size for payload");
                        continue;
                    }
                    self.header = Some(h);
                    h
                }
            };
            let size = header.payload_size as usize;
            if self.pending.len() < size {
                break;
            }
            let payload: Vec<u8> = self.pending.drain(..size).collect();
            self.header = None;
            self.dispatch(&header, &payload, now, &mut rows);
        }
        rows
    }

    fn dispatch(
        &mut self,
        h: &Header,
        payload: &[u8],
        now: f64,
        rows: &mut Vec<(Preset, Vec<f64>)>,
    ) {
        if h.pid == 0x0D {
            if let Some(row) = self.orientation(h, payload, now) {
                rows.push((Preset::Auxiliary, row));
            }
        } else if h.pid == 0x13 {
            if let Some(row) = self.env(h, payload, now) {
                rows.push((Preset::Ancillary, row));
            }
        } else if let Some((vref, n)) = eeg_format(h.pid) {
            rows.extend(
                self.eeg(h, payload, vref, n, now)
                    .into_iter()
                    .map(|r| (Preset::Default, r)),
            );
        } else {
            log::trace!("received header: {}", h.pid);
        }
    }

    fn orientation(&self, h: &Header, payload: &[u8], now: f64) -> Option<Vec<f64>> {
        if !checksum_ok(payload) {
            return None;
        }
        let data = &payload[..payload.len() - 4];
        if !data.len().is_multiple_of(2) {
            log::warn!("Invalid payload size for Orn package: {}", data.len());
            return None;
        }
        let d = self.descr(Preset::Auxiliary);
        let mut row = vec![0.0; d.num_rows];
        for i in 0..data.len() / 2 {
            let mut v = f64::from(cast_16bit_to_int32_swap_order(&data[2 * i..]));
            let slot = if i < 3 {
                v *= 0.061;
                d.accel_channels.get(i)
            } else if i < 6 {
                v *= 8.750;
                d.gyro_channels.get(i - 3)
            } else {
                if i == 6 {
                    v = -v; // as Explorepy
                }
                v *= 1.52;
                d.magnetometer_channels.get(i - 6)
            };
            if let Some(&ch) = slot {
                row[ch] = v;
            }
        }
        row[d.timestamp_channel] = now;
        row[d.package_num_channel.expect("package_num_channel")] = f64::from(h.counter);
        Some(row)
    }

    fn eeg(
        &mut self,
        h: &Header,
        payload: &[u8],
        vref: f64,
        n_packages: usize,
        now: f64,
    ) -> Vec<Vec<f64>> {
        if !checksum_ok(payload) {
            return Vec::new();
        }
        let data = &payload[..payload.len() - 4];
        let d = self.descr(Preset::Default);
        if !data.len().is_multiple_of(n_packages) || !data.len().is_multiple_of(3) {
            log::warn!(
                "Invalid payload size for EEG package: {}, n_packages: {n_packages}",
                data.len()
            );
            return Vec::new();
        }
        let total_channels = d.eeg_channels.len() + 1;
        if !data.len().is_multiple_of(total_channels) {
            log::warn!(
                "Invalid payload size for num_eeg_channels: {}, {}",
                data.len(),
                d.eeg_channels.len()
            );
            return Vec::new();
        }
        let values: Vec<f64> = data
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| f64::from(cast_24bit_to_int32_swap_order(c)))
            .collect();
        let mut rows = Vec::new();
        // The first packet only sets the clock the next one interpolates from.
        if let Some(last) = self.last_eeg_timestamp {
            let step = (now - last) / n_packages as f64;
            let gain = 1.0e-6 * (2f64.powi(23) - 1.0) * 6.0;
            let other = d.other_channels[0];
            for i in 0..n_packages {
                let mut row = vec![0.0; d.num_rows];
                for j in 0..total_channels {
                    let Some(&v) = values.get(i * total_channels + j) else {
                        break;
                    };
                    if j == 0 {
                        row[other] = v;
                    } else {
                        row[d.eeg_channels[j - 1]] = v * vref / gain;
                    }
                }
                row[d.timestamp_channel] = last + step * (i + 1) as f64;
                row[d.package_num_channel.expect("package_num_channel")] = f64::from(h.counter);
                rows.push(row);
            }
        }
        self.last_eeg_timestamp = Some(now);
        rows
    }

    fn env(&self, h: &Header, payload: &[u8], now: f64) -> Option<Vec<f64>> {
        if !checksum_ok(payload) {
            return None;
        }
        let data = &payload[..payload.len() - 4];
        if data.len() < 5 {
            log::warn!("invalid size for env package: {}", data.len());
            return None;
        }
        let d = self.descr(Preset::Ancillary);
        let mut row = vec![0.0; d.num_rows];
        let battery_raw = u16::from_le_bytes([data[3], data[4]]);
        let battery = (16.8 / 6.8) * (1.8 / 2457.0) * f64::from(battery_raw);
        row[d.temperature_channels[0]] = f64::from(data[0]);
        row[d.battery_channel.expect("battery_channel")] = battery_percentage(battery);
        let light_raw = u16::from_le_bytes([data[1], data[2]]);
        row[d.other_channels[0]] = (1000.0 / 4095.0) * f64::from(light_raw);
        row[d.timestamp_channel] = now;
        row[d.package_num_channel.expect("package_num_channel")] = f64::from(h.counter);
        Some(row)
    }
}

/// The 14-byte command `config_board` sends for `config`, and the new
/// sampling rate if it sets one. Formats: `sampling_rate:<250|500|1000>`,
/// `test_signal:<0–255>`.
pub fn command_for(config: &str) -> Result<([u8; 14], Option<u32>)> {
    let mut cmd = [0u8; 14];
    cmd[0] = 0xA0; // pid
    cmd[2] = 10; // payload length
                 // The timestamp does not matter; Explorepy sends this one too.
    cmd[4..8].copy_from_slice(&[0x17, 0x15, 0xEC, 0x1E]);
    cmd[10..14].copy_from_slice(&FLETCHER);
    // `std::stoi`: a leading integer, the rest ignored.
    let leading_int = |s: &str| -> Option<i64> {
        let s = s.trim_start();
        let end = s
            .char_indices()
            .find(|&(i, c)| !(c.is_ascii_digit() || (i == 0 && (c == '-' || c == '+'))))
            .map_or(s.len(), |(i, _)| i);
        s[..end].parse().ok()
    };
    let mut found = false;
    let mut rate = None;
    const SPS: &str = "sampling_rate:";
    const TEST: &str = "test_signal:";
    if config.contains(SPS) {
        found = true;
        let value = config
            .get(SPS.len()..)
            .and_then(leading_int)
            .ok_or_else(|| Error::InvalidArguments(format!("format is '{SPS}value'")))?;
        cmd[8] = 0xA1;
        cmd[9] = match value {
            250 => 0x01,
            500 => 0x02,
            1000 => 0x03,
            _ => {
                return Err(Error::InvalidArguments(
                    "invalid sampling rate provided, possible values are 250, 500, 1000".into(),
                ))
            }
        };
        rate = Some(value as u32);
    }
    if config.contains(TEST) {
        found = true;
        let mask = config
            .get(TEST.len()..)
            .and_then(leading_int)
            .ok_or_else(|| Error::InvalidArguments(format!("format is '{TEST}value'")))?;
        if !(0..=255).contains(&mask) {
            return Err(Error::InvalidArguments(
                "invalid mask provided, should be between 1 and 255".into(),
            ));
        }
        cmd[8] = 0xAA;
        cmd[9] = mask as u8;
    }
    if !found {
        return Err(Error::InvalidArguments(
            "invalid config format, supported formats are sampling_rate:value and test_signal:value".into(),
        ));
    }
    Ok((cmd, rate))
}

/// The address of the paired device whose name contains `selector`.
async fn discover(selector: &str) -> Result<String> {
    let paired = bluetooth::paired_devices()
        .await
        .map_err(|e| Error::General(format!("failed to autodiscover device: {e:#}")))?;
    paired
        .into_iter()
        .find(|p| p.name.as_deref().is_some_and(|n| n.contains(selector)))
        .map(|p| p.address)
        .ok_or_else(|| Error::BoardNotReady("check that device paired and connected".into()))
}

#[derive(Debug, Default)]
struct FirstPacket {
    received: Mutex<bool>,
    cv: Condvar,
}

/// A Mentalab Explore / Explore+. `params.mac_address` is its Bluetooth
/// address (found among paired devices by name when empty); `params.ip_port`
/// the RFCOMM channel (5 when unset).
pub struct Explore {
    board: ExploreBoard,
    params: InputParams,
    buffers: Buffers,
    rt: tokio::runtime::Runtime,
    initialized: bool,
    link: Option<Rfcomm>,
    task: Option<tokio::task::JoinHandle<()>>,
    eeg_sampling_rate: u32,
}

impl Explore {
    pub fn new(board: ExploreBoard, params: InputParams) -> Self {
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .expect("tokio runtime");
        Self {
            board,
            params,
            buffers: Buffers::new(board.presets()),
            rt,
            initialized: false,
            link: None,
            task: None,
            eeg_sampling_rate: board.presets()[0].1.sampling_rate,
        }
    }

    pub fn board(&self) -> ExploreBoard {
        self.board
    }

    /// The EEG sampling rate: the descriptor's, until `config_board` sets
    /// another.
    pub fn sampling_rate(&self) -> u32 {
        self.eeg_sampling_rate
    }

    /// The device's Bluetooth address, once known.
    pub fn address(&self) -> &str {
        &self.params.mac_address
    }
}

impl Board for Explore {
    fn board_id(&self) -> i32 {
        self.board.board_id()
    }

    fn buffers(&self) -> &Buffers {
        &self.buffers
    }

    /// The EEG rate set with `sampling_rate:` for the default preset.
    fn get_board_sampling_rate(&self, preset: Preset) -> Result<u32> {
        if preset == Preset::Default {
            return Ok(self.eeg_sampling_rate);
        }
        self.descr(preset)
            .map(|d| d.sampling_rate)
            .ok_or_else(|| Error::InvalidArguments(format!("no preset {preset:?} for this board")))
    }

    fn is_prepared(&self) -> bool {
        self.initialized
    }

    fn prepare_session(&mut self) -> Result<()> {
        if self.initialized {
            log::info!("Session is already prepared");
            return Ok(());
        }
        if self.params.ip_port <= 0 {
            self.params.ip_port = i32::from(DEFAULT_CHANNEL);
        }
        log::info!("Use bluetooth port: {}", self.params.ip_port);
        if self.params.mac_address.is_empty() {
            log::warn!("mac address is not provided, trying to autodiscover device");
            self.params.mac_address = self.rt.block_on(discover(NAME_SELECTOR))?;
            log::info!("found device {}", self.params.mac_address);
        }
        self.initialized = true;
        Ok(())
    }

    /// Opens the RFCOMM link and waits up to 7 s for the first packet.
    fn start_stream(&mut self, buffer_size: usize, streamer_params: &str) -> Result<()> {
        if !self.initialized {
            return Err(Error::BoardNotCreated);
        }
        if self.link.is_some() {
            return Err(Error::StreamAlreadyRunning);
        }
        self.buffers.prepare(buffer_size, streamer_params)?;
        let channel = u8::try_from(self.params.ip_port).map_err(|_| {
            Error::InvalidArguments(format!("RFCOMM channel {}", self.params.ip_port))
        })?;
        let link = self
            .rt
            .block_on(bluetooth::open(&self.params.mac_address, channel))
            .map_err(|e| Error::BoardNotReady(format!("failed to open bt connection: {e:#}")))?;
        let mut incoming = link
            .incoming()
            .map_err(|e| Error::General(format!("{e:#}")))?;
        let first = Arc::new(FirstPacket::default());
        let first_task = Arc::clone(&first);
        let buffers = self.buffers.clone();
        let mut parser = Parser::new(self.board);
        self.task = Some(self.rt.spawn(async move {
            while let Some(bytes) = incoming.next().await {
                let rows = parser.push(&bytes, timestamp(), || {
                    let mut got = first_task.received.lock().expect("first lock");
                    if !*got {
                        *got = true;
                        first_task.cv.notify_all();
                        log::debug!("received first package");
                    }
                });
                for (preset, mut row) in rows {
                    buffers.push_package(&mut row, preset);
                }
            }
        }));
        self.link = Some(link);

        let got = first.received.lock().expect("first lock");
        let (got, _) = first
            .cv
            .wait_timeout_while(got, FIRST_PACKET_TIMEOUT, |g| !*g)
            .expect("first lock");
        if !*got {
            drop(got);
            log::error!("no data received in 7 sec, stopping thread");
            let _ = self.stop_stream();
            return Err(Error::BoardNotReady("no data received".into()));
        }
        Ok(())
    }

    fn stop_stream(&mut self) -> Result<()> {
        let link = self.link.take().ok_or(Error::StreamThreadNotRunning)?;
        if let Some(task) = self.task.take() {
            task.abort();
        }
        link.close();
        Ok(())
    }

    fn release_session(&mut self) -> Result<()> {
        if self.initialized {
            let _ = self.stop_stream();
            self.buffers.free();
        }
        self.initialized = false;
        Ok(())
    }

    /// `sampling_rate:<250|500|1000>` or `test_signal:<mask>`, sent as the
    /// device's 14-byte command. The link has to be open (streaming).
    fn config_board(&mut self, config: &str) -> Result<String> {
        let (cmd, rate) = command_for(config)?;
        log::info!("sending command {cmd:?} to device");
        let link = self
            .link
            .as_ref()
            .ok_or_else(|| Error::BoardWrite("bluetooth link is not open".into()))?;
        link.send(&cmd)
            .map_err(|e| Error::BoardWrite(format!("failed to config device: {e:#}")))?;
        if let Some(rate) = rate {
            self.eeg_sampling_rate = rate;
        }
        Ok(String::new())
    }
}

impl Drop for Explore {
    fn drop(&mut self) {
        let _ = self.release_session();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet(pid: u8, counter: u8, data: &[u8]) -> Vec<u8> {
        let size = (data.len() + 4 + 4) as u16;
        let mut p = vec![pid, counter];
        p.extend_from_slice(&size.to_le_bytes());
        p.extend_from_slice(&[0; 4]);
        p.extend_from_slice(data);
        p.extend_from_slice(&FLETCHER);
        p
    }

    fn eeg_payload(channels: usize, samples: usize) -> Vec<u8> {
        let mut d = Vec::new();
        for s in 0..samples {
            d.extend_from_slice(&[s as u8, 0, 0]); // status
            for _ in 0..channels {
                d.extend_from_slice(&[0xFF, 0xFF, 0xFF]); // -1, little-endian
            }
        }
        d
    }

    #[test]
    fn eeg_first_packet_only_sets_the_clock() {
        let mut p = Parser::new(ExploreBoard::Explore4);
        let pkt = packet(0x94, 7, &eeg_payload(4, 4));
        let mut headers = 0;
        assert!(p.push(&pkt, 10.0, || headers += 1).is_empty());
        let rows = p.push(&pkt, 11.0, || headers += 1);
        assert_eq!(headers, 2);
        assert_eq!(rows.len(), 4);
        let (preset, r) = &rows[0];
        assert_eq!(*preset, Preset::Default);
        let gain = 1.0e-6 * (2f64.powi(23) - 1.0) * 6.0;
        assert_eq!(r[1], -2.4 / gain);
        assert_eq!(r[5], 0.0); // status of sample 0
        assert_eq!(rows[3].1[5], 3.0);
        assert_eq!(r[6], 10.25);
        assert_eq!(rows[3].1[6], 11.0);
        assert_eq!(r[0], 7.0);
    }

    #[test]
    fn split_and_bad_checksum() {
        let mut p = Parser::new(ExploreBoard::Explore8);
        let mut orn = packet(
            0x0D,
            1,
            &[1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0, 7, 0, 8, 0, 9, 0],
        );
        let tail = orn.split_off(10);
        assert!(p.push(&orn, 1.0, || {}).is_empty());
        let rows = p.push(&tail, 1.0, || {});
        assert_eq!(rows.len(), 1);
        let (preset, r) = &rows[0];
        assert_eq!(*preset, Preset::Auxiliary);
        assert_eq!(r[1], 0.061);
        assert_eq!(r[4], 4.0 * 8.75);
        assert_eq!(r[7], -7.0 * 1.52);
        assert_eq!(r[9], 9.0 * 1.52);
        let mut bad = packet(0x0D, 1, &[0; 18]);
        let n = bad.len();
        bad[n - 1] = 0;
        assert!(p.push(&bad, 1.0, || {}).is_empty());
    }

    #[test]
    fn env() {
        let mut p = Parser::new(ExploreBoard::Explore4);
        let rows = p.push(&packet(0x13, 2, &[25, 0xFF, 0x0F, 0x80, 0x0C]), 5.0, || {});
        let (preset, r) = &rows[0];
        assert_eq!(*preset, Preset::Ancillary);
        assert_eq!(r[1], 25.0);
        assert_eq!(r[3], 1000.0);
        let v = (16.8 / 6.8) * (1.8 / 2457.0) * f64::from(0x0C80u16);
        assert_eq!(r[2], battery_percentage(v));
    }

    #[test]
    fn commands() {
        let (cmd, rate) = command_for("sampling_rate:500").unwrap();
        assert_eq!(rate, Some(500));
        assert_eq!(
            &cmd[..],
            &[0xA0, 0, 10, 0, 0x17, 0x15, 0xEC, 0x1E, 0xA1, 0x02, 0xAF, 0xBE, 0xAD, 0xDE]
        );
        let (cmd, rate) = command_for("test_signal:3").unwrap();
        assert_eq!((cmd[8], cmd[9], rate), (0xAA, 3, None));
        assert!(command_for("sampling_rate:300").is_err());
        assert!(command_for("channels:3").is_err());
    }

    #[test]
    fn battery() {
        assert_eq!(battery_percentage(3.0), 1.0);
        assert_eq!(battery_percentage(4.3), 100.0);
        assert!((battery_percentage(3.85) - 50.0).abs() < 1e-9);
    }
}
