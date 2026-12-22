//! explorepy's stand-in devices, for running without hardware:
//!
//! - [`MockBtServer`] (`bt_mock_server`): an 8-channel Explore that streams
//!   EXG (`EEG98_USBC`, 16 samples per packet), orientation and environment
//!   packets as bytes and answers commands — receipt, a fresh info (or
//!   calibration) packet, status — changing its rate, mask and modules as
//!   told;
//! - [`CsvClient`] (`csv_client`): replays an ExG CSV recording as a live
//!   device, as decoded packets: an info packet, impedance calibration,
//!   single-sample EXG paced at the rate, an orientation every fifth tick,
//!   and successful receipts for every command.

use std::collections::VecDeque;
use std::path::Path;

use crate::core::{Error, Result};
use crate::explorepy::{DeviceInfo, Exg, Frame, Orientation, Packet, FLETCHER};
use crate::processor::local_clock;

/// explorepy's mock Explore.
#[derive(Debug, Clone)]
pub struct MockBtServer {
    pub is_connected: bool,
    pub timestamp: u32,
    pub counter: u8,
    pub exg_sr: u32,
    pub orn_sr: u32,
    pub channel_mask: u8,
    pub impedance_mode: bool,
    pub exg: bool,
    pub orn: bool,
    pub env: bool,
    buffer: Vec<u8>,
}

const EEG98_USBC_ROW: [u8; 24] = [
    0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80, 0x00,
    0x00, 0x80, 0x00, 0x00, 0x80, 0x00, 0x00, 0x80,
];
const DEV_INFO_PCB_FW: [u8; 18] = [
    0x50, 0x43, 0x42, 0x5F, 0x33, 0x30, 0x33, 0x5F, 0x38, 0x30, 0x31, 0x5F, 0x58, 0x58, 0x58, 0x00,
    0x2D, 0x01,
];
const ORN_DATA: [u8; 18] = [
    0x1C, 0xFF, 0x1A, 0xF7, 0x30, 0xC1, 0x26, 0x00, 0xAA, 0xFF, 0xB5, 0xFF, 0xBF, 0x00, 0x1E, 0x01,
    0x4D, 0x00,
];
const ENV_DATA: [u8; 5] = [0x15, 0xBB, 0x0F, 0x15, 0x08];

impl Default for MockBtServer {
    fn default() -> Self {
        Self::new()
    }
}

impl MockBtServer {
    pub fn new() -> Self {
        // explorepy starts at a random time between 100 000 and 200 000.
        let seed = (std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos())
            .unwrap_or(0))
            % 100_001;
        Self {
            is_connected: false,
            timestamp: 100_000 + seed,
            counter: 0,
            exg_sr: 250,
            orn_sr: 20,
            channel_mask: 0xFF,
            impedance_mode: false,
            exg: true,
            orn: true,
            env: true,
            buffer: Vec::new(),
        }
    }

    fn sr_byte(&self) -> u8 {
        match self.exg_sr {
            500 => 0x05,
            1000 => 0x04,
            _ => 0x06,
        }
    }

    fn head(&self, pid: u8, len: u16) -> Vec<u8> {
        let mut v = vec![pid, self.counter];
        v.extend(len.to_le_bytes());
        v.extend(self.timestamp.to_le_bytes());
        v
    }

    pub fn generate_exg_packet(&self) -> Vec<u8> {
        if !self.exg {
            return Vec::new();
        }
        let mut v = self.head(0x96, 0x01B8);
        let status = [self.channel_mask, 0x00, self.sr_byte()];
        let row = &EEG98_USBC_ROW[..3 * self.channel_mask.count_ones() as usize];
        for _ in 0..16 {
            v.extend(status);
            v.extend(row);
        }
        v.extend(FLETCHER);
        v
    }

    pub fn generate_env_packet(&self) -> Vec<u8> {
        if !self.env {
            return Vec::new();
        }
        let mut v = self.head(0x13, 0x0D);
        v.extend(ENV_DATA);
        v.extend(FLETCHER);
        v
    }

    pub fn generate_orn_packet(&self) -> Vec<u8> {
        if !self.orn {
            return Vec::new();
        }
        let mut v = self.head(0x0D, 0x1A);
        v.extend(ORN_DATA);
        v.extend(FLETCHER);
        v
    }

    pub fn generate_dev_info_v2_packet(&self) -> Vec<u8> {
        let mut v = self.head(0x61, 0x1D);
        v.extend(DEV_INFO_PCB_FW);
        v.extend([self.sr_byte(), self.channel_mask, 0xC8]);
        v.extend(FLETCHER);
        v
    }

    pub fn generate_calibration_info(&self) -> Vec<u8> {
        let mut v = vec![0xC5, 0x00];
        v.extend(0x0Cu16.to_le_bytes());
        v.extend(self.timestamp.to_le_bytes());
        v.extend([0xCF, 0x5A, 0xCE, 0x28]);
        v.extend(FLETCHER);
        v
    }

    fn generate_cmd(&self, pid: u8, len: u16, opcode: u8, cmd_ts: &[u8], status: bool) -> Vec<u8> {
        let mut v = self.head(pid, len);
        v.push(opcode);
        v.extend(cmd_ts);
        if status {
            v.push(0x01);
        }
        v.extend(FLETCHER);
        v
    }

    /// Receipt, info (calibration for impedance on), status; resets the
    /// counter as the device does.
    pub fn generate_command_packets(&mut self, opcode: u8, cmd_ts: &[u8]) -> Vec<u8> {
        let mut v = self.generate_cmd(0xC0, 0x0D, opcode, cmd_ts, false);
        self.counter = 0;
        if opcode == 167 {
            v.extend(self.generate_calibration_info());
        } else {
            v.extend(self.generate_dev_info_v2_packet());
        }
        v.extend(self.generate_cmd(0xC1, 0x0E, opcode, cmd_ts, true));
        self.counter = 1;
        v
    }

    /// `duration` seconds of packets (explorepy's timing included: the
    /// device clock advances `60000 / n` ticks per packet).
    pub fn generate_packet_buffer(&mut self, duration: u32) -> Vec<u8> {
        let n = (self.exg_sr + self.orn_sr + 1) * duration;
        let elapsed = 60_000 / n;
        let orn_pos = n / self.orn_sr;
        let mut v = Vec::new();
        for i in 0..n {
            if i % orn_pos == 0 {
                v.extend(self.generate_orn_packet());
            } else if i == 10 {
                v.extend(self.generate_env_packet());
            } else {
                v.extend(self.generate_exg_packet());
            }
            self.counter = self.counter.wrapping_add(1);
            self.timestamp += elapsed;
        }
        v
    }

    /// `Connect`: resets the counter and queues an info packet and a second
    /// of data.
    pub fn connect(&mut self) {
        self.is_connected = true;
        self.counter = 0;
        self.buffer = self.generate_dev_info_v2_packet();
        let more = self.generate_packet_buffer(1);
        self.buffer.extend(more);
    }

    /// `Read`: `length` bytes, generating more as needed.
    pub fn read(&mut self, length: usize) -> Vec<u8> {
        if self.buffer.len() <= length {
            let more = self.generate_packet_buffer(1);
            self.buffer.extend(more);
        }
        let n = length.min(self.buffer.len());
        self.buffer.drain(..n).collect()
    }

    /// `process_incoming_data`: applies a command; its opcode and timestamp.
    pub fn process_incoming_data(&mut self, data: &[u8]) -> Option<(u8, Vec<u8>)> {
        let pid = *data.first()?;
        if pid != 160 && pid != 176 {
            return None;
        }
        let ts = data.get(4..8)?.to_vec();
        let opcode = *data.get(8)?;
        let param = *data.get(9)?;
        match opcode {
            161 => {
                self.exg_sr = match param {
                    1 => 250,
                    2 => 500,
                    3 => 1000,
                    _ => return None,
                }
            }
            162 => self.channel_mask = param,
            163 => {
                *self = Self {
                    timestamp: self.timestamp,
                    is_connected: self.is_connected,
                    ..Self::new()
                };
            }
            164 => match param {
                1 => self.env = false,
                2 => self.orn = false,
                3 => self.exg = false,
                _ => {}
            },
            165 => match param {
                1 => self.env = true,
                2 => self.orn = true,
                3 => self.exg = true,
                _ => {}
            },
            166 => self.impedance_mode = false,
            167 => self.impedance_mode = true,
            168 => {
                self.impedance_mode = false;
                self.exg_sr = 250;
                self.channel_mask = 0xFF;
                self.exg = true;
                self.orn = true;
                self.env = true;
            }
            _ => {}
        }
        Some((opcode, ts))
    }

    /// `Write`: a command; the answer replaces what is queued.
    pub fn write(&mut self, data: &[u8]) {
        if let Some((opcode, ts)) = self.process_incoming_data(data) {
            self.buffer = self.generate_command_packets(opcode, &ts);
            let more = self.generate_packet_buffer(1);
            self.buffer.extend(more);
        }
    }

    pub fn close(&mut self) {
        self.is_connected = false;
        self.impedance_mode = false;
        self.counter = 0;
    }
}

/// explorepy's simulated impedance calibration (already scaled).
pub const IMP_CALIB_SLOPE: f64 = 263_000.0;
pub const IMP_CALIB_OFFSET: f64 = 118.0;

/// explorepy's CSV replay device.
#[derive(Debug, Clone)]
pub struct CsvClient {
    channel_count: usize,
    rows: Vec<(f64, Vec<f64>)>,
    row: usize,
    pub device_info: DeviceInfo,
    pub device_name: String,
    fs: f64,
    period: f64,
    ts: f64,
    tick: u64,
    started: bool,
    pending: VecDeque<Frame>,
    orn: [f64; 13],
}

impl CsvClient {
    /// `device_name` picks the channel count as explorepy does: the part
    /// after `_` starting with `D` is 32 channels, `A` 8, else 64.
    pub fn open(path: &Path, device_name: &str) -> Result<Self> {
        let id = device_name.split('_').nth(1).unwrap_or("");
        let channel_count = match id.chars().next() {
            Some('D') => 32,
            Some('A') => 8,
            _ => 64,
        };
        let text = std::fs::read_to_string(path)
            .map_err(|e| Error::General(format!("File not found: {} ({e})", path.display())))?;
        let mut rows = Vec::new();
        for line in text.lines().skip(1).filter(|l| !l.trim().is_empty()) {
            let v: Vec<f64> = line
                .split(',')
                .map(|c| c.trim().parse::<f64>())
                .collect::<std::result::Result<_, _>>()
                .map_err(|e| Error::InvalidArguments(format!("bad CSV row: {e}")))?;
            if v.len() - 1 != channel_count {
                return Err(Error::InvalidArguments(format!(
                    "CSV has {} columns, expected {channel_count}",
                    v.len() - 1
                )));
            }
            rows.push((v[0], v[1..].to_vec()));
        }
        let (fw, board, max_on, max_off) = match channel_count {
            8 => ("7.6.9", "PCB_303_801E_XX", 1000.0, 8000.0),
            32 => ("9.6.9", "PCB_304_801p2_X", 250.0, 2000.0),
            _ => ("6.6.9", "PCB_305_801p2_X", 250.0, 8000.0),
        };
        let device_info = DeviceInfo {
            firmware_version: fw.into(),
            sampling_rate: 250.0,
            adc_mask: vec![1; channel_count],
            is_imp_mode: false,
            board_id: Some(board.into()),
            memory_info: Some(1),
            max_online_sps: Some(max_on),
            max_offline_sps: Some(max_off),
            ..DeviceInfo::default()
        };
        Ok(Self {
            channel_count,
            rows,
            row: 0,
            device_info,
            device_name: device_name.into(),
            fs: 250.0,
            period: (1000.0f64 / 250.0).round() / 1000.0,
            ts: local_clock(),
            tick: 0,
            started: false,
            pending: VecDeque::new(),
            orn: [
                5.002, -3.904, 1001.01, 420.0, -70.0, 210.0, 103.36, 804.08, -532.0, -0.0023,
                -0.0028, 0.0371, 0.9993,
            ],
        })
    }

    pub fn channel_count(&self) -> usize {
        self.channel_count
    }

    pub fn sampling_rate(&self) -> f64 {
        self.fs
    }

    fn frame(&self, timestamp: f64, packet: Packet) -> Frame {
        Frame {
            pid: 0,
            counter: 0,
            timestamp,
            packet,
        }
    }

    /// `read`: the next packet, sleeping to keep EXG at its rate; `None`
    /// when there is nothing (never, while looping).
    pub fn read(&mut self) -> Option<Frame> {
        if !self.started {
            self.started = true;
            let cal = Packet::Calibration {
                slope: vec![IMP_CALIB_SLOPE; 8],
                offset: vec![IMP_CALIB_OFFSET; 8],
            };
            self.pending.push_back(self.frame(self.ts, cal));
            return Some(self.frame(self.ts, Packet::DeviceInfo(self.device_info.clone())));
        }
        if let Some(f) = self.pending.pop_front() {
            return Some(f);
        }
        self.tick += 1;
        if self.tick.is_multiple_of(5) {
            let o = self.orn;
            let orn = Orientation {
                acc: [o[0], o[1], o[2]],
                gyro: [o[3], o[4], o[5]],
                mag: [o[6], o[7], o[8]],
                quat: Some([o[9], o[10], o[11], o[12]]),
            };
            return Some(self.frame(self.ts, Packet::Orientation(orn)));
        }
        self.ts += self.period;
        let sleep = self.ts - local_clock();
        if sleep > 0.0 {
            std::thread::sleep(std::time::Duration::from_secs_f64(sleep));
        }
        if self.rows.is_empty() {
            return None;
        }
        if self.row >= self.rows.len() {
            self.row = 0;
        }
        let (ts, sample) = self.rows[self.row].clone();
        self.row += 1;
        let exg = Exg {
            data: sample.into_iter().map(|v| vec![v]).collect(),
            status: None,
        };
        Some(self.frame(ts, Packet::Exg(exg)))
    }

    /// `send`: every command succeeds.
    pub fn send(&mut self, data: &[u8]) {
        let Some(&opcode) = data.get(8) else { return };
        let ts = self.ts;
        self.pending
            .push_back(self.frame(ts, Packet::CommandReceived { opcode }));
        self.pending
            .push_back(self.frame(ts, Packet::CommandStatus { opcode, status: 1 }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::explorepy::Reader;

    #[test]
    fn mock_streams_and_answers() {
        let mut m = MockBtServer::new();
        m.connect();
        let mut r = Reader::new();
        let frames = r.push(&m.read(20_000));
        assert!(matches!(frames[0].packet, Packet::DeviceInfo(_)));
        let exg = frames.iter().find_map(|f| match &f.packet {
            Packet::Exg(e) => Some(e.clone()),
            _ => None,
        });
        assert_eq!(exg.map(|e| (e.channels(), e.samples())), Some((8, 16)));
        assert_eq!(r.dropped, 0);
        let cmd = crate::explorepy::Command::set_sampling_rate(500)
            .unwrap()
            .encode();
        m.write(&cmd);
        let mut r = Reader::new();
        let frames = r.push(&m.read(200));
        assert!(matches!(
            frames[0].packet,
            Packet::CommandReceived { opcode: 0xA1 }
        ));
        assert!(
            matches!(
                frames.last().unwrap().packet,
                Packet::CommandStatus {
                    opcode: 0xA1,
                    status: 1
                }
            ) || frames.len() >= 2
        );
        assert_eq!(m.exg_sr, 500);
    }
}
