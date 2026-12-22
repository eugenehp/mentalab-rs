//! The Explore Pro protocol, ported from Mentalab's explorepy (MIT): packets, the stream framing,
//! commands, device information and impedance measurement.
//!
//! explorepy 4 speaks to Explore Pro devices over Bluetooth LE and USB; the
//! byte stream is the same on both. Each packet is a header — packet id,
//! counter, `u16` LE payload length, then a `u32` LE device timestamp (or a
//! `u64` one when the first packet of the session is a hypersync or
//! binary-time info packet) in units of 10 µs — followed by the payload, whose
//! last four bytes are the `AF BE AD DE` end marker (`FF FF FF FF` for host
//! timestamps). A packet that fails to parse is dropped and the reader skips
//! to the next end marker.

use std::time::{SystemTime, UNIX_EPOCH};

use crate::filters::{ptp, Band, Filter};

/// The end marker ("fletcher") of a packet.
pub const FLETCHER: [u8; 4] = [0xAF, 0xBE, 0xAD, 0xDE];
/// explorepy's `TIMESTAMP_SCALE_BLE`: device ticks per second.
pub const TIMESTAMP_SCALE: f64 = 100_000.0;
/// The largest payload length explorepy accepts.
pub const MAX_PAYLOAD: usize = 550;
/// explorepy's `GAIN`: `EXG_UNIT * 8388607 * 6`.
pub const GAIN: f64 = 1e-6 * 8_388_607.0 * 6.0;

/// Packet ids (`PACKET_ID`).
pub mod pid {
    pub const ORN_V1: u8 = 13;
    pub const ORN_V2: u8 = 14;
    pub const ENV: u8 = 19;
    pub const TS: u8 = 27;
    pub const DISCONNECT: u8 = 111;
    pub const INFO_BLE: u8 = 98;
    pub const INFO_HYP: u8 = 99;
    pub const INFO_TIME_CMD: u8 = 100;
    pub const INFO_V2: u8 = 97;
    pub const INFO: u8 = 96;
    pub const EEG94: u8 = 144;
    pub const EEG98: u8 = 146;
    pub const EEG32: u8 = 148;
    pub const EEG98_USBC: u8 = 150;
    pub const EEG98_BLE: u8 = 151;
    pub const EEG32_BLE: u8 = 152;
    pub const EEG16_BLE: u8 = 153;
    pub const EEG64_BLE: u8 = 154;
    pub const EEG99: u8 = 62;
    pub const EEG94R: u8 = 208;
    pub const EEG98R: u8 = 210;
    pub const CMDRCV: u8 = 192;
    pub const CMDSTAT: u8 = 193;
    pub const PUSHMARKER: u8 = 194;
    pub const CALIBINFO: u8 = 195;
    pub const CALIBINFO_PRO: u8 = 196;
    pub const CALIBINFO_USBC: u8 = 197;
    pub const TRIGGER_OUT: u8 = 177;
    pub const TRIGGER_IN: u8 = 178;
    pub const VERSION_INFO: u8 = 199;
}

/// `np.round(x, decimals)`: half to even.
fn np_round(x: f64, decimals: i32) -> f64 {
    let m = 10f64.powi(decimals);
    (x * m).round_ties_even() / m
}

/// A packet that does not parse (explorepy's `FletcherError`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BadPacket(pub String);

type Parsed<T> = std::result::Result<T, BadPacket>;

fn bad<T>(why: impl Into<String>) -> Parsed<T> {
    Err(BadPacket(why.into()))
}

fn u16le(b: &[u8], at: usize) -> Parsed<u16> {
    b.get(at..at + 2)
        .map(|s| u16::from_le_bytes([s[0], s[1]]))
        .ok_or_else(|| BadPacket("short packet".into()))
}

/// Device information (`DeviceInfo.get_info()` and its variants).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DeviceInfo {
    /// Digits of the firmware number joined by dots, e.g. `7.1.8`.
    pub firmware_version: String,
    pub sampling_rate: f64,
    /// The ADC mask, most significant bit first (8 entries), as explorepy.
    pub adc_mask: Vec<u8>,
    pub is_imp_mode: bool,
    /// Explore+ and Pro: the PCB id.
    pub board_id: Option<String>,
    pub memory_info: Option<u8>,
    /// Pro (BLE info): the highest rates streaming / recording to memory.
    pub max_online_sps: Option<f64>,
    pub max_offline_sps: Option<f64>,
    /// Info packet 99 or 100.
    pub is_hypersync: bool,
    /// Info packet 100: the device wants the time for its recordings
    /// (explorepy sends it on connect).
    pub time_cmd: bool,
}

impl DeviceInfo {
    fn base(b: &[u8]) -> Parsed<Self> {
        if b.len() < 4 {
            return bad("short info packet");
        }
        let fw = u16le(b, 0)?.to_string();
        let digits: Vec<String> = fw.chars().map(String::from).collect();
        Ok(Self {
            firmware_version: digits.join("."),
            sampling_rate: (16000.0 / 2f64.powi(i32::from(b[2]))).trunc(),
            adc_mask: (0..8).rev().map(|i| (b[3] >> i) & 1).collect(),
            ..Self::default()
        })
    }

    fn parse(pid: u8, b: &[u8]) -> Parsed<Self> {
        match pid {
            pid::INFO => Self::base(b),
            _ => {
                if b.len() < 21 {
                    return bad("short info packet");
                }
                let mut info = Self::base(&b[16..])?;
                info.board_id = Some(String::from_utf8_lossy(&b[..15]).replace('\u{FFFD}', ""));
                let memory = b[20];
                info.memory_info = Some(memory);
                if pid != pid::INFO_V2 {
                    let sps = *b
                        .get(21)
                        .ok_or_else(|| BadPacket("short info packet".into()))?;
                    let rate = |nibble: u8| 250.0 * 2f64.powi(6 - i32::from(nibble));
                    info.max_online_sps = Some(rate(sps & 0x0F));
                    info.max_offline_sps = Some(rate(sps >> 4));
                    info.is_imp_mode = memory == 3;
                    info.is_hypersync = pid == pid::INFO_HYP || pid == pid::INFO_TIME_CMD;
                    info.time_cmd = pid == pid::INFO_TIME_CMD;
                }
                Ok(info)
            }
        }
    }

    /// The device's EXG channel count: by firmware major (`7` → 8, `8` → 16,
    /// `9` → 32, `4` → 64), else by PCB id, as explorepy's settings manager.
    pub fn channel_count(&self) -> Option<usize> {
        let by_fw = match self.firmware_version.split('.').next() {
            Some("7") => Some(8),
            Some("8") => Some(16),
            Some("9") => Some(32),
            Some("4") => Some(64),
            _ => None,
        };
        by_fw.or_else(|| match self.board_id.as_deref()? {
            "PCB_304_801_XXX" | "PCB_304_801p2_X" => Some(32),
            "PCB_305_801_XXX" | "PCB_304_891p2_X" => Some(16),
            "PCB_303_801E_XX" => Some(8),
            "PCB_305_801p2_X" => Some(64),
            _ => None,
        })
    }

    /// Orientation channels explorepy records: 13 (with the quaternion) or 9,
    /// by its `get_orn_chan_len` — which builds the number from the last
    /// three characters of the version with Python's string repetition.
    pub fn orientation_channel_count(&self) -> usize {
        let fw = &self.firmware_version;
        let tail: String = fw
            .chars()
            .rev()
            .take(3)
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect();
        let parts: Vec<&str> = tail.split('.').collect();
        let n = match parts.as_slice() {
            [a, b, ..] => format!("{}{}", a.repeat(10), b).parse::<u128>().ok(),
            _ => None,
        };
        if n.is_some_and(|n| n >= 7) {
            13
        } else {
            9
        }
    }
}

/// An EXG packet's samples: `data[channel][sample]`, in µV rounded to two
/// decimals, and for non-BLE packets the ADS status of each sample.
#[derive(Debug, Clone, PartialEq)]
pub struct Exg {
    pub data: Vec<Vec<f64>>,
    pub status: Option<Vec<i64>>,
}

/// explorepy's BLE channel order: each bank of 8 reversed.
const BLE_CHANNEL_ORDER: [usize; 64] = {
    let mut order = [0; 64];
    let mut i = 0;
    while i < 64 {
        order[i] = (i / 8) * 8 + 7 - i % 8;
        i += 1;
    }
    order
};

fn int24(b: &[u8], big_endian: bool) -> i32 {
    let v = if big_endian {
        (i32::from(b[0]) << 16) | (i32::from(b[1]) << 8) | i32::from(b[2])
    } else {
        i32::from(b[0]) | (i32::from(b[1]) << 8) | (i32::from(b[2]) << 16)
    };
    if v >= 0x80_0000 {
        v - 0x100_0000
    } else {
        v
    }
}

impl Exg {
    fn parse(pid: u8, b: &[u8]) -> Parsed<Self> {
        let (v_ref, n_packet, ble) = match pid {
            pid::EEG94 | pid::EEG94R => (2.4, 33, false),
            pid::EEG98 | pid::EEG98R | pid::EEG98_USBC | pid::EEG32 => {
                (2.4, if pid == pid::EEG32 { 4 } else { 16 }, false)
            }
            pid::EEG99 => (4.5, 16, false),
            pid::EEG98_BLE | pid::EEG32_BLE | pid::EEG16_BLE | pid::EEG64_BLE => (2.4, 1, true),
            _ => return bad("not an EXG packet"),
        };
        if !b.len().is_multiple_of(3) {
            return bad("Packet length error!");
        }
        let values: Vec<i32> = b.as_chunks::<3>().0.iter().map(|c| int24(c, ble)).collect();
        if values.is_empty() || !values.len().is_multiple_of(n_packet) {
            return bad("cannot reshape EXG packet");
        }
        let rows = values.len() / n_packet;
        // reshape((n_packet, -1)).T: row r = channel r, column s = sample s.
        let column = |r: usize| -> Vec<f64> {
            (0..n_packet)
                .map(|s| f64::from(values[s * rows + r]))
                .collect()
        };
        let scaled = |r: usize| -> Vec<f64> {
            column(r)
                .into_iter()
                .map(|x| np_round(x * v_ref / GAIN, 2))
                .collect()
        };
        if ble {
            let data: Vec<Vec<f64>> = (0..rows).map(scaled).collect();
            if rows > BLE_CHANNEL_ORDER.len() {
                return bad("too many channels");
            }
            let data = BLE_CHANNEL_ORDER[..rows]
                .iter()
                .map(|&i| data[i].clone())
                .collect();
            Ok(Self { data, status: None })
        } else {
            let status = column(0).into_iter().map(|x| x as i64).collect();
            let data = (1..rows).map(scaled).collect();
            Ok(Self {
                data,
                status: Some(status),
            })
        }
    }

    pub fn channels(&self) -> usize {
        self.data.len()
    }

    pub fn samples(&self) -> usize {
        self.data.first().map_or(0, Vec::len)
    }
}

/// Orientation: accelerometer (mg), gyroscope (mdps), magnetometer (mgauss),
/// and on version 2 packets the quaternion.
#[derive(Debug, Clone, PartialEq)]
pub struct Orientation {
    pub acc: [f64; 3],
    pub gyro: [f64; 3],
    pub mag: [f64; 3],
    pub quat: Option<[f64; 4]>,
}

impl Orientation {
    fn parse(pid: u8, b: &[u8]) -> Parsed<Self> {
        let v2 = pid == pid::ORN_V2;
        let n16 = if v2 { 9 } else { b.len() / 2 };
        if b.len() < 18 || (!v2 && !b.len().is_multiple_of(2)) || (v2 && b.len() < 34) {
            return bad("bad orientation packet");
        }
        let d: Vec<f64> = (0..n16)
            .map(|i| f64::from(i16::from_le_bytes([b[2 * i], b[2 * i + 1]])))
            .collect();
        let (ka, kg) = if v2 { (0.122, 70.0) } else { (0.061, 8.750) };
        let quat = v2.then(|| {
            let f = |i: usize| {
                f64::from(f32::from_le_bytes([
                    b[18 + 4 * i],
                    b[19 + 4 * i],
                    b[20 + 4 * i],
                    b[21 + 4 * i],
                ]))
            };
            [f(0), f(1), f(2), f(3)]
        });
        Ok(Self {
            acc: [ka * d[0], ka * d[1], ka * d[2]],
            gyro: [kg * d[3], kg * d[4], kg * d[5]],
            mag: [-1.52 * d[6], 1.52 * d[7], 1.52 * d[8]],
            quat,
        })
    }
}

/// Environment: temperature (°C), light (lux), battery (V and %).
#[derive(Debug, Clone, PartialEq)]
pub struct Environment {
    pub temperature: f64,
    pub light: f64,
    pub battery: f64,
    pub battery_percentage: f64,
}

impl Environment {
    fn parse(b: &[u8]) -> Parsed<Self> {
        if b.len() < 5 {
            return bad("short environment packet");
        }
        let battery = (16.8 / 6.8) * (1.8 / 2457.0) * f64::from(u16le(b, 3)?);
        let percent = (((battery - 3.45) / (4.1 - 3.45)) * 100.0).trunc();
        Ok(Self {
            temperature: f64::from(b[0]),
            light: (1000.0 / 4095.0) * f64::from(u16le(b, 1)?),
            battery,
            battery_percentage: percent.clamp(0.0, 100.0),
        })
    }
}

/// Where a device event came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkerKind {
    /// The device's button (`pb_`).
    PushButton,
    /// A trigger into the device (`in_`).
    TriggerIn,
    /// A trigger out of the device (`out_`).
    TriggerOut,
    /// Set by the host (`sw_`).
    Software,
    /// Set by the host for an external source, e.g. LSL (`lsl_`).
    External,
}

impl MarkerKind {
    pub fn prefix(self) -> &'static str {
        match self {
            Self::PushButton => "pb_",
            Self::TriggerIn => "in_",
            Self::TriggerOut => "out_",
            Self::Software => "sw_",
            Self::External => "lsl_",
        }
    }
}

/// A packet, decoded.
#[derive(Debug, Clone, PartialEq)]
pub enum Packet {
    Exg(Exg),
    Orientation(Orientation),
    Environment(Environment),
    /// A host timestamp echoed by the device.
    TimeStamp(u64),
    Disconnect,
    DeviceInfo(DeviceInfo),
    /// The device received the command with this opcode.
    CommandReceived {
        opcode: u8,
    },
    /// The device executed it, with this status.
    CommandStatus {
        opcode: u8,
        status: u8,
    },
    Marker {
        kind: MarkerKind,
        code: u16,
        mac: Option<u16>,
    },
    /// Impedance calibration: per ADC, slope and offset.
    Calibration {
        slope: Vec<f64>,
        offset: Vec<f64>,
    },
    VersionInfo(String),
}

impl Packet {
    /// Decodes `payload` (end marker included) of packet `pid`.
    pub fn parse(pid: u8, payload: &[u8]) -> Parsed<Self> {
        if payload.len() < 4 {
            return bad("no end marker");
        }
        let (b, end) = payload.split_at(payload.len() - 4);
        let want: &[u8] = if pid == pid::TS {
            &[0xFF; 4]
        } else {
            &FLETCHER
        };
        let packet = match pid {
            pid::ORN_V1 | pid::ORN_V2 => Self::Orientation(Orientation::parse(pid, b)?),
            pid::ENV => Self::Environment(Environment::parse(b)?),
            pid::TS => {
                let raw: [u8; 8] = b
                    .get(..8)
                    .and_then(|s| s.try_into().ok())
                    .ok_or_else(|| BadPacket("short ts".into()))?;
                Self::TimeStamp(u64::from_le_bytes(raw))
            }
            pid::DISCONNECT => Self::Disconnect,
            pid::INFO | pid::INFO_V2 | pid::INFO_BLE | pid::INFO_HYP | pid::INFO_TIME_CMD => {
                Self::DeviceInfo(DeviceInfo::parse(pid, b)?)
            }
            pid::EEG94
            | pid::EEG98
            | pid::EEG99
            | pid::EEG94R
            | pid::EEG98R
            | pid::EEG98_USBC
            | pid::EEG98_BLE
            | pid::EEG32_BLE
            | pid::EEG16_BLE
            | pid::EEG64_BLE
            | pid::EEG32 => Self::Exg(Exg::parse(pid, b)?),
            pid::CMDRCV => Self::CommandReceived {
                opcode: *b.first().ok_or_else(|| BadPacket("empty".into()))?,
            },
            pid::CMDSTAT => {
                if b.len() < 6 {
                    return bad("short command status");
                }
                Self::CommandStatus {
                    opcode: b[0],
                    status: b[5],
                }
            }
            pid::PUSHMARKER => Self::Marker {
                kind: MarkerKind::PushButton,
                code: u16le(b, 0)?,
                mac: None,
            },
            pid::TRIGGER_IN | pid::TRIGGER_OUT => Self::Marker {
                kind: if pid == pid::TRIGGER_IN {
                    MarkerKind::TriggerIn
                } else {
                    MarkerKind::TriggerOut
                },
                code: u16le(b, 4)?,
                mac: Some(u16le(b, 6)?),
            },
            pid::CALIBINFO | pid::CALIBINFO_PRO | pid::CALIBINFO_USBC => {
                // explorepy 4.6: × 0.01 for every calibration packet (195 now
                // comes from the 64-channel amplifier), eight ADCs.
                let multiplier = 0.01;
                let pairs = b.len() / 4;
                let (mut slope, mut offset) = (Vec::new(), Vec::new());
                for i in 0..8 {
                    if pairs <= i {
                        let (s, o) = (
                            *slope
                                .first()
                                .ok_or_else(|| BadPacket("no calibration".into()))?,
                            offset[0],
                        );
                        slope.push(s);
                        offset.push(o);
                        continue;
                    }
                    slope.push(f64::from(u16le(b, 4 * i)?) * 10.0);
                    offset.push(f64::from(u16le(b, 4 * i + 2)?) * multiplier);
                }
                Self::Calibration { slope, offset }
            }
            pid::VERSION_INFO => {
                Self::VersionInfo(String::from_utf8_lossy(b).replace('\u{FFFD}', ""))
            }
            other => return bad(format!("Unknown Packet ID:{other}")),
        };
        // explorepy converts first, then checks the marker; version info does
        // not check it at all after the conversion.
        if pid != pid::VERSION_INFO && end != want {
            return bad("Fletcher value is incorrect!");
        }
        Ok(packet)
    }
}

/// A decoded packet with its header.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub pid: u8,
    pub counter: u8,
    /// Device time, seconds.
    pub timestamp: f64,
    pub packet: Packet,
}

/// The stream reader (`Parser._generate_packet`): feed it bytes in any
/// chunking; it returns the packets they complete.
#[derive(Debug, Default)]
pub struct Reader {
    buf: std::collections::VecDeque<u8>,
    /// 0 until the first header: then 8, or 12 for 64-bit timestamps.
    header_len: usize,
    seeking: bool,
    header: Option<(u8, u8, f64, usize)>,
    /// Packets dropped as unparseable.
    pub dropped: u64,
    /// Every packet's bytes (header and payload) when `keep_raw` is set,
    /// parsed or not: explorepy's `PacketBIN`, for [`crate::debug`].
    pub raw: Vec<Vec<u8>>,
    pub keep_raw: bool,
    raw_header: Vec<u8>,
}

impl Reader {
    pub fn new() -> Self {
        Self::default()
    }

    fn take(&mut self, n: usize) -> Vec<u8> {
        self.buf.drain(..n).collect()
    }

    pub fn push(&mut self, bytes: &[u8]) -> Vec<Frame> {
        self.buf.extend(bytes);
        let mut out = Vec::new();
        loop {
            if self.seeking {
                // One byte at a time; on `AF`, the next three are read too,
                // matched or not.
                let mut found = false;
                while let Some(&b) = self.buf.front() {
                    if b == 0xAF {
                        if self.buf.len() < 4 {
                            break;
                        }
                        let tail = self.take(4);
                        if tail[1..] == FLETCHER[1..] {
                            found = true;
                            break;
                        }
                    } else {
                        self.buf.pop_front();
                    }
                }
                if !found {
                    return out;
                }
                self.seeking = false;
            }
            let (pid, counter, ts, payload_len) = match self.header {
                Some(h) => h,
                None => {
                    if self.header_len == 0 {
                        let Some(&first) = self.buf.front() else {
                            return out;
                        };
                        self.header_len = if first == pid::INFO_HYP || first == pid::INFO_TIME_CMD {
                            12
                        } else {
                            8
                        };
                    }
                    if self.buf.len() < self.header_len {
                        return out;
                    }
                    let h = self.take(self.header_len);
                    self.raw_header.clone_from(&h);
                    let raw_ts = if self.header_len == 12 {
                        u64::from_le_bytes(h[4..12].try_into().expect("8 bytes"))
                    } else {
                        u64::from(u32::from_le_bytes(h[4..8].try_into().expect("4 bytes")))
                    };
                    let payload = usize::from(u16::from_le_bytes([h[2], h[3]]));
                    let data_len = self.header_len - 4;
                    if payload > MAX_PAYLOAD || payload < data_len {
                        log::debug!("bad payload length {payload}");
                        self.dropped += 1;
                        self.seeking = true;
                        continue;
                    }
                    let hdr = (
                        h[0],
                        h[1],
                        raw_ts as f64 / TIMESTAMP_SCALE,
                        payload - data_len,
                    );
                    self.header = Some(hdr);
                    hdr
                }
            };
            if self.buf.len() < payload_len {
                return out;
            }
            let payload = self.take(payload_len);
            if self.keep_raw {
                self.raw
                    .push([self.raw_header.as_slice(), &payload].concat());
            }
            self.header = None;
            match Packet::parse(pid, &payload) {
                Ok(packet) => out.push(Frame {
                    pid,
                    counter,
                    timestamp: ts,
                    packet,
                }),
                Err(BadPacket(why)) => {
                    log::warn!("Incomplete packet received, parsing will continue ({why})");
                    self.dropped += 1;
                    self.seeking = true;
                }
            }
        }
    }
}

// ── Commands (`command.py`) ──────────────────────────────────────────────────

/// Command opcodes (`OpcodeID`).
pub mod opcode {
    pub const SPS_SET: u8 = 0xA1;
    pub const CH_SET: u8 = 0xA2;
    pub const MEM_FORMAT: u8 = 0xA3;
    pub const ZM_DISABLE: u8 = 0xA6;
    pub const ZM_ENABLE: u8 = 0xA7;
    pub const SOFT_RESET: u8 = 0xA8;
    pub const TEST_SIG: u8 = 0xAA;
    pub const SET_EMMC_TIME: u8 = 0xAB;
}

/// explorepy's `int2bytearray`: the first `2 * n` hex digits of the number,
/// zero-padded on the left, as bytes — reversed for 2-byte values.
pub fn int2bytearray(value: u128, n: usize) -> Vec<u8> {
    let mut hex = format!("{value:x}");
    hex.truncate(2 * n);
    let hex = format!("{hex:0>width$}", width = 2 * n);
    let mut out: Vec<u8> = (0..n)
        .map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).expect("hex"))
        .collect();
    if n == 2 {
        out.reverse();
    }
    out
}

fn now_ns() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0)
}

/// A device command.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Command {
    pub opcode: u8,
    pub param: Vec<u8>,
}

impl Command {
    /// `SetSPS`: 250, 500, 1000, 2000, 4000, 8000 or 16000.
    pub fn set_sampling_rate(rate: u32) -> Option<Self> {
        let p = match rate {
            250 => 1,
            500 => 2,
            1000 => 3,
            2000 => 4,
            4000 => 5,
            8000 => 6,
            16000 => 7,
            _ => return None,
        };
        Some(Self {
            opcode: opcode::SPS_SET,
            param: vec![p],
        })
    }
    /// `SetChTest`: the internal test signal on the channels of `mask`.
    pub fn test_signal(mask: u8) -> Self {
        Self {
            opcode: opcode::TEST_SIG,
            param: vec![mask],
        }
    }
    pub fn memory_format() -> Self {
        Self {
            opcode: opcode::MEM_FORMAT,
            param: vec![0],
        }
    }
    pub fn impedance_enable() -> Self {
        Self {
            opcode: opcode::ZM_ENABLE,
            param: vec![0],
        }
    }
    pub fn impedance_disable() -> Self {
        Self {
            opcode: opcode::ZM_DISABLE,
            param: vec![0],
        }
    }
    pub fn soft_reset() -> Self {
        Self {
            opcode: opcode::SOFT_RESET,
            param: vec![0],
        }
    }
    /// `SetBinaryTime`: the local date and time for the device's recordings
    /// (`year - 2000, month, day, weekday (Monday 0), hour, minute, second,
    /// 1, 2, 3`, then 41 zeros). `None` outside 2021–2098, as explorepy.
    pub fn binary_time(local: LocalTime) -> Option<Self> {
        if !(2020 < local.year && local.year < 2099) {
            return None;
        }
        let mut param = vec![
            (local.year - 2000) as u8,
            local.month,
            local.day,
            local.weekday,
            local.hour,
            local.minute,
            local.second,
            1,
            2,
            3,
        ];
        param.extend([0u8; 41]);
        Some(Self {
            opcode: opcode::SET_EMMC_TIME,
            param,
        })
    }

    /// `Command.translate()`, stamped with `host_ns` (nanoseconds since the
    /// epoch; explorepy keeps the leading 8 hex digits).
    pub fn encode_at(&self, host_ns: u128) -> Vec<u8> {
        let (pid, len) = if self.opcode == opcode::SET_EMMC_TIME {
            (0xC0, 40)
        } else {
            (0xA0, 10)
        };
        let mut out = vec![pid, 0x00];
        out.extend(int2bytearray(len, 2));
        out.extend(int2bytearray(host_ns, 4));
        out.push(self.opcode);
        out.extend(&self.param);
        out.extend(FLETCHER);
        out
    }

    pub fn encode(&self) -> Vec<u8> {
        self.encode_at(now_ns())
    }
}

/// A broken-down local time, for [`Command::binary_time`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalTime {
    pub year: i32,
    pub month: u8,
    pub day: u8,
    /// Monday is 0.
    pub weekday: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    /// Seconds east of UTC.
    pub utc_offset: i64,
}

impl LocalTime {
    /// The local time now, from the C library.
    pub fn now() -> Self {
        let t = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        local_time(t)
    }
}

#[cfg(unix)]
fn local_time(t: i64) -> LocalTime {
    #[repr(C)]
    struct Tm {
        sec: i32,
        min: i32,
        hour: i32,
        mday: i32,
        mon: i32,
        year: i32,
        wday: i32,
        yday: i32,
        isdst: i32,
        gmtoff: std::ffi::c_long,
        zone: *const std::ffi::c_char,
    }
    extern "C" {
        fn localtime_r(t: *const i64, tm: *mut Tm) -> *mut Tm;
    }
    let mut tm = std::mem::MaybeUninit::<Tm>::zeroed();
    // SAFETY: `localtime_r` writes a `struct tm` (whose layout `Tm` mirrors
    // on the Unix targets this builds for) and keeps no reference to it.
    let tm = unsafe {
        localtime_r(&t, tm.as_mut_ptr());
        tm.assume_init()
    };
    LocalTime {
        year: tm.year + 1900,
        month: (tm.mon + 1) as u8,
        day: tm.mday as u8,
        weekday: ((tm.wday + 6) % 7) as u8,
        hour: tm.hour as u8,
        minute: tm.min as u8,
        second: tm.sec as u8,
        #[allow(clippy::useless_conversion)] // `c_long` is 32-bit on some targets
        utc_offset: i64::from(tm.gmtoff),
    }
}

#[cfg(not(unix))]
fn local_time(t: i64) -> LocalTime {
    // UTC, where the C library's local time is not at hand.
    let days = t.div_euclid(86_400);
    let secs = t.rem_euclid(86_400);
    let (y, m, d) = civil_from_days(days);
    LocalTime {
        year: y,
        month: m,
        day: d,
        weekday: ((days + 3).rem_euclid(7)) as u8,
        hour: (secs / 3600) as u8,
        minute: (secs / 60 % 60) as u8,
        second: (secs % 60) as u8,
        utc_offset: 0,
    }
}

#[cfg(not(unix))]
fn civil_from_days(z: i64) -> (i32, u8, u8) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u8;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u8;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y as i32, m, d)
}

/// `HostTimeStamp.translate()`: local wall-clock seconds for the device.
pub fn host_timestamp(local_seconds: u64) -> Vec<u8> {
    let mut out = vec![0x1B, 0x01];
    out.extend(int2bytearray(16, 2));
    out.extend([0u8; 4]);
    out.extend(int2bytearray(u128::from(local_seconds), 8));
    out.extend([0xFF; 4]);
    out
}

/// The USB link's stream switches and name query: the byte ten times, then
/// the end marker.
pub fn usb_command(byte: u8) -> Vec<u8> {
    let mut out = vec![byte; 10];
    out.extend(FLETCHER);
    out
}
pub const USB_STOP: u8 = 0xE5;
pub const USB_START: u8 = 0xE4;
pub const USB_GET_NAME: u8 = 0xC6;

/// `send_8_bit_trigger`: written to the USB port at 2 Mbaud.
pub fn eight_bit_trigger(value: u32) -> [u8; 14] {
    [
        0xAB,
        (value % 256) as u8,
        1,
        2,
        3,
        4,
        5,
        6,
        7,
        8,
        0xAF,
        0xBE,
        0xAD,
        0xDE,
    ]
}

// ── Impedance (`ImpedanceMeasurement`) ───────────────────────────────────────

/// The impedance meter: every 16 EXG packets, per ADC of 8 channels, notch
/// the line frequency, measure the noise band (65–68 Hz) and the
/// demodulated 61–64 Hz band, and turn their peak-to-peak difference into
/// impedances with the device's calibration. The device must run at 250 Hz
/// in impedance mode, as explorepy assumes.
#[derive(Debug, Clone)]
pub struct ImpedanceMeter {
    slope: Vec<f64>,
    offset: Vec<f64>,
    adcs: usize,
    notch: Vec<Filter>,
    demodulation: Vec<Filter>,
    base_noise: Vec<Filter>,
    buffer: Vec<Exg>,
    first_timestamp: f64,
}

/// The 250 Hz rate explorepy designs the impedance filters for.
const IMP_RATE: f64 = 250.0;

fn notch_imp(freq: f64, channels: usize) -> Filter {
    let nyq = IMP_RATE / 2.0;
    Filter::butter(
        5,
        Band::Bandstop((freq - 2.0) / nyq, (freq + 2.0) / nyq),
        channels,
    )
}

fn bandpass(lo: f64, hi: f64, channels: usize) -> Filter {
    let nyq = IMP_RATE / 2.0;
    Filter::butter(5, Band::Bandpass(lo / nyq, hi / nyq), channels)
}

impl ImpedanceMeter {
    /// `channels` the device's EXG channel count; `line_freq` 50 or 60 Hz.
    pub fn new(channels: usize, line_freq: f64, slope: Vec<f64>, offset: Vec<f64>) -> Self {
        let center = IMP_RATE / 4.0;
        let adcs = channels / 8;
        Self {
            slope,
            offset,
            adcs,
            notch: (0..adcs).map(|_| notch_imp(line_freq, 8)).collect(),
            demodulation: (0..adcs)
                .map(|_| bandpass(center - 1.5, center + 1.5, 8))
                .collect(),
            base_noise: (0..adcs)
                .map(|_| bandpass(center + 2.5, center + 5.5, 8))
                .collect(),
            buffer: Vec::new(),
            first_timestamp: 0.0,
        }
    }

    /// The impedances (one per channel) with the first buffered packet's
    /// time, every 16th packet.
    pub fn push(&mut self, timestamp: f64, packet: &Exg) -> Option<(f64, Vec<f64>)> {
        if self.buffer.is_empty() {
            self.first_timestamp = timestamp;
        }
        self.buffer.push(packet.clone());
        if self.buffer.len() < 16 {
            return None;
        }
        let channels = self.buffer[0].channels();
        let data: Vec<Vec<f64>> = (0..channels)
            .map(|c| {
                self.buffer
                    .iter()
                    .flat_map(|p| p.data.get(c).cloned().unwrap_or_default())
                    .collect()
            })
            .collect();
        self.buffer.clear();
        let mut out = Vec::new();
        for i in 0..self.adcs {
            let slice: Vec<Vec<f64>> = data.iter().skip(i * 8).take(8).cloned().collect();
            let notched = self.notch[i].apply(&slice);
            let noise = ptp(&self.base_noise[i].apply(&notched));
            let demod = self.demodulation[i].apply(&notched);
            let slope = self
                .slope
                .get(i)
                .or(self.slope.first())
                .copied()
                .unwrap_or(0.0);
            let offset = self
                .offset
                .get(i)
                .or(self.offset.first())
                .copied()
                .unwrap_or(0.0);
            out.extend(
                ptp(&demod)
                    .iter()
                    .zip(&noise)
                    .map(|(p, n)| np_round((p - n) * slope / 1.0e6 - offset, 0)),
            );
        }
        Some((self.first_timestamp, out))
    }
}

/// The notch explorepy runs the streamed EXG through while measuring
/// impedance: 62.5 Hz ± 2 Hz, for the 250 Hz rate.
pub fn impedance_stream_notch(channels: usize) -> Filter {
    notch_imp(62.5, channels)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(pid: u8, counter: u8, ts: u32, data: &[u8]) -> Vec<u8> {
        let mut v = vec![pid, counter];
        v.extend(((data.len() + 8) as u16).to_le_bytes());
        v.extend(ts.to_le_bytes());
        v.extend(data);
        v.extend(FLETCHER);
        v
    }

    #[test]
    fn ble_exg_is_big_endian_one_sample_reordered() {
        let mut d = Vec::new();
        for ch in 0..8i32 {
            d.extend(&(ch + 1).to_be_bytes()[1..]);
        }
        let mut r = Reader::new();
        let frames = r.push(&frame(pid::EEG98_BLE, 3, 250_000, &d));
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].timestamp, 2.5);
        let Packet::Exg(e) = &frames[0].packet else {
            panic!()
        };
        let k = 2.4 / GAIN;
        assert_eq!(e.data[0], vec![np_round(8.0 * k, 2)]);
        assert_eq!(e.data[7], vec![np_round(1.0 * k, 2)]);
        assert!(e.status.is_none());
    }

    #[test]
    fn usbc_exg_has_status_row() {
        // 16 samples × (status + 8 channels), little-endian.
        let mut d = Vec::new();
        for s in 0..16i32 {
            d.extend(&(0x01_0000i32 * 2).to_le_bytes()[..3]);
            for ch in 0..8i32 {
                d.extend(&(s * 10 + ch).to_le_bytes()[..3]);
            }
        }
        let Packet::Exg(e) =
            Packet::parse(pid::EEG98_USBC, &[d, FLETCHER.to_vec()].concat()).unwrap()
        else {
            panic!()
        };
        assert_eq!((e.channels(), e.samples()), (8, 16));
        assert_eq!(e.data[2][1], np_round(12.0 * 2.4 / GAIN, 2));
        assert_eq!(e.status.unwrap()[0], 0x02_0000);
    }

    #[test]
    fn resyncs_on_end_marker_after_garbage() {
        let mut r = Reader::new();
        let mut bytes = frame(pid::PUSHMARKER, 1, 100, &[5, 0]);
        // An unknown pid, then a good packet.
        bytes.extend(frame(250, 2, 100, &[1, 2, 3]));
        bytes.extend(frame(pid::PUSHMARKER, 3, 200, &[6, 0]));
        let frames: Vec<Frame> = bytes.chunks(3).flat_map(|c| r.push(c)).collect();
        let codes: Vec<u16> = frames
            .iter()
            .filter_map(|f| match f.packet {
                Packet::Marker { code, .. } => Some(code),
                _ => None,
            })
            .collect();
        // As explorepy: the bad packet is read whole, then the search for the
        // next end marker swallows the packet after it too.
        assert_eq!(codes, vec![5]);
        assert_eq!(r.dropped, 1);
        let more = r.push(&frame(pid::PUSHMARKER, 4, 300, &[7, 0]));
        assert!(matches!(
            more[..],
            [Frame {
                packet: Packet::Marker { code: 7, .. },
                ..
            }]
        ));
    }

    #[test]
    fn twelve_byte_headers_after_a_time_cmd_info() {
        let mut info = vec![0u8; 22];
        info[..15].copy_from_slice(b"PCB_305_801_XXX");
        info[16..18].copy_from_slice(&801u16.to_le_bytes());
        info[18] = 6; // 16000 / 64 = 250
        info[19] = 0xFF;
        info[20] = 1;
        info[21] = 0x42;
        let mut v = vec![pid::INFO_TIME_CMD, 0];
        v.extend(((info.len() + 4 + 8) as u16).to_le_bytes());
        v.extend(123_456_789u64.to_le_bytes());
        v.extend(&info);
        v.extend(FLETCHER);
        let frames = Reader::new().push(&v);
        let Packet::DeviceInfo(i) = &frames[0].packet else {
            panic!("{frames:?}")
        };
        assert_eq!(frames[0].timestamp, 1234.56789);
        assert_eq!(i.firmware_version, "8.0.1");
        assert_eq!(i.sampling_rate, 250.0);
        assert_eq!(i.adc_mask, vec![1; 8]);
        assert_eq!(i.channel_count(), Some(16));
        assert_eq!(
            (i.max_online_sps, i.max_offline_sps),
            (Some(4000.0), Some(1000.0))
        );
        assert!(i.time_cmd && i.is_hypersync && !i.is_imp_mode);
        assert_eq!(i.orientation_channel_count(), 9);
    }

    #[test]
    fn orientation_v2_and_environment() {
        let mut d = Vec::new();
        for v in [1i16, 2, 3, 4, 5, 6, 7, 8, 9] {
            d.extend(v.to_le_bytes());
        }
        for q in [1.0f32, 0.0, 0.5, -0.5] {
            d.extend(q.to_le_bytes());
        }
        let Packet::Orientation(o) =
            Packet::parse(pid::ORN_V2, &[d, FLETCHER.to_vec()].concat()).unwrap()
        else {
            panic!()
        };
        assert_eq!(o.acc, [0.122, 0.244, 0.122 * 3.0]);
        assert_eq!(o.gyro, [280.0, 350.0, 420.0]);
        assert_eq!(o.mag, [-1.52 * 7.0, 1.52 * 8.0, 1.52 * 9.0]);
        assert_eq!(o.quat, Some([1.0, 0.0, 0.5, -0.5]));
        let Packet::Environment(e) = Packet::parse(
            pid::ENV,
            &[25, 0xFF, 0x0F, 0x80, 0x0C, 0xAF, 0xBE, 0xAD, 0xDE],
        )
        .unwrap() else {
            panic!()
        };
        assert_eq!(e.temperature, 25.0);
        assert_eq!(e.battery_percentage, 100.0);
    }

    #[test]
    fn commands_encode_like_explorepy() {
        assert_eq!(int2bytearray(10, 2), vec![0x0A, 0x00]);
        assert_eq!(
            int2bytearray(0x1234_5678_9ABC_DEF0, 4),
            vec![0x12, 0x34, 0x56, 0x78]
        );
        assert_eq!(int2bytearray(0xAB, 4), vec![0, 0, 0, 0xAB]);
        let c = Command::set_sampling_rate(500)
            .unwrap()
            .encode_at(0x1734_5678_9ABC_DEF0);
        assert_eq!(
            c,
            vec![0xA0, 0, 0x0A, 0, 0x17, 0x34, 0x56, 0x78, 0xA1, 0x02, 0xAF, 0xBE, 0xAD, 0xDE]
        );
        let t = LocalTime {
            year: 2026,
            month: 12,
            day: 22,
            weekday: 1,
            hour: 9,
            minute: 5,
            second: 7,
            utc_offset: 0,
        };
        let c = Command::binary_time(t).unwrap().encode_at(1);
        assert_eq!(c.len(), 64);
        assert_eq!((c[0], c[2], c[8]), (0xC0, 40, 0xAB));
        assert_eq!(&c[9..19], &[26, 12, 22, 1, 9, 5, 7, 1, 2, 3]);
        assert!(Command::set_sampling_rate(300).is_none());
        let h = host_timestamp(0x0102_0304);
        assert_eq!(h.len(), 20);
        assert_eq!(&h[..4], &[0x1B, 0x01, 0x10, 0x00]);
        assert_eq!(&h[8..16], &[0, 0, 0, 0, 1, 2, 3, 4]);
        assert_eq!(
            usb_command(USB_STOP)[..11],
            [0xE5; 10]
                .iter()
                .chain(&[0xAF])
                .copied()
                .collect::<Vec<_>>()[..]
        );
        assert_eq!(eight_bit_trigger(257)[1], 1);
    }

    #[test]
    fn calibration_and_markers() {
        let p = Packet::parse(pid::CALIBINFO_PRO, &[10, 0, 50, 0, 0xAF, 0xBE, 0xAD, 0xDE]).unwrap();
        assert_eq!(
            p,
            Packet::Calibration {
                slope: vec![100.0; 8],
                offset: vec![0.5; 8]
            }
        );
        let p = Packet::parse(
            pid::TRIGGER_IN,
            &[0, 0, 0, 0, 9, 0, 0x34, 0x12, 0xAF, 0xBE, 0xAD, 0xDE],
        )
        .unwrap();
        assert_eq!(
            p,
            Packet::Marker {
                kind: MarkerKind::TriggerIn,
                code: 9,
                mac: Some(0x1234)
            }
        );
        assert!(Packet::parse(pid::PUSHMARKER, &[1, 0, 1, 2, 3, 4]).is_err());
    }

    #[test]
    fn impedance_meter_emits_every_sixteen_packets() {
        let mut m = ImpedanceMeter::new(8, 50.0, vec![1e6; 4], vec![0.0; 4]);
        let mut last = None;
        for s in 0..32 {
            let v = (std::f64::consts::PI * 2.0 * 62.5 * f64::from(s) / 250.0).sin() * 100.0;
            let e = Exg {
                data: vec![vec![v]; 8],
                status: None,
            };
            if let Some((_, z)) = m.push(f64::from(s), &e) {
                last = Some(z);
            }
        }
        let z = last.unwrap();
        assert_eq!(z.len(), 8);
        assert!(z.iter().all(|x| x.is_finite()));
    }
}
