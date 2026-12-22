//! explorepy's `Debug`: metrics on the raw packets (`PacketBin`) — bytes per
//! second over the last packets, the last packet's bytes, and checks for
//! dropped packets by counter and by per-type timestamp order.

use std::collections::BTreeMap;
use std::fmt;
use std::time::{SystemTime, UNIX_EPOCH};

/// Which metrics to keep (explorepy's `settings`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DebugSettings {
    pub bps: bool,
    pub bin: bool,
    pub rssi: bool,
    pub dropped_counter: bool,
    pub dropped_ts: bool,
}

impl Default for DebugSettings {
    fn default() -> Self {
        Self {
            bps: true,
            bin: true,
            rssi: false,
            dropped_counter: false,
            dropped_ts: true,
        }
    }
}

/// The debug monitor.
#[derive(Debug, Clone)]
pub struct Debug {
    pub settings: DebugSettings,
    bps: Vec<(f64, usize)>,
    pub bps_avg: f64,
    pub bps_max: f64,
    pub bps_min: f64,
    bps_pos: usize,
    bps_buffer_size: usize,
    pub rssi: Option<i16>,
    pub last_packet: Option<Vec<u8>>,
    dropped_counter: Option<u8>,
    dropped_ts: BTreeMap<u8, u32>,
    /// Problems found, in the words explorepy prints.
    pub notices: Vec<String>,
    pub print_to_console: bool,
}

fn now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl Debug {
    pub fn new(bps_buffer_size: usize, settings: DebugSettings, print_to_console: bool) -> Self {
        Self {
            settings,
            bps: Vec::new(),
            bps_avg: -1.0,
            bps_max: -1.0,
            bps_min: -1.0,
            bps_pos: 0,
            bps_buffer_size,
            rssi: None,
            last_packet: None,
            dropped_counter: None,
            dropped_ts: BTreeMap::new(),
            notices: Vec::new(),
            print_to_console,
        }
    }

    fn update_bps(&mut self, packet: &[u8], t: f64) {
        let n = packet.len();
        let t_diff = if self.bps.len() < self.bps_buffer_size {
            self.bps.push((t, n));
            self.bps[self.bps.len() - 1].0 - self.bps[0].0
        } else {
            self.bps[self.bps_pos] = (t, n);
            self.bps_pos = (self.bps_pos + 1) % self.bps_buffer_size;
            let prev = (self.bps_pos + self.bps_buffer_size - 1) % self.bps_buffer_size;
            self.bps[prev].0 - self.bps[self.bps_pos].0
        };
        // explorepy's guard: a zero span divides by -1.
        let t_diff = if t_diff.abs() < 0.0001 { -1.0 } else { t_diff };
        let res = self.bps.iter().map(|(_, b)| *b as f64).sum::<f64>() / t_diff;
        self.bps_avg = res;
        if self.bps.len() == self.bps_buffer_size {
            if self.bps_min == -1.0 || self.bps_min > res {
                self.bps_min = res;
            }
            if self.bps_max < res {
                self.bps_max = res;
            }
        }
    }

    fn update_dropped_counter(&mut self, packet: &[u8]) {
        let Some(&counter) = packet.get(1) else {
            return;
        };
        // explorepy skips the check while the previous counter is 0 (falsy).
        if let Some(prev) = self.dropped_counter.filter(|&c| c != 0) {
            let distance = i16::from(counter) - i16::from(prev);
            if !(distance == 1 || distance == -255) {
                self.notices.push(format!(
                    "Packet counter interrupted or reset, received counter: {counter},previous counter: {prev}, counter distance: {distance}"
                ));
            }
        }
        self.dropped_counter = Some(counter);
    }

    fn update_dropped_ts(&mut self, packet: &[u8]) {
        let (Some(&pid), Some(ts)) = (packet.first(), packet.get(4..8)) else {
            return;
        };
        let ts = u32::from_le_bytes(ts.try_into().expect("4 bytes"));
        if self.dropped_ts.get(&pid).is_some_and(|&prev| prev > ts) {
            self.notices.push(format!(
                "Dropped packet with ID {pid} (Order of timestamps wrong)"
            ));
        }
        self.dropped_ts.insert(pid, ts);
    }

    /// `process_bin`: one packet's bytes.
    pub fn process_bin(&mut self, packet: &[u8]) {
        if self.settings.bps {
            self.update_bps(packet, now());
        }
        if self.settings.bin {
            self.last_packet = Some(packet.to_vec());
        }
        if self.settings.dropped_counter {
            self.update_dropped_counter(packet);
        }
        if self.settings.dropped_ts {
            self.update_dropped_ts(packet);
        }
        if self.print_to_console {
            print!("{self}");
        }
    }
}

impl Default for Debug {
    fn default() -> Self {
        Self::new(100, DebugSettings::default(), true)
    }
}

impl fmt::Display for Debug {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.settings.bps {
            write!(
                f,
                "[Bytes per second]\tavg: {:.2}\tmin: {:.2}\tmax: {:.2}\t\t",
                self.bps_avg, self.bps_min, self.bps_max
            )?;
        }
        if self.settings.rssi {
            write!(
                f,
                "[RSSI]:\t{}\t",
                self.rssi.map_or("None".to_string(), |r| r.to_string())
            )?;
        }
        if self.settings.bps || self.settings.rssi {
            writeln!(f)?;
        }
        if self.settings.bin {
            let hex: String = self
                .last_packet
                .as_deref()
                .unwrap_or_default()
                .iter()
                .map(|b| format!("{b:02x}"))
                .collect();
            writeln!(f, "[Last packet]\t\tb'{hex}'")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counters_and_order() {
        let mut d = Debug::new(
            3,
            DebugSettings {
                dropped_counter: true,
                ..Default::default()
            },
            false,
        );
        let p = |pid: u8, c: u8, ts: u32| {
            let mut v = vec![pid, c, 0, 0];
            v.extend(ts.to_le_bytes());
            v
        };
        d.process_bin(&p(1, 5, 100));
        d.process_bin(&p(1, 6, 200));
        d.process_bin(&p(1, 9, 150));
        assert_eq!(d.notices.len(), 2, "{:?}", d.notices);
        assert!(d.to_string().contains("[Last packet]\t\tb'01090000"));
    }
}
