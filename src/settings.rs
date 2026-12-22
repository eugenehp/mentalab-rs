//! The device settings explorepy keeps between sessions — the device
//! information, channel count, hardware / software / ADC masks, channel
//! names, sampling rate and MAC address — in one TOML file, a table per
//! device:
//!
//! ```toml
//! [Explore_8441]
//! adc_mask = [1, 1, 1, 1, 1, 1, 1, 1]
//! channel_count = 8
//! channel_name = ["ch1", "ch2", "ch3", "ch4", "ch5", "ch6", "ch7", "ch8"]
//! firmware_version = "7.1.8"
//! sampling_rate = 250
//!
//! [archive.Explore_8441]   # the last saved session
//! ```
//!
//! The file is `mentalab.toml` in the user's Documents folder (per OS:
//! `~/Documents` on macOS, the Documents known folder on Windows,
//! `XDG_DOCUMENTS_DIR` on Linux), unless the `MENTALAB_SETTINGS` environment
//! variable names another file, or the caller picks one
//! ([`SettingsManager::in_file`], `ExplorePro::set_settings_file`).

use std::path::{Path, PathBuf};
use std::sync::Mutex;

use toml::{Table, Value};

use crate::core::{Error, Result};
use crate::explorepy::DeviceInfo;

/// Serialises reads and writes of the file within the process.
static LOCK: Mutex<()> = Mutex::new(());

/// The environment variable that moves the settings file.
pub const SETTINGS_ENV: &str = "MENTALAB_SETTINGS";
/// The settings file's name in the Documents folder.
pub const SETTINGS_FILE: &str = "mentalab.toml";

/// Python's `repr(float)`.
pub fn py_float_repr(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0.0".into()
        } else {
            "0.0".into()
        };
    }
    let sci = format!("{:e}", v.abs());
    let (mantissa, exp) = sci.split_once('e').expect("exponent");
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let exp: i32 = exp.parse().expect("exponent");
    let sign = if v < 0.0 { "-" } else { "" };
    if (-4..16).contains(&exp) {
        let n = exp + 1;
        let k = digits.len() as i32;
        let body = if n <= 0 {
            format!("0.{}{}", "0".repeat((-n) as usize), digits)
        } else if n >= k {
            format!("{}{}.0", digits, "0".repeat((n - k) as usize))
        } else {
            format!("{}.{}", &digits[..n as usize], &digits[n as usize..])
        };
        format!("{sign}{body}")
    } else {
        let m = if digits.len() > 1 {
            format!("{}.{}", &digits[..1], &digits[1..])
        } else {
            digits
        };
        format!(
            "{sign}{m}e{}{:02}",
            if exp < 0 { '-' } else { '+' },
            exp.abs()
        )
    }
}

/// The settings file: `$MENTALAB_SETTINGS`, else `mentalab.toml` in the
/// OS's Documents folder (the home folder if there is none).
pub fn default_file() -> PathBuf {
    if let Some(p) = std::env::var_os(SETTINGS_ENV).filter(|p| !p.is_empty()) {
        return PathBuf::from(p);
    }
    dirs::document_dir()
        .or_else(dirs::home_dir)
        .unwrap_or_default()
        .join(SETTINGS_FILE)
}

const HARDWARE_MASK: &str = "hardware_mask";
const SOFTWARE_MASK: &str = "software_mask";
const FIRMWARE_VERSION: &str = "firmware_version";
const ADC_MASK: &str = "adc_mask";
const CHANNEL_NAME: &str = "channel_name";
const CHANNEL_COUNT: &str = "channel_count";
const MAC_ADDRESS: &str = "mac_address";
const BOARD_ID: &str = "board_id";
const SAMPLING_RATE: &str = "sampling_rate";
const ARCHIVE: &str = "archive";

fn int_list(v: &[u8]) -> Value {
    Value::Array(v.iter().map(|&x| Value::Integer(i64::from(x))).collect())
}

/// One device's settings (explorepy's `SettingsManager`).
#[derive(Debug, Clone)]
pub struct SettingsManager {
    file: PathBuf,
    device: String,
}

impl SettingsManager {
    /// The device's settings in [`default_file`].
    pub fn new(device_name: &str) -> Self {
        Self::in_file(default_file(), device_name)
    }

    /// The device's settings in `file`.
    pub fn in_file(file: impl Into<PathBuf>, device_name: &str) -> Self {
        Self {
            file: file.into(),
            device: device_name.to_string(),
        }
    }

    pub fn path(&self) -> &Path {
        &self.file
    }

    fn read_all(&self) -> Table {
        match std::fs::read_to_string(&self.file) {
            Ok(text) => text.parse::<Table>().unwrap_or_else(|e| {
                log::info!(
                    "Corrupt settings file {} ({e}), starting afresh",
                    self.file.display()
                );
                Table::new()
            }),
            Err(_) => Table::new(),
        }
    }

    fn write_all(&self, all: &Table) -> Result<()> {
        if let Some(dir) = self.file.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| Error::General(e.to_string()))?;
        }
        std::fs::write(&self.file, all.to_string())
            .map_err(|e| Error::General(format!("{}: {e}", self.file.display())))
    }

    /// The device's table (empty when there is none).
    pub fn load(&self) -> Table {
        let _g = LOCK.lock().expect("settings lock");
        match self.read_all().remove(&self.device) {
            Some(Value::Table(t)) => t,
            _ => Table::new(),
        }
    }

    /// Replaces the device's table.
    pub fn write(&self, settings: &Table) -> Result<()> {
        let _g = LOCK.lock().expect("settings lock");
        let mut all = self.read_all();
        all.insert(self.device.clone(), Value::Table(settings.clone()));
        self.write_all(&all)
    }

    fn update(&self, f: impl FnOnce(&mut Table)) -> Result<()> {
        let _g = LOCK.lock().expect("settings lock");
        let mut all = self.read_all();
        let mut t = match all.remove(&self.device) {
            Some(Value::Table(t)) => t,
            _ => Table::new(),
        };
        f(&mut t);
        all.insert(self.device.clone(), Value::Table(t));
        self.write_all(&all)
    }

    pub fn set_hardware_channel_mask(&self, mask: &[u8]) -> Result<()> {
        self.update(|s| {
            s.insert(HARDWARE_MASK.into(), int_list(mask));
        })
    }

    pub fn set_software_channel_mask(&self, mask: &[u8]) -> Result<()> {
        self.update(|s| {
            s.insert(SOFTWARE_MASK.into(), int_list(mask));
        })
    }

    /// The virtual channel mask: a bit string, as explorepy's `set_adc_mask`
    /// (software mask and ADC mask both).
    pub fn set_adc_mask(&self, bits: &str) -> Result<()> {
        let mask: Vec<u8> = bits.bytes().map(|b| b.wrapping_sub(b'0')).collect();
        if mask.is_empty() || mask.iter().any(|&b| b > 1) {
            return Err(Error::InvalidArguments(
                "Input must be bytes or binary string!".into(),
            ));
        }
        self.update(|s| {
            s.insert(SOFTWARE_MASK.into(), int_list(&mask));
            s.insert(ADC_MASK.into(), int_list(&mask));
        })
    }

    fn bits(&self, key: &str) -> Option<Vec<u8>> {
        let s = self.load();
        Some(
            s.get(key)?
                .as_array()?
                .iter()
                .map(|v| v.as_integer().unwrap_or(0) as u8)
                .collect(),
        )
    }

    pub fn get_adc_mask(&self) -> Option<Vec<u8>> {
        self.bits(ADC_MASK)
    }

    /// Sets the channel count, unless one is set already.
    pub fn set_channel_count(&self, count: usize) -> Result<()> {
        self.update(|s| {
            s.entry(CHANNEL_COUNT)
                .or_insert(Value::Integer(count as i64));
        })
    }

    pub fn get_channel_count(&self) -> Option<usize> {
        self.load()
            .get(CHANNEL_COUNT)?
            .as_integer()
            .map(|n| n as usize)
    }

    pub fn get_mac_address(&self) -> Option<String> {
        self.load().get(MAC_ADDRESS)?.as_str().map(String::from)
    }

    pub fn set_mac_address(&self, mac: &str) -> Result<()> {
        self.update(|s| {
            s.insert(MAC_ADDRESS.into(), Value::String(mac.into()));
        })
    }

    pub fn set_sampling_rate(&self, rate: u32) -> Result<()> {
        self.update(|s| {
            s.insert(SAMPLING_RATE.into(), Value::Integer(i64::from(rate)));
        })
    }

    pub fn get_sampling_rate(&self) -> Option<i64> {
        let s = self.load();
        let v = s.get(SAMPLING_RATE)?;
        v.as_integer().or_else(|| v.as_float().map(|f| f as i64))
    }

    pub fn set_chan_names(&self, names: &[String]) -> Result<()> {
        self.update(|s| {
            s.insert(
                CHANNEL_NAME.into(),
                Value::Array(names.iter().cloned().map(Value::String).collect()),
            );
        })
    }

    pub fn get_channel_names(&self) -> Option<Vec<String>> {
        let s = self.load();
        Some(
            s.get(CHANNEL_NAME)?
                .as_array()?
                .iter()
                .map(|v| v.as_str().map_or_else(|| v.to_string(), String::from))
                .collect(),
        )
    }

    /// `update_device_settings`: stores the device information, then the
    /// channel count (by firmware, else by PCB id) with its hardware mask, the
    /// software mask (kept if set) as the ADC mask, and default channel names.
    pub fn update_device_settings(&self, info: &DeviceInfo) -> Result<()> {
        let mut missing = false;
        self.update(|s| {
            for (k, v) in info_items(info) {
                s.insert(k.into(), v);
            }
            match info.channel_count() {
                Some(n) => {
                    s.insert(CHANNEL_COUNT.into(), Value::Integer(n as i64));
                    s.insert(HARDWARE_MASK.into(), int_list(&vec![1; n]));
                    if !s.contains_key(SOFTWARE_MASK) {
                        let hw = s[HARDWARE_MASK].clone();
                        s.insert(SOFTWARE_MASK.into(), hw);
                    }
                    let sw = s[SOFTWARE_MASK].clone();
                    s.insert(ADC_MASK.into(), sw);
                }
                None => log::warn!(
                    "Could not retrieve channel count from firmware version, attempting to get channel count from board ID..."
                ),
            }
            match s.get(CHANNEL_COUNT).and_then(Value::as_integer) {
                Some(count) => {
                    s.entry(CHANNEL_NAME).or_insert_with(|| {
                        Value::Array((1..=count).map(|i| Value::String(format!("ch{i}"))).collect())
                    });
                }
                None => missing = true,
            }
        })?;
        if missing {
            return Err(Error::General(
                "Channel count could not be set from firmware or hardware version!".into(),
            ));
        }
        Ok(())
    }

    /// `save_current_session`: copies the device's settings to
    /// `[archive.<device>]` in the same file.
    pub fn save_current_session(&self) -> Result<()> {
        let _g = LOCK.lock().expect("settings lock");
        let mut all = self.read_all();
        let current = all
            .get(&self.device)
            .cloned()
            .unwrap_or(Value::Table(Table::new()));
        let archive = all
            .entry(ARCHIVE)
            .or_insert_with(|| Value::Table(Table::new()));
        if let Value::Table(a) = archive {
            a.insert(self.device.clone(), current);
        }
        self.write_all(&all)
    }

    /// The device's archived settings.
    pub fn archived(&self) -> Option<Table> {
        let _g = LOCK.lock().expect("settings lock");
        match self.read_all().get(ARCHIVE)?.get(&self.device)? {
            Value::Table(t) => Some(t.clone()),
            _ => None,
        }
    }
}

/// `DeviceInfo.get_info()`, as settings values.
pub fn info_items(info: &DeviceInfo) -> Vec<(&'static str, Value)> {
    let sps = |v: f64| {
        if v.fract() == 0.0 && v >= 250.0 {
            Value::Integer(v as i64)
        } else {
            Value::Float(v)
        }
    };
    let mut out = vec![
        (
            FIRMWARE_VERSION,
            Value::String(info.firmware_version.clone()),
        ),
        (ADC_MASK, int_list(&info.adc_mask)),
        (SAMPLING_RATE, Value::Integer(info.sampling_rate as i64)),
        ("is_imp_mode", Value::Boolean(info.is_imp_mode)),
    ];
    if let Some(b) = &info.board_id {
        out.push((BOARD_ID, Value::String(b.clone())));
    }
    if let Some(m) = info.memory_info {
        out.push(("memory_info", Value::Integer(i64::from(m))));
    }
    if let (Some(on), Some(off)) = (info.max_online_sps, info.max_offline_sps) {
        out.push(("max_online_sps", sps(on)));
        out.push(("max_offline_sps", sps(off)));
    }
    if info.is_hypersync {
        out.push(("is_hypersync", Value::Boolean(true)));
    }
    if info.time_cmd {
        out.push(("time_cmd", Value::Boolean(true)));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "mentalab-settings-{}-{name}.toml",
            std::process::id()
        ))
    }

    #[test]
    fn python_floats() {
        assert_eq!(py_float_repr(1e16), "1e+16");
        assert_eq!(py_float_repr(0.00001), "1e-05");
        assert_eq!(py_float_repr(123.25), "123.25");
        assert_eq!(py_float_repr(250.0), "250.0");
    }

    #[test]
    fn devices_share_one_file() {
        let file = tmp("dev");
        let _ = std::fs::remove_file(&file);
        let m = SettingsManager::in_file(&file, "Explore_TEST");
        let info = DeviceInfo {
            firmware_version: "8.0.1".into(),
            sampling_rate: 250.0,
            adc_mask: vec![1; 8],
            board_id: Some("PCB_305_801_XXX".into()),
            memory_info: Some(1),
            max_online_sps: Some(4000.0),
            max_offline_sps: Some(125.0),
            ..DeviceInfo::default()
        };
        m.update_device_settings(&info).unwrap();
        assert_eq!(m.get_channel_count(), Some(16));
        assert_eq!(m.get_adc_mask(), Some(vec![1; 16]));
        assert_eq!(m.get_channel_names().unwrap()[15], "ch16");
        m.set_adc_mask("0111").unwrap();
        m.update_device_settings(&info).unwrap();
        assert_eq!(m.get_adc_mask(), Some(vec![0, 1, 1, 1]));
        let other = SettingsManager::in_file(&file, "Explore_OTHER");
        other.set_sampling_rate(500).unwrap();
        m.save_current_session().unwrap();
        let text = std::fs::read_to_string(&file).unwrap();
        let all: Table = text.parse().unwrap();
        assert!(
            all.contains_key("Explore_TEST") && all.contains_key("Explore_OTHER"),
            "{text}"
        );
        assert_eq!(
            all["Explore_TEST"]["max_offline_sps"].as_float(),
            Some(125.0)
        );
        assert_eq!(
            all["Explore_TEST"]["max_online_sps"].as_integer(),
            Some(4000)
        );
        assert_eq!(
            m.archived().unwrap()["channel_count"].as_integer(),
            Some(16)
        );
        assert_eq!(other.get_sampling_rate(), Some(500));
        assert!(m.set_adc_mask("012").is_err());
        let _ = std::fs::remove_file(&file);
    }

    #[test]
    fn default_location() {
        let f = default_file();
        // $MENTALAB_SETTINGS, or mentalab.toml in Documents.
        assert!(
            std::env::var_os(SETTINGS_ENV).is_some() || f.ends_with(SETTINGS_FILE),
            "{}",
            f.display()
        );
    }
}
