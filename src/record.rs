//! explorepy 4.6's file recorders (`FileRecorder` and the
//! `create_*_recorder` helpers): ExG, orientation, marker and meta files in
//! CSV, and ExG / orientation in BDF+ with markers as annotations.
//!
//! CSV is written as explorepy writes it: live recordings through Python's
//! `csv` writer (shortest round-trip numbers, `\r\n` line ends), converted
//! recordings (`batch`) through NumPy's `savetxt` (`%.12g`, `\n`). Samples
//! are rounded as `round_samples` does (time to 10 µs, values to 4 decimals)
//! in live recordings. BDF+ splits the time stamp into a 24-bit `TimeStamp`
//! channel over 48 hours from the first second and a `TimeStampFine`
//! residual, as explorepy does.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

use crate::bdf::{BdfWriter, SignalHeader};
use crate::core::{Error, Result};
use crate::explorepy::{LocalTime, Orientation};
use crate::processor::{ExgPacket, MarkerPacket};
use crate::settings::py_float_repr;

/// explorepy's `MAX_CHANNELS`.
pub const MAX_CHANNELS: usize = 64;
pub const EXG_MAX_LIM: f64 = 400_000.0;
pub const EXG_MIN_LIM: f64 = -400_000.0;
pub const BDF_DIGITAL_MIN: i32 = -8_388_608;
pub const BDF_DIGITAL_MAX: i32 = 8_388_607;
/// The span of the BDF `TimeStamp` channel.
pub const TIMESTAMP_SPAN: f64 = 48.0 * 3600.0;
pub const TIMESTAMP_FINE_RANGE: f64 = 1.0;
pub const ORN_CHANNELS: [&str; 13] = [
    "ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz", "quat_w", "quat_x", "quat_y", "quat_z",
];
pub const ORN_UNITS: [&str; 13] = [
    "mg", "mg", "mg", "mdps", "mdps", "mdps", "mgauss", "mgauss", "mgauss", "1", "1", "1", "1",
];

/// File types.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FileType {
    Csv,
    /// BDF+ (explorepy calls it `edf`).
    Edf,
}

impl FileType {
    pub fn parse(s: &str) -> Result<Self> {
        match s {
            "csv" => Ok(Self::Csv),
            "edf" => Ok(Self::Edf),
            other => Err(Error::InvalidArguments(format!(
                "{other} is not a supported file extension!"
            ))),
        }
    }
}

/// C's `%.12g`.
pub fn fmt_g12(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() {
            "-0".into()
        } else {
            "0".into()
        };
    }
    let p = 12;
    let sci = format!("{:.*e}", p - 1, v);
    let (m, e) = sci.split_once('e').expect("exponent");
    let exp: i32 = e.parse().expect("exponent");
    let strip = |s: &str| {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s.to_string()
        }
    };
    if exp < -4 || exp >= p as i32 {
        format!(
            "{}e{}{:02}",
            strip(m),
            if exp < 0 { '-' } else { '+' },
            exp.abs()
        )
    } else {
        let decimals = (p as i32 - 1 - exp).max(0) as usize;
        strip(&format!("{v:.decimals$}"))
    }
}

/// Python's `csv` writer, minimal quoting.
fn csv_field(s: &str) -> String {
    if s.contains([',', '"', '\r', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_string()
    }
}

fn round_to(v: f64, d: i32) -> f64 {
    let m = 10f64.powi(d);
    (v * m).round_ties_even() / m
}

/// `split_timestamps`: the value to write to the 24-bit TimeStamp channel
/// (nudged so edflib's truncation lands on the right step) and the residual.
pub fn split_timestamp(ts: f64, low: f64, high: f64) -> (f64, f64) {
    let gain = (high - low) / f64::from(BDF_DIGITAL_MAX - BDF_DIGITAL_MIN);
    let digital = ((ts - low) / gain).round_ties_even() + f64::from(BDF_DIGITAL_MIN);
    let decoded = low + (digital - f64::from(BDF_DIGITAL_MIN)) * gain;
    let written = decoded + if digital >= 0.0 { 0.25 } else { -0.25 } * gain;
    (written, ts - decoded)
}

/// The channels of an ADC mask (most significant first, as explorepy keeps
/// it), channel 1 first.
pub fn mask_channels(adc_mask: &[u8]) -> Vec<usize> {
    adc_mask
        .iter()
        .rev()
        .enumerate()
        .filter(|(_, &f)| f == 1)
        .map(|(i, _)| i)
        .collect()
}

enum Sink {
    Csv(BufWriter<File>),
    Edf(Box<Edf>),
}

struct Edf {
    w: BdfWriter,
    data: Vec<Vec<f64>>,
    timestamps: Vec<f64>,
    annotations: Vec<(f64, String)>,
    has_timestamp: bool,
    range: Option<(f64, f64)>,
    clipped: bool,
}

/// One output file (`FileRecorder`).
pub struct FileRecorder {
    path: PathBuf,
    sink: Option<Sink>,
    pub file_type: FileType,
    labels: Vec<String>,
    unit: Vec<String>,
    adc_mask: Option<Vec<u8>>,
    device_name: String,
    fs: u32,
    batch: bool,
    timestamp: String,
    imp_freq: Option<f64>,
    is_imp_running: bool,
    rec_time_offset: Option<f64>,
}

/// What a recorder takes.
#[derive(Debug, Clone, Copy)]
pub enum Record<'a> {
    Exg(&'a ExgPacket),
    Orientation {
        timestamp: f64,
        orn: &'a Orientation,
    },
}

fn orn_values(orn: &Orientation) -> Vec<f64> {
    let mut v: Vec<f64> = orn
        .acc
        .iter()
        .chain(&orn.gyro)
        .chain(&orn.mag)
        .copied()
        .collect();
    if let Some(q) = orn.quat {
        v.extend(q);
    }
    v
}

impl FileRecorder {
    #[allow(clippy::too_many_arguments)]
    fn new(
        filename: &str,
        labels: Vec<String>,
        fs: f64,
        units: Vec<String>,
        mins: Option<Vec<f64>>,
        maxs: Option<Vec<f64>>,
        adc_mask: Option<Vec<u8>>,
        device_name: &str,
        file_type: FileType,
        overwrite: bool,
        batch: bool,
    ) -> Result<Self> {
        if filename.contains(['<', '>', '{', '}', '[', ']', '~', '`', '*', '%']) {
            return Err(Error::InvalidArguments(
                "Invalid character in file name".into(),
            ));
        }
        let ext = if file_type == FileType::Edf {
            "bdf"
        } else {
            "csv"
        };
        let path = PathBuf::from(format!("{filename}.{ext}"));
        if !overwrite && path.exists() {
            return Err(Error::General(format!(
                "{} already exists!",
                path.display()
            )));
        }
        let sink = match file_type {
            FileType::Csv => {
                let f = File::create(&path)
                    .map_err(|e| Error::General(format!("{}: {e}", path.display())))?;
                let mut f = BufWriter::new(f);
                let header = if batch {
                    format!("{}\n", labels.join(","))
                } else {
                    format!(
                        "{}\r\n",
                        labels
                            .iter()
                            .map(|l| csv_field(l))
                            .collect::<Vec<_>>()
                            .join(",")
                    )
                };
                f.write_all(header.as_bytes()).map_err(io)?;
                f.flush().map_err(io)?;
                Sink::Csv(f)
            }
            FileType::Edf => {
                let (mins, maxs) = (mins.expect("edf ranges"), maxs.expect("edf ranges"));
                if units.len() != labels.len()
                    || labels.len() != mins.len()
                    || labels.len() != maxs.len()
                {
                    return Err(Error::InvalidArguments(
                        "ch_label, ch_unit, ch_min and ch_max must have the same length!".into(),
                    ));
                }
                let has_timestamp = labels[0] == "TimeStamp";
                let (mut l, mut u, mut lo, mut hi) = (labels.clone(), units.clone(), mins, maxs);
                if has_timestamp {
                    l.insert(1, "TimeStampFine".into());
                    u.insert(1, "s".into());
                    lo.insert(1, -TIMESTAMP_FINE_RANGE);
                    hi.insert(1, TIMESTAMP_FINE_RANGE);
                }
                let mut w = BdfWriter::create(&path, l.len(), true)?;
                w.set_equipment(device_name);
                w.set_start(LocalTime::now());
                for i in 0..l.len() {
                    w.set_signal_header(
                        i,
                        SignalHeader {
                            label: l[i].clone(),
                            dimension: u[i].clone(),
                            sample_frequency: fs as u32,
                            physical_max: hi[i],
                            physical_min: lo[i],
                            digital_max: BDF_DIGITAL_MAX,
                            digital_min: BDF_DIGITAL_MIN,
                            prefilter: String::new(),
                            transducer: String::new(),
                        },
                    );
                }
                Sink::Edf(Box::new(Edf {
                    w,
                    data: vec![Vec::new(); l.len()],
                    timestamps: Vec::new(),
                    annotations: Vec::new(),
                    has_timestamp,
                    range: None,
                    clipped: false,
                }))
            }
        };
        Ok(Self {
            path,
            sink: Some(sink),
            file_type,
            labels,
            unit: units,
            adc_mask,
            device_name: device_name.to_string(),
            fs: fs as u32,
            batch,
            timestamp: String::new(),
            imp_freq: None,
            is_imp_running: false,
            rec_time_offset: None,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn fs(&self) -> u32 {
        self.fs
    }

    fn csv_row(f: &mut BufWriter<File>, cells: &[String], batch: bool) -> Result<()> {
        let line = cells
            .iter()
            .map(|c| if batch { c.clone() } else { csv_field(c) })
            .collect::<Vec<_>>()
            .join(",");
        f.write_all(line.as_bytes()).map_err(io)?;
        f.write_all(if batch { b"\n" } else { b"\r\n" }).map_err(io)
    }

    /// The columns (time first) of what `rec` adds: EXG masked by the
    /// recorder's ADC mask, rounded unless batch.
    fn columns(&mut self, rec: Record<'_>) -> Vec<Vec<f64>> {
        let fs = f64::from(self.fs.max(1));
        let mut rows: Vec<Vec<f64>> = match rec {
            Record::Exg(p) => {
                let n = p.data.first().map_or(0, Vec::len);
                if self.rec_time_offset.is_none() {
                    self.rec_time_offset = Some(p.timestamp);
                }
                let mut rows = vec![(0..n)
                    .map(|k| p.timestamp + k as f64 / fs)
                    .collect::<Vec<f64>>()];
                let keep: Vec<usize> = match (
                    &self.adc_mask,
                    self.batch && self.file_type == FileType::Csv,
                ) {
                    (Some(mask), false) => mask_channels(mask),
                    _ => (0..p.data.len()).collect(),
                };
                rows.extend(keep.iter().filter_map(|&c| p.data.get(c).cloned()));
                rows
            }
            Record::Orientation { timestamp, orn } => std::iter::once(vec![timestamp])
                .chain(orn_values(orn).into_iter().map(|v| vec![v]))
                .collect(),
        };
        if !(self.batch && self.file_type == FileType::Csv) {
            for (i, r) in rows.iter_mut().enumerate() {
                for v in r.iter_mut() {
                    *v = round_to(*v, if i == 0 { 5 } else { 4 });
                }
            }
        }
        rows
    }

    /// `write_data`: one packet.
    pub fn write_data(&mut self, rec: Record<'_>) -> Result<()> {
        let rows = self.columns(rec);
        let batch = self.batch;
        let fs = self.fs as usize;
        match self
            .sink
            .as_mut()
            .ok_or_else(|| Error::General("recorder stopped".into()))?
        {
            Sink::Csv(f) => {
                let n = rows.first().map_or(0, Vec::len);
                for k in 0..n {
                    let cells: Vec<String> = rows
                        .iter()
                        .map(|r| {
                            if batch {
                                fmt_g12(r[k])
                            } else {
                                py_float_repr(r[k])
                            }
                        })
                        .collect();
                    Self::csv_row(f, &cells, batch)?;
                }
                if !batch {
                    f.flush().map_err(io)?;
                }
                Ok(())
            }
            Sink::Edf(e) => {
                let mut rows = rows;
                let timestamps = rows[0].clone();
                if e.has_timestamp {
                    let ts = rows.remove(0);
                    let (low, high) = *e.range.get_or_insert_with(|| {
                        let low = ts[0].floor();
                        (low, low + TIMESTAMP_SPAN)
                    });
                    e.w.set_physical_minimum(0, low);
                    e.w.set_physical_maximum(0, high);
                    if ts.last().is_some_and(|&t| t > high) && !e.clipped {
                        e.clipped = true;
                        log::warn!(
                            "Recording exceeds {} h, BDF timestamps are clipped",
                            TIMESTAMP_SPAN as u64 / 3600
                        );
                    }
                    let (written, fine): (Vec<f64>, Vec<f64>) = ts
                        .iter()
                        .map(|&t| split_timestamp(t.clamp(low, high), low, high))
                        .unzip();
                    rows.insert(0, fine);
                    rows.insert(0, written);
                }
                if rows.len() != e.data.len() {
                    return Err(Error::InvalidArguments(format!(
                        "Input first dimension must be {}",
                        e.data.len()
                    )));
                }
                for (d, r) in e.data.iter_mut().zip(rows) {
                    d.extend(r);
                }
                e.timestamps.extend(timestamps);
                let n = (e.data[0].len() / fs.max(1)) * fs;
                if n > 0 {
                    let chunk: Vec<Vec<f64>> =
                        e.data.iter_mut().map(|d| d.drain(..n).collect()).collect();
                    e.w.write_samples(&chunk)?;
                    Self::write_annotations(e, fs, false);
                }
                Ok(())
            }
        }
    }

    fn write_annotations(e: &mut Edf, fs: usize, flush: bool) {
        if e.timestamps.is_empty() {
            return;
        }
        let last = *e.timestamps.last().expect("non-empty");
        let mut keep = Vec::new();
        for (ts, code) in std::mem::take(&mut e.annotations) {
            let idx = match e.timestamps.iter().position(|&t| t > ts) {
                Some(i) => i as i64 - 1,
                None if flush && last == ts => e.timestamps.len() as i64 - 1,
                None => -1,
            };
            if idx != -1 {
                e.w.write_annotation(idx as f64 / fs as f64, 0.001, &code);
            } else {
                keep.push((ts, code));
            }
        }
        e.annotations = keep;
    }

    /// `set_marker`.
    pub fn set_marker(&mut self, m: &MarkerPacket) -> Result<()> {
        let ts = round_to(m.timestamp, 4);
        let label = m.label();
        let batch = self.batch;
        match self
            .sink
            .as_mut()
            .ok_or_else(|| Error::General("recorder stopped".into()))?
        {
            Sink::Csv(f) => {
                Self::csv_row(f, &[py_float_repr(ts), label], batch)?;
                f.flush().map_err(io)
            }
            Sink::Edf(e) => {
                if self.rec_time_offset.is_none() {
                    self.rec_time_offset = Some(ts);
                }
                e.annotations.push((ts, label));
                Ok(())
            }
        }
    }

    /// `write_meta`.
    pub fn write_meta(&mut self) -> Result<()> {
        let mask = self.adc_mask.clone().unwrap_or_default();
        let channels: Vec<String> = mask_channels(&mask)
            .iter()
            .map(|i| format!("ch{}", i + 1))
            .collect();
        let batch = self.batch;
        let mut cells = vec![
            self.timestamp.clone(),
            self.device_name.clone(),
            self.fs.to_string(),
            channels.join(" "),
            self.unit.concat(),
        ];
        if !batch {
            if let Some(f) = self.imp_freq {
                cells.push(py_float_repr(f));
            }
        }
        cells.push(if self.is_imp_running { "True" } else { "False" }.into());
        match self.sink.as_mut() {
            Some(Sink::Csv(f)) => {
                Self::csv_row(f, &cells, batch)?;
                f.flush().map_err(io)
            }
            _ => Err(Error::General("meta files are CSV".into())),
        }
    }

    /// `stop`: flushes and closes.
    pub fn stop(&mut self) -> Result<()> {
        match self.sink.take() {
            Some(Sink::Csv(mut f)) => f.flush().map_err(io),
            Some(Sink::Edf(mut e)) => {
                let fs = self.fs as usize;
                if e.data.first().is_some_and(|d| !d.is_empty()) {
                    let rest: Vec<Vec<f64>> = e.data.iter_mut().map(std::mem::take).collect();
                    e.w.write_samples(&rest)?;
                }
                Self::write_annotations(&mut e, fs, true);
                e.w.close()
            }
            None => Err(Error::General(
                "Usage Error: File object has not been created yet.".into(),
            )),
        }
    }

    pub fn labels(&self) -> &[String] {
        &self.labels
    }
}

impl Drop for FileRecorder {
    fn drop(&mut self) {
        if self.sink.is_some() {
            let _ = self.stop();
        }
    }
}

fn io(e: std::io::Error) -> Error {
    Error::General(e.to_string())
}

/// `create_exg_recorder`: `TimeStamp` and the channels of `adc_mask` (or
/// `channel_names`, unmasked).
#[allow(clippy::too_many_arguments)]
pub fn create_exg_recorder(
    filename: &str,
    file_type: FileType,
    adc_mask: &[u8],
    fs: f64,
    overwrite: bool,
    channel_names: Option<&[String]>,
    batch: bool,
    device_name: &str,
) -> Result<FileRecorder> {
    let keep = mask_channels(adc_mask);
    let labels: Vec<String> = match channel_names {
        Some(n) => std::iter::once("TimeStamp".to_string())
            .chain(n.iter().cloned())
            .collect(),
        None => std::iter::once("TimeStamp".to_string())
            .chain(keep.iter().map(|i| format!("ch{}", i + 1)))
            .collect(),
    };
    let units = std::iter::once("s".to_string())
        .chain(keep.iter().map(|_| "uV".to_string()))
        .collect();
    let maxs = std::iter::once(21600.0)
        .chain(keep.iter().map(|_| EXG_MAX_LIM))
        .collect();
    let mins = std::iter::once(0.0)
        .chain(keep.iter().map(|_| EXG_MIN_LIM))
        .collect();
    FileRecorder::new(
        filename,
        labels,
        fs,
        units,
        Some(mins),
        Some(maxs),
        Some(adc_mask.to_vec()),
        device_name,
        file_type,
        overwrite,
        batch,
    )
}

/// `create_orn_recorder`: `TimeStamp` and `n_chan` orientation channels at
/// 20 Hz.
pub fn create_orn_recorder(
    filename: &str,
    file_type: FileType,
    overwrite: bool,
    n_chan: usize,
    batch: bool,
    device_name: &str,
) -> Result<FileRecorder> {
    let n = n_chan.min(13);
    let labels = std::iter::once("TimeStamp")
        .chain(ORN_CHANNELS[..n].iter().copied())
        .map(String::from)
        .collect();
    let units = std::iter::once("s")
        .chain(ORN_UNITS[..n].iter().copied())
        .map(String::from)
        .collect();
    let maxs = [
        21600.0, 2000.0, 2000.0, 2000.0, 250000.0, 250000.0, 250000.0, 50000.0, 50000.0, 50000.0,
        1.0, 1.0, 1.0, 1.0,
    ];
    let mins = [
        0.0, -2000.0, -2000.0, -2000.0, -250000.0, -250000.0, -250000.0, -50000.0, -50000.0,
        -50000.0, -1.0, -1.0, -1.0, -1.0,
    ];
    FileRecorder::new(
        filename,
        labels,
        20.0,
        units,
        Some(mins[..=n].to_vec()),
        Some(maxs[..=n].to_vec()),
        None,
        device_name,
        file_type,
        overwrite,
        batch,
    )
}

/// `create_marker_recorder`: `TimeStamp,Code`, CSV.
pub fn create_marker_recorder(
    filename: &str,
    overwrite: bool,
    batch: bool,
) -> Result<FileRecorder> {
    FileRecorder::new(
        filename,
        vec!["TimeStamp".into(), "Code".into()],
        0.0,
        vec!["s".into(), "-".into()],
        None,
        None,
        None,
        "Explore",
        FileType::Csv,
        overwrite,
        batch,
    )
}

/// `create_meta_recorder`: `TimeOffset,Device,sr,adcMask,ExGUnits`, then
/// `ImpFreq` (when given) and `ImpRunning`.
#[allow(clippy::too_many_arguments)]
pub fn create_meta_recorder(
    filename: &str,
    fs: f64,
    adc_mask: &[u8],
    device_name: &str,
    overwrite: bool,
    batch: bool,
    imp_freq: Option<f64>,
    is_imp_running: bool,
) -> Result<FileRecorder> {
    let mut header: Vec<String> = ["TimeOffset", "Device", "sr", "adcMask", "ExGUnits"]
        .map(String::from)
        .to_vec();
    if imp_freq.is_some() {
        header.push("ImpFreq".into());
    }
    header.push("ImpRunning".into());
    let mut r = FileRecorder::new(
        filename,
        header,
        fs,
        vec!["uV".into()],
        None,
        None,
        Some(adc_mask.to_vec()),
        device_name,
        FileType::Csv,
        overwrite,
        batch,
    )?;
    r.imp_freq = imp_freq;
    r.is_imp_running = is_imp_running;
    Ok(r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::explorepy::MarkerKind;

    fn tmp(name: &str) -> String {
        std::env::temp_dir()
            .join(format!("mentalab-rec-{}-{name}", std::process::id()))
            .display()
            .to_string()
    }

    #[test]
    fn numbers() {
        assert_eq!(fmt_g12(1234.5678), "1234.5678");
        assert_eq!(fmt_g12(0.1 + 0.2), "0.3");
        assert_eq!(fmt_g12(1e-5), "1e-05");
        assert_eq!(fmt_g12(123456789012345.0), "1.23456789012e+14");
        assert_eq!(fmt_g12(-2.0), "-2");
        let (w, fine) = split_timestamp(1000.123456, 1000.0, 1000.0 + TIMESTAMP_SPAN);
        assert!((w + fine - 1000.123456).abs() < 0.01);
        assert!(fine.abs() < 0.02);
    }

    #[test]
    fn live_csv_like_python() {
        let base = tmp("live");
        let mut r = create_exg_recorder(
            &format!("{base}_ExG"),
            FileType::Csv,
            &[0, 0, 0, 0, 0, 1, 0, 1],
            250.0,
            true,
            None,
            false,
            "Explore_T",
        )
        .unwrap();
        r.write_data(Record::Exg(&ExgPacket {
            timestamp: 12.000004,
            data: vec![vec![1.23456], vec![2.0], vec![3.0], vec![4.0]],
        }))
        .unwrap();
        r.stop().unwrap();
        let text = std::fs::read_to_string(format!("{base}_ExG.csv")).unwrap();
        assert_eq!(text, "TimeStamp,ch1,ch3\r\n12.0,1.2346,3.0\r\n");
        let mut m = create_marker_recorder(&format!("{base}_Marker"), true, false).unwrap();
        m.set_marker(&MarkerPacket {
            timestamp: 12.34567,
            kind: MarkerKind::PushButton,
            code: "1".into(),
            mac: None,
        })
        .unwrap();
        m.stop().unwrap();
        assert_eq!(
            std::fs::read_to_string(format!("{base}_Marker.csv")).unwrap(),
            "TimeStamp,Code\r\n12.3457,pb_1\r\n"
        );
        let mut meta = create_meta_recorder(
            &format!("{base}_Meta"),
            250.0,
            &[1; 8],
            "Explore_T",
            true,
            false,
            Some(62.5),
            true,
        )
        .unwrap();
        meta.write_meta().unwrap();
        meta.stop().unwrap();
        assert_eq!(
            std::fs::read_to_string(format!("{base}_Meta.csv")).unwrap(),
            "TimeOffset,Device,sr,adcMask,ExGUnits,ImpFreq,ImpRunning\r\n,Explore_T,250,ch1 ch2 ch3 ch4 ch5 ch6 ch7 ch8,uV,62.5,True\r\n"
        );
        for f in ["ExG", "Marker", "Meta"] {
            let _ = std::fs::remove_file(format!("{base}_{f}.csv"));
        }
    }

    #[test]
    fn bdf_with_fine_timestamps_and_annotation() {
        let base = tmp("bdf");
        let mut r = create_exg_recorder(
            &base,
            FileType::Edf,
            &[1; 8],
            4.0,
            true,
            None,
            false,
            "Explore_T",
        )
        .unwrap();
        for k in 0..6 {
            let t = 100.0 + f64::from(k) * 0.25;
            r.write_data(Record::Exg(&ExgPacket {
                timestamp: t,
                data: vec![vec![f64::from(k)]; 8],
            }))
            .unwrap();
            if k == 2 {
                r.set_marker(&MarkerPacket {
                    timestamp: t,
                    kind: MarkerKind::Software,
                    code: "go".into(),
                    mac: None,
                })
                .unwrap();
            }
        }
        r.stop().unwrap();
        let b = std::fs::read(format!("{base}.bdf")).unwrap();
        let _ = std::fs::remove_file(format!("{base}.bdf"));
        let ns: usize = std::str::from_utf8(&b[252..256])
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        assert_eq!(ns, 11); // TimeStamp, TimeStampFine, 8 channels, annotations
        let label = |i: usize| {
            std::str::from_utf8(&b[256 + 16 * i..256 + 16 * (i + 1)])
                .unwrap()
                .trim()
                .to_string()
        };
        assert_eq!(
            (label(0), label(1), label(2)),
            ("TimeStamp".into(), "TimeStampFine".into(), "ch1".into())
        );
        let pmin = std::str::from_utf8(&b[256 + ns * 104..256 + ns * 104 + 8])
            .unwrap()
            .trim()
            .to_string();
        assert_eq!(pmin, "100");
        assert!(String::from_utf8_lossy(&b).contains("+0.5\x150.001\x14sw_go"));
    }
}
