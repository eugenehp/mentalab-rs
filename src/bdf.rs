//! A BDF+ (24-bit EDF+) writer, equivalent to what explorepy gets from
//! pyedflib / edflib: one-second data records, a `BDF Annotations` signal of
//! 38 samples (114 bytes, one annotation and the record's time stamp) per
//! record, and edflib's conversion of physical values to digital ones
//! (`phys / bitvalue - offset`, truncated toward zero, clipped).

use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::Path;

use crate::core::{Error, Result};
use crate::explorepy::LocalTime;

/// One signal's header (pyedflib's `setSignalHeader` dictionary).
#[derive(Debug, Clone, PartialEq)]
pub struct SignalHeader {
    pub label: String,
    pub dimension: String,
    pub sample_frequency: u32,
    pub physical_max: f64,
    pub physical_min: f64,
    pub digital_max: i32,
    pub digital_min: i32,
    pub prefilter: String,
    pub transducer: String,
}

/// Bytes of the annotation signal per record (edflib's
/// `EDFLIB_ANNOTATION_BYTES`).
const ANNOTATION_BYTES: usize = 114;

/// A BDF+ file being written.
pub struct BdfWriter {
    file: BufWriter<File>,
    signals: Vec<SignalHeader>,
    equipment: String,
    start: LocalTime,
    records: u64,
    header_written: bool,
    /// Samples waiting for a full record, per signal.
    pending: Vec<Vec<f64>>,
    annotations: Vec<(f64, f64, String)>,
}

fn field(s: &str, n: usize) -> Vec<u8> {
    let mut b: Vec<u8> = s
        .bytes()
        .map(|c| if (0x20..0x7F).contains(&c) { c } else { b'_' })
        .take(n)
        .collect();
    b.resize(n, b' ');
    b
}

/// A number in an 8-character header field, as edflib prints it.
fn number(v: f64) -> String {
    if v.fract() == 0.0 && v.abs() < 1e8 {
        return format!("{}", v as i64);
    }
    for decimals in (0..8).rev() {
        let s = format!("{v:.decimals$}");
        let s = if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s
        };
        if s.len() <= 8 {
            return s;
        }
    }
    format!("{}", v.round() as i64)
}

/// An onset or duration as an EDF+ TAL number: no exponent, trailing zeros
/// dropped.
fn tal_number(v: f64) -> String {
    let s = format!("{:.7}", v.abs());
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

const MONTHS: [&str; 12] = [
    "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC",
];

impl BdfWriter {
    /// Creates `path` for `signals` signals (headers set before the first
    /// write); refuses an existing file unless `overwrite`.
    pub fn create(path: &Path, signals: usize, overwrite: bool) -> Result<Self> {
        if !overwrite && path.exists() {
            return Err(Error::General(format!(
                "{} already exists!",
                path.display()
            )));
        }
        let file =
            File::create(path).map_err(|e| Error::General(format!("{}: {e}", path.display())))?;
        Ok(Self {
            file: BufWriter::new(file),
            signals: vec![
                SignalHeader {
                    label: String::new(),
                    dimension: String::new(),
                    sample_frequency: 1,
                    physical_max: 1.0,
                    physical_min: -1.0,
                    digital_max: 8_388_607,
                    digital_min: -8_388_608,
                    prefilter: String::new(),
                    transducer: String::new(),
                };
                signals
            ],
            equipment: String::new(),
            start: LocalTime::now(),
            records: 0,
            header_written: false,
            pending: vec![Vec::new(); signals],
            annotations: Vec::new(),
        })
    }

    pub fn set_equipment(&mut self, equipment: &str) {
        self.equipment = equipment.to_string();
    }

    pub fn set_start(&mut self, start: LocalTime) {
        self.start = start;
    }

    pub fn set_signal_header(&mut self, i: usize, h: SignalHeader) {
        self.signals[i] = h;
    }

    pub fn set_physical_minimum(&mut self, i: usize, v: f64) {
        self.signals[i].physical_min = v;
    }

    pub fn set_physical_maximum(&mut self, i: usize, v: f64) {
        self.signals[i].physical_max = v;
    }

    fn header(&self, records: i64) -> Vec<u8> {
        let ns = self.signals.len() + 1;
        let t = self.start;
        let mut h = Vec::with_capacity(256 * (ns + 1));
        h.push(0xFF);
        h.extend(field("BIOSEMI", 7));
        h.extend(field("X X X X", 80));
        let date = format!(
            "{:02}-{}-{}",
            t.day,
            MONTHS[usize::from(t.month.clamp(1, 12)) - 1],
            t.year
        );
        let equipment = if self.equipment.is_empty() {
            "X".to_string()
        } else {
            self.equipment.replace(' ', "_")
        };
        h.extend(field(&format!("Startdate {date} X X {equipment}"), 80));
        h.extend(field(
            &format!("{:02}.{:02}.{:02}", t.day, t.month, t.year.rem_euclid(100)),
            8,
        ));
        h.extend(field(
            &format!("{:02}.{:02}.{:02}", t.hour, t.minute, t.second),
            8,
        ));
        h.extend(field(&(256 * (ns + 1)).to_string(), 8));
        h.extend(field("BDF+C", 44));
        h.extend(field(&records.to_string(), 8));
        h.extend(field("1", 8));
        h.extend(field(&ns.to_string(), 4));
        let ann = SignalHeader {
            label: "BDF Annotations".into(),
            dimension: String::new(),
            sample_frequency: (ANNOTATION_BYTES / 3) as u32,
            physical_max: 1.0,
            physical_min: -1.0,
            digital_max: 8_388_607,
            digital_min: -8_388_608,
            prefilter: String::new(),
            transducer: String::new(),
        };
        let all: Vec<&SignalHeader> = self.signals.iter().chain(std::iter::once(&ann)).collect();
        for s in &all {
            h.extend(field(&s.label, 16));
        }
        for s in &all {
            h.extend(field(&s.transducer, 80));
        }
        for s in &all {
            h.extend(field(&s.dimension, 8));
        }
        for s in &all {
            h.extend(field(&number(s.physical_min), 8));
        }
        for s in &all {
            h.extend(field(&number(s.physical_max), 8));
        }
        for s in &all {
            h.extend(field(&s.digital_min.to_string(), 8));
        }
        for s in &all {
            h.extend(field(&s.digital_max.to_string(), 8));
        }
        for s in &all {
            h.extend(field(&s.prefilter, 80));
        }
        for s in &all {
            h.extend(field(&s.sample_frequency.to_string(), 8));
        }
        for _ in &all {
            h.extend(field("", 32));
        }
        h
    }

    /// edflib's physical → digital conversion.
    fn digital(s: &SignalHeader, v: f64) -> i32 {
        let bitvalue = (s.physical_max - s.physical_min) / f64::from(s.digital_max - s.digital_min);
        let offset = s.physical_max / bitvalue - f64::from(s.digital_max);
        let d = v / bitvalue - offset;
        if d.is_nan() {
            return 0;
        }
        d.trunc()
            .clamp(f64::from(s.digital_min), f64::from(s.digital_max)) as i32
    }

    fn write_record(&mut self, take: &[Vec<f64>]) -> Result<()> {
        if !self.header_written {
            let h = self.header(-1);
            self.file.write_all(&h).map_err(io)?;
            self.header_written = true;
        }
        for (s, samples) in self.signals.iter().zip(take) {
            for &v in samples {
                let d = Self::digital(s, v);
                self.file.write_all(&d.to_le_bytes()[..3]).map_err(io)?;
            }
        }
        let tal = format!("+{}\x14\x14\0", self.records);
        let mut ann = tal.into_bytes();
        ann.resize(ANNOTATION_BYTES, 0);
        self.file.write_all(&ann).map_err(io)?;
        self.records += 1;
        Ok(())
    }

    /// `writeSamples`: one row per signal; whole records are written as soon
    /// as they are complete.
    pub fn write_samples(&mut self, data: &[Vec<f64>]) -> Result<()> {
        for (p, d) in self.pending.iter_mut().zip(data) {
            p.extend_from_slice(d);
        }
        loop {
            let complete = self
                .signals
                .iter()
                .zip(&self.pending)
                .all(|(s, p)| p.len() >= s.sample_frequency as usize);
            if !complete {
                return Ok(());
            }
            let take: Vec<Vec<f64>> = self
                .signals
                .iter()
                .zip(self.pending.iter_mut())
                .map(|(s, p)| p.drain(..s.sample_frequency as usize).collect())
                .collect();
            self.write_record(&take)?;
        }
    }

    /// `writeAnnotation(onset, duration, text)`, in seconds from the start.
    pub fn write_annotation(&mut self, onset: f64, duration: f64, text: &str) {
        self.annotations.push((onset, duration, text.to_string()));
    }

    /// Pads and writes the last record, writes the annotations into the
    /// records' annotation signal (one per record, in order), and the record
    /// count into the header.
    pub fn close(mut self) -> Result<()> {
        if self.pending.iter().any(|p| !p.is_empty()) || !self.header_written {
            let take: Vec<Vec<f64>> = self
                .signals
                .iter()
                .zip(self.pending.iter_mut())
                .map(|(s, p)| {
                    let mut v: Vec<f64> = std::mem::take(p);
                    v.resize(s.sample_frequency as usize, 0.0);
                    v
                })
                .collect();
            self.write_record(&take)?;
        }
        let record_bytes: u64 = self
            .signals
            .iter()
            .map(|s| u64::from(s.sample_frequency) * 3)
            .sum::<u64>()
            + ANNOTATION_BYTES as u64;
        let header_len = 256 * (self.signals.len() as u64 + 2);
        let mut annotations = std::mem::take(&mut self.annotations);
        annotations.sort_by(|a, b| a.0.total_cmp(&b.0));
        if annotations.len() as u64 > self.records {
            log::warn!(
                "{} annotations do not fit in {} records",
                annotations.len(),
                self.records
            );
        }
        for (k, (onset, duration, text)) in
            annotations.iter().enumerate().take(self.records as usize)
        {
            let sign = if *onset < 0.0 { '-' } else { '+' };
            let mut tal = format!("+{}\x14\x14\0", k).into_bytes();
            let mut text: String = text.chars().filter(|c| !c.is_control()).collect();
            let head = format!(
                "{sign}{}\x15{}\x14",
                tal_number(*onset),
                tal_number(*duration)
            );
            let room = ANNOTATION_BYTES - tal.len() - head.len() - 2;
            while text.len() > room {
                text.pop();
            }
            tal.extend(head.as_bytes());
            tal.extend(text.as_bytes());
            tal.extend(b"\x14\0");
            tal.resize(ANNOTATION_BYTES, 0);
            let at = header_len + k as u64 * record_bytes + record_bytes - ANNOTATION_BYTES as u64;
            self.file.seek(SeekFrom::Start(at)).map_err(io)?;
            self.file.write_all(&tal).map_err(io)?;
        }
        self.file.seek(SeekFrom::Start(236)).map_err(io)?;
        self.file
            .write_all(&field(&self.records.to_string(), 8))
            .map_err(io)?;
        self.file.flush().map_err(io)
    }
}

fn io(e: std::io::Error) -> Error {
    Error::General(e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_a_readable_bdf_plus() {
        let path = std::env::temp_dir().join(format!("mentalab-bdf-{}.bdf", std::process::id()));
        let mut w = BdfWriter::create(&path, 1, true).unwrap();
        w.set_equipment("Explore_TEST");
        w.set_signal_header(
            0,
            SignalHeader {
                label: "ch1".into(),
                dimension: "uV".into(),
                sample_frequency: 4,
                physical_max: 400_000.0,
                physical_min: -400_000.0,
                digital_max: 8_388_607,
                digital_min: -8_388_608,
                prefilter: String::new(),
                transducer: String::new(),
            },
        );
        w.write_samples(&[vec![0.0, 1.0, -1.0, 400_000.0, 5.0]])
            .unwrap();
        w.write_annotation(0.25, 0.001, "sw_go");
        w.close().unwrap();
        let b = std::fs::read(&path).unwrap();
        let _ = std::fs::remove_file(&path);
        assert_eq!(&b[..8], b"\xFFBIOSEMI");
        assert_eq!(&b[192..197], b"BDF+C");
        assert_eq!(std::str::from_utf8(&b[236..244]).unwrap().trim(), "2");
        assert_eq!(b.len(), 768 + 2 * (4 * 3 + 114));
        // 400000 is the physical maximum.
        assert_eq!(&b[768 + 9..768 + 12], &8_388_607i32.to_le_bytes()[..3]);
        let ann = &b[768 + 12..768 + 12 + 114];
        let text = String::from_utf8_lossy(ann);
        assert!(
            text.starts_with("+0\x14\x14\0+0.25\x150.001\x14sw_go\x14\0"),
            "{text:?}"
        );
    }
}
