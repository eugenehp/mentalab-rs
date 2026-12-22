//! Converting an Explore Pro's memory recording (`.BIN`) to CSV or BDF+, as
//! explorepy 4.6's `convert_bin`.
//!
//! The file is the device's packet stream. As explorepy, the device
//! information is read from the start of the file the way a live stream is
//! read; then every packet that follows an end marker is parsed, in batches
//! of 10 000, each batch handled by kind (EXG, orientation, device info,
//! commands, environment, markers sorted by time, calibration). A change of
//! sampling rate or ADC mask in the file starts new ExG (and meta) files.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use crate::core::{Error, Result};
use crate::explorepy::{
    pid, DeviceInfo, Frame, Packet, Reader, FLETCHER, MAX_PAYLOAD, TIMESTAMP_SCALE,
};
use crate::processor::{Message, StreamProcessor, Topic};
use crate::record::{
    create_exg_recorder, create_marker_recorder, create_meta_recorder, create_orn_recorder,
    FileRecorder, FileType, Record,
};
use crate::settings::py_float_repr;

/// Markers per batch (`batch_size`).
pub const BATCH_SIZE: usize = 10_000;

/// `check_bin_compatibility`: recordings start with a BLE info packet
/// (0x62–0x64); older ones need explorepy 3.
pub fn check_compatibility(bytes: &[u8]) -> Result<()> {
    match bytes.first().copied() {
        Some(pid::INFO_BLE | pid::INFO_HYP | pid::INFO_TIME_CMD) => Ok(()),
        _ => Err(Error::Unsupported(
            "this recording is from a legacy Explore device (explorepy 3.x reads it)".into(),
        )),
    }
}

/// `read_device_info`: the first device info packet, read as a live stream.
pub fn read_device_info(bytes: &[u8]) -> Result<DeviceInfo> {
    let mut reader = Reader::new();
    for chunk in bytes.chunks(4096) {
        for f in reader.push(chunk) {
            if let Packet::DeviceInfo(info) = f.packet {
                return Ok(info);
            }
        }
    }
    Err(Error::General(
        "Conversion ended incomplete. The binary file is corrupted.".into(),
    ))
}

/// The packets following each end marker (`_generate_packets_from_file`), in
/// batches of [`BATCH_SIZE`] markers, and the marker count.
pub fn file_batches(bytes: &[u8]) -> (Vec<Vec<Frame>>, usize) {
    let header_len = match bytes.first() {
        Some(&p) if p == pid::INFO_HYP || p == pid::INFO_TIME_CMD => 12,
        _ => 8,
    };
    let data_len = header_len - 4;
    // explorepy reads the first header, then the whole file after it.
    let first = &bytes[..header_len.min(bytes.len())];
    let buffer = [first, bytes].concat();
    let markers: Vec<usize> = buffer
        .windows(4)
        .enumerate()
        .filter(|(_, w)| *w == FLETCHER)
        .map(|(i, _)| i)
        .collect();
    let mut batches = Vec::new();
    for chunk in markers.chunks(BATCH_SIZE) {
        let mut batch = Vec::new();
        for &pos in chunk {
            let h = pos + 4;
            if h + header_len > buffer.len() {
                continue;
            }
            let hdr = &buffer[h..h + header_len];
            let payload_len = usize::from(u16::from_le_bytes([hdr[2], hdr[3]]));
            if payload_len > MAX_PAYLOAD || payload_len < data_len {
                continue;
            }
            let raw_ts = if header_len == 12 {
                u64::from_le_bytes(hdr[4..12].try_into().expect("8"))
            } else {
                u64::from(u32::from_le_bytes(hdr[4..8].try_into().expect("4")))
            };
            let start = h + header_len;
            let end = start + payload_len - data_len;
            if end > buffer.len() {
                continue;
            }
            match Packet::parse(hdr[0], &buffer[start..end]) {
                Ok(packet) => batch.push(Frame {
                    pid: hdr[0],
                    counter: hdr[1],
                    timestamp: raw_ts as f64 / TIMESTAMP_SCALE,
                    packet,
                }),
                Err(e) => log::warn!("Error processing packet: {}", e.0),
            }
        }
        batches.push(batch);
    }
    (batches, markers.len())
}

/// The order explorepy's `process_batch` handles a batch in.
fn batch_order(batch: Vec<Frame>) -> Vec<Frame> {
    let rank = |p: &Packet| match p {
        Packet::Exg(_) => 0,
        Packet::Orientation(_) => 1,
        Packet::DeviceInfo(_) => 2,
        Packet::CommandReceived { .. } => 3,
        Packet::CommandStatus { .. } => 4,
        Packet::Environment(_) => 5,
        Packet::Marker { .. } => 6,
        Packet::Calibration { .. } => 7,
        _ => 8,
    };
    let mut groups: Vec<Vec<Frame>> = vec![Vec::new(); 9];
    for f in batch {
        groups[rank(&f.packet)].push(f);
    }
    groups[6].sort_by(|a, b| a.timestamp.total_cmp(&b.timestamp));
    groups.into_iter().flatten().collect()
}

/// How to convert.
pub struct ConvertOptions {
    /// The output folder: relative to the working directory unless
    /// `out_dir_is_full`.
    pub out_dir: PathBuf,
    pub out_dir_is_full: bool,
    pub file_type: FileType,
    pub overwrite: bool,
    /// The meta file's device name (explorepy writes `None` here when
    /// converting without a connected device).
    pub device_name: Option<String>,
    /// Progress in percent, per batch.
    pub progress: Option<Box<dyn FnMut(f64)>>,
}

impl Default for ConvertOptions {
    fn default() -> Self {
        Self {
            out_dir: PathBuf::new(),
            out_dir_is_full: false,
            file_type: FileType::Edf,
            overwrite: false,
            device_name: None,
            progress: None,
        }
    }
}

/// The ADC mask a conversion records: all of a known PCB's channels, else
/// the info packet's mask.
fn conversion_mask(info: &DeviceInfo) -> Vec<u8> {
    let n = match info.board_id.as_deref() {
        Some(b) if b.contains("PCB_304_801_XXX") || b.contains("PCB_304_801p2_X") => Some(32),
        Some(b) if b.contains("PCB_305_801_XXX") || b.contains("PCB_304_891p2_X") => Some(16),
        Some(b) if b.contains("PCB_303_801E_XX") => Some(8),
        Some(b) if b.contains("PCB_305_801p2_X") => Some(64),
        _ => None,
    };
    n.map_or_else(|| info.adc_mask.clone(), |n| vec![1; n])
}

struct Recorders {
    exg: FileRecorder,
    orn: FileRecorder,
    marker: Option<FileRecorder>,
}

/// `convert_bin`: `bin_file` (`.BIN`) to `<name>_ExG`, `_ORN` (and for CSV
/// `_Marker`, `_Meta`) in the output folder. Returns the files written.
pub fn convert_bin(bin_file: &Path, mut opts: ConvertOptions) -> Result<Vec<PathBuf>> {
    let bytes = std::fs::read(bin_file)
        .map_err(|e| Error::General(format!("{}: {e}", bin_file.display())))?;
    check_compatibility(&bytes)?;
    if bin_file.extension().and_then(|e| e.to_str()) != Some("BIN") {
        return Err(Error::InvalidArguments(
            "File type error! File extension must be BIN.".into(),
        ));
    }
    let stem = bin_file
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("recording")
        .to_string();
    let out = if opts.out_dir_is_full {
        opts.out_dir.clone()
    } else {
        std::env::current_dir()
            .map_err(|e| Error::General(e.to_string()))?
            .join(&opts.out_dir)
    };
    let base = |suffix: &str| out.join(format!("{stem}_{suffix}")).display().to_string();
    let (exg_out, orn_out, marker_out, meta_out) =
        (base("ExG"), base("ORN"), base("Marker"), base("Meta"));
    let device_name = opts.device_name.clone().unwrap_or_else(|| "None".into());
    let ft = opts.file_type;

    let info = read_device_info(&bytes)?;
    let mask = conversion_mask(&info);
    let fs = info.sampling_rate;
    let mut written = Vec::new();
    let exg = create_exg_recorder(
        &exg_out,
        ft,
        &mask,
        fs,
        opts.overwrite,
        None,
        true,
        &device_name,
    )?;
    let orn = create_orn_recorder(
        &orn_out,
        ft,
        opts.overwrite,
        info.orientation_channel_count(),
        true,
        &device_name,
    )?;
    written.push(exg.path().to_path_buf());
    written.push(orn.path().to_path_buf());
    let marker = if ft == FileType::Csv {
        let m = create_marker_recorder(&marker_out, opts.overwrite, true)?;
        let mut meta = create_meta_recorder(
            &meta_out,
            fs,
            &mask,
            &device_name,
            opts.overwrite,
            true,
            None,
            false,
        )?;
        meta.write_meta()?;
        meta.stop()?;
        written.push(m.path().to_path_buf());
        written.push(meta.path().to_path_buf());
        Some(m)
    } else {
        None
    };
    let recs = Arc::new(Mutex::new(Recorders { exg, orn, marker }));
    let errors: Arc<Mutex<Vec<Error>>> = Arc::default();

    let processor = StreamProcessor::new(&device_name, false, false);
    // `read_device_info` ran through the processor too.
    processor.process(Frame {
        pid: pid::INFO_BLE,
        counter: 0,
        timestamp: 0.0,
        packet: Packet::DeviceInfo(info),
    });

    let (r, e) = (Arc::clone(&recs), Arc::clone(&errors));
    processor.subscribe(Topic::RawExg, move |m| {
        if let Message::Exg(p) = m {
            if let Err(err) = r.lock().expect("recorders").exg.write_data(Record::Exg(p)) {
                e.lock().expect("errors").push(err);
            }
        }
    });
    let (r, e) = (Arc::clone(&recs), Arc::clone(&errors));
    processor.subscribe(Topic::RawOrn, move |m| {
        if let Message::Orientation { timestamp, orn } = m {
            if let Err(err) = r
                .lock()
                .expect("recorders")
                .orn
                .write_data(Record::Orientation {
                    timestamp: *timestamp,
                    orn,
                })
            {
                e.lock().expect("errors").push(err);
            }
        }
    });
    let (r, e) = (Arc::clone(&recs), Arc::clone(&errors));
    processor.subscribe(Topic::Marker, move |m| {
        if let Message::Marker(mk) = m {
            let mut r = r.lock().expect("recorders");
            let res = match r.marker.as_mut() {
                Some(rec) => rec.set_marker(mk),
                None => r.exg.set_marker(mk),
            };
            if let Err(err) = res {
                e.lock().expect("errors").push(err);
            }
        }
    });
    let (batches, total) = file_batches(&bytes);
    let mut progress = 0.0;
    for batch in batches {
        let n = batch.len();
        for frame in batch_order(batch) {
            let ts = frame.timestamp;
            let is_info = matches!(frame.packet, Packet::DeviceInfo(_));
            processor.process(frame);
            if is_info {
                let (new, old) = (processor.device_info(), processor.old_device_info());
                if let (Some(new), Some(old)) = (new, old) {
                    if new.sampling_rate != old.sampling_rate || new.adc_mask != old.adc_mask {
                        let tag = py_float_repr(ts.round_ties_even());
                        let name = format!("{}_{tag}_ExG", &exg_out[..exg_out.len() - 4]);
                        let meta = format!("{}_{tag}_Meta", &meta_out[..meta_out.len() - 4]);
                        log::warn!(
                            "Creating a new file: {name}.{}",
                            if ft == FileType::Csv { "csv" } else { "bdf" }
                        );
                        let exg = create_exg_recorder(
                            &name,
                            ft,
                            &new.adc_mask,
                            new.sampling_rate,
                            opts.overwrite,
                            None,
                            true,
                            &device_name,
                        )?;
                        written.push(exg.path().to_path_buf());
                        let mut r = recs.lock().expect("recorders");
                        let mut old_exg = std::mem::replace(&mut r.exg, exg);
                        old_exg.stop()?;
                        if ft == FileType::Csv {
                            let mut m = create_meta_recorder(
                                &meta,
                                new.sampling_rate,
                                &new.adc_mask,
                                &device_name,
                                opts.overwrite,
                                true,
                                None,
                                false,
                            )?;
                            m.write_meta()?;
                            m.stop()?;
                            written.push(m.path().to_path_buf());
                        }
                    }
                }
            }
        }
        progress += n as f64 / total.max(1) as f64 * 100.0;
        if let Some(p) = opts.progress.as_mut() {
            p(progress.min(100.0).floor());
        }
    }
    if let Some(p) = opts.progress.as_mut() {
        p(100.0);
    }
    let mut r = recs.lock().expect("recorders");
    if let Some(m) = r.marker.as_mut() {
        m.stop()?;
    }
    r.exg.stop()?;
    r.orn.stop()?;
    if let Some(e) = errors.lock().expect("errors").drain(..).next() {
        log::warn!("conversion: {e}");
    }
    log::info!("Conversion process terminated.");
    Ok(written)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn packet(pid: u8, counter: u8, ts: u32, data: &[u8]) -> Vec<u8> {
        let mut v = vec![pid, counter];
        v.extend(((data.len() + 8) as u16).to_le_bytes());
        v.extend(ts.to_le_bytes());
        v.extend(data);
        v.extend(FLETCHER);
        v
    }

    fn info(rate_code: u8) -> Vec<u8> {
        let mut info = vec![0u8; 22];
        info[..15].copy_from_slice(b"PCB_303_801E_XX");
        info[16..18].copy_from_slice(&701u16.to_le_bytes());
        info[18] = rate_code;
        info[19] = 0xFF;
        info[20] = 1;
        info[21] = 0x22;
        packet(pid::INFO_BLE, 0, 0, &info)
    }

    #[test]
    fn converts_to_csv_like_explorepy() {
        let mut file = info(6);
        for k in 0..10u32 {
            let mut d = Vec::new();
            for ch in 0..8i32 {
                d.extend(&(ch * 100 + k as i32).to_be_bytes()[1..]);
            }
            file.extend(packet(pid::EEG98_BLE, k as u8, 100_000 + k * 400, &d));
        }
        file.extend(packet(pid::PUSHMARKER, 0, 100_800, &[7, 0]));
        // A rate change: new ExG and meta files.
        file.extend(info(5));
        let dir = std::env::temp_dir().join(format!("mentalab-bin-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bin = dir.join("DATA001.BIN");
        std::fs::write(&bin, &file).unwrap();
        let files = convert_bin(
            &bin,
            ConvertOptions {
                out_dir: dir.clone(),
                out_dir_is_full: true,
                file_type: FileType::Csv,
                overwrite: true,
                ..Default::default()
            },
        )
        .unwrap();
        let read = |n: &str| std::fs::read_to_string(dir.join(n)).unwrap();
        let exg = read("DATA001_ExG.csv");
        let lines: Vec<&str> = exg.lines().collect();
        assert_eq!(lines[0], "TimeStamp,ch1,ch2,ch3,ch4,ch5,ch6,ch7,ch8");
        // The first EXG packet follows the info packet's end marker.
        assert_eq!(lines.len(), 11);
        assert!(lines[1].starts_with("1,"), "{}", lines[1]);
        assert_eq!(read("DATA001_Marker.csv"), "TimeStamp,Code\n1.008,pb_7\n");
        assert_eq!(read("DATA001_Meta.csv"), "TimeOffset,Device,sr,adcMask,ExGUnits,ImpRunning\n,None,250,ch1 ch2 ch3 ch4 ch5 ch6 ch7 ch8,uV,False\n");
        assert!(
            files.iter().any(|f| f.ends_with("DATA001__0.0_Meta.csv")),
            "{files:?}"
        );
        assert!(
            files.iter().any(|f| f.ends_with("DATA001_0.0_ExG.csv")),
            "{files:?}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
