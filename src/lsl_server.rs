//! explorepy 4.6's `LslServer` (`push2lsl`): three Lab Streaming Layer
//! outlets — `<device>_ExG` (the channels of the ADC mask, float32, the
//! device's rate), `<device>_ORN` (orientation, 20 Hz) and `<device>_Marker`
//! (strings) — with explorepy's stream metadata, through the crate's LSL
//! layer (`rlsl-*` features).

use crate::lsl::{Channel, Format, Outlet, StreamSpec};

use crate::explorepy::{DeviceInfo, Orientation};
use crate::processor::{ExgPacket, MarkerPacket};
use crate::record::{mask_channels, ORN_CHANNELS, ORN_UNITS};

/// The three outlets.
pub struct LslServer {
    pub device_name: String,
    adc_mask: Vec<u8>,
    exg: Outlet,
    orn: Outlet,
    marker: Outlet,
    orn_ch: usize,
}

impl LslServer {
    /// `adc_mask` and `channel_names` from the device's settings (names are
    /// used when there is one per mask entry, else `ch1`…).
    pub fn new(
        device_name: &str,
        info: &DeviceInfo,
        adc_mask: &[u8],
        channel_names: Option<&[String]>,
    ) -> Self {
        let names: Vec<String> = match channel_names {
            Some(n) if n.len() == adc_mask.len() => n.to_vec(),
            _ => (1..=64).map(|i| format!("ch{i}")).collect(),
        };
        let keep = mask_channels(adc_mask);
        let exg = StreamSpec {
            name: format!("{device_name}_ExG"),
            kind: "ExG".into(),
            channel_count: keep.len() as u32,
            srate: info.sampling_rate,
            format: Format::Float32,
            source_id: format!("{device_name}_ExG"),
            manufacturer: Some("Mentalab".into()),
            channels: keep
                .iter()
                .map(|&i| Channel {
                    label: names.get(i).cloned().unwrap_or_default(),
                    unit: "uV".into(),
                    kind: "ExG".into(),
                })
                .collect(),
        };
        let orn_ch = info.orientation_channel_count();
        let orn = StreamSpec {
            name: format!("{device_name}_ORN"),
            kind: "ORN".into(),
            channel_count: orn_ch as u32,
            srate: 20.0,
            format: Format::Float32,
            source_id: format!("{device_name}_ORN"),
            manufacturer: Some("Mentalab".into()),
            // explorepy describes all 13, whatever the stream carries.
            channels: ORN_CHANNELS
                .iter()
                .zip(ORN_UNITS)
                .map(|(c, u)| Channel {
                    label: (*c).into(),
                    unit: u.into(),
                    kind: "ORN".into(),
                })
                .collect(),
        };
        let marker = StreamSpec {
            name: format!("{device_name}_Marker"),
            kind: "Markers".into(),
            channel_count: 1,
            srate: 0.0,
            format: Format::String,
            source_id: format!("{device_name}_Markers"),
            manufacturer: None,
            channels: Vec::new(),
        };
        log::info!(
            "LSL Streams have been created with names/source IDs as the following:\n\t\t\t\t\t {device_name}_ExG\n\t\t\t\t\t {device_name}_ORN\n\t\t\t\t\t {device_name}_Markers\n"
        );
        Self {
            device_name: device_name.into(),
            adc_mask: adc_mask.to_vec(),
            orn: Outlet::new(&orn),
            exg: Outlet::new(&exg),
            marker: Outlet::new(&marker),
            orn_ch,
        }
    }

    /// `push_exg`: the mask's channels, as a chunk.
    pub fn push_exg(&self, p: &ExgPacket) {
        let keep = mask_channels(&self.adc_mask);
        let n = p.data.first().map_or(0, Vec::len);
        let mut flat = Vec::with_capacity(n * keep.len());
        for k in 0..n {
            for &c in &keep {
                flat.push(p.data.get(c).and_then(|r| r.get(k)).copied().unwrap_or(0.0) as f32);
            }
        }
        if !flat.is_empty() {
            self.exg.push_chunk_f32(&flat, 0.0);
        }
    }

    /// `push_orn`.
    pub fn push_orn(&self, orn: &Orientation) {
        let mut v: Vec<f32> = orn
            .acc
            .iter()
            .chain(&orn.gyro)
            .chain(&orn.mag)
            .map(|&x| x as f32)
            .collect();
        if let Some(q) = orn.quat {
            v.extend(q.iter().map(|&x| x as f32));
        }
        v.resize(self.orn_ch, 0.0);
        self.orn.push_f32(&v, 0.0);
    }

    /// `push_marker`: the label (`sw_go`, `pb_1`…).
    pub fn push_marker(&self, m: &MarkerPacket) {
        self.marker.push_str(&[m.label()], 0.0);
    }
}
