//! The LSL layer over `rlsl` 0.1.3. See [`super`] for the contract.

use rlsl::prelude::{ChannelFormat, StreamInfo, StreamOutlet};

use super::{Format, StreamSpec};

pub(crate) fn local_clock() -> f64 {
    rlsl::prelude::local_clock()
}

/// A stream outlet.
pub(crate) struct Outlet(StreamOutlet);

#[allow(dead_code)] // not every crate pushes every sample type
impl Outlet {
    pub fn new(spec: &StreamSpec) -> Self {
        let format = match spec.format {
            Format::Float32 => ChannelFormat::Float32,
            Format::Double64 => ChannelFormat::Double64,
            Format::String => ChannelFormat::String,
        };
        let info = StreamInfo::new(
            &spec.name,
            &spec.kind,
            spec.channel_count,
            spec.srate,
            format,
            &spec.source_id,
        );
        let desc = info.desc();
        if let Some(m) = &spec.manufacturer {
            desc.append_child_value("manufacturer", m);
        }
        if !spec.channels.is_empty() {
            let channels = desc.append_child("channels");
            for c in &spec.channels {
                let ch = channels.append_child("channel");
                ch.append_child_value("label", &c.label);
                ch.append_child_value("unit", &c.unit);
                ch.append_child_value("type", &c.kind);
            }
        }
        // As liblsl's defaults: no chunking, 360 s (or samples) buffered.
        Self(StreamOutlet::new(&info, 0, 360))
    }

    pub fn push_f64(&self, sample: &[f64], t: f64) {
        self.0.push_sample_d(sample, t, true);
    }

    pub fn push_f32(&self, sample: &[f32], t: f64) {
        self.0.push_sample_f(sample, t, true);
    }

    pub fn push_chunk_f32(&self, samples: &[f32], t: f64) {
        self.0.push_chunk_f(samples, t, true);
    }

    pub fn push_str(&self, sample: &[String], t: f64) {
        self.0.push_sample_str(sample, t, true);
    }
}
