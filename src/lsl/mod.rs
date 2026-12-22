//! The LSL layer: the one place that names `rlsl`.
//!
//! The crate talks to Lab Streaming Layer only through what this module
//! exports, so moving to another `rlsl` version means writing one file here,
//! not editing the crate. Which file is built is a Cargo feature — `rlsl-013`
//! for `rlsl` 0.1.3; each such feature also turns on `lsl`, which is what the
//! rest of the crate is gated on.
//!
//! # The contract
//!
//! | Item | What it is |
//! |---|---|
//! | `local_clock()` | LSL's clock, seconds |
//! | `Outlet::new(&StreamSpec)` | an outlet with the stream's metadata (`manufacturer`, `channels/channel/{label,unit,type}`) |
//! | `Outlet` | `push_f64(sample, t)`, `push_f32(sample, t)`, `push_chunk_f32(samples, t)` (multiplexed), `push_str(sample, t)`; `t` of 0 is now |
//!
//! Nothing of a particular `rlsl` version crosses the boundary.
//!
//! `rlsl` is GPL-3.0: a build with an `rlsl-*` feature is GPL-3.0 as a
//! whole; without one, the crate keeps its own licence.

// Newest first, each excluding the ones above it, so that enabling two
// `rlsl-*` features builds the newer rather than failing. A new version goes
// at the top, e.g.
//
//     #[cfg(feature = "rlsl-014")]
//     #[path = "rlsl014.rs"]
//     mod imp;
//
// and the `rlsl-013` arm below gains `not(feature = "rlsl-014")`.

#[cfg(feature = "rlsl-013")]
#[path = "rlsl013.rs"]
mod imp;

#[cfg(not(feature = "rlsl-013"))]
compile_error!(
    "the `lsl` feature needs an rlsl version to build against: enable `rlsl-013` (which turns `lsl` on too)"
);

pub(crate) use imp::{local_clock, Outlet};

/// The sample type of a stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)] // not every crate streams every format
pub(crate) enum Format {
    Float32,
    Double64,
    String,
}

/// One channel's metadata.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Channel {
    pub label: String,
    pub unit: String,
    pub kind: String,
}

/// An outlet's stream description.
#[derive(Debug, Clone)]
pub(crate) struct StreamSpec {
    pub name: String,
    pub kind: String,
    pub channel_count: u32,
    /// 0 for an irregular stream.
    pub srate: f64,
    pub format: Format,
    pub source_id: String,
    pub manufacturer: Option<String>,
    pub channels: Vec<Channel>,
}
