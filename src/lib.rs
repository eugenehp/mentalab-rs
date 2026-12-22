//! # mentalab
//!
//! A Rust driver for **Mentalab Explore** (4 / 8 channels) and **Explore+** (8 / 32
//! channels) over Bluetooth Classic: packet parsing (EEG in its five formats, orientation, environment), scaling,
//! timestamps, commands and row layout (board ids 44, 45, 54, 55). Bluetooth goes
//! through `webbluetooth`'s RFCOMM, isolated in one module whose version the
//! `wb-006` feature picks.
//!
//! The current **Explore Pro** (8 / 16 / 32 / 64 channels, Bluetooth LE or
//! USB) is [`pro::ExplorePro`]: Mentalab's explorepy 4.6 ported module for
//! module —
//! protocol ([`explorepy`]), stream processor ([`processor`]), filters,
//! recording to CSV / BDF+ ([`record`], [`bdf`]), `.BIN` conversion
//! ([`bin`]), LSL (`rlsl-*` features), settings ([`settings`]), debug metrics,
//! the mock device and CSV replay ([`mock`]).
//!
//! On macOS, IOBluetooth needs the main thread's run loop turning: an app has
//! one; a command-line program wraps its work in
//! `mentalab::webbluetooth::run_with_main_run_loop`.
//!
//! The API is the [`core::Board`] trait:
//! `prepare_session`, `start_stream`, `get_board_data` /
//! `get_current_board_data`, `insert_marker`, `stop_stream`,
//! `release_session`. Data comes back as one `Vec<f64>` per row of the board
//! descriptor ([`descr`]).
//!
//! ```no_run
//! use mentalab::prelude::*;
//!
//! # fn main() -> mentalab::Result<()> {
//! // mac_address empty: the paired device named like "Explore…".
//! let mut board = Explore::new(ExploreBoard::Explore8, InputParams::default());
//! board.prepare_session()?;
//! board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
//! board.config_board("sampling_rate:500")?;
//! std::thread::sleep(std::time::Duration::from_secs(1));
//! let eeg = board.get_board_data(None, Preset::Default)?;
//! let imu = board.get_board_data(None, Preset::Auxiliary)?;
//! board.release_session()?;
//! # Ok(())
//! # }
//! ```

pub mod bdf;
pub mod bin;
mod bluetooth;
pub mod board;
pub mod core;
pub mod debug;
pub mod descr;
pub mod explorepy;
pub mod filters;
#[cfg(feature = "lsl")]
mod lsl;
#[cfg(feature = "lsl")]
pub mod lsl_server;
pub mod mock;
pub mod pro;
pub mod processor;
pub mod record;
pub mod settings;
pub mod usb;

pub use crate::core::{Error, Result};

/// The `rlsl` the LSL outlets are built on (feature `rlsl-013`). Use it from
/// here rather than depending on `rlsl` yourself, so both stay one version.
#[cfg(feature = "rlsl-013")]
pub use rlsl;

/// The `webbluetooth` this crate is built against. Use it from here rather than
/// depending on `webbluetooth` yourself: Cargo treats each 0.0.x as
/// incompatible with the next, and two copies are two Bluetooth sessions.
/// On macOS, a command-line program reading a Classic device has to turn the
/// main thread's run loop: `webbluetooth::run_with_main_run_loop`.
#[cfg(feature = "wb-006")]
pub use webbluetooth;

pub mod prelude {
    pub use crate::board::{Explore, ExploreBoard};
    pub use crate::core::{Board, InputParams, DEFAULT_BUFFER_SIZE};
    pub use crate::descr::{BoardDescr, Preset};
    pub use crate::pro::{ExplorePro, ExploreProBoard, Transport};
    pub use crate::processor::{Message, Topic};
}
