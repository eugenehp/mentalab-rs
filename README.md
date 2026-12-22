# mentalab

Rust driver for **Mentalab Explore** (4 / 8 channels) and **Explore+** (8 / 32
channels) over Bluetooth Classic RFCOMM (board ids 44, 45, 54, 55): RFCOMM
channel 5, the
device found among paired devices by name (`Explore`) when no address is
given, 8-byte headers and `AF BE AD DE`-terminated payloads; EEG (eeg94 /
eeg98 / eeg99 / eeg98+ / eeg32+, 2.4 or 4.5 V reference) to µV with
timestamps spread between packets, orientation (accel / gyro / magnetometer)
in the auxiliary preset, temperature / light / battery % in the ancillary one,
and `config_board` with `sampling_rate:<250|500|1000>` and `test_signal:<mask>`.

Bluetooth goes through [`webbluetooth`](https://crates.io/crates/webbluetooth)'s
RFCOMM, all of it in `src/bluetooth/`; the version is the `wb-006` feature (on
by default), and the crate re-exports it as `mentalab::webbluetooth`. On macOS
IOBluetooth needs the main thread's run loop: an app has one; a command-line
program wraps its work in `mentalab::webbluetooth::run_with_main_run_loop`.

```rust
use mentalab::prelude::*;

fn main() -> mentalab::Result<()> {
    // mac_address empty: the paired device named like "Explore…".
    let mut board = Explore::new(ExploreBoard::Explore8, InputParams::default());
    board.prepare_session()?;
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    board.config_board("sampling_rate:500")?;
    std::thread::sleep(std::time::Duration::from_secs(1));
    let eeg = board.get_board_data(None, Preset::Default)?;
    let imu = board.get_board_data(None, Preset::Auxiliary)?;
    board.release_session()?;
    Ok(())
}
```

The API is one `Board` trait: `prepare_session`, `start_stream`,
`get_board_data` / `get_current_board_data`, `insert_marker`, `stop_stream`,
`release_session`. Data comes back as one `Vec<f64>` per row of the board
descriptor (`descr`).

## Explore Pro (Bluetooth LE and USB): explorepy 4.6

`ExplorePro` drives the current **Explore Pro** (8 / 16 / 32 / 64 channels)
as Mentalab's own explorepy 4.6.0 (MIT) does, module for module:

| explorepy | here |
|---|---|
| `packet`, `parser`, `command` | `explorepy`: every packet type (EXG for 8–64 channels, orientation v1 / v2, environment, device info variants, markers, triggers, command receipt / status, calibration, version, disconnect), the 8 / 12-byte headers, resync after a bad packet, every command |
| `BLEClient`, `serial_client` | Bluetooth LE (`FFFE0001-…`) and USB (`0483:5740`, port-in-use tracking) |
| `bt_mock_server`, `csv_client` | `mock`: the simulated device, and CSV replay (`Transport::Mock`, `Transport::Csv`) |
| `stream_processor` | `processor`: topics and subscribers, raw then filtered ExG, impedance and calibration mode, link-stability tracking, software-marker timing |
| `filters` | `filters`: low / high / band pass, notch, impedance notch; reset and rebuild on rate change (SciPy's `butter`, `iirnotch`, `lfilter`, `lfilter_zi`, checked against SciPy) |
| `tools` recorders | `record` + `bdf`: CSV (Python's / NumPy's number formats) and BDF+ with `TimeStampFine` and marker annotations (read back with MNE) |
| `convert_bin` | `bin`: `.BIN` memory recordings to CSV / BDF+, batch semantics and file splitting included |
| `LslServer` (`push2lsl`) | `lsl_server`, behind the `rlsl-013` feature (on `rlsl`, GPL-3.0) |
| `settings_manager` | `settings`: the same keys, in one TOML file — `mentalab.toml` in the OS Documents folder, or `$MENTALAB_SETTINGS`, or `set_settings_file` |
| `debug` | `debug`: bytes/s, last packet, dropped-packet checks |
| `cli` | `examples/explorepy.rs` |

`ExplorePro` is also a `Board`: rows in a fixed layout (raw EXG in µV,
packet counter, device and host time; orientation with quaternion;
environment), under this crate's board ids (1008 / 1016 / 1032 / 1064).
`ExplorePro::auto` takes the device's channel count, as explorepy does.

Not here: explorepy's ASR, which wraps the `eegprep` library.

```rust
use mentalab::prelude::*;
use mentalab::pro::RecordOptions;

fn main() -> mentalab::Result<()> {
    let params = InputParams { serial_number: "Explore_8441".into(), ..Default::default() };
    let mut pro = ExplorePro::auto(Transport::Ble, params);
    pro.prepare_session()?;
    pro.add_filter(mentalab::filters::FilterType::Notch(50.0))?;
    pro.record_data("session", RecordOptions::default())?;
    pro.set_marker("start", None, true)?;
    std::thread::sleep(std::time::Duration::from_secs(10));
    pro.stop_recording()?;
    pro.release_session()?;
    Ok(())
}
```

Streamers: pass `file://<path>:w`,
`streaming_board://<multicast ip>:<port>` or `plotjuggler_udp://<ip>:<port>` to
`start_stream`, or add and remove them with `add_streamer` / `delete_streamer`.

With the `rlsl-013` feature, `lsl://<name>:<group>` streams a preset to a Lab
Streaming Layer outlet (through [`rlsl`](https://crates.io/crates/rlsl), re-exported
as `mentalab::rlsl`). `rlsl` is GPL-3.0, so a build with that feature is GPL-3.0.

MIT licensed.
