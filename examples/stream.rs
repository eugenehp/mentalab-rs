//! cargo run --example stream -- [explore4|explore8|explore-plus8|explore-plus32] [address]
//!
//! On macOS the Bluetooth work runs on a worker thread while the main thread
//! turns the run loop IOBluetooth delivers on.

use mentalab::prelude::*;

fn run() -> mentalab::Result<()> {
    let mut args = std::env::args().skip(1);
    let kind = match args.next().as_deref() {
        Some("explore4") => ExploreBoard::Explore4,
        Some("explore-plus8") => ExploreBoard::ExplorePlus8,
        Some("explore-plus32") => ExploreBoard::ExplorePlus32,
        _ => ExploreBoard::Explore8,
    };
    let mac_address = args.next().unwrap_or_default();
    let mut board = Explore::new(
        kind,
        InputParams {
            mac_address,
            ..Default::default()
        },
    );
    board.prepare_session()?;
    println!("device {}", board.address());
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    std::thread::sleep(std::time::Duration::from_secs(5));
    board.stop_stream()?;
    for preset in [Preset::Default, Preset::Auxiliary, Preset::Ancillary] {
        let d = board.descr(preset).expect("preset");
        let data = board.get_board_data(None, preset)?;
        println!("{preset:?}: {} samples", data[d.timestamp_channel].len());
    }
    board.release_session()
}

fn main() -> mentalab::Result<()> {
    mentalab::webbluetooth::run_with_main_run_loop(run)
}
