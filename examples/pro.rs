//! cargo run --example pro -- [ble|usb] [8|16|32] [Explore_XXXX]
//!
//! Streams an Explore Pro for five seconds, then prints what arrived. With
//! `ble` and no name, lists the Explore devices in range first and takes the
//! first one.

use mentalab::prelude::*;

fn main() -> mentalab::Result<()> {
    let mut args = std::env::args().skip(1);
    let transport = if args.next().as_deref() == Some("usb") {
        Transport::Usb
    } else {
        Transport::Ble
    };
    let board = args
        .next()
        .and_then(|n| n.parse().ok())
        .and_then(ExploreProBoard::for_channels)
        .unwrap_or(ExploreProBoard::Ch8);
    let serial_number = args.next().unwrap_or_default();
    if transport == Transport::Ble && serial_number.is_empty() {
        for d in ExplorePro::scan(std::time::Duration::from_secs(5))? {
            println!("{}  {}", d.id, d.name.as_deref().unwrap_or(""));
        }
    }
    let mut pro = ExplorePro::new(
        board,
        transport,
        InputParams {
            serial_number,
            ..Default::default()
        },
    );
    pro.prepare_session()?;
    println!("{:?}", pro.device_info());
    pro.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    std::thread::sleep(std::time::Duration::from_secs(5));
    pro.stop_stream()?;
    for preset in [Preset::Default, Preset::Auxiliary, Preset::Ancillary] {
        println!("{preset:?}: {} samples", pro.get_board_data_count(preset)?);
    }
    for e in pro.take_events() {
        println!("{e:?}");
    }
    pro.release_session()
}
