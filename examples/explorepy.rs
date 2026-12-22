//! explorepy's command line, on this crate:
//!
//! ```text
//! cargo run --example explorepy -- <command> [options]
//!
//!   acquire            -n NAME | -a ADDRESS  [-d SECONDS]
//!   record_data        -n NAME | -a ADDRESS  -f FILE [-ow] [-d SECONDS] [--edf|--csv] [--imp-mode]
//!   push2lsl           -n NAME | -a ADDRESS  [-d SECONDS]          (needs --features rlsl-013)
//!   bin2csv            -f FILE.BIN [-ow]
//!   bin2edf            -f FILE.BIN [-ow]
//!   format_memory      -n NAME | -a ADDRESS
//!   set_sampling_rate  -n NAME | -a ADDRESS  -sr 250|500|1000
//!   soft_reset         -n NAME | -a ADDRESS
//!   --version
//!
//! --interface ble|usb|mock (explorepy's set_bt_interface; ble by default)
//! --settings FILE  the device settings file (else $MENTALAB_SETTINGS, else
//!                  mentalab.toml in Documents)
//! ```

use std::path::PathBuf;
use std::time::Duration;

use mentalab::bin::ConvertOptions;
use mentalab::prelude::*;
use mentalab::pro::{RecordOptions, Transport};
use mentalab::record::FileType;

const VERSION: &str = "4.6.0";

struct Args {
    cmd: String,
    name: Option<String>,
    address: Option<String>,
    duration: Option<u64>,
    file: Option<String>,
    overwrite: bool,
    edf: bool,
    imp_mode: bool,
    sr: Option<u32>,
    interface: String,
    settings: Option<String>,
}

fn parse() -> Result<Args, String> {
    let mut a = Args {
        cmd: String::new(),
        name: None,
        address: None,
        duration: None,
        file: None,
        overwrite: false,
        edf: false,
        imp_mode: false,
        sr: None,
        interface: "ble".into(),
        settings: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut value = || it.next().ok_or(format!("{arg} needs a value"));
        match arg.as_str() {
            "-n" | "--name" => a.name = Some(value()?),
            "-a" | "--address" => a.address = Some(value()?),
            "-d" | "--duration" => a.duration = Some(value()?.parse().map_err(|e| format!("{e}"))?),
            "-f" | "--filename" => a.file = Some(value()?),
            "-ow" | "--overwrite" => a.overwrite = true,
            "--edf" => a.edf = true,
            "--csv" => a.edf = false,
            "--imp-mode" => a.imp_mode = true,
            "-sr" | "--sampling-rate" => {
                let v = value()?;
                if !["250", "500", "1000"].contains(&v.as_str()) {
                    return Err(format!("invalid sampling rate {v}: 250, 500 or 1000"));
                }
                a.sr = Some(v.parse().expect("checked"));
            }
            "--interface" => a.interface = value()?,
            "--settings" => a.settings = Some(value()?),
            "-V" | "--version" => a.cmd = "version".into(),
            "-h" | "--help" => a.cmd = String::new(),
            c if a.cmd.is_empty() && !c.starts_with('-') => a.cmd = c.into(),
            other => return Err(format!("unknown option {other}")),
        }
    }
    Ok(a)
}

/// explorepy's `verify_inputs`.
fn verify(a: &Args) -> Result<(), String> {
    if a.name.is_none() && a.address.is_none() {
        return Err("Either name or address must be given!".into());
    }
    if let Some(n) = &a.name {
        if !n.starts_with("Explore_") {
            return Err("Invalid device name! Please check the device name and try again.".into());
        }
    }
    if let Some(addr) = &a.address {
        let sep = if addr.contains(':') {
            Some(':')
        } else if addr.contains('-') {
            Some('-')
        } else {
            None
        };
        if let Some(sep) = sep {
            if addr.split(sep).any(|u| u.len() != 2) {
                return Err(
                    "Invalid device mac address! Please check the MAC address and try again."
                        .into(),
                );
            }
        }
    }
    Ok(())
}

fn connect(a: &Args) -> mentalab::Result<ExplorePro> {
    let transport = match a.interface.as_str() {
        "usb" | "pyserial" => Transport::Usb,
        "mock" => Transport::Mock,
        _ => Transport::Ble,
    };
    let params = InputParams {
        serial_number: a.name.clone().unwrap_or_default(),
        mac_address: a.address.clone().unwrap_or_default(),
        ..Default::default()
    };
    let mut explore = ExplorePro::auto(transport, params);
    if let Some(f) = &a.settings {
        explore.set_settings_file(f);
    }
    explore.prepare_session()?;
    Ok(explore)
}

fn run(a: Args) -> mentalab::Result<()> {
    let duration = a.duration.map(Duration::from_secs);
    match a.cmd.as_str() {
        "version" => println!("{VERSION}"),
        "bin2csv" | "bin2edf" => {
            let file = PathBuf::from(
                a.file
                    .ok_or(mentalab::Error::InvalidArguments("-f is required".into()))?,
            );
            let file_type = if a.cmd == "bin2csv" {
                FileType::Csv
            } else {
                FileType::Edf
            };
            let out_dir = file.parent().map(PathBuf::from).unwrap_or_default();
            let files = ExplorePro::convert_bin(
                &file,
                ConvertOptions {
                    out_dir,
                    out_dir_is_full: true,
                    file_type,
                    overwrite: a.overwrite,
                    progress: Some(Box::new(|p| eprint!("\rProgress: {p}%"))),
                    ..Default::default()
                },
            )?;
            eprintln!();
            for f in files {
                println!("{}", f.display());
            }
        }
        cmd => {
            verify(&a).map_err(mentalab::Error::InvalidArguments)?;
            let mut explore = connect(&a)?;
            match cmd {
                "acquire" => explore.acquire(duration)?,
                "record_data" => {
                    let file = a
                        .file
                        .clone()
                        .ok_or(mentalab::Error::InvalidArguments("-f is required".into()))?;
                    if a.imp_mode {
                        explore.start_impedance(50.0, false)?;
                    }
                    explore.record_data(
                        &file,
                        RecordOptions {
                            file_type: if a.edf { FileType::Edf } else { FileType::Csv },
                            overwrite: a.overwrite,
                            duration,
                            imp_mode: a.imp_mode,
                            block: true,
                            ..Default::default()
                        },
                    )?;
                    if a.imp_mode {
                        explore.stop_impedance()?;
                    }
                }
                #[cfg(feature = "lsl")]
                "push2lsl" => {
                    explore.push2lsl(duration, true, mentalab::processor::Topic::RawExg)?
                }
                "format_memory" => {
                    explore.format_memory()?;
                }
                "set_sampling_rate" => {
                    let sr =
                        a.sr.ok_or(mentalab::Error::InvalidArguments("-sr is required".into()))?;
                    explore.set_sampling_rate(sr)?;
                }
                "soft_reset" => {
                    explore.reset_soft()?;
                }
                other => {
                    return Err(mentalab::Error::InvalidArguments(format!(
                        "unknown command {other}"
                    )))
                }
            }
            explore.release_session()?;
        }
    }
    Ok(())
}

fn main() {
    let args = match parse() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    if args.cmd.is_empty() {
        println!(
            "{}",
            include_str!("explorepy.rs")
                .lines()
                .skip(2)
                .take(15)
                .map(|l| l.trim_start_matches("//!"))
                .collect::<Vec<_>>()
                .join("\n")
        );
        return;
    }
    if let Err(e) = run(args) {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
