//! Explore Pro over USB, ported from explorepy's `serial_client`: the device
//! is a USB serial port (`0483:5740`) at 115 200 baud that streams the same
//! packets as over Bluetooth LE once told to start.

use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Duration;

use crate::core::{Error, Result};
use crate::explorepy::{eight_bit_trigger, usb_command, USB_GET_NAME, USB_START, USB_STOP};

/// The Explore Pro's USB vendor id.
pub const VID: u16 = 0x0483;
/// The Explore Pro's USB product id.
pub const PID: u16 = 0x5740;
/// The streaming speed.
pub const BAUD_RATE: u32 = 115_200;
/// The speed explorepy opens the port at to send an 8-bit trigger.
pub const TRIGGER_BAUD_RATE: u32 = 2_000_000;

type Port = Box<dyn serialport::SerialPort>;

/// The serial ports of connected Explore Pro devices.
pub fn explore_ports() -> Vec<String> {
    serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .filter(|p| matches!(&p.port_type, serialport::SerialPortType::UsbPort(u) if u.vid == VID && u.pid == PID))
        .map(|p| p.port_name)
        .collect()
}

/// Reads until a read times out (pyserial's `readall`).
fn drain(port: &mut Port) {
    let mut buf = [0u8; 4096];
    while let Ok(n) = port.read(&mut buf) {
        if n == 0 {
            break;
        }
    }
}

/// explorepy's `get_correct_com_port`: the first Explore Pro port whose name
/// contains `device_name`, or one that does not answer the name query (an
/// older firmware). Each port is stopped, drained and asked its name.
pub fn find_port(device_name: &str) -> Result<String> {
    for name in explore_ports() {
        let Ok(mut port) = serialport::new(&name, BAUD_RATE)
            .timeout(Duration::from_secs(2))
            .open()
        else {
            continue;
        };
        let _ = port.write_all(&usb_command(USB_STOP));
        std::thread::sleep(Duration::from_millis(100));
        drain(&mut port);
        let _ = port.write_all(&usb_command(USB_GET_NAME));
        let mut answer = [0u8; 24];
        let mut got = 0;
        while got < answer.len() {
            match port.read(&mut answer[got..]) {
                Ok(0) | Err(_) => break,
                Ok(n) => got += n,
            }
        }
        if got == 0 {
            log::info!("{name} does not answer the name query; using it");
            return Ok(name);
        }
        if String::from_utf8_lossy(&answer[..got]).contains(device_name) {
            return Ok(name);
        }
    }
    Err(Error::BoardNotReady("Could not find the device! Please turn on the device, wait a few seconds and connect to serial port".into()))
}

/// A streaming USB connection: a reader thread hands every chunk to the
/// callback.
pub struct Usb {
    port: Arc<Mutex<Port>>,
    stop: Arc<AtomicBool>,
    reader: Option<JoinHandle<()>>,
}

impl Usb {
    /// explorepy's `SerialStream.connect`: find the port, stop the stream,
    /// drain it, start reading, start the stream. Up to five attempts, two
    /// seconds apart.
    pub fn connect(
        device_name: &str,
        on_bytes: impl FnMut(&[u8]) + Send + 'static,
    ) -> Result<Self> {
        let mut on_bytes = Some(on_bytes);
        let mut last = None;
        for _ in 0..5 {
            match Self::try_connect(device_name) {
                Ok((port, reader)) => {
                    let stop = Arc::new(AtomicBool::new(false));
                    let mut cb = on_bytes.take().expect("one connection");
                    let stop_r = Arc::clone(&stop);
                    let mut reader = reader;
                    let handle = std::thread::spawn(move || {
                        let mut buf = vec![0u8; 2048];
                        while !stop_r.load(Ordering::SeqCst) {
                            match reader.read(&mut buf) {
                                Ok(n) if n > 0 => cb(&buf[..n]),
                                Ok(_) => {}
                                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                                Err(e) => {
                                    log::debug!("Got Exception in USB read method: {e}");
                                    std::thread::sleep(Duration::from_millis(10));
                                }
                            }
                        }
                    });
                    let usb = Self {
                        port: Arc::new(Mutex::new(port)),
                        stop,
                        reader: Some(handle),
                    };
                    usb.send(&usb_command(USB_START))?;
                    return Ok(usb);
                }
                Err(e) => {
                    log::warn!("Could not connect; Retrying in 2s... ({e})");
                    last = Some(e);
                    std::thread::sleep(Duration::from_secs(2));
                }
            }
        }
        Err(last.unwrap_or(Error::BoardNotReady("no Explore Pro on USB".into())))
    }

    fn try_connect(device_name: &str) -> Result<(Port, Port)> {
        let name = find_port(device_name)?;
        let mut port = serialport::new(&name, BAUD_RATE)
            .timeout(Duration::from_millis(500))
            .open()
            .map_err(|e| Error::UnableToOpenPort(format!("{name}: {e}")))?;
        port.write_all(&usb_command(USB_STOP))
            .map_err(|e| Error::BoardWrite(e.to_string()))?;
        std::thread::sleep(Duration::from_secs(1));
        drain(&mut port);
        let reader = port
            .try_clone()
            .map_err(|e| Error::UnableToOpenPort(e.to_string()))?;
        Ok((port, reader))
    }

    pub fn send(&self, bytes: &[u8]) -> Result<()> {
        self.port
            .lock()
            .expect("usb lock")
            .write_all(bytes)
            .map_err(|e| Error::BoardWrite(e.to_string()))
    }

    /// Stops reading and closes the port (the stream is not stopped, as in
    /// explorepy).
    pub fn disconnect(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(r) = self.reader.take() {
            let _ = r.join();
        }
    }
}

impl Drop for Usb {
    fn drop(&mut self) {
        self.disconnect();
    }
}

/// explorepy's `send_8_bit_trigger`: `value % 256` to the first Explore Pro
/// USB port, opened at 2 Mbaud for the write. The device can stream over
/// Bluetooth meanwhile.
pub fn send_8_bit_trigger(value: u32) -> Result<()> {
    let name = explore_ports()
        .into_iter()
        .next()
        .ok_or_else(|| Error::BoardNotReady("No USB device found".into()))?;
    let mut port = serialport::new(&name, TRIGGER_BAUD_RATE)
        .timeout(Duration::from_millis(500))
        .open()
        .map_err(|e| Error::UnableToOpenPort(format!("{name}: {e}")))?;
    port.write_all(&eight_bit_trigger(value))
        .map_err(|e| Error::BoardWrite(e.to_string()))
}
