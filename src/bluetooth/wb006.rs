//! The Bluetooth layer over `webbluetooth` 0.0.6: Classic (`rfcomm`) and
//! LE (`uuid`, `unrestricted`). See [`super`] for the contract.

use std::collections::BTreeMap;
use std::time::Duration;

use anyhow::{anyhow, Context, Result};
use uuid::Uuid;
use webbluetooth::chooser::Candidate;
use webbluetooth::stream::{BoxStream, StreamExt};
use webbluetooth::{Bluetooth, BluetoothDevice, Grant, LeScanOptions, RemoteGattCharacteristic};

use super::{Paired, Sighting};

/// The paired Classic devices.
pub(crate) async fn paired_devices() -> Result<Vec<Paired>> {
    let devices = Bluetooth::shared().paired_devices().await?;
    Ok(devices
        .into_iter()
        .filter_map(|d| {
            Some(Paired {
                address: d.address?.to_string(),
                name: d.name,
            })
        })
        .collect())
}

/// An RFCOMM connection to `address` on server `channel`.
pub(crate) async fn open(address: &str, channel: u8) -> Result<Rfcomm> {
    let ch = Bluetooth::shared()
        .open_rfcomm_channel(address, channel)
        .await?;
    Ok(Rfcomm(ch))
}

pub(crate) struct Rfcomm(webbluetooth::RfcommChannel);

impl Rfcomm {
    pub fn send(&self, bytes: &[u8]) -> Result<()> {
        Ok(self.0.send(bytes)?)
    }

    /// The received bytes. Only the first call returns them.
    pub fn incoming(&self) -> Result<Incoming> {
        let incoming = self
            .0
            .take_incoming()
            .ok_or_else(|| anyhow!("incoming data already taken"))?;
        Ok(Incoming(incoming.boxed()))
    }

    pub fn close(&self) {
        self.0.close();
    }
}

pub(crate) struct Incoming(BoxStream<'static, Vec<u8>>);

impl Incoming {
    pub async fn next(&mut self) -> Option<Vec<u8>> {
        self.0.next().await
    }
}

// ── Bluetooth LE ──────────────────────────────────────────────────────────────

/// Waits for the adapter's first state report.
pub(crate) async fn ready() -> Result<()> {
    Bluetooth::shared()
        .availability()
        .await
        .context("Bluetooth is not usable")?;
    Ok(())
}

fn sighting(c: &Candidate) -> Sighting {
    Sighting {
        id: c.id.clone(),
        name: c
            .name
            .clone()
            .or_else(|| c.advertisement.local_name.clone()),
    }
}

/// The first LE device `accept` takes within `timeout`, or every device seen
/// in it when `accept` takes none (then `Ok((None, seen))`).
pub(crate) async fn le_scan(
    timeout: Duration,
    mut accept: impl FnMut(&Sighting) -> bool,
) -> Result<(Option<Sighting>, Vec<Sighting>)> {
    let options = LeScanOptions::accept_all_advertisements().keep_repeated_devices(true);
    let mut scan = Bluetooth::shared().request_le_scan(options).await?;
    let mut seen: BTreeMap<String, Candidate> = BTreeMap::new();
    let found = tokio::time::timeout(timeout, async {
        while let Some(candidate) = scan.next().await {
            let id = candidate.id.clone();
            match seen.get_mut(&id) {
                Some(known) => known.merge(candidate),
                None => {
                    seen.insert(id.clone(), candidate);
                }
            }
            let merged = sighting(&seen[&id]);
            if accept(&merged) {
                return Some(merged);
            }
        }
        None
    })
    .await
    .ok()
    .flatten();
    scan.stop();
    Ok((found, seen.values().map(sighting).collect()))
}

/// A connected LE device with its write and notify characteristics.
pub(crate) struct Le {
    device: BluetoothDevice,
    write: RemoteGattCharacteristic,
    notify: RemoteGattCharacteristic,
}

/// Connects to the LE device `id` and subscribes to `notify`; `write` is
/// where commands go.
pub(crate) async fn le_connect(
    id: &str,
    write: Uuid,
    notify: Uuid,
    timeout: Duration,
) -> Result<(Le, Incoming)> {
    let device = Bluetooth::shared()
        .adopt_device(id, Grant::all_services())
        .await?;
    match tokio::time::timeout(timeout, device.gatt().connect()).await {
        Ok(r) => r?,
        Err(_) => {
            device.gatt().disconnect();
            return Err(anyhow!("connect timed out"));
        }
    }
    let chars = device.gatt().get_characteristics().await?;
    let find = |u: Uuid| {
        chars
            .iter()
            .find(|c| Uuid::from(*c.uuid()) == u)
            .cloned()
            .ok_or_else(|| anyhow!("characteristic {u} not found"))
    };
    let (write, notify) = match (find(write), find(notify)) {
        (Ok(w), Ok(n)) => (w, n),
        (Err(e), _) | (_, Err(e)) => {
            device.gatt().disconnect();
            return Err(e);
        }
    };
    let values = notify.start_notifications().await?;
    Ok((
        Le {
            device,
            write,
            notify,
        },
        Incoming(values.boxed()),
    ))
}

impl Le {
    pub async fn write(&self, bytes: &[u8]) -> Result<()> {
        Ok(self.write.write_value_without_response(bytes).await?)
    }

    pub fn connected(&self) -> bool {
        self.device.gatt().connected()
    }

    pub async fn close(&self) {
        let _ = self.notify.stop_notifications().await;
        self.device.gatt().disconnect();
    }
}
