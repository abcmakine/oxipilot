// SPDX-License-Identifier: BSD-3-Clause
//! The Bluetooth LE carrier of the vehicle link, on `btleplug` (MIT /
//! Apache-2.0 / BSD-3-Clause). It only moves values: every
//! [`tunnel::SPACING`] it writes what [`Uplink`] gives next to the up
//! characteristic, and hands every notification of the down
//! characteristic to [`Downlink`]. What the values mean is in
//! `tunnel.rs`.
//!
//! A thread with its own small tokio runtime holds the connection. When
//! the connection is lost, or nothing comes down for [`SILENCE`], the
//! link reports an error and the bridge stops: the vehicle's RC-loss
//! rule has acted by then, and a stick stream that silently came back
//! would be a surprise.

use std::collections::VecDeque;
use std::io;
use std::sync::mpsc::{self, RecvTimeoutError};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use btleplug::api::{
    Central, CharPropFlags, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType,
};
use btleplug::platform::{Adapter, Manager, Peripheral};
use futures_util::{FutureExt, StreamExt};
use uuid::Uuid;

use crate::tunnel::{self, Downlink, UpStats, Uplink};

/// The Crazyflie 2.x link service's characteristics (Bitcraze's published
/// "Crazyflie 2.X BLE Protocol"; the same as OxiDeck's profile).
const UP_UUID: Uuid = Uuid::from_u128(0x0000_0203_1C7F_4F9E_947B_43B7_C00A_9A08);
const DOWN_UUID: Uuid = Uuid::from_u128(0x0000_0204_1C7F_4F9E_947B_43B7_C00A_9A08);
/// A device without an address given is taken by the start of its name.
const NAME_PREFIXES: [&str; 2] = ["Crazyflie", "Bitcraze"];
/// How long the device is looked for.
const FIND_TIMEOUT: Duration = Duration::from_secs(8);
/// Nothing from the vehicle for this long ends the link.
const SILENCE: Duration = Duration::from_secs(2);
const LOOP_PERIOD: Duration = Duration::from_millis(2);
const READ_TIMEOUT: Duration = Duration::from_millis(100);

type Down = Result<Vec<u8>, String>;

/// An open Bluetooth link.
pub struct Ble {
    up: Arc<Mutex<Uplink>>,
    down: Mutex<mpsc::Receiver<Down>>,
    /// Bytes received and not yet read.
    left: Mutex<VecDeque<u8>>,
    lost: Arc<Mutex<u64>>,
    /// The name the device was found under.
    pub name: String,
}

impl Ble {
    /// Connects to the device with this address (`EB:F4:...`), or, with an
    /// empty address, to the first one whose name says Crazyflie. Returns
    /// once connected and subscribed.
    pub fn open(address: &str) -> Result<Self, String> {
        let up = Arc::new(Mutex::new(Uplink::default()));
        let lost = Arc::new(Mutex::new(0));
        let (down_tx, down) = mpsc::channel();
        let (ready_tx, ready) = mpsc::channel();
        let (up2, lost2, address) = (Arc::clone(&up), Arc::clone(&lost), address.to_owned());
        let _ = std::thread::spawn(move || {
            let runtime = tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build();
            match runtime {
                Ok(rt) => rt.block_on(carry(&address, &up2, &lost2, &ready_tx, &down_tx)),
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("Bluetooth runtime: {e}")));
                }
            }
        });
        let name = ready
            .recv()
            .map_err(|_| "the Bluetooth thread stopped".to_owned())??;
        Ok(Self {
            up,
            down: Mutex::new(down),
            left: Mutex::new(VecDeque::new()),
            lost,
            name,
        })
    }

    /// Queues one MAVLink frame for the vehicle.
    pub fn send(&self, frame: &[u8]) {
        let _ = self
            .up
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(frame);
    }

    /// Reads tunnelled bytes; 0 when none came in time.
    pub fn recv(&self, buf: &mut [u8]) -> io::Result<usize> {
        let mut left = self.left.lock().unwrap_or_else(PoisonError::into_inner);
        if left.is_empty() {
            let down = self.down.lock().unwrap_or_else(PoisonError::into_inner);
            match down.recv_timeout(READ_TIMEOUT) {
                Ok(Ok(bytes)) => left.extend(bytes),
                Ok(Err(why)) => return Err(io::Error::other(why)),
                Err(RecvTimeoutError::Timeout) => return Ok(0),
                Err(RecvTimeoutError::Disconnected) => {
                    return Err(io::Error::other("the Bluetooth thread stopped"));
                }
            }
        }
        let n = buf.len().min(left.len());
        for (slot, b) in buf.iter_mut().zip(left.drain(..n)) {
            *slot = b;
        }
        Ok(n)
    }

    /// The uplink's counters and the downlink values that were lost.
    pub fn stats(&self) -> (UpStats, u64) {
        let up = self
            .up
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .stats();
        (
            up,
            *self.lost.lock().unwrap_or_else(PoisonError::into_inner),
        )
    }
}

async fn adapter() -> Result<Adapter, String> {
    let manager = Manager::new()
        .await
        .map_err(|e| format!("Bluetooth is not available: {e}"))?;
    manager
        .adapters()
        .await
        .map_err(|e| format!("Bluetooth adapters: {e}"))?
        .into_iter()
        .next()
        .ok_or_else(|| "no Bluetooth adapter found".to_owned())
}

/// Scans until the wanted device is seen.
async fn find(a: &Adapter, address: &str) -> Result<(Peripheral, String), String> {
    a.start_scan(ScanFilter::default())
        .await
        .map_err(|e| format!("Bluetooth scan: {e}"))?;
    let started = Instant::now();
    let found = loop {
        let mut hit = None;
        for p in a.peripherals().await.unwrap_or_default() {
            let props = p.properties().await.ok().flatten().unwrap_or_default();
            let name = props
                .local_name
                .or(props.advertisement_name)
                .unwrap_or_default();
            let id = p.id().to_string();
            let wanted = if address.is_empty() {
                NAME_PREFIXES.iter().any(|pre| name.starts_with(pre))
            } else {
                id.eq_ignore_ascii_case(address)
            };
            if wanted {
                hit = Some((
                    p,
                    if name.is_empty() {
                        id
                    } else {
                        format!("{name} ({id})")
                    },
                ));
                break;
            }
        }
        if hit.is_some() || started.elapsed() > FIND_TIMEOUT {
            break hit;
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
    };
    let _ = a.stop_scan().await;
    found.ok_or_else(|| {
        let what = if address.is_empty() {
            "a Crazyflie"
        } else {
            address
        };
        format!(
            "{what} not found over Bluetooth: powered off, out of range, or connected elsewhere"
        )
    })
}

async fn connect(
    address: &str,
) -> Result<(Peripheral, Characteristic, Characteristic, String), String> {
    let a = adapter().await?;
    let (p, name) = find(&a, address).await?;
    p.connect()
        .await
        .map_err(|e| format!("Bluetooth connect to {name}: {e}"))?;
    p.discover_services()
        .await
        .map_err(|e| format!("Bluetooth services of {name}: {e}"))?;
    let chars = p.characteristics();
    let pick = |u: Uuid| chars.iter().find(|c| c.uuid == u).cloned();
    let (Some(up), Some(down)) = (pick(UP_UUID), pick(DOWN_UUID)) else {
        let _ = p.disconnect().await;
        return Err(format!("{name} has no Crazyflie link characteristics"));
    };
    p.subscribe(&down)
        .await
        .map_err(|e| format!("Bluetooth notifications of {name}: {e}"))?;
    Ok((p, up, down, name))
}

/// The thread's work: connect, then move values until the link ends.
async fn carry(
    address: &str,
    uplink: &Mutex<Uplink>,
    lost: &Mutex<u64>,
    ready: &mpsc::Sender<Result<String, String>>,
    down_tx: &mpsc::Sender<Down>,
) {
    let (p, up, down, name) = match connect(address).await {
        Ok(open) => open,
        Err(e) => {
            let _ = ready.send(Err(e));
            return;
        }
    };
    let _ = ready.send(Ok(name));
    let why = session(&p, &up, &down, uplink, lost, down_tx).await;
    let _ = p.disconnect().await;
    uplink
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .clear();
    let _ = down_tx.send(Err(why));
}

async fn session(
    p: &Peripheral,
    up: &Characteristic,
    down: &Characteristic,
    uplink: &Mutex<Uplink>,
    lost: &Mutex<u64>,
    down_tx: &mpsc::Sender<Down>,
) -> String {
    let mut stream = match p.notifications().await {
        Ok(s) => s,
        Err(e) => return format!("Bluetooth notifications: {e}"),
    };
    // Acknowledged writes were measured at under one value a second on
    // this device (OxiDeck's profile); without a response is the link.
    let write = if up
        .properties
        .contains(CharPropFlags::WRITE_WITHOUT_RESPONSE)
    {
        WriteType::WithoutResponse
    } else {
        WriteType::WithResponse
    };
    let mut downlink = Downlink::default();
    let mut last_rx = Instant::now();
    let mut next_write = Instant::now();
    loop {
        loop {
            match stream.next().now_or_never() {
                Some(Some(n)) if n.uuid == down.uuid => {
                    last_rx = Instant::now();
                    let bytes = downlink.push(&n.value);
                    *lost.lock().unwrap_or_else(PoisonError::into_inner) = downlink.lost();
                    if !bytes.is_empty() && down_tx.send(Ok(bytes)).is_err() {
                        return "the bridge stopped".into();
                    }
                }
                Some(Some(_)) => {}
                Some(None) => return "Bluetooth connection lost".into(),
                None => break,
            }
        }
        let now = Instant::now();
        if now >= next_write {
            // A late turn is not made up for: values written back to back
            // are the ones the radio drops.
            next_write = now + tunnel::SPACING;
            let value = uplink
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .next_value();
            if let Err(e) = p.write(up, &value, write).await {
                return format!("Bluetooth write failed: {e}");
            }
        }
        if last_rx.elapsed() > SILENCE {
            return format!(
                "nothing from the vehicle for {} s over Bluetooth",
                SILENCE.as_secs()
            );
        }
        tokio::time::sleep(LOOP_PERIOD).await;
    }
}
