// SPDX-License-Identifier: BSD-3-Clause
//! Power management and link reports from the nRF51, and the frames the
//! STM32 sends to it.
//!
//! After the STM32 sends `PM_BATTERY_AUTOUPDATE` once, the nRF reports the
//! battery (`PM_BATTERY_STATE`) and, on a Crazyradio link, the RSSI
//! (`RADIO_RSSI`) every 10 ms. A short button press arrives as
//! `PM_SHUTDOWN_REQUEST`; the STM32 answers `PM_SHUTDOWN_ACK` (without it
//! the nRF powers off after 100 ms anyway).

use crate::syslink::{Frame, kind};

/// The battery report.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BatteryState {
    /// The charger is charging.
    pub charging: bool,
    /// Powered from USB.
    pub usb_powered: bool,
    /// The charger could charge (input present).
    pub can_charge: bool,
    /// Battery voltage, V.
    pub voltage_v: f32,
    /// Charge current set point, mA.
    pub charge_current_ma: f32,
    /// Temperature, °C, when the nRF firmware was built to send it.
    pub temp_c: Option<f32>,
}

fn f32_at(d: &[u8], i: usize) -> Option<f32> {
    let b: [u8; 4] = d.get(i..i + 4)?.try_into().ok()?;
    let v = f32::from_le_bytes(b);
    v.is_finite().then_some(v)
}

/// Decodes a `PM_BATTERY_STATE` frame: flags (1 byte), voltage (f32),
/// charge current (f32), optionally temperature (f32). `None` for another
/// frame type, a short payload or a non-finite voltage or current.
#[must_use]
pub fn battery(f: &Frame) -> Option<BatteryState> {
    if f.kind != kind::PM_BATTERY_STATE {
        return None;
    }
    let d = f.data();
    let flags = *d.first()?;
    Some(BatteryState {
        charging: flags & 0x01 != 0,
        usb_powered: flags & 0x02 != 0,
        can_charge: flags & 0x04 != 0,
        voltage_v: f32_at(d, 1)?,
        charge_current_ma: f32_at(d, 5)?,
        temp_c: f32_at(d, 9),
    })
}

/// Decodes a `RADIO_RSSI` frame: the received signal strength in dBm
/// (the byte is the magnitude: 40..100 means -40..-100 dBm).
#[must_use]
pub fn rssi_dbm(f: &Frame) -> Option<i16> {
    if f.kind != kind::RADIO_RSSI {
        return None;
    }
    f.data().first().map(|&v| -i16::from(v))
}

/// A frame with no payload of `kind` (the STM32's requests).
#[must_use]
pub fn request(kind: u8) -> Frame {
    Frame::truncated(kind, &[])
}

/// `PM_BATTERY_AUTOUPDATE`: start the battery and RSSI reports.
#[must_use]
pub fn battery_autoupdate() -> Frame {
    request(kind::PM_BATTERY_AUTOUPDATE)
}

/// `RADIO_READY`: the STM32 accepts radio packets.
#[must_use]
pub fn radio_ready() -> Frame {
    request(kind::RADIO_READY)
}

/// `PM_SHUTDOWN_ACK`: answer to a shutdown request.
#[must_use]
pub fn shutdown_ack() -> Frame {
    request(kind::PM_SHUTDOWN_ACK)
}
