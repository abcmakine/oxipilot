// SPDX-License-Identifier: BSD-3-Clause
//! Board definition format (unified target, ADR-0008) parser and validator.
//!
//! Two layers:
//!
//! - **`no_std` value types** (always): [`Pin`], [`Rotation`],
//!   [`MotorProtocol`], [`DmaSlot`]. No allocation, `Copy`; the firmware will
//!   use the same types for validation at boot (level 3).
//! - **`std` feature**: the TOML schema ([`board::BoardDef`], [`mcu::McuDef`])
//!   and lint ([`lint::lint`]). The schema carries `String`/`BTreeMap`, because
//!   a board file is written by a human and the error message must show the
//!   names back. This layer does not go into the firmware: parsing TOML on the
//!   MCU needs allocation (rule 4). The form that goes to the firmware (a
//!   compiled, fixed-size table) is Phase 1 work.
//!
//! Small `no_std` helpers the firmware uses and the host tests:
//! [`fwstamp`] (image integrity stamp) and [`load`] (1 s average step load,
//! the arming overload rule).
#![no_std]
#![forbid(clippy::mem_forget)]

#[cfg(feature = "std")]
extern crate std;

#[cfg(feature = "std")]
pub mod board;
pub mod boot_request;
#[cfg(any(feature = "bringup", feature = "std"))]
pub mod bringup;
pub mod classes;
#[cfg(feature = "std")]
pub mod drivers;
pub mod fwstamp;
pub mod image;
#[cfg(feature = "std")]
pub mod layout;
#[cfg(feature = "std")]
pub mod lint;
pub mod load;
pub mod logdest;
#[cfg(feature = "std")]
pub mod mcu;
#[cfg(feature = "std")]
pub mod metadata;
pub mod mounting;
#[cfg(feature = "std")]
pub mod nn;
#[cfg(feature = "std")]
pub mod placement;
pub mod ports;
pub mod sha256;
pub mod usb_id;

use core::fmt;

/// MCU pin: port letter (`A`..=`K`) and number (0..=15).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Pin {
    port: u8,
    num: u8,
}

impl Pin {
    /// Parses the `"PA5"` form. An invalid name returns `None` (no panic).
    pub fn parse(s: &str) -> Option<Pin> {
        let b = s.as_bytes();
        if b.len() < 3 || b.len() > 4 || b[0] != b'P' || !(b'A'..=b'K').contains(&b[1]) {
            return None;
        }
        let mut num: u8 = 0;
        for &d in &b[2..] {
            if !d.is_ascii_digit() {
                return None;
            }
            num = num * 10 + (d - b'0');
        }
        // Leading zeros such as "PA05" are rejected: one spelling per pin.
        if b.len() == 4 && b[2] == b'0' || num > 15 {
            return None;
        }
        Some(Pin { port: b[1], num })
    }

    /// Port letter (`b'A'`..).
    pub fn port(self) -> u8 {
        self.port
    }

    /// Pin number within the port.
    pub fn num(self) -> u8 {
        self.num
    }
}

impl fmt::Display for Pin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "P{}{}", self.port as char, self.num)
    }
}

/// A sensor chip's placement on its board, named and defined exactly as
/// Betaflight's `sensor_align_e` (`CW0_DEG` .. `CW270_DEG_FLIP`); in a
/// board file `"cw0"`, `"cw90"`, `"cw180"`, `"cw270"`, `"cw0_flip"`,
/// `"cw90_flip"`, `"cw180_flip"`, `"cw270_flip"`. What each one does to a
/// chip vector is [`image::mount_rotation`].
///
/// It is a fact of the printed board only: with it, the board lying flat
/// the way its maker intends it mounted (arrow forward, top side up) reads
/// level and forward. How a user mounts the board in a vehicle is never
/// written here: that is the user's `BRD_ROT` and `BRD_*_OFF`
/// ([`mounting`], ADR-0045).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(rename_all = "snake_case")
)]
#[allow(missing_docs)]
pub enum Rotation {
    #[default]
    Cw0,
    Cw90,
    Cw180,
    Cw270,
    Cw0Flip,
    Cw90Flip,
    Cw180Flip,
    Cw270Flip,
}

/// Lowest rate of a `pwm` output, Hz (ADR-0048 2.4, PX4's PWM range).
pub const PWM_HZ_MIN: u32 = 50;
/// Highest rate of a `pwm` output, Hz: a frame still holds the longest
/// pulse (2000 us) with a gap.
pub const PWM_HZ_MAX: u32 = 490;
/// DShot outputs one board can drive, all rates together (the firmware's
/// GPIO-timed DShot, `platform_embassy::dshot::MAX_MOTORS`).
pub const MAX_DSHOT_OUTPUTS: usize = 8;
/// Output timer groups with a protocol parameter (`OUT_TIM1..8`).
pub const MAX_TIMER_GROUPS: usize = 8;

/// Motor/servo output protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(rename_all = "snake_case")
)]
#[allow(missing_docs)]
pub enum MotorProtocol {
    /// Servo-type PWM (a 1000..2000 us pulse at a low rate).
    Pwm,
    Oneshot125,
    Dshot150,
    Dshot300,
    Dshot600,
    /// Brushed motor driven through a transistor: timer PWM whose duty
    /// cycle (0..100 %) is the motor power. Needs `pwm_hz` in the board
    /// file.
    Brushed,
}

impl MotorProtocol {
    /// Whether the protocol needs one DMA stream per timer channel (the DShot
    /// waveform is written to the timer's compare register by DMA).
    pub fn needs_dma(self) -> bool {
        matches!(self, Self::Dshot150 | Self::Dshot300 | Self::Dshot600)
    }

    /// Whether the protocol is plain timer PWM whose frequency the board
    /// file gives (`pwm_hz`). Brushed outputs must give it; servo PWM may.
    pub fn takes_pwm_hz(self) -> bool {
        matches!(self, Self::Pwm | Self::Brushed)
    }
}

/// A place a DMA request can be bound to: controller, stream, channel.
///
/// The unit of conflict is the stream: the same `(dma, stream)` cannot be given to two requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct DmaSlot {
    /// DMA controller (F4: 1 or 2).
    pub dma: u8,
    /// Stream (0..=7).
    pub stream: u8,
    /// Request channel (0..=7).
    pub channel: u8,
}

impl fmt::Display for DmaSlot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "dma{}.s{}.c{}", self.dma, self.stream, self.channel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gecerli_pin_adlari_cozulur() {
        let p = Pin::parse("PA5").unwrap();
        assert_eq!((p.port(), p.num()), (b'A', 5));
        assert_eq!(Pin::parse("PC15").unwrap().num(), 15);
    }

    #[test]
    fn gecersiz_pin_adi_panik_etmez_none_doner() {
        for s in [
            "", "P", "PA", "PA16", "PZ1", "pa5", "PA05", "PA1x", "XA1", "PA123",
        ] {
            assert_eq!(Pin::parse(s), None, "{s}");
        }
    }

    #[test]
    fn pin_yazimi_geri_ayni_adi_uretir() {
        extern crate std;
        assert_eq!(std::format!("{}", Pin::parse("PB10").unwrap()), "PB10");
    }

    #[test]
    fn yalnizca_dshot_dma_ister() {
        assert!(MotorProtocol::Dshot600.needs_dma());
        assert!(!MotorProtocol::Pwm.needs_dma());
        assert!(!MotorProtocol::Oneshot125.needs_dma());
        assert!(!MotorProtocol::Brushed.needs_dma());
    }

    #[test]
    fn only_timer_pwm_protocols_take_a_frequency() {
        assert!(MotorProtocol::Brushed.takes_pwm_hz());
        assert!(MotorProtocol::Pwm.takes_pwm_hz());
        assert!(!MotorProtocol::Dshot600.takes_pwm_hz());
        assert!(!MotorProtocol::Oneshot125.takes_pwm_hz());
    }
}
