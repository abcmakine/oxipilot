// SPDX-License-Identifier: BSD-3-Clause
//! Board image: the binary form of a board TOML that the firmware reads at
//! boot (ADR-0008: one binary, board behaviour from a runtime definition).
//!
//! The host builds it from a **linted** board ([`build`], `std`): every pin
//! already carries its alternate-function number and every motor output its
//! timer, channel and DMA slot as chosen by boardlint's solver. The
//! firmware therefore needs no MCU table and no solver; it only decodes
//! ([`BoardImage::decode`], `no_std`, no allocation) and configures what the
//! image says.
//!
//! Layout (little endian): magic `OXB1`, `u16` format version, `u16` payload
//! length, payload, CRC-32 of everything before it. Strings are a length byte
//! plus ASCII (at most 16). A pin byte is `(port - 'A') << 4 | number`;
//! `0xFF` means none.
//!
//! **Optional records** (format version 4, added for ADR-0024): after the
//! ADC block the payload may carry records `tag u8, length u8, data`, each
//! only when the board uses it ([`TAG_APP_OFFSET`], [`TAG_LOOP_HZ`],
//! [`TAG_OUTPUT_HZ`], [`TAG_UART_EXTRA`]). A board that uses none of them
//! gives the same bytes as before the records existed, so the version did
//! not change; a decoder from before them rejects an image that has them
//! (trailing data), which is the safe answer. An unknown tag is rejected
//! the same way.
//!
//! [`TAG_BDSHOT_CAPTURE`] (ADR-0025) is such a record too: a DShot board
//! whose ESC-reply capture boardlint can place gets it, so its image grew
//! by the record (8 + 6 per motor port bytes) and a firmware from before
//! it rejects that image; firmware and image are flashed together.
//!
//! [`TAG_OSD`] (ADR-0027) likewise: only a board with an `[osd]` section
//! carries it (5 bytes of data), so a board without the chip keeps its
//! image byte for byte.
//!
//! [`TAG_LOG_DEST`] (ADR-0028): one record per `[log.dest.<name>]` of the
//! board file. A board without a `[log]` section keeps its image, and its
//! `flash` sensor stays its only log destination.
//!
//! **Schema S1** (ADR-0033 BC7b): supply, power switches, idle chip
//! selects, sensor alternatives, storage, heater and multiplexer UART
//! streams travel in a separate block after the base image's CRC
//! ([`S1_MAGIC`], [`BoardSetup::decode`]); a board without them has no
//! block, and [`BoardImage::decode`] never sees it.
//!
//! **Boot block** (ADR-0042 OB1, [`boot`]): the board file's `[boot]`
//! table, in a block of the same form after the S1 block (or after the
//! base image when there is none). A board without `[boot]` has none, so
//! its image keeps every byte; the decoders above stop before it.

pub mod boot;

mod base;
#[cfg(feature = "std")]
mod build;
mod rotation;
mod s1;
mod wire;

pub use base::{
    AdcPin, BoardImage, Bus, BusKind, Capture, Dma, LogDest, Name, Osd, Output, PinAf, Sensor, Uart,
};
pub use rotation::{mount_rotation, rotation_code};
pub use s1::{
    Alternatives, BoardSetup, Heater, IdleSelects, MAX_ALTERNATIVES, MAX_IDLE_CS, MAX_POWER,
    MAX_STORAGE, PowerSwitch, S1_ALTERNATIVES, S1_HEATER, S1_IDLE_CS, S1_MAGIC, S1_POWER,
    S1_STORAGE, S1_SUPPLY, S1_UART_RX_DMA, S1_VERSION, Storage, UartRxDma,
};
pub use wire::{ImageError, crc32, pin_code, protocol_code};

/// Magic bytes.
pub const MAGIC: [u8; 4] = *b"OXB1";
/// Format version.
pub const VERSION: u16 = 4;
/// "No pin" / "no value" marker.
pub const NONE: u8 = 0xFF;
/// Record: firmware start in flash after a kept bootloader (`u32`).
pub const TAG_APP_OFFSET: u8 = 1;
/// Record: control loop rate the board asks for (`u16`, Hz).
pub const TAG_LOOP_HZ: u8 = 2;
/// Record: timer PWM frequency of every output in image order (`u32` each,
/// Hz, 0 = not a timer PWM output).
pub const TAG_OUTPUT_HZ: u8 = 3;
/// Record (one per UART that needs it): UART index in image order (`u8`),
/// flow-control pin (`u8`), flags (`u8`, bit 0 pull-up), fixed baud rate
/// (`u32`, 0 = the function's own).
pub const TAG_UART_EXTRA: u8 = 4;
/// Record: bidirectional DShot capture (ADR-0025), six bytes per GPIO port
/// of the motor pins: port index (`0` = A), timer instance, request (`0`
/// update, `1..=4` compare channel), DMA controller, stream, channel. Only
/// for a DShot board whose capture boardlint could place.
pub const TAG_BDSHOT_CAPTURE: u8 = 5;
/// Record: analog OSD chip (ADR-0027): bus index in image order (`u8`),
/// chip-select pin (`u8`), chip (`u8`, [`OSD_MAX7456`]), highest SPI clock
/// (`u16`, kHz).
pub const TAG_OSD: u8 = 6;
/// [`TAG_OSD`] chip code of the MAX7456 (and AT7456E).
pub const OSD_MAX7456: u8 = 0;
/// Record (one per log destination the board offers, ADR-0028): kind
/// (`u8`, [`crate::logdest`] numbers), highest `LOG_MODE` (`u8`), flags
/// (`u8`, bit 0: the board's default), address (`u32`), size (`u32`); the
/// last two are 0 unless the kind is a memory region.
pub const TAG_LOG_DEST: u8 = 7;
/// Record: the motor layout of a vehicle built as a product (ADR-0024,
/// ADR-0030): flags (`u8`, bit 0: the rotors turn the other way from the
/// frame table), then the frame position (`u8`, 1..8, 0: not given) of each
/// motor output in image order. Only for a board file with
/// `[out.motor] positions` or `spin`.
pub const TAG_MOTOR_LAYOUT: u8 = 8;
/// Record: the vehicle classes the board is for (DL71, ADR-0052): the
/// class bit mask (`u8`, [`crate::classes`]) and the default class's bit
/// (`u8`, one bit of the mask). Only for a board file whose `classes` is
/// not multirotor alone, so the images of multirotor boards keep their
/// bytes.
pub const TAG_CLASSES: u8 = 9;
/// Most log destinations a board declares.
pub const MAX_LOG_DESTS: usize = 4;
/// Most GPIO ports a bidirectional DShot capture covers.
pub const MAX_CAPTURE_PORTS: usize = 4;
/// Capacity limits (Tier 0).
pub const MAX_BUSES: usize = 6;
/// See [`MAX_BUSES`].
pub const MAX_UARTS: usize = 8;
/// See [`MAX_BUSES`].
pub const MAX_SENSORS: usize = 8;
/// See [`MAX_BUSES`].
pub const MAX_OUTPUTS: usize = 16;

#[cfg(feature = "std")]
pub use build::build;

#[cfg(all(test, feature = "std"))]
mod tests;
