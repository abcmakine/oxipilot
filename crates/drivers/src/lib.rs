// SPDX-License-Identifier: GPL-3.0-or-later
//! HAL trait'leri üzerinde jenerik sensör/aktüatör sürücüleri.
//!
//! Sürücüler `oxi-hal`'in `SpiDevice`/`I2c` trait'leri üzerinde jeneriktir ve
//! çekirdek tiplerini ([`ImuSample`](core_types::ImuSample) ...) üretir.
//! Çekirdek bu crate'i görmez; platform katmanı sürücüden aldığı örneği
//! `Inputs`'a koyar.
//!
//! # Dağıtım (ADR-0007)
//!
//! Derlemeye giren tüm sürücüler bir enum'un varyantıdır ([`ImuDevice`]).
//! Enum, `create()` fabrikası ve trait impl'leri `build.rs` tarafından
//! `manifest.toml`'dan üretilir: vtable yok, tahsis yok, çağrı statik çözülür.
//! Sürücü eklemek = modülü yazmak + manifest'e bir giriş.
//!
//! # Donanımsız test
//!
//! [`trace`] modülü (`mock` özelliği), beklenen bus işlem dizisini oynatan
//! sahte bir `SpiDevice` sunar; sürücü izden saparsa test kırılır (plan §6.6).
#![cfg_attr(not(test), no_std)]
#![forbid(clippy::mem_forget)]

pub mod error;
pub mod imu;
#[cfg(any(test, feature = "mock"))]
pub mod trace;

pub use error::{BusHandle, DriverError};
pub use imu::{Imu, ImuCaps};

/// `manifest.toml`'dan üretilen sürücü enum'ları.
mod devices {
    use crate::error::{BusHandle, DriverError};
    #[allow(unused_imports)]
    use crate::imu::Imu as _;
    use crate::imu::ImuCaps;
    use core_types::{ImuSample, SensorId, Timestamp};
    use oxi_hal::i2c::I2c;
    use oxi_hal::spi::SpiDevice;

    include!(concat!(env!("OUT_DIR"), "/devices.rs"));
}

pub use devices::ImuDevice;

#[cfg(test)]
#[path = "../build/gen.rs"]
#[allow(dead_code)]
mod generator;

#[cfg(test)]
mod tests;
