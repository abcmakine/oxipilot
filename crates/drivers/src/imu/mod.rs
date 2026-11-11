// SPDX-License-Identifier: GPL-3.0-or-later
//! IMU sürücü sözleşmesi.

use core_types::{ImuSample, Timestamp};

use crate::DriverError;

pub mod icm42688p;
#[cfg(any(test, feature = "mock"))]
pub mod mock;

/// Bir IMU'nun yetenekleri: kestirimci ve filtre ayarı bunlara göre yapılır.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuCaps {
    /// Yapılandırılmış çıkış veri hızı, Hz.
    pub sample_rate_hz: f32,
    /// Jiroskop tam ölçeği, rad/s (± bu değer).
    pub gyro_range_rps: f32,
    /// İvmeölçer tam ölçeği, m/s² (± bu değer).
    pub accel_range_mps2: f32,
    /// Sensör içi alçak geçiren filtre kesimi, Hz; `0.0` = yok/bilinmiyor.
    pub internal_lpf_hz: f32,
}

/// IMU sürücüsü.
///
/// Sürücü bus'ını (SPI cihazı veya I2C bus + adres) kendisi tutar; paylaşımlı
/// bus'ın chip-select yönetimi `SpiDevice` içinde, platform katmanındadır.
/// Zaman argümandır: sürücü saat okumaz, örneğin damgası `read`'e girer.
pub trait Imu {
    /// Sensörü tanır (kimlik register'ı) ve yapılandırır.
    ///
    /// # Errors
    /// Bus hatası veya kimlik uyuşmazlığı.
    fn init(&mut self) -> Result<(), DriverError>;

    /// Son örneği okur; `t` örneğe damgalanır.
    ///
    /// # Errors
    /// Bus hatası, `init` yapılmamış olması veya hazır veri olmaması.
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError>;

    /// Yapılandırılmış yetenekler.
    fn caps(&self) -> ImuCaps;
}
