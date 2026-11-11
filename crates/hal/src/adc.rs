// SPDX-License-Identifier: Apache-2.0
//! Analog-dijital çevirici (opsiyonel, `adc` özelliği).
//!
//! Tipik kullanım: batarya gerilimi ve akımı, analog hava hızı sensörü, RSSI.

use crate::error::Error;

/// ADC kanalları.
pub trait Adc {
    /// Hata tipi.
    type Error: Error;

    /// Kanal sayısı.
    fn channel_count(&self) -> u8;

    /// Bir kanalın ADC pinindeki gerilimi, milivolt.
    ///
    /// Ölçek (ör. gerilim bölücü oranı) kart tanımından gelir ve sürücü
    /// katmanında uygulanır; HAL yalnızca pindeki gerilimi bildirir.
    fn read_mv(&mut self, channel: u8) -> Result<u16, Self::Error>;
}
