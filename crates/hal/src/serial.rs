// SPDX-License-Identifier: Apache-2.0
//! Seri port (UART + DMA).
//!
//! Veri yolu `embedded-io` 0.6 trait'leriyle tanımlıdır (`Read`, `Write`,
//! `ReadReady`); bu crate yalnızca `embedded-io`'da olmayan yapılandırmayı
//! ekler. GNSS, telemetri (MAVLink), RC (SBUS/CRSF) ve İHATTYS bağlantısı bu
//! yüzeyi kullanır — hepsi async I/O yolundadır, kontrol döngüsünde değil
//! (ADR-0002).

pub use embedded_io::{ErrorType, Read, ReadReady, Write};

use crate::error::Error;

/// Seri port yapılandırması.
///
/// Hata tipi `ConfigError` olarak adlandırılmıştır; `embedded_io::ErrorType`
/// içindeki `Error` ile çakışmasın diye.
pub trait SerialConfig {
    /// Yapılandırma hatası.
    type ConfigError: Error;

    /// Baud hızını değiştirir.
    ///
    /// GNSS alıcıları açılışta düşük hızda başlayıp yüksek hıza geçirilir; bu
    /// yüzden çalışma zamanında değişebilmesi şarttır. İstenen hız donanım
    /// tarafından yeterli doğrulukla (%2) üretilemiyorsa `Unsupported` döner,
    /// sessizce yakın bir değere yuvarlanmaz.
    fn set_baud(&mut self, baud: u32) -> Result<(), Self::ConfigError>;

    /// Geçerli baud hızı.
    fn baud(&self) -> u32;
}

/// Tam seri port yüzeyi: veri yolu + yapılandırma.
///
/// Ayrıca implemente edilmez; üç trait'i sağlayan her tip otomatik olarak
/// `SerialPort`'tur.
pub trait SerialPort: Read + Write + SerialConfig {}

impl<T: Read + Write + SerialConfig> SerialPort for T {}
