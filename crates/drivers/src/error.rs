// SPDX-License-Identifier: GPL-3.0-or-later
//! Sürücü hataları ve bus tutamacı.

use oxi_hal::i2c;
use oxi_hal::spi;

/// Tüm sürücülerin ortak hata tipi.
///
/// Bus hatası tipi jenerik değildir: `embedded-hal` hatası kendi
/// [`ErrorKind`](spi::ErrorKind)'ına indirgenir. Böylece enum dağıtımı tek bir
/// hata tipi döndürür ve hata loga/GCS'e taşınabilir.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DriverError {
    /// SPI işlemi başarısız.
    Spi(spi::ErrorKind),
    /// I2C işlemi başarısız.
    I2c(i2c::ErrorKind),
    /// Kimlik register'ı beklenen değeri vermedi: yanlış sensör, bağlı değil
    /// veya bus arızalı.
    WhoAmI {
        /// Beklenen.
        expected: u8,
        /// Okunan.
        got: u8,
    },
    /// `init()` başarıyla tamamlanmadan `read()` çağrıldı.
    NotInitialized,
    /// Yeni örnek henüz hazır değil; hata değil, bir sonraki çevrimde tekrar.
    DataNotReady,
    /// Kimlik manifest'te yok.
    UnknownDriver,
    /// Kimlik manifest'te var ama bu binary'de derli değil (tier filtresi).
    NotCompiled,
    /// Sürücü başka bir bus türü bekliyor (kart tanımında SPI/I2C karışıklığı).
    BusMismatch,
}

impl DriverError {
    /// SPI hatasını sürücü hatasına çevirir.
    pub fn spi<E: spi::Error>(e: E) -> Self {
        Self::Spi(e.kind())
    }

    /// I2C hatasını sürücü hatasına çevirir.
    pub fn i2c<E: i2c::Error>(e: E) -> Self {
        Self::I2c(e.kind())
    }
}

/// Sürücü fabrikasına (`create()`) verilen bus.
///
/// Platform katmanı kart tanımındaki bus'ı kurar ve buraya sarar; hangi
/// sürücünün hangi bus'ı istediğini manifest bilir.
pub enum BusHandle<S, I> {
    /// Chip-select'i yönetilen SPI cihazı.
    Spi(S),
    /// I2C bus'ı ve 7 bit cihaz adresi.
    I2c(I, u8),
}
