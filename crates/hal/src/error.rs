// SPDX-License-Identifier: Apache-2.0
//! Bu crate'in kendi trait'leri için ortak hata sınıflandırması.
//!
//! Her implementasyon kendi hata tipini taşır; üst katmanlar ise yalnızca
//! [`ErrorKind`]'e bakarak karar verir (tekrar dene, sensörü devre dışı bırak,
//! failsafe'e geç). `embedded-hal` 1.0 ile aynı desen.

/// Hata sınıfı.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[non_exhaustive]
pub enum ErrorKind {
    /// İşlem süresinde tamamlanmadı.
    Timeout,
    /// Çevre birimi meşgul; daha sonra tekrar denenebilir.
    Busy,
    /// Adres, uzunluk veya kanal aralık dışı.
    OutOfBounds,
    /// Hizalama şartı sağlanmadı (ör. silme bloğu sınırı).
    Misaligned,
    /// Önkoşul sağlanmadı (ör. silinmemiş flash alanına yazma).
    InvalidState,
    /// Bu MCU veya yapılandırma istenen işlemi desteklemiyor.
    Unsupported,
    /// Donanım arızası (bus hatası, CRC, parite).
    Hardware,
    /// Diğer.
    Other,
}

/// Hata tipleri için ortak arayüz.
pub trait Error: core::fmt::Debug {
    /// Hatanın sınıfı.
    fn kind(&self) -> ErrorKind;
}

impl Error for ErrorKind {
    fn kind(&self) -> ErrorKind {
        *self
    }
}

impl Error for core::convert::Infallible {
    fn kind(&self) -> ErrorKind {
        match *self {}
    }
}
