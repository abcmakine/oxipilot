// SPDX-License-Identifier: Apache-2.0
//! Donanım soyutlama yüzeyi (HAL).
//!
//! Yeni bir MCU'ya port etmenin maliyeti bu yüzeyin genişliğiyle doğru
//! orantılıdır (plan §5.2). Bu yüzden yüzey **bilinçli olarak dardır**: sekiz
//! trait grubu, zorunlu ~25 fonksiyon, varsayılanlarla birlikte ~36.
//!
//! | Grup | Kaynak | Zorunlu fonksiyon |
//! |---|---|---|
//! | [`Clock`] | bu crate | `now_us`, `resolution_ns` |
//! | GPIO ([`gpio`]) | `embedded-hal` 1.0 | `set_high`, `set_low`, `is_high`, `is_low` |
//! | [`SerialPort`] | `embedded-io` 0.6 + [`SerialConfig`] | `read`, `write`, `flush`, `set_baud`, `baud` |
//! | SPI ([`spi::SpiDevice`]) | `embedded-hal` 1.0 | `transaction` |
//! | I2C ([`i2c::I2c`]) | `embedded-hal` 1.0 | `transaction` |
//! | [`PwmOut`] | bu crate | `configure`, `protocol`, `channel_count`, `write_raw`, `stop` |
//! | [`Storage`] | bu crate | `capacity`, `erase_size`, `read`, `write`, `erase` |
//! | [`Rng`] + [`UniqueId`] | bu crate | `fill_bytes`, `unique_id` |
//!
//! Standart karşılığı olan yerde `embedded-hal`/`embedded-io` trait'leri
//! **olduğu gibi** yeniden dışa aktarılır; böylece mevcut STM32 HAL'leri bu
//! yüzeyin büyük kısmını bedavaya sağlar (ADR-0010).
//!
//! Pin yapılandırması (alternate function, pull, hız) çalışma zamanı trait'i
//! **değildir**: kart tanımından (`boards/*.toml`) başlatma sırasında bir kez
//! uygulanır ve platform katmanının işidir.
//!
//! # Opsiyonel trait'ler
//!
//! ADC ve CAN, cargo özellikleri (`adc`, `can`) arkasındadır. Desteklemeyen bir
//! MCU portu bu özellikleri açmaz ve o yetenek o binary'de derlenmez. USB
//! henüz tanımlanmadı; yapılandırıcı (Faz 2) ile birlikte gelecek.
//!
//! # Lisans ve bağımlılık yönü
//!
//! Bu crate Apache-2.0'dır ve GPL lisanslı hiçbir crate'e bağımlı olamaz. Bu
//! yüzden zaman, `core-types::Timestamp` yerine düz `u64` mikrosaniye olarak
//! verilir; dönüşüm platform katmanında yapılır. Çekirdek (`core-*`) ise bu
//! crate'i hiç görmez (ADR-0003).
#![no_std]
#![deny(missing_docs)]

#[cfg(feature = "adc")]
pub mod adc;
#[cfg(feature = "can")]
pub mod can;
pub mod clock;
pub mod error;
pub mod id;
#[cfg(any(test, feature = "mock"))]
pub mod mock;
pub mod pwm;
pub mod serial;
pub mod storage;
pub mod watchdog;

pub use clock::Clock;
pub use error::{Error, ErrorKind};
pub use id::{Rng, UniqueId};
pub use pwm::{OutputProtocol, PwmOut};
pub use serial::{SerialConfig, SerialPort};
pub use storage::{Region, Storage};
pub use watchdog::{ResetCause, Watchdog};

/// GPIO: `embedded-hal` 1.0 dijital pin trait'leri.
pub mod gpio {
    pub use embedded_hal::digital::{ErrorType, InputPin, OutputPin, PinState, StatefulOutputPin};
}

/// SPI: `embedded-hal` 1.0.
///
/// Planın "SpiBus" dediği yüzey burada [`SpiDevice`](spi::SpiDevice)'tır:
/// chip-select yönetimini içerir ve bir sürücünün ihtiyaç duyduğu tek şey
/// odur. `embedded-hal`'in kendi `SpiBus` trait'i (CS'siz ham bus) paylaşımlı
/// bus'ı yöneten platform katmanında kullanılır, sürücülere verilmez.
pub mod spi {
    pub use embedded_hal::spi::{
        Error, ErrorKind, ErrorType, MODE_0, MODE_3, Mode, Operation, SpiDevice,
    };
}

/// I2C: `embedded-hal` 1.0.
pub mod i2c {
    pub use embedded_hal::i2c::{
        Error, ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation, SevenBitAddress,
    };
}
