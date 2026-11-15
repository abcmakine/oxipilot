// SPDX-License-Identifier: Apache-2.0
//! Kart tanımı şeması (`boards/*.toml`).
//!
//! Tablo anahtarları periferik adıdır ve anlam taşır: `[bus.spi1]` SPI1'i,
//! `[uart.usart1]` USART1'i seçer. Pinler burada metin olarak tutulur; adın
//! geçerliliği ve MCU tablosunda varlığı [`crate::lint`] işidir, böylece hata
//! mesajı kartın yazdığı adı gösterebilir.
//!
//! Bilinmeyen alan reddedilir (`deny_unknown_fields`): yazım hatası sessizce
//! yok sayılırsa kart "geçer" ama pin bağlanmaz.

use std::collections::BTreeMap;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use crate::{MotorProtocol, Rotation};

/// Bir kart tanımı dosyasının tamamı.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardDef {
    /// Kimlik ve MCU.
    pub board: BoardInfo,
    /// SPI/I2C bus'ları; anahtar periferik adı (`spi1`, `i2c1`).
    #[serde(default)]
    pub bus: BTreeMap<String, BusDef>,
    /// Seri portlar; anahtar periferik adı (`usart1`, `uart4`).
    #[serde(default)]
    pub uart: BTreeMap<String, UartDef>,
    /// Sensörler; anahtar kart içi örnek adı (`imu0`, `baro0`).
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorDef>,
    /// Çıkış grupları; anahtar grup adı (`motor`, `servo`).
    #[serde(default)]
    pub out: BTreeMap<String, OutputDef>,
}

/// `[board]` bölümü.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardInfo {
    /// İnsan okunur ad.
    pub name: String,
    /// MCU yetenek tablosunun adı: `mcu/<mcu>.toml`.
    pub mcu: String,
    /// Kararlı kimlik (`[a-z0-9-]`); GCS ve log bunu kullanır.
    pub uid: String,
    /// External crystal frequency, MHz (`None`: internal oscillator; USB
    /// needs a crystal).
    #[serde(default)]
    pub hse_mhz: Option<u8>,
    /// Status LED pin (`PC14`), when the board has one.
    #[serde(default)]
    pub led: Option<String>,
    /// The LED lights when the pin is low (the usual wiring). Default true.
    #[serde(default = "yes")]
    pub led_active_low: bool,
}

const fn yes() -> bool {
    true
}

/// SPI veya I2C bus pinleri. Türü anahtarın önekinden gelir; türe uymayan
/// alan (I2C'de `sck`) lint hatasıdır.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BusDef {
    /// SPI saat.
    pub sck: Option<String>,
    /// SPI veri girişi.
    pub miso: Option<String>,
    /// SPI veri çıkışı.
    pub mosi: Option<String>,
    /// I2C saat.
    pub scl: Option<String>,
    /// I2C veri.
    pub sda: Option<String>,
}

impl BusDef {
    /// Tanımlı sinyaller: `(sinyal adı, pin metni)`.
    pub fn signals(&self) -> impl Iterator<Item = (&'static str, &str)> {
        [
            ("sck", &self.sck),
            ("miso", &self.miso),
            ("mosi", &self.mosi),
            ("scl", &self.scl),
            ("sda", &self.sda),
        ]
        .into_iter()
        .filter_map(|(n, p)| p.as_deref().map(|p| (n, p)))
    }
}

/// Seri port.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UartDef {
    /// Gönderme pini.
    pub tx: Option<String>,
    /// Alma pini.
    pub rx: Option<String>,
    /// Açılıştaki varsayılan protokol (`mavlink2`, `crsf`...). The user's
    /// choice (parameter `SERn_FUNC`) overrides it (ADR-0014).
    pub default: Option<String>,
    /// The RX pad goes through a hardware inverter on the board (an SBUS
    /// pad): normal UART signals do not work there on an MCU that cannot
    /// invert by itself.
    #[serde(default)]
    pub rx_inverted: bool,
    /// What the board's silkscreen calls the pads (`T2/R2`, `RX2`, ...),
    /// shown by the ground station.
    pub label: Option<String>,
}

/// Sensör örneği.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorDef {
    /// Sürücü kimliği (A9 manifestindeki `id`).
    #[serde(rename = "type")]
    pub kind: String,
    /// Bağlı olduğu bus (`[bus.*]` anahtarı).
    pub bus: String,
    /// SPI chip-select pini.
    pub cs: Option<String>,
    /// Kesme (data-ready) pini.
    pub int: Option<String>,
    /// I2C 7 bit adres.
    pub addr: Option<u16>,
    /// Montaj rotasyonu.
    #[serde(default)]
    pub rotation: Rotation,
}

/// Motor veya servo çıkış grubu. Bir grubun tüm pinleri aynı protokolü
/// konuşur.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutputDef {
    /// Çıkış sırasıyla pinler (motor 1, 2, ...).
    pub pins: Vec<String>,
    /// Protokol.
    pub protocol: MotorProtocol,
}

/// TOML metninden kart tanımı. Hata metni satır/sütun ve alan adını içerir.
pub fn parse(text: &str) -> Result<BoardDef, toml::de::Error> {
    toml::from_str(text)
}
