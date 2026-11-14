// SPDX-License-Identifier: Apache-2.0
//! MCU yetenek tablosu şeması (`mcu/*.toml`).
//!
//! Tablo üreticinin belgesinden bir kez çıkarılır (temiz oda politikası:
//! başka bir otopilot projesinden kopyalanmaz). Her girdi `verified` bayrağı
//! taşır; yazılmamışsa **doğrulanmamış** sayılır. Lint, doğrulanmamış girdi
//! kullanan kartı uyarıyla işaretler.

use std::collections::BTreeMap;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use crate::DmaSlot;

/// Bir MCU tablosunun tamamı.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McuDef {
    /// Kimlik ve kaynak.
    pub mcu: McuInfo,
    /// Pin adı → yetenekler. Tabloda olmayan pin kartta kullanılamaz.
    #[serde(default)]
    pub pin: BTreeMap<String, PinCaps>,
    /// DMA isteği adı (`spi1_rx`, `tim8_ch1`) → bağlanabileceği yerler.
    #[serde(default)]
    pub dma: BTreeMap<String, DmaRequest>,
}

/// `[mcu]` bölümü.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McuInfo {
    /// Kartların `board.mcu` alanında yazdığı ad.
    pub name: String,
    /// Verinin çıkarıldığı belge(ler).
    pub source: String,
    /// The MCU's UARTs can invert their signals by themselves (STM32F7/H7:
    /// yes; STM32F4: no). Decides whether SBUS needs an inverter pad.
    #[serde(default)]
    pub uart_invert: bool,
}

/// Bir pinin yetenekleri.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinCaps {
    /// Alternate function: sinyal adı (`spi1_sck`, `tim3_ch1`) → AF numarası.
    /// Boş tablo: pin yalnızca GPIO olarak kullanılabilir.
    #[serde(default)]
    pub af: BTreeMap<String, u8>,
    /// Girdi kaynak belgeyle satır satır karşılaştırıldı mı.
    #[serde(default)]
    pub verified: bool,
}

/// Bir DMA isteğinin seçenekleri.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DmaRequest {
    /// Seçenekler; lint bunlardan çakışmasız birini arar.
    pub options: Vec<DmaSlot>,
    /// Girdi kaynak belgeyle satır satır karşılaştırıldı mı.
    #[serde(default)]
    pub verified: bool,
}

/// TOML metninden MCU tablosu.
pub fn parse(text: &str) -> Result<McuDef, toml::de::Error> {
    toml::from_str(text)
}
