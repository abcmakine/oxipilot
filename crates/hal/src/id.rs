// SPDX-License-Identifier: Apache-2.0
//! Rastgelelik kaynağı ve cihaz kimliği.

use crate::error::Error;

/// Donanım rastgele sayı üreteci.
///
/// **Çekirdek bu kaynağı doğrudan kullanmaz.** Determinizm kuralı (ADR-0006)
/// gereği çekirdekteki tüm rastgelelik tek bir tohumdan türetilir; bu trait
/// yalnızca boot'ta o tohumu üretmek (ve tohum log başlığına yazılır) ile
/// kriptografik ihtiyaçlar (Remote ID imzası, İHATTYS oturumu) içindir.
pub trait Rng {
    /// Hata tipi (ör. entropi kaynağı hazır değil, sağlık testi başarısız).
    type Error: Error;

    /// Arabelleği rastgele baytlarla doldurur.
    fn fill_bytes(&mut self, buf: &mut [u8]) -> Result<(), Self::Error>;
}

/// Cihaza özgü, değişmez kimlik.
///
/// STM32'de 96 bitlik fabrika kimliğidir. Remote ID seri numarası türetme,
/// log dosyası eşleme ve lisans doğrulama için kullanılır.
pub trait UniqueId {
    /// Ham kimlik baytları. Uzunluk MCU'ya göre değişir ama bir cihazda
    /// sabittir.
    fn unique_id(&self) -> &[u8];
}
