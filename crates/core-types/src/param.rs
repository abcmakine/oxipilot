// SPDX-License-Identifier: GPL-3.0-or-later
//! Parametre kimliği ve değeri.
//!
//! Parametreler `Inputs` içinde çekirdeğe girer ve loga yazılır (ADR-0006):
//! replay sırasında "o uçuşta hangi kazanç değeri vardı" sorusu kesin
//! cevaplanabilmelidir. Uçuş ortasında değişen bir parametre, log'da tam o anda
//! görünür.

use crate::time::Timestamp;

/// Parametre kimliği: sabit uzunluklu ASCII ad.
///
/// MAVLink parametre protokolü 16 baytlık ad kullanır; aynı sınırı benimsemek
/// QGroundControl uyumluluğunu bedava getirir. Ad `String` değildir çünkü
/// çekirdekte tahsis yoktur.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ParamId([u8; 16]);

impl ParamId {
    /// Bir bayt dizisinden kurar; 16 bayttan uzun ad kırpılır.
    #[must_use]
    pub const fn from_bytes(bytes: [u8; 16]) -> Self {
        Self(bytes)
    }

    /// ASCII bir isimden kurar. 16 karakterden uzunsa kırpılır, kısaysa sıfırla
    /// doldurulur.
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        let mut buf = [0u8; 16];
        let src = name.as_bytes();
        let n = if src.len() > 16 { 16 } else { src.len() };
        let mut i = 0;
        while i < n {
            buf[i] = src[i];
            i += 1;
        }
        Self(buf)
    }

    /// Ham baytlar.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; 16] {
        &self.0
    }

    /// Sıfır dolgusu atılmış ad. Geçersiz UTF-8 durumunda `None`.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.0[..end]).ok()
    }
}

/// Parametre değeri.
///
/// Tip bilgisi değerin içinde taşınır; parametre tablosu her kimliğin beklenen
/// tipini bilir ve uyuşmazlık bir olay üretir (sessiz dönüşüm yapılmaz — bir
/// kazancın yanlışlıkla tamsayıya yuvarlanması uçuş davranışını değiştirir).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ParamValue {
    /// Boole.
    Bool(bool),
    /// İşaretli tamsayı.
    I32(i32),
    /// Tek duyarlıklı kayan nokta. Çekirdekte `f64` kullanılmaz.
    F32(f32),
}

/// Bir parametre değişikliği.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ParamUpdate {
    /// Değişikliğin uygulandığı an.
    pub t: Timestamp,
    /// Hangi parametre.
    pub id: ParamId,
    /// Yeni değer.
    pub value: ParamValue,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isimden_kurma_ve_okuma() {
        let id = ParamId::from_name("INS_GYRO_FILT");
        assert_eq!(id.as_str(), Some("INS_GYRO_FILT"));
    }

    #[test]
    fn uzun_isim_kirpilir_panik_etmez() {
        let id = ParamId::from_name("BU_ISIM_ON_ALTI_KARAKTERDEN_UZUN");
        assert_eq!(id.as_str().map(str::len), Some(16));
    }

    #[test]
    fn bos_isim() {
        assert_eq!(ParamId::from_name("").as_str(), Some(""));
    }

    #[test]
    fn ayni_isim_ayni_kimlik() {
        assert_eq!(
            ParamId::from_name("MOT_SPIN_MIN"),
            ParamId::from_name("MOT_SPIN_MIN")
        );
        assert_ne!(
            ParamId::from_name("MOT_SPIN_MIN"),
            ParamId::from_name("MOT_SPIN_MAX")
        );
    }
}
