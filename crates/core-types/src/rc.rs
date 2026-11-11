// SPDX-License-Identifier: GPL-3.0-or-later
//! Uzaktan kumanda (RC) girdisi.

use crate::limits::MAX_RC_CHANNELS;
use crate::time::Timestamp;

/// Bağlantı kalitesi göstergeleri.
///
/// CRSF bunları doğrudan verir; SBUS yalnızca frame-lost/failsafe bitlerini
/// verir ve eksik alanlar `None` kalır. Kestirim ve failsafe mantığı `None` ile
/// "kötü" arasındaki farkı görebilmelidir: veri yokluğu, kötü veri değildir.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LinkQuality {
    /// Alınan sinyal gücü göstergesi, dBm.
    pub rssi_dbm: Option<i16>,
    /// Bağlantı kalitesi yüzdesi 0..=100.
    pub lq_percent: Option<u8>,
    /// Verici tarafından bildirilen failsafe.
    pub failsafe: bool,
    /// Kaybedilen çerçeve sayacı.
    pub lost_frames: u16,
}

/// Bir RC çerçevesi.
///
/// Kanal değerleri ham birimdedir (tipik 988..2012 µs). Kalibrasyon,
/// ters çevirme ve ölü bölge uygulaması çekirdeğin görevidir; sürücü ham veriyi
/// olduğu gibi iletir. Böylece log replay'inde kalibrasyon değişikliğinin
/// etkisi geçmiş uçuşlar üzerinde ölçülebilir.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RcInput {
    /// Çerçevenin alındığı an.
    pub t: Timestamp,
    /// Ham kanal değerleri.
    pub channels: [u16; MAX_RC_CHANNELS],
    /// Gerçekten dolu kanal sayısı.
    pub channel_count: u8,
    /// Bağlantı kalitesi.
    pub link: LinkQuality,
}

impl Default for RcInput {
    fn default() -> Self {
        Self {
            t: Timestamp::ZERO,
            channels: [0; MAX_RC_CHANNELS],
            channel_count: 0,
            link: LinkQuality::default(),
        }
    }
}

impl RcInput {
    /// Bir kanalın ham değeri. Kanal yoksa `None`.
    ///
    /// Sınır dışı indeks panik değil `None` üretir: RC çerçevesi dış dünyadan
    /// gelir ve dış veri çekirdeği düşürmemelidir.
    #[must_use]
    pub fn raw(&self, ch: usize) -> Option<u16> {
        if ch < self.channel_count as usize && ch < MAX_RC_CHANNELS {
            Some(self.channels[ch])
        } else {
            None
        }
    }

    /// Bir kanalı `[-1, 1]` aralığına ölçekler (merkezi 1500 µs kabul eder).
    ///
    /// Kalibrasyon parametreleri devreye girene kadar kullanılan varsayılan
    /// eşlemedir; parametre tablosu hazır olduğunda kanal başına min/orta/maks
    /// değerleri kullanılacaktır.
    #[must_use]
    pub fn normalized(&self, ch: usize) -> Option<f32> {
        let raw = f32::from(self.raw(ch)?);
        // Sabit sınırlarla `clamp` panik edemez (panik yalnızca min > max
        // durumunda olurdu); ham RC değeri NaN olamaz çünkü `u16`'dan gelir.
        Some(((raw - 1500.0) / 500.0).clamp(-1.0, 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn girdi() -> RcInput {
        let mut rc = RcInput::default();
        rc.channels[0] = 1500;
        rc.channels[1] = 2000;
        rc.channels[2] = 1000;
        rc.channels[3] = 2500; // aralık dışı: kırpılmalı
        rc.channel_count = 4;
        rc
    }

    #[test]
    fn normalizasyon_ve_kirpma() {
        let rc = girdi();
        assert_eq!(rc.normalized(0), Some(0.0));
        assert_eq!(rc.normalized(1), Some(1.0));
        assert_eq!(rc.normalized(2), Some(-1.0));
        assert_eq!(rc.normalized(3), Some(1.0));
    }

    #[test]
    fn tanimsiz_kanal_panik_etmez() {
        let rc = girdi();
        assert_eq!(rc.raw(9), None);
        assert_eq!(rc.normalized(9), None);
        assert_eq!(rc.raw(MAX_RC_CHANNELS + 5), None);
    }
}
