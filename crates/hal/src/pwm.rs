// SPDX-License-Identifier: Apache-2.0
//! Motor ve servo çıkışları (PWM, OneShot125, DShot).
//!
//! # Ham değer birimleri
//!
//! [`PwmOut::write_raw`] protokolün kendi birimini alır:
//!
//! | Protokol | Aralık | Birim | Durdurma değeri |
//! |---|---|---|---|
//! | `Pwm` | 1000..=2000 | µs darbe genişliği | 1000 |
//! | `OneShot125` | 1000..=2000 | 1/8 µs (125..=250 µs) | 1000 |
//! | `DShot*` | 48..=2047 | gaz adımı | 0 |
//!
//! Normalize `[0, 1]` komuttan ham değere çevirme protokolden bağımsız bir
//! hesaptır ve burada [`OutputProtocol::normalized_to_raw`] olarak tek yerde
//! yapılır; darbe/bit dizisi üretimi (timer + DMA) ise MCU'ya özgüdür ve
//! trait implementasyonunun işidir.
//!
//! # DShot komut aralığı
//!
//! DShot'ta 1..=47 değerleri gaz değil **ESC komutudur** (bip, 3B mod, dönüş
//! yönü, ayar kaydetme). Bu değerlerin gaz yolundan gönderilmesi uçuşta motor
//! yönünü değiştirebilir. Bu yüzden `write_raw` bu aralığı reddetmek
//! zorundadır ([`validate_raw`]); ESC komutları ayrı, yerde ve kilitli durumda
//! kullanılan bir yoldan gönderilecektir (Faz 1).

use crate::error::{Error, ErrorKind};

/// Çıkış protokolü.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OutputProtocol {
    /// Standart PWM, verilen yenileme frekansında (servo 50 Hz, ESC 400 Hz'e
    /// kadar).
    Pwm {
        /// Yenileme frekansı, Hz.
        freq_hz: u16,
    },
    /// OneShot125 (125..250 µs darbe).
    OneShot125,
    /// DShot150.
    DShot150,
    /// DShot300.
    DShot300,
    /// DShot600.
    DShot600,
}

impl OutputProtocol {
    /// Dijital (DShot) protokol mü.
    #[must_use]
    pub const fn is_digital(self) -> bool {
        matches!(self, Self::DShot150 | Self::DShot300 | Self::DShot600)
    }

    /// Gaz aralığı (dahil), ham birimde.
    #[must_use]
    pub const fn throttle_range(self) -> (u16, u16) {
        if self.is_digital() {
            (48, 2047)
        } else {
            (1000, 2000)
        }
    }

    /// Motorun durması için gönderilecek değer.
    #[must_use]
    pub const fn stop_value(self) -> u16 {
        if self.is_digital() { 0 } else { 1000 }
    }

    /// Normalize komutu (`[0, 1]`) ham gaz değerine çevirir.
    ///
    /// Aralık dışı değer kırpılır, `NaN` en düşük gaza çekilir. Sonuç daima
    /// [`throttle_range`](Self::throttle_range) içindedir: bu fonksiyon DShot
    /// komut aralığına (1..=47) veya durdurma değerine asla düşmez; motoru
    /// durdurmak [`PwmOut::stop`] ile yapılır.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "değer kırpılmış aralıkta; float-tamsayı as dönüşümü doyurucudur"
    )]
    pub fn normalized_to_raw(self, v: f32) -> u16 {
        let (lo, hi) = self.throttle_range();
        let v = if v.is_nan() { 0.0 } else { v.clamp(0.0, 1.0) };
        let raw = f32::from(lo) + v * f32::from(hi - lo) + 0.5;
        (raw as u16).clamp(lo, hi)
    }
}

/// Motor/servo çıkış grubu.
///
/// # Sözleşme
///
/// - `write_raw` gruptaki tüm kanalları **aynı timer güncelleme olayında**
///   değiştirir. Kanalların farklı döngülerde güncellenmesi, bir kontrol
///   adımında motorların yarısının eski yarısının yeni komutla dönmesi
///   demektir ve INDI'nin varsaydığı eş zamanlı aktüasyonu bozar.
/// - Kontrol döngüsünden (kesme bağlamı) çağrılır; bloklamaz.
/// - Değerler [`validate_raw`] ile doğrulanmalıdır; geçersiz bir değer
///   içeren yazma **hiçbir kanalı değiştirmeden** reddedilir (kısmi yazma yok).
pub trait PwmOut {
    /// Hata tipi.
    type Error: Error;

    /// Protokolü ve (PWM için) frekansı ayarlar. Yalnızca motorlar
    /// durdurulmuşken çağrılabilir; aksi hâlde `InvalidState`.
    fn configure(&mut self, protocol: OutputProtocol) -> Result<(), Self::Error>;

    /// Geçerli protokol.
    fn protocol(&self) -> OutputProtocol;

    /// Bu gruptaki kanal sayısı.
    fn channel_count(&self) -> u8;

    /// Ham değerleri yazar. `values[i]` kanal `i`'ye gider; `values`
    /// kanal sayısından kısaysa kalan kanallar değişmez.
    fn write_raw(&mut self, values: &[u16]) -> Result<(), Self::Error>;

    /// Tüm kanallara durdurma değerini yazar. Hata dönse bile implementasyon
    /// en azından çıkışları durdurma değerine çekmeyi denemiş olmalıdır.
    fn stop(&mut self) -> Result<(), Self::Error>;
}

/// `write_raw` girdisini doğrular. Implementasyonların paylaştığı tek kontrol
/// noktasıdır; uygunluk testi de bunu kullanır.
///
/// # Errors
///
/// - Kanal sayısından fazla değer: [`ErrorKind::OutOfBounds`].
/// - DShot'ta 1..=47 (ESC komut aralığı) veya 2047 üstü: `OutOfBounds`.
/// - PWM/OneShot'ta 1000..=2000 dışı: `OutOfBounds`.
pub fn validate_raw(
    protocol: OutputProtocol,
    channel_count: u8,
    values: &[u16],
) -> Result<(), ErrorKind> {
    if values.len() > usize::from(channel_count) {
        return Err(ErrorKind::OutOfBounds);
    }
    let (lo, hi) = protocol.throttle_range();
    let stop = protocol.stop_value();
    if values.iter().all(|&v| v == stop || (lo..=hi).contains(&v)) {
        Ok(())
    } else {
        Err(ErrorKind::OutOfBounds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DSHOT: OutputProtocol = OutputProtocol::DShot600;
    const PWM: OutputProtocol = OutputProtocol::Pwm { freq_hz: 400 };

    #[test]
    fn normalize_uc_degerler() {
        assert_eq!(DSHOT.normalized_to_raw(0.0), 48);
        assert_eq!(DSHOT.normalized_to_raw(1.0), 2047);
        assert_eq!(PWM.normalized_to_raw(0.0), 1000);
        assert_eq!(PWM.normalized_to_raw(1.0), 2000);
        assert_eq!(PWM.normalized_to_raw(0.5), 1500);
        assert_eq!(OutputProtocol::OneShot125.normalized_to_raw(0.5), 1500);
    }

    #[test]
    fn normalize_asla_dshot_komut_araligina_dusmez() {
        for v in [-10.0, -0.01, 0.0, 1e-9, f32::NAN, f32::NEG_INFINITY] {
            let raw = DSHOT.normalized_to_raw(v);
            assert!(raw >= 48, "v={v} -> {raw}: ESC komut aralığına düştü");
        }
        assert_eq!(DSHOT.normalized_to_raw(f32::INFINITY), 2047);
        assert_eq!(DSHOT.normalized_to_raw(7.0), 2047);
    }

    #[test]
    fn dshot_komut_degerleri_gaz_yolundan_reddedilir() {
        // 7 ve 8: dönüş yönü komutları. Gaz yolundan gitmeleri kabul edilemez.
        for cmd in [1u16, 7, 8, 12, 47] {
            assert_eq!(
                validate_raw(DSHOT, 4, &[48, cmd, 48, 48]),
                Err(ErrorKind::OutOfBounds)
            );
        }
        assert_eq!(validate_raw(DSHOT, 4, &[0, 48, 1000, 2047]), Ok(()));
        assert_eq!(validate_raw(DSHOT, 4, &[2048]), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn pwm_araligi_disi_reddedilir() {
        assert_eq!(
            validate_raw(PWM, 2, &[999, 1500]),
            Err(ErrorKind::OutOfBounds)
        );
        assert_eq!(validate_raw(PWM, 2, &[1000, 2000]), Ok(()));
        assert_eq!(validate_raw(PWM, 2, &[2001]), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn kanal_sayisindan_fazla_deger_reddedilir() {
        assert_eq!(
            validate_raw(DSHOT, 4, &[48; 5]),
            Err(ErrorKind::OutOfBounds)
        );
        assert_eq!(validate_raw(DSHOT, 4, &[]), Ok(()));
    }

    #[test]
    fn durdurma_degerleri() {
        assert_eq!(DSHOT.stop_value(), 0);
        assert_eq!(PWM.stop_value(), 1000);
        assert!(DSHOT.is_digital());
        assert!(!PWM.is_digital());
    }
}
