// SPDX-License-Identifier: GPL-3.0-or-later
//! Uyum modülünün kararlarını taşıyan tipler.
//!
//! Bu tipler `core-types` içinde durur ki `core-compliance` crate'i diğer
//! çekirdek crate'lerine bağımlı olmasın: SHGM yazılım sertifikasyonunda uyum
//! modülünün **bağımsız analiz edilebilmesi** şartı, bağımlılık yönünü
//! belirleyen mimari kısıttır (plan §6.4).
//!
//! Kontrol katmanı uyum kararını bir *girdi* olarak alır ve ona uymak
//! zorundadır; kararın nasıl üretildiğini bilmez.

use crate::time::Timestamp;

/// Geofence değerlendirmesi.
///
/// SHT-İHA geofence'in yalnızca uyarmasını değil **fiilen engellemesini**
/// istediği için karar üç değerlidir: içeride, tampon bölgede (yaklaşıyor) ve
/// dışarıda. Tampon bölge, engellemenin sert bir duvara çarpmak gibi değil
/// yumuşak bir yavaşlama olarak uygulanmasını sağlar.
// `Eq` yok: `Approaching` bir `f32` marj taşır. Karar tiplerinde marjı tamsayı
// santimetreye çevirip `Eq` kazanmak mümkündü, ama uyum kararının okunabilirliği
// sertifikasyon incelemesinde daha değerli.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum GeofenceVerdict {
    /// Değerlendirme yapılamadı: konum kaynağı yok.
    ///
    /// **Bu durum "izin verildi" anlamına gelmez.** Konum bilinmiyorsa
    /// otonom modlara girilmez; failsafe politikası devreye girer.
    #[default]
    Unknown,
    /// İzinli alanın içinde.
    Inside,
    /// Sınıra yaklaşıldı; hız sınırlanır ve sınıra doğru hareket kısıtlanır.
    Approaching {
        /// Sınıra kalan en kısa mesafe, metre.
        margin_m: f32,
        /// Hangi bölgeye yaklaşılıyor.
        zone: u8,
    },
    /// Sınır dışında; sınırdan uzaklaşma dışındaki hareketler engellenir.
    Outside {
        /// Hangi bölge ihlal edildi.
        zone: u8,
    },
}

impl GeofenceVerdict {
    /// Sınıra doğru serbest hareket izinli mi.
    #[must_use]
    pub fn allows_free_motion(self) -> bool {
        matches!(self, Self::Inside)
    }

    /// Otonom moda girmek için yeterli mi.
    ///
    /// `Unknown` yeterli değildir: konum bilinmeden geofence uygulanamaz ve
    /// uygulanamayan bir geofence mevzuat açısından yok sayılır.
    #[must_use]
    pub fn allows_autonomous(self) -> bool {
        matches!(self, Self::Inside | Self::Approaching { .. })
    }
}

/// Uzaktan tanımlama (Remote ID) yayın durumu.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum RemoteIdStatus {
    /// Bu yapılandırmada gerekli değil (örn. kara aracı).
    NotRequired,
    /// Gerekli ama henüz yayın başlamadı.
    #[default]
    Pending,
    /// Yayında.
    Broadcasting,
    /// Gerekli ve başarısız: yayın yapılamıyor.
    ///
    /// Kayıt yükümlülüğüne tabi bir İHA'da bu durum kalkışı engeller.
    Failed,
}

impl RemoteIdStatus {
    /// Kalkışa/arm'a izin veriyor mu.
    #[must_use]
    pub fn allows_arm(self) -> bool {
        matches!(self, Self::NotRequired | Self::Broadcasting)
    }
}

/// Trafik yönetim sistemi (İHATTYS) bağlantı durumu.
///
/// Protokol henüz yayımlanmadığı için burada yalnızca bağlantı durumu
/// modellenir; protokole özel alanlar `core-compliance` içindeki adaptörde
/// yaşar. Protokol yayımlandığında yalnızca o adaptör değişir.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum TrafficServiceStatus {
    /// Bu operasyon için gerekli değil.
    NotRequired,
    /// Bağlantı kurulmadı.
    #[default]
    Disconnected,
    /// Bağlantı kurulu ve bildirim akıyor.
    Connected,
    /// Bağlantı koptu; yerel politika devrede.
    Degraded,
}

/// Uyum modülünün bir `step` için verdiği toplu karar.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ComplianceVerdict {
    /// Kararın üretildiği an.
    pub t: Timestamp,
    /// Geofence değerlendirmesi.
    pub geofence: GeofenceVerdict,
    /// Remote ID durumu.
    pub remote_id: RemoteIdStatus,
    /// Trafik yönetim sistemi durumu.
    pub traffic_service: TrafficServiceStatus,
    /// Uyum modülünün dayattığı azami yatay hız, m/s. `None` ise sınır yok.
    pub max_speed_mps: Option<f32>,
    /// Uyum modülünün dayattığı azami yükseklik (yerden), metre.
    pub max_alt_m: Option<f32>,
}

impl ComplianceVerdict {
    /// Arm/kalkış uyum açısından serbest mi.
    ///
    /// Geofence'in `Unknown` olması arm'ı engellemez: GNSS henüz sabitlenmemiş
    /// bir araç yerde manuel modda arm edilebilir. Engellenen şey `Unknown`
    /// ile **otonom moda girmek**tir (bkz.
    /// [`GeofenceVerdict::allows_autonomous`]). Sınır dışında arm ise her
    /// hâlükârda reddedilir.
    #[must_use]
    pub fn allows_arm(&self) -> bool {
        self.remote_id.allows_arm() && !matches!(self.geofence, GeofenceVerdict::Outside { .. })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bilinmeyen_konum_izin_degildir() {
        let v = GeofenceVerdict::Unknown;
        assert!(!v.allows_free_motion());
        assert!(!v.allows_autonomous());
    }

    #[test]
    fn yaklasma_otonoma_izin_verir_serbest_harekete_vermez() {
        let v = GeofenceVerdict::Approaching {
            margin_m: 12.0,
            zone: 1,
        };
        assert!(v.allows_autonomous());
        assert!(!v.allows_free_motion());
    }

    #[test]
    fn disari_cikma_otonomu_engeller() {
        let v = GeofenceVerdict::Outside { zone: 2 };
        assert!(!v.allows_autonomous());
    }

    #[test]
    fn remote_id_basarisizsa_arm_yok() {
        assert!(!RemoteIdStatus::Failed.allows_arm());
        assert!(!RemoteIdStatus::Pending.allows_arm());
        assert!(RemoteIdStatus::Broadcasting.allows_arm());
        assert!(RemoteIdStatus::NotRequired.allows_arm());
    }

    #[test]
    fn varsayilanlar_guvenli_taraftadir() {
        let v = ComplianceVerdict::default();
        // Varsayılan hâl "bilinmiyor / beklemede" olmalı ki eksik yapılandırma
        // kazara izin vermesin.
        assert_eq!(v.geofence, GeofenceVerdict::Unknown);
        assert_eq!(v.remote_id, RemoteIdStatus::Pending);
        assert!(!v.allows_arm());
    }
}
