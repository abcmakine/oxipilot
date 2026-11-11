// SPDX-License-Identifier: GPL-3.0-or-later
//! Araç tipinin çekirdeğe anlattığı şey: serbestlik dereceleri, alan ve
//! genelleştirilmiş kuvvet.
//!
//! `Vehicle` trait'inin kendisi `core-vehicle` içindedir; burada yalnızca o
//! trait'in döndürdüğü **veri** tipleri durur, çünkü kontrol ve tahsis
//! katmanları bunları `core-vehicle`'a bağımlı olmadan kullanır.

use crate::vec::Vec3;

/// Aracın çalıştığı ortam.
///
/// Kestirim çekirdeği aynı kalır; ortam yalnızca hangi ölçüm modellerinin
/// eklendiğini ve hangi kısıtların geçerli olduğunu belirler. InEKF'in bu
/// projede seçilmesinin nedeni tam olarak budur: araç tipi değişince
/// kestirimci değişmez, ölçüm modelleri değişir.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Domain {
    /// Hava: üç boyutlu hareket, yer çekimi başat kuvvet.
    #[default]
    Air,
    /// Kara: iki boyutlu hareket, zemin teması kısıtı.
    Ground,
    /// Su üstü: iki boyutlu hareket, dalga hareketi nedeniyle yönelim
    /// ölçümü kısmi.
    Surface,
    /// Sualtı: üç boyutlu hareket, derinlik ve DVL ölçümleri.
    Underwater,
}

impl Domain {
    /// Bu ortamda dikey hareket kontrol edilen bir büyüklük mü.
    #[must_use]
    pub fn controls_vertical(self) -> bool {
        matches!(self, Self::Air | Self::Underwater)
    }

    /// Bu ortamda GNSS yükseklik ölçümü anlamlı mı.
    ///
    /// Su üstü araçlarında yükseklik neredeyse sabittir ve GNSS dikey gürültüsü
    /// gereksiz bilgidir; sualtında GNSS hiç yoktur.
    #[must_use]
    pub fn uses_gnss_altitude(self) -> bool {
        matches!(self, Self::Air)
    }
}

/// Serbestlik derecesi tanımı.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DofSpec {
    /// Kontrol edilebilen öteleme serbestliği sayısı (rover: 1, quad: 3).
    pub translational: u8,
    /// Kontrol edilebilen dönme serbestliği sayısı (rover: 1, quad: 3).
    pub rotational: u8,
    /// Araç holonomik mi: her yöne bağımsız hareket edebiliyor mu.
    ///
    /// Ackermann bir rover holonomik değildir (yana gidemez); diferansiyel bir
    /// rover da değildir (anında yana gidemez). Bu bayrak, görev katmanının
    /// üretebileceği yörünge sınıfını belirler.
    pub holonomic: bool,
    /// Ortam.
    pub domain: Domain,
}

impl DofSpec {
    /// Standart bir multikopter.
    #[must_use]
    pub const fn multirotor() -> Self {
        Self {
            translational: 3,
            rotational: 3,
            holonomic: true,
            domain: Domain::Air,
        }
    }

    /// Sabit kanat: itki tek eksende, dönüş koordineli manevra gerektirir.
    #[must_use]
    pub const fn fixed_wing() -> Self {
        Self {
            translational: 1,
            rotational: 3,
            holonomic: false,
            domain: Domain::Air,
        }
    }

    /// Diferansiyel veya Ackermann kara aracı.
    #[must_use]
    pub const fn ground_rover() -> Self {
        Self {
            translational: 1,
            rotational: 1,
            holonomic: false,
            domain: Domain::Ground,
        }
    }

    /// Tek pervaneli/dümenli su üstü aracı.
    #[must_use]
    pub const fn surface_vessel() -> Self {
        Self {
            translational: 1,
            rotational: 1,
            holonomic: false,
            domain: Domain::Surface,
        }
    }

    /// Bu araç dikey hareketi kontrol ediyor mu.
    #[must_use]
    pub fn has_vertical_control(&self) -> bool {
        self.domain.controls_vertical() && self.translational >= 3
    }
}

impl Default for DofSpec {
    fn default() -> Self {
        Self::multirotor()
    }
}

/// Genelleştirilmiş kuvvet: kontrol katmanının istediği, tahsis katmanının
/// aktüatörlere dağıttığı büyüklük.
///
/// Gövde çerçevesindedir. Kontrol katmanı bunu üretir ve **aktüatörleri
/// bilmez**; hangi motorun ne kadar döneceğini yalnızca araç eklentisinin
/// `allocate()` fonksiyonu bilir. Bu ayrım, aynı kontrolcünün quadrotor,
/// hexarotor ve rover için değişmeden çalışmasını sağlar.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Wrench {
    /// İstenen kuvvet, gövde çerçevesi, Newton.
    pub force_n: Vec3,
    /// İstenen moment, gövde çerçevesi, Newton-metre.
    pub torque_nm: Vec3,
}

impl Wrench {
    /// Sıfır kuvvet ve moment.
    pub const ZERO: Self = Self {
        force_n: Vec3::ZERO,
        torque_nm: Vec3::ZERO,
    };

    /// Tüm bileşenler sonlu mu.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.force_n.is_finite() && self.torque_nm.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quad_dikey_kontrol_eder_rover_etmez() {
        assert!(DofSpec::multirotor().has_vertical_control());
        assert!(!DofSpec::ground_rover().has_vertical_control());
        assert!(!DofSpec::surface_vessel().has_vertical_control());
    }

    #[test]
    fn sabit_kanat_dikey_kontrolu_uc_eksenli_degil() {
        // Sabit kanat yükseklik değiştirir ama bunu bağımsız bir öteleme
        // serbestliğiyle değil hız ve yönelim üzerinden yapar.
        let fw = DofSpec::fixed_wing();
        assert!(fw.domain.controls_vertical());
        assert!(!fw.has_vertical_control());
        assert!(!fw.holonomic);
    }

    #[test]
    fn deniz_araci_gnss_yuksekligi_kullanmaz() {
        assert!(!Domain::Surface.uses_gnss_altitude());
        assert!(!Domain::Underwater.uses_gnss_altitude());
        assert!(Domain::Air.uses_gnss_altitude());
    }

    #[test]
    fn wrench_sagligi() {
        assert!(Wrench::ZERO.is_finite());
        let bad = Wrench {
            force_n: Vec3::new(f32::NAN, 0.0, 0.0),
            torque_nm: Vec3::ZERO,
        };
        assert!(!bad.is_finite());
    }
}
