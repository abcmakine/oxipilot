// SPDX-License-Identifier: GPL-3.0-or-later
//! Uçuş/sürüş/seyir modları.
//!
//! Modlar alan-bağımsız adlandırılmıştır: aynı enum hava, kara ve deniz
//! araçları için kullanılır. Bir modun o araç tipinde anlamlı olup olmadığı
//! araç eklentisinin [`crate::vehicle_spec::DofSpec`] tanımından çıkar; örneğin
//! `AltHold` yalnızca dikey serbestliği olan araçlarda kabul edilir.

/// Aracın hangi büyüklüğü kontrol ettiği: mod hiyerarşisinin alt katmanı.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ControlMode {
    /// Aktüatörler doğrudan sürülür; kestirim/kontrol devrede değil.
    /// Yalnızca yerde test ve kalibrasyon için.
    #[default]
    Passthrough,
    /// Açısal hız kontrolü (acro).
    RateControl,
    /// Yönelim kontrolü.
    AttitudeControl,
    /// Hız kontrolü.
    VelocityControl,
    /// Konum kontrolü.
    PositionControl,
}

/// Operatörün gördüğü mod.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum FlightMode {
    /// Motorlar kilitli, aktüatörler güvenli durumda.
    #[default]
    Disarmed,
    /// Manuel: operatör girdisi doğrudan kontrol katmanına gider.
    Manual,
    /// Yönelim stabilizasyonu.
    Stabilize,
    /// Yükseklik (hava) veya derinlik (sualtı) tutma.
    AltHold,
    /// Konum tutma.
    PositionHold,
    /// Otonom görev takibi.
    Mission,
    /// Kalkış noktasına dönüş.
    ReturnToLaunch,
    /// İniş (hava) veya durma (kara/deniz).
    Land,
    /// Uyum modülü veya failsafe tarafından zorlanmış güvenli mod.
    ///
    /// Operatör bu moddan yalnızca tetikleyen koşul ortadan kalktıktan sonra
    /// çıkabilir; bu, geofence'in "yalnızca uyaran" değil "fiilen engelleyen"
    /// olması şartının mod katmanındaki karşılığıdır.
    SafetyOverride,
}

impl FlightMode {
    /// Bu modda motorların dönmesine izin var mı.
    #[must_use]
    pub fn allows_armed(self) -> bool {
        !matches!(self, Self::Disarmed)
    }

    /// Bu mod operatör girdisi olmadan sürdürülebilir mi (otonom mod mu).
    #[must_use]
    pub fn is_autonomous(self) -> bool {
        matches!(
            self,
            Self::Mission | Self::ReturnToLaunch | Self::Land | Self::SafetyOverride
        )
    }

    /// Bu modun gerektirdiği en düşük kontrol katmanı.
    ///
    /// Kestirimci bu bilgiyi hangi ölçüm modellerinin zorunlu olduğuna karar
    /// vermek için kullanır: `PositionHold` GNSS veya eşdeğer bir konum kaynağı
    /// olmadan kabul edilemez.
    #[must_use]
    pub fn required_control(self) -> ControlMode {
        match self {
            Self::Disarmed => ControlMode::Passthrough,
            Self::Manual => ControlMode::RateControl,
            Self::Stabilize => ControlMode::AttitudeControl,
            Self::AltHold => ControlMode::VelocityControl,
            Self::PositionHold
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride => ControlMode::PositionControl,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarmed_varsayilan_ve_kilitli() {
        assert_eq!(FlightMode::default(), FlightMode::Disarmed);
        assert!(!FlightMode::Disarmed.allows_armed());
        assert!(FlightMode::Stabilize.allows_armed());
    }

    #[test]
    fn otonom_modlar() {
        assert!(FlightMode::Mission.is_autonomous());
        assert!(FlightMode::SafetyOverride.is_autonomous());
        assert!(!FlightMode::Stabilize.is_autonomous());
    }

    #[test]
    fn mod_kontrol_gereksinimi() {
        assert_eq!(
            FlightMode::PositionHold.required_control(),
            ControlMode::PositionControl
        );
        assert_eq!(
            FlightMode::Stabilize.required_control(),
            ControlMode::AttitudeControl
        );
    }
}
