// SPDX-License-Identifier: GPL-3.0-or-later
//! Dışarıdan gelen komutlar.
//!
//! Komutlar `Inputs` içinde çekirdeğe girer ve çekirdek bunları kabul veya
//! reddeder. Reddetme sessiz olmaz: her red bir [`crate::event::Event`] üretir.
//! "Neden arm olmadı" sorusunun cevabı loga yazılmalıdır, aksi halde saha
//! desteği tahmin yürütmeye başlar.

use crate::mode::FlightMode;
use crate::time::Timestamp;

/// Komutun kaynağı.
///
/// Uyum modülü ve failsafe için kaynak bilgisi şarttır: bir geofence
/// zorlamasını operatör iptal edemez, ama operatör komutunu failsafe iptal
/// edebilir.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum CommandSource {
    /// RC vericisi (anahtar veya kanal).
    Rc,
    /// Yer istasyonu (MAVLink).
    GroundStation,
    /// Yerleşik bilgisayar (ROS 2 / uXRCE-DDS köprüsü).
    Onboard,
    /// Uyum modülünün kendisi (geofence, İHATTYS talimatı).
    Compliance,
    /// Failsafe durum makinesi.
    Failsafe,
}

/// Çekirdeğe verilebilecek komutlar.
///
/// The list is small on purpose. Mission upload and parameter changes are
/// not commands but channels of their own (`ParamUpdate`, the mission
/// protocol), because one control step cannot finish them. A command may
/// start something the core then carries over many steps (take-off, the
/// gyro calibration) and reports with an event.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Command {
    /// Motorları etkinleştir.
    Arm,
    /// Motorları kilitle.
    Disarm,
    /// Mod değiştir.
    SetMode(FlightMode),
    /// Kalkış (hava) — verilen yükseklik metre cinsinden, yerden itibaren.
    Takeoff {
        /// Hedef yükseklik, yerden itibaren metre.
        alt_m: f32,
    },
    /// İniş / durma.
    Land,
    /// Kalkış noktasına dön.
    ReturnToLaunch,
    /// Görevi belirtilen öğeden itibaren sürdür.
    MissionStart {
        /// Kaçıncı görev öğesinden başlanacak (0 tabanlı).
        from_item: u16,
    },
    /// Görevi duraklat, mevcut konumu tut.
    MissionPause,
    /// Acil durdurma: aktüatörler derhal güvenli duruma gider.
    ///
    /// Havada bu komut aracı düşürür; bu nedenle yalnızca `Rc` ve
    /// `GroundStation` kaynaklarından ve yalnızca açık onay biti ile kabul
    /// edilir. Kabul mantığı `core-failsafe` içindedir.
    EmergencyStop {
        /// Açık onay biti. `false` ise komut reddedilir.
        confirm: bool,
    },
    /// Measure the gyro bias again: the vehicle must be disarmed and
    /// still. The command only starts it; the core averages the gyro over
    /// the next steps and reports with `Event::GyroCalibration`. Nothing
    /// is stored: the estimator measures the bias at every boot and
    /// tracks it in flight, this repeats the boot measurement on request.
    CalibrateGyro,
    /// Start the six-side accelerometer calibration: disarmed, the
    /// vehicle is then held still on each of its six sides in any order.
    /// `Event::AccelCalSide` reports each side, `Event::AccelCalibration`
    /// the end; a good result is written to `ACC_OFF_*` / `ACC_SCALE_*`.
    CalibrateAccel,
}

/// Zaman damgalı ve kaynaklı komut.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StampedCommand {
    /// Komutun çekirdeğe ulaştığı an.
    pub t: Timestamp,
    /// Kim istedi.
    pub source: CommandSource,
    /// Ne istedi.
    pub command: Command,
}

impl CommandSource {
    /// Bu kaynağın komutu operatör tarafından geçersiz kılınabilir mi.
    ///
    /// `Compliance` ve `Failsafe` kaynaklı kararlar operatör tarafından
    /// geçersiz kılınamaz; SHT-İHA'nın geofence'in fiilen engellemesi şartı
    /// budur.
    #[must_use]
    pub fn is_operator_overridable(self) -> bool {
        matches!(self, Self::Rc | Self::GroundStation | Self::Onboard)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uyum_karari_gecersiz_kilinamaz() {
        assert!(!CommandSource::Compliance.is_operator_overridable());
        assert!(!CommandSource::Failsafe.is_operator_overridable());
        assert!(CommandSource::Rc.is_operator_overridable());
    }

    #[test]
    fn acil_durdurma_onay_tasir() {
        // Onay biti tipin içinde: "yanlışlıkla EmergencyStop" mümkün olmasın.
        let c = Command::EmergencyStop { confirm: false };
        assert_eq!(c, Command::EmergencyStop { confirm: false });
        assert_ne!(c, Command::EmergencyStop { confirm: true });
    }
}
