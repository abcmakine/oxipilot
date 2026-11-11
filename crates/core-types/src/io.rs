// SPDX-License-Identifier: GPL-3.0-or-later
//! Çekirdeğin merkezi sözleşmesi: `Inputs` girer, `Outputs` çıkar.
//!
//! ```text
//! impl Autopilot {
//!     pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs;
//! }
//! ```
//!
//! Yan etki yok, I/O yok, uyku yok, tahsis yok (ADR-0003). Bu sözleşme
//! tutulduğu sürece SITL, SIH, HIL ve gerçek uçuş **aynı kodu** çalıştırır;
//! yalnızca `step`'i kimin çağırdığı ve `Inputs`'u kimin doldurduğu değişir.
//!
//! # Neden dilim (slice), sabit dizi değil
//!
//! Sensör örnekleri `&[T]` olarak geçer. Çağıran taraf bunları kendi
//! yığınında (stack) veya statik arabelleğinde tutar; çekirdek hiçbir şey
//! tahsis etmez ve kopyalamaz. Bir `step` çağrısında bir sensörden birden fazla
//! örnek gelebilir (IMU 8 kHz örneklerken kontrol 1 kHz koşuyorsa) ve bu
//! yapının doğal karşılığı dilimdir.
//!
//! # Girdi-tam log
//!
//! ADR-0006 gereği bu yapının **tamamı** loglanır. Çoğu otopilot yalnızca
//! çıktıyı loglar ve bu yüzden replay yapamaz. Buradaki her alan log şemasında
//! bir karşılığı olacak şekilde tasarlanmıştır: `Inputs` yeniden kurulabiliyorsa
//! uçuş yeniden koşturulabilir.

use crate::actuator::ActuatorSet;
use crate::command::StampedCommand;
use crate::compliance::{ComplianceVerdict, RemoteIdReport};
use crate::event::EventQueue;
use crate::mission::MissionItem;
use crate::mode::{ControlMode, FlightMode};
use crate::param::ParamUpdate;
use crate::rc::RcInput;
use crate::sensor::{AirspeedSample, BaroSample, GnssFix, ImuSample, MagSample, RangeSample};
use crate::state::State;
use crate::time::{Duration, Timestamp};
use crate::vehicle_spec::Wrench;

/// Bir kontrol adımının tüm girdileri.
///
/// Boş bir `Inputs` geçerli bir girdidir: hiçbir sensör örneği gelmemiş bir
/// adım normaldir (kontrol döngüsü sensörlerden hızlı koşabilir) ve çekirdek bu
/// durumda yalnızca öngörü (prediction) adımı atar.
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs<'a> {
    /// Bu adımda gelen IMU örnekleri, zaman sırasına göre.
    pub imu: &'a [ImuSample],
    /// Manyetometre örnekleri.
    pub mag: &'a [MagSample],
    /// Barometre örnekleri.
    pub baro: &'a [BaroSample],
    /// GNSS çözümleri.
    pub gnss: &'a [GnssFix],
    /// Hava hızı örnekleri.
    pub airspeed: &'a [AirspeedSample],
    /// Mesafe sensörü örnekleri.
    pub range: &'a [RangeSample],
    /// En son RC çerçevesi. `None`, "bu adımda yeni çerçeve gelmedi"
    /// demektir — RC kaybı **değildir**. Kayıp kararını zaman aşımına bakarak
    /// `core-failsafe` verir.
    pub rc: Option<RcInput>,
    /// Bu adımda işlenecek komutlar.
    pub commands: &'a [StampedCommand],
    /// Bu adımda uygulanacak parametre değişiklikleri.
    pub params: &'a [ParamUpdate],
    /// Latest Remote ID transmitter report. `None` means "no new report
    /// this step", not a failure; the compliance module decides on a
    /// timeout.
    pub remote_id: Option<RemoteIdReport>,
    /// A new mission replacing the stored one (`Some(&[])` clears it);
    /// `None` = no upload this step.
    pub mission: Option<&'a [MissionItem]>,
}

impl<'a> Inputs<'a> {
    /// Hiç veri içermeyen girdi (yalnızca öngörü adımı).
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            imu: &[],
            mag: &[],
            baro: &[],
            gnss: &[],
            airspeed: &[],
            range: &[],
            rc: None,
            commands: &[],
            params: &[],
            remote_id: None,
            mission: None,
        }
    }

    /// Yalnızca IMU örnekleri içeren girdi (en sık kullanılan test kurulumu).
    #[must_use]
    pub const fn with_imu(imu: &'a [ImuSample]) -> Self {
        Self {
            imu,
            ..Self::empty()
        }
    }

    /// Herhangi bir sensör örneği var mı.
    #[must_use]
    pub fn has_sensor_data(&self) -> bool {
        !self.imu.is_empty()
            || !self.mag.is_empty()
            || !self.baro.is_empty()
            || !self.gnss.is_empty()
            || !self.airspeed.is_empty()
            || !self.range.is_empty()
    }

    /// Bu adımdaki en yeni IMU örneği.
    ///
    /// Örnekler zaman sırasında varsayılmaz; en büyük zaman damgası aranır.
    /// Sürücü katmanının sıralamayı garanti ettiğine güvenmek, çoklu IMU'da
    /// sessiz hatalara yol açar.
    #[must_use]
    pub fn newest_imu(&self) -> Option<&ImuSample> {
        self.imu.iter().max_by_key(|s| s.t)
    }
}

/// Bir kontrol adımının tüm çıktıları.
///
/// Çekirdek hiçbir şey yazmaz, göndermez, kaydetmez: ne yapılması gerektiğini
/// buraya koyar. Aktüatörlere yazmak, telemetri göndermek ve loga yazmak
/// platform katmanının işidir.
///
/// `PartialEq` determinizm testleri içindir: aynı girdi dizisi iki ayrı
/// `Autopilot` örneğinde birebir aynı çıktıyı üretmelidir (ADR-0006).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Outputs {
    /// Aktüatörlere yazılacak komutlar.
    pub actuators: ActuatorSet,
    /// Kestirilen durum (telemetri ve log için).
    pub state: State,
    /// Operatörün göreceği mod.
    pub mode: FlightMode,
    /// Fiilen etkin kontrol katmanı.
    ///
    /// İstenen moddan farklı olabilir: konum tutma istenmiş ama kestirimci
    /// konum vermiyorsa kontrol katmanı yönelime düşer. Bu farkın loga
    /// yazılması, "neden konumu tutmadı" sorusunun cevabıdır.
    pub control_mode: ControlMode,
    /// Kontrol katmanının istediği genelleştirilmiş kuvvet.
    ///
    /// Tahsis sonrası doyum bilgisiyle birlikte loglanır: istenen ile üretilen
    /// arasındaki fark, tuning ve arıza analizinin ana girdisidir.
    pub demanded_wrench: Wrench,
    /// Uyum modülünün bu adımdaki kararı.
    pub compliance: ComplianceVerdict,
    /// Bu adımda üretilen olaylar.
    pub events: EventQueue,
    /// Çekirdeğin kendi ölçtüğü adım süresi.
    ///
    /// `None` ise ölçüm yapılmamıştır. Ölçümü platform katmanı doldurur; burada
    /// durmasının nedeni logun tek bir yapıdan üretilebilmesidir. Çekirdek bunu
    /// kendisi ölçmez, çünkü ölçmek için saat okuması gerekirdi ve bu ADR-0003
    /// ile yasaktır.
    pub step_duration: Option<Duration>,
}

impl Default for Outputs {
    fn default() -> Self {
        Self::safe(Timestamp::ZERO)
    }
}

impl Outputs {
    /// Güvenli çıkış: motorlar durur, mod `Disarmed`, olay kuyruğu boş.
    ///
    /// Bir hata yolunda ne döndürüleceği sorusunun tek cevabı budur; çekirdekte
    /// panik yoktur, bu nedenle "cevaplanamayan" bir adım güvenli çıktı üretir.
    #[must_use]
    pub fn safe(t: Timestamp) -> Self {
        let state = State {
            t,
            ..State::default()
        };
        Self {
            actuators: ActuatorSet::disarmed(),
            state,
            mode: FlightMode::Disarmed,
            control_mode: ControlMode::Passthrough,
            demanded_wrench: Wrench::ZERO,
            compliance: ComplianceVerdict::default(),
            events: EventQueue::new(),
            step_duration: None,
        }
    }

    /// Araç arm durumunda mı.
    #[must_use]
    pub fn is_armed(&self) -> bool {
        self.mode.allows_armed()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensor::SensorId;
    use crate::vec::Vec3;

    fn imu(t_us: u64, id: u8) -> ImuSample {
        ImuSample {
            t: Timestamp::from_micros(t_us),
            id: SensorId(id),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 25.0,
        }
    }

    #[test]
    fn bos_girdi_gecerlidir() {
        let i = Inputs::empty();
        assert!(!i.has_sensor_data());
        assert!(i.newest_imu().is_none());
        assert!(i.rc.is_none());
    }

    #[test]
    fn en_yeni_imu_siralamaya_guvenmez() {
        // Sürücü sırasız verdi: en yeni örnek yine bulunmalı.
        let ornekler = [imu(300, 0), imu(900, 1), imu(500, 0)];
        let i = Inputs::with_imu(&ornekler);
        assert!(i.has_sensor_data());
        assert_eq!(i.newest_imu().map(|s| s.t.as_micros()), Some(900));
        assert_eq!(i.newest_imu().map(|s| s.id), Some(SensorId(1)));
    }

    #[test]
    fn guvenli_cikti_disarm_ve_sifir_itki() {
        let o = Outputs::safe(Timestamp::from_micros(42));
        assert!(!o.is_armed());
        assert_eq!(o.mode, FlightMode::Disarmed);
        assert_eq!(o.control_mode, ControlMode::Passthrough);
        assert!(o.actuators.motors.iter().all(|m| *m == 0.0));
        assert_eq!(o.demanded_wrench, Wrench::ZERO);
        assert!(o.events.is_empty());
        assert_eq!(o.state.t.as_micros(), 42);
        // Uyum varsayılanı da güvenli tarafta olmalı.
        assert!(!o.compliance.allows_arm());
    }

    #[test]
    fn varsayilan_cikti_guvenlidir() {
        assert!(!Outputs::default().is_armed());
    }
}
