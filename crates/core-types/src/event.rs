// SPDX-License-Identifier: GPL-3.0-or-later
//! Olaylar ve sabit kapasiteli olay kuyruğu.
//!
//! Çekirdek I/O yapmadığı için (ADR-0003) "bir şey oldu" bilgisini `Outputs`
//! içinde geri verir. Platform katmanı bunu telemetriye ve loga aktarır.
//!
//! Kapasite aşıldığında **en eski olay düşürülmez ve sayaç sıfırlanmaz**: taşma
//! sayacı raporlanır. Bir olayın sessizce kaybolması kaza analizinde en kötü
//! senaryodur; "log eksik" bilgisinin kendisi de bir veridir.

use crate::limits::MAX_EVENTS_PER_STEP;
use crate::param::ParamId;
use crate::sensor::SensorId;
use crate::time::Timestamp;

/// Olay önem derecesi.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Severity {
    /// Bilgi.
    Info,
    /// Dikkat gerektirir ama uçuş sürebilir.
    Warning,
    /// Uçuş güvenliğini etkiler; failsafe devreye girmiş olabilir.
    Critical,
}

/// Çekirdeğin raporladığı olaylar.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Event {
    /// Mod değişti.
    ModeChanged {
        /// Önceki mod.
        from: crate::mode::FlightMode,
        /// Yeni mod.
        to: crate::mode::FlightMode,
    },
    /// Arm isteği reddedildi.
    ArmRejected {
        /// Makine tarafından okunabilir red nedeni.
        reason: RejectReason,
    },
    /// Komut reddedildi.
    CommandRejected {
        /// Red nedeni.
        reason: RejectReason,
    },
    /// Bir sensör örneği makul aralık dışında olduğu için kestirime alınmadı.
    SensorRejected {
        /// Hangi sensör.
        id: SensorId,
        /// Sensör türü etiketi.
        kind: SensorKind,
    },
    /// Bir sensörden beklenen süre içinde veri gelmedi.
    SensorTimeout {
        /// Hangi sensör.
        id: SensorId,
        /// Sensör türü etiketi.
        kind: SensorKind,
    },
    /// Geofence sınırı ihlal edildi veya ihlal engellendi.
    GeofenceBreach {
        /// İhlal edilen bölge indeksi.
        zone: u8,
    },
    /// Kestirimci yakınsamasını kaybetti (kovaryans veya artık testi).
    EstimatorDiverged,
    /// Aktüatör doyumu sürüyor: istenen kuvvet üretilemiyor.
    ActuatorSaturated,
    /// Kontrol döngüsü periyodunu kaçırdı.
    ///
    /// SIH zamanlama testinin yakaladığı asıl hata budur: "kod doğru ama
    /// döngüye yetişmiyor".
    LoopOverrun {
        /// Ne kadar gecikti, mikrosaniye.
        overrun_us: u32,
    },
    /// Parametre değişikliği reddedildi (tip uyuşmazlığı veya aralık dışı).
    ParamRejected {
        /// Hangi parametre.
        id: ParamId,
    },
    /// `step()` bir öncekinden daha eski bir zaman damgasıyla çağrıldı.
    ///
    /// Monotonik saatin geri gitmesi platform katmanında bir hatadır (taşma,
    /// yanlış saat kaynağı, replay'de bozuk log). Çekirdek bu adımda durumunu
    /// ilerletmez; geri giden bir zamanla entegrasyon yapmak kestirimi bozar.
    TimeRegression {
        /// Ne kadar geri gitti, mikrosaniye (u32 sınırında doyurulur).
        by_us: u32,
    },
    /// The accelerometer calibration measured one side.
    AccelCalSide {
        /// Which: 0 level, 1 upside down, 2 nose up, 3 nose down, 4 left
        /// side down, 5 right side down.
        side: u8,
        /// Bit per side measured so far.
        done: u8,
    },
    /// The accelerometer calibration (`Command::CalibrateAccel`) ended.
    AccelCalibration {
        /// All six sides gave a plausible result and `ACC_OFF_*` /
        /// `ACC_SCALE_*` hold it (not saved yet); `false`: timed out,
        /// armed, or the readings are not a sane accelerometer.
        ok: bool,
    },
    /// A gyro calibration (`Command::CalibrateGyro`) ended.
    GyroCalibration {
        /// The vehicle stayed still and the estimator took the new bias;
        /// `false`: it moved (or armed) and nothing changed.
        ok: bool,
    },
    /// Kestirimci yönü (yaw) manyetometreye sıfırladı: manyetometre uzun
    /// süre kesintisiz reddedildi (yön büyük kaymış veya manyetik bozulma).
    HeadingReset,
    /// The Remote ID transmitter failed or went silent (was broadcasting).
    RemoteIdFailed,
    /// The vehicle is back inside the geofence after a breach.
    GeofenceRestored,
    /// An uploaded mission was stored.
    MissionAccepted {
        /// Number of items.
        count: u16,
    },
    /// An uploaded mission was refused; the stored one is unchanged.
    MissionRejected {
        /// Why.
        reason: crate::mission::MissionError,
    },
    /// The mission advanced to item `index` (MAVLink MISSION_CURRENT).
    MissionItemStarted {
        /// Item index.
        index: u16,
    },
    /// The last mission item was completed; the vehicle holds position.
    MissionFinished,
    /// RC bağlantısı kesildi.
    RcLost,
    /// RC bağlantısı geri geldi.
    RcRestored,
}

impl Event {
    /// Olayın önem derecesi.
    #[must_use]
    pub fn severity(&self) -> Severity {
        match self {
            Self::ModeChanged { .. }
            | Self::RcRestored
            | Self::GeofenceRestored
            | Self::MissionAccepted { .. }
            | Self::MissionItemStarted { .. }
            | Self::MissionFinished
            | Self::AccelCalSide { .. }
            | Self::AccelCalibration { ok: true }
            | Self::GyroCalibration { ok: true } => Severity::Info,
            Self::ArmRejected { .. }
            | Self::CommandRejected { .. }
            | Self::SensorRejected { .. }
            | Self::ParamRejected { .. }
            | Self::ActuatorSaturated
            | Self::HeadingReset
            | Self::GyroCalibration { ok: false }
            | Self::AccelCalibration { ok: false }
            | Self::MissionRejected { .. } => Severity::Warning,
            Self::SensorTimeout { .. }
            | Self::GeofenceBreach { .. }
            | Self::EstimatorDiverged
            | Self::LoopOverrun { .. }
            | Self::TimeRegression { .. }
            | Self::RcLost
            | Self::RemoteIdFailed => Severity::Critical,
        }
    }
}

/// Sensör türü etiketi (olay raporlamada tür ayrımı için).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SensorKind {
    /// Eylemsizlik ölçüm birimi.
    Imu,
    /// Manyetometre.
    Mag,
    /// Barometre.
    Baro,
    /// GNSS alıcısı.
    Gnss,
    /// Hava hızı.
    Airspeed,
    /// Mesafe sensörü.
    Range,
}

/// Bir isteğin neden reddedildiği.
///
/// Serbest metin yerine enum kullanılır: hem `no_std` ortamında tahsis
/// gerektirmez hem de yer istasyonu bunu yerelleştirilmiş bir mesaja
/// çevirebilir.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum RejectReason {
    /// Kestirimci henüz hazır değil.
    EstimatorNotReady,
    /// Mod bu araç tipinde desteklenmiyor.
    ModeUnsupportedForVehicle,
    /// Modun gerektirdiği sensör kaynağı yok (örn. konum tutma için GNSS).
    MissingSensorForMode,
    /// Uyum modülü izin vermiyor (geofence, İHATTYS kısıtı).
    ComplianceDenied,
    /// Failsafe devrede; operatör komutu geçersiz.
    FailsafeActive,
    /// Araç zaten istenen durumda.
    AlreadyInState,
    /// Komut kaynağı bu komut için yetkili değil.
    UnauthorizedSource,
    /// Onay biti gerekliydi ve verilmemişti.
    ConfirmationRequired,
    /// Değer aralık dışı.
    OutOfRange,
    /// Parametre tipi uyuşmuyor.
    TypeMismatch,
    /// Platform saati geri gitti (`TimeRegression`).
    ///
    /// O adımda yalnızca aracı durduran komutlar (disarm, onaylı acil
    /// durdurma) işlenir; geri kalan her şey bu nedenle reddedilir. Bozuk bir
    /// saat aracı durdurmanın önüne geçmemeli, ama başka bir şeyi de
    /// başlatmamalıdır.
    ClockFault,
    /// RC bağlantısı yok veya zaman aşımında; arm ve manuel modlar RC ister.
    RcMissing,
    /// Arm için gaz kolu en altta olmalı.
    ThrottleNotLow,
    /// İstenen mod yalnızca arm iken seçilebilir.
    NotArmed,
    /// The last start was a watchdog or brown-out reset; arming needs a
    /// deliberate restart (power cycle or reboot command).
    UnexpectedReset,
    /// A motor position of the frame has no output, or two (`OUTn_FUNC`).
    MotorOutputs,
    /// Two RC functions share a channel (`RC_MAP_*`, `RC_ARM_CH`,
    /// `RC_MODE_CH`).
    RcChannels,
    /// The kill switch is on.
    KillSwitch,
    /// The vehicle is tilted more than 30 degrees (or upside down).
    NotLevel,
    /// The platform reported a fault at boot (`Config::platform_fault`):
    /// firmware image check failed, board setup incomplete, or the
    /// parameter store did not load what was last saved (defaults or the
    /// old table in effect). Cleared by fixing it and restarting; for the
    /// parameter store a successful Save (which restarts) clears it.
    PlatformFault,
    /// A ground station or onboard disarm while armed and not landed. The
    /// forced disarm (`EmergencyStop` with confirmation; MAVLink param2
    /// 21196) and the RC switches are not refused.
    NotLanded,
    /// The command needs a disarmed vehicle (gyro calibration).
    NotDisarmed,
}

/// Sabit kapasiteli olay kuyruğu.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EventQueue {
    items: [Option<(Timestamp, Event)>; MAX_EVENTS_PER_STEP],
    len: usize,
    dropped: u16,
}

impl Default for EventQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl EventQueue {
    /// Boş kuyruk.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: [None; MAX_EVENTS_PER_STEP],
            len: 0,
            dropped: 0,
        }
    }

    /// Olay ekler. Kapasite dolmuşsa olay düşürülür ve taşma sayacı artar.
    /// Panik etmez; çekirdek kodda panik yoktur.
    pub fn push(&mut self, t: Timestamp, event: Event) {
        if self.len < MAX_EVENTS_PER_STEP {
            self.items[self.len] = Some((t, event));
            self.len += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// Kuyruktaki olay sayısı.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Kuyruk boş mu.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Kapasite aşımı nedeniyle düşürülen olay sayısı.
    ///
    /// Sıfırdan farklıysa bu bilgi telemetriye çıkar: eksik log sessizce
    /// geçilmez.
    #[must_use]
    pub const fn dropped(&self) -> u16 {
        self.dropped
    }

    /// Taşma sayacına `n` ekler.
    ///
    /// Log çözücünün kaydedilmiş bir kuyruğu birebir yeniden kurması içindir;
    /// çekirdek taşmayı yalnızca [`push`](Self::push) üzerinden sayar.
    pub fn add_dropped(&mut self, n: u16) {
        self.dropped = self.dropped.saturating_add(n);
    }

    /// Olaylar üzerinde sırayla yineler.
    pub fn iter(&self) -> impl Iterator<Item = (Timestamp, Event)> + '_ {
        self.items[..self.len].iter().filter_map(|e| *e)
    }

    /// Kuyruğu boşaltır; taşma sayacı da sıfırlanır (bir `step` sınırında).
    pub fn clear(&mut self) {
        self.items = [None; MAX_EVENTS_PER_STEP];
        self.len = 0;
        self.dropped = 0;
    }

    /// Kuyrukta belirtilen önem derecesinde veya üstünde olay var mı.
    #[must_use]
    pub fn has_at_least(&self, s: Severity) -> bool {
        self.iter().any(|(_, e)| e.severity() >= s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ekleme_ve_yineleme() {
        let mut q = EventQueue::new();
        assert!(q.is_empty());
        q.push(Timestamp::from_micros(1), Event::RcLost);
        q.push(Timestamp::from_micros(2), Event::RcRestored);
        assert_eq!(q.len(), 2);
        assert_eq!(q.iter().count(), 2);
        assert_eq!(q.dropped(), 0);
    }

    #[test]
    fn tasma_sayilir_panik_edilmez() {
        let mut q = EventQueue::new();
        for i in 0..(MAX_EVENTS_PER_STEP + 5) {
            q.push(Timestamp::from_micros(i as u64), Event::ActuatorSaturated);
        }
        assert_eq!(q.len(), MAX_EVENTS_PER_STEP);
        assert_eq!(q.dropped(), 5);
    }

    #[test]
    fn onem_derecesi_siralamasi() {
        assert!(Severity::Critical > Severity::Warning);
        assert!(Severity::Warning > Severity::Info);
        assert_eq!(Event::RcLost.severity(), Severity::Critical);
        assert_eq!(
            Event::LoopOverrun { overrun_us: 120 }.severity(),
            Severity::Critical
        );
    }

    #[test]
    fn kritik_olay_sorgusu() {
        let mut q = EventQueue::new();
        q.push(Timestamp::ZERO, Event::ActuatorSaturated);
        assert!(q.has_at_least(Severity::Warning));
        assert!(!q.has_at_least(Severity::Critical));
        q.push(Timestamp::ZERO, Event::EstimatorDiverged);
        assert!(q.has_at_least(Severity::Critical));
    }

    #[test]
    fn temizleme() {
        let mut q = EventQueue::new();
        for _ in 0..(MAX_EVENTS_PER_STEP + 2) {
            q.push(Timestamp::ZERO, Event::RcLost);
        }
        q.clear();
        assert!(q.is_empty());
        assert_eq!(q.dropped(), 0);
    }
}
