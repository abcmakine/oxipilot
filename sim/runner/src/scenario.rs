// SPDX-License-Identifier: GPL-3.0-or-later
//! TOML senaryoları: zamanlı arıza enjeksiyonu ve yapılandırılmış doğrulama.
//!
//! Senaryolar kod değil, veridir (plan §6.5). Bir dosya üç bölümden oluşur:
//!
//! ```toml
//! [scenario]
//! name = "imu_bozulmasi"
//! vehicle = "quad_x_2kg"
//! duration_s = 3.0
//! seed = 7                      # isteğe bağlı, varsayılan 1
//! initial_alt_m = 10.0          # isteğe bağlı, varsayılan 0
//! wind_ned_mps = [3.0, 0.0, 0.0] # isteğe bağlı, sabit rüzgâr
//!
//! [[events]]
//! t_s = 1.0
//! kind = "sensor_fault"         # veya "sensor_restore"
//! target = "imu0"               # imu0 | baro0 | gnss0 | mag0
//! mode = "dropout"              # off | dropout | corrupt (yalnızca imu0)
//! prob = 0.5                    # yalnızca dropout
//!
//! [[assert]]
//! check = "events"
//! event = "SensorRejected"
//! from_s = 1.0
//! to_s = 2.0
//! min = 1
//! ```
//!
//! Doğrulamalar serbest metin ifade değil, yapılandırılmış alanlardır: ifade
//! ayrıştırıcı yazmak ve onu belgelemek, onun yerine geçen birkaç alandan
//! pahalıdır. Her `check`'in kabul ettiği alanlar [`Check`]'te yazılıdır;
//! ilgisiz bir alan veya bilinmeyen bir anahtar hatadır (yazım hatası sessizce
//! "her zaman geçen" bir doğrulamaya dönüşmesin).
//!
//! `from_s`/`to_s` penceresi verilmezse doğrulama tüm koşuyu kapsar. Adım
//! zamanı, adımın başlangıç zamanıdır.

use std::fmt;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use core_types::{Event, FlightMode, Severity};
use serde::Deserialize;
use sim_physics::V3;

use crate::{Sim, SimConfig, StepRecord, Summary};

/// Senaryo süresinin üst sınırı, s. Yanlışlıkla saatlerce koşan bir CI kapısı
/// olmasın.
pub const MAX_DURATION_S: f32 = 3600.0;

// ------------------------------------------------------------------ şema

/// Bir senaryo dosyası.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// Koşu tanımı.
    pub scenario: Header,
    /// Zamanlı olaylar (arıza enjeksiyonu).
    #[serde(default)]
    pub events: Vec<FaultEvent>,
    /// Koşu sonunda değerlendirilen doğrulamalar.
    #[serde(default, rename = "assert")]
    pub asserts: Vec<Assert>,
}

/// `[scenario]` bölümü.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Header {
    /// Senaryo adı (raporda görünür).
    pub name: String,
    /// Serbest açıklama.
    #[serde(default)]
    pub description: String,
    /// Araç modeli.
    pub vehicle: Vehicle,
    /// Simüle edilecek süre, s.
    pub duration_s: f32,
    /// Ana tohum.
    #[serde(default = "default_seed")]
    pub seed: u64,
    /// Başlangıç yüksekliği, m.
    #[serde(default)]
    pub initial_alt_m: f32,
    /// Sabit rüzgâr, NED, m/s. Esinti henüz modellenmiyor.
    #[serde(default)]
    pub wind_ned_mps: [f32; 3],
    /// Kontrol ve fizik frekansı, Hz; verilmezse koşucu varsayılanı.
    #[serde(default)]
    pub rate_hz: Option<f32>,
}

const fn default_seed() -> u64 {
    1
}

/// Araç modeli.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum Vehicle {
    /// 2 kg X-quad (`QuadParams::quad_x_2kg`).
    #[serde(rename = "quad_x_2kg")]
    QuadX2kg,
}

/// `[[events]]` girdisi.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultEvent {
    /// Uygulanma zamanı, s. Bu zamana eşit veya sonraki ilk adımdan önce
    /// uygulanır.
    pub t_s: f32,
    /// Olay türü.
    pub kind: EventKind,
    /// Hedef sensör.
    pub target: Target,
    /// Arıza biçimi (`sensor_fault` için zorunlu).
    #[serde(default)]
    pub mode: Option<FaultMode>,
    /// Örnek kaybolma olasılığı, `[0, 1]` (yalnızca `dropout`).
    #[serde(default)]
    pub prob: Option<f32>,
}

/// Olay türü.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    /// Sensöre arıza uygula.
    SensorFault,
    /// Sensörü sağlam hâline döndür (açık, kayıpsız, bozulmasız).
    SensorRestore,
}

/// Hedef sensör. Şimdilik her türden tek örnek var.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Target {
    /// IMU.
    Imu0,
    /// Barometre.
    Baro0,
    /// GNSS.
    Gnss0,
    /// Manyetometre.
    Mag0,
}

impl Target {
    const fn index(self) -> usize {
        match self {
            Self::Imu0 => 0,
            Self::Baro0 => 1,
            Self::Gnss0 => 2,
            Self::Mag0 => 3,
        }
    }

    const fn name(self) -> &'static str {
        match self {
            Self::Imu0 => "imu0",
            Self::Baro0 => "baro0",
            Self::Gnss0 => "gnss0",
            Self::Mag0 => "mag0",
        }
    }
}

/// Arıza biçimi.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultMode {
    /// Sensör hiç ölçüm üretmez.
    Off,
    /// Her örnek `prob` olasılıkla kaybolur.
    Dropout,
    /// Örnekler çekirdeğe NaN olarak gider (yalnızca `imu0`).
    Corrupt,
}

/// `[[assert]]` girdisi.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assert {
    /// Ne ölçülüyor.
    pub check: Check,
    /// Pencere başı, s (dahil).
    #[serde(default)]
    pub from_s: Option<f32>,
    /// Pencere sonu, s (dahil).
    #[serde(default)]
    pub to_s: Option<f32>,
    /// Alt sınır (dahil).
    #[serde(default)]
    pub min: Option<f32>,
    /// Üst sınır (dahil).
    #[serde(default)]
    pub max: Option<f32>,
    /// `mode` için beklenen mod.
    #[serde(default)]
    pub equals: Option<ModeName>,
    /// `samples` için sensör.
    #[serde(default)]
    pub sensor: Option<Target>,
    /// `events` için önem süzgeci.
    #[serde(default)]
    pub severity: Option<SeverityName>,
    /// `events` için olay türü süzgeci.
    #[serde(default)]
    pub event: Option<EventName>,
}

/// Doğrulama türü ve kabul ettiği alanlar.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Check {
    /// Mod pencere boyunca `equals`; pencere yoksa son adımda. Alanlar:
    /// `equals`, pencere.
    Mode,
    /// Penceredeki olay sayısı; `severity` ve/veya `event` ile süzülür.
    /// Alanlar: `min`/`max`, `severity`, `event`, pencere.
    Events,
    /// Kapasite aşımıyla düşen olay sayısı. Alanlar: `min`/`max`, pencere.
    DroppedEvents,
    /// Çekirdeğe verilen örnek sayısı. Alanlar: `sensor`, `min`/`max`,
    /// pencere.
    Samples,
    /// Penceredeki en yüksek irtifa, m. Alanlar: `min`/`max`, pencere.
    MaxAltM,
    /// Penceredeki en düşük irtifa, m. Alanlar: `min`/`max`, pencere.
    MinAltM,
    /// Penceredeki ilk yere değme zamanı, s; yere değmezse başarısız.
    /// Alanlar: `min`/`max`, pencere.
    TouchdownTimeS,
    /// Penceredeki ilk yere değmenin çarpma hızı, m/s; yere değmezse
    /// başarısız. Alanlar: `min`/`max`, pencere.
    TouchdownSpeedMps,
    /// Pencerede yere değme olmamalı. Alanlar: pencere.
    NoTouchdown,
    /// Penceredeki en büyük motor komutu. Alanlar: `min`/`max`, pencere.
    MaxMotorCmd,
}

impl Check {
    const fn name(self) -> &'static str {
        match self {
            Self::Mode => "mode",
            Self::Events => "events",
            Self::DroppedEvents => "dropped_events",
            Self::Samples => "samples",
            Self::MaxAltM => "max_alt_m",
            Self::MinAltM => "min_alt_m",
            Self::TouchdownTimeS => "touchdown_time_s",
            Self::TouchdownSpeedMps => "touchdown_speed_mps",
            Self::NoTouchdown => "no_touchdown",
            Self::MaxMotorCmd => "max_motor_cmd",
        }
    }

    const fn takes_range(self) -> bool {
        !matches!(self, Self::Mode | Self::NoTouchdown)
    }
}

/// Uçuş modu adı (çekirdekteki varyant adıyla aynı).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "varyantlar FlightMode'un birebir aynısı")]
pub enum ModeName {
    Disarmed,
    Manual,
    Stabilize,
    AltHold,
    PositionHold,
    Mission,
    ReturnToLaunch,
    Land,
    SafetyOverride,
}

impl ModeName {
    /// Joker kolsuz: çekirdeğe eklenen her mod burada da adlandırılmadan
    /// derlenmez.
    const fn of(m: FlightMode) -> Self {
        match m {
            FlightMode::Disarmed => Self::Disarmed,
            FlightMode::Manual => Self::Manual,
            FlightMode::Stabilize => Self::Stabilize,
            FlightMode::AltHold => Self::AltHold,
            FlightMode::PositionHold => Self::PositionHold,
            FlightMode::Mission => Self::Mission,
            FlightMode::ReturnToLaunch => Self::ReturnToLaunch,
            FlightMode::Land => Self::Land,
            FlightMode::SafetyOverride => Self::SafetyOverride,
        }
    }
}

/// Olay önemi.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
#[allow(missing_docs, reason = "varyantlar Severity'nin birebir aynısı")]
pub enum SeverityName {
    Info,
    Warning,
    Critical,
}

impl SeverityName {
    const fn of(s: Severity) -> Self {
        match s {
            Severity::Info => Self::Info,
            Severity::Warning => Self::Warning,
            Severity::Critical => Self::Critical,
        }
    }
}

/// Olay türü adı (çekirdekteki `Event` varyant adıyla aynı).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "varyantlar Event'in birebir aynısı")]
pub enum EventName {
    ModeChanged,
    ArmRejected,
    CommandRejected,
    SensorRejected,
    SensorTimeout,
    GeofenceBreach,
    EstimatorDiverged,
    ActuatorSaturated,
    LoopOverrun,
    ParamRejected,
    TimeRegression,
    HeadingReset,
    RcLost,
    RcRestored,
    RemoteIdFailed,
    GeofenceRestored,
    MissionAccepted,
    MissionRejected,
    MissionItemStarted,
    MissionFinished,
    GyroCalibration,
    AccelCalSide,
    AccelCalibration,
}

impl EventName {
    /// Joker kolsuz: bkz. [`ModeName::of`].
    const fn of(e: &Event) -> Self {
        match e {
            Event::ModeChanged { .. } => Self::ModeChanged,
            Event::ArmRejected { .. } => Self::ArmRejected,
            Event::CommandRejected { .. } => Self::CommandRejected,
            Event::SensorRejected { .. } => Self::SensorRejected,
            Event::SensorTimeout { .. } => Self::SensorTimeout,
            Event::GeofenceBreach { .. } => Self::GeofenceBreach,
            Event::EstimatorDiverged => Self::EstimatorDiverged,
            Event::ActuatorSaturated => Self::ActuatorSaturated,
            Event::LoopOverrun { .. } => Self::LoopOverrun,
            Event::ParamRejected { .. } => Self::ParamRejected,
            Event::TimeRegression { .. } => Self::TimeRegression,
            Event::HeadingReset => Self::HeadingReset,
            Event::RcLost => Self::RcLost,
            Event::RcRestored => Self::RcRestored,
            Event::RemoteIdFailed => Self::RemoteIdFailed,
            Event::GeofenceRestored => Self::GeofenceRestored,
            Event::MissionAccepted { .. } => Self::MissionAccepted,
            Event::MissionRejected { .. } => Self::MissionRejected,
            Event::MissionItemStarted { .. } => Self::MissionItemStarted,
            Event::MissionFinished => Self::MissionFinished,
            Event::GyroCalibration { .. } => Self::GyroCalibration,
            Event::AccelCalSide { .. } => Self::AccelCalSide,
            Event::AccelCalibration { .. } => Self::AccelCalibration,
        }
    }
}

// --------------------------------------------------------- okuma, denetim

/// Senaryo metnini ayrıştırır ve denetler.
///
/// # Errors
///
/// TOML hatası, bilinmeyen alan veya tutarsız değer.
pub fn parse(text: &str) -> Result<Scenario, String> {
    let mut sc: Scenario = toml::from_str(text).map_err(|e| e.to_string())?;
    sc.validate()?;
    // Aynı zamanlı olaylar dosyadaki sırayla uygulanır (kararlı sıralama).
    sc.events.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    Ok(sc)
}

/// Dosyadan okur.
///
/// # Errors
///
/// Okuma veya [`parse`] hatası.
pub fn load(path: &Path) -> Result<Scenario, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    parse(&text)
}

/// `path` bir dosyaysa onu, dizinse altındaki tüm `.toml` dosyalarını
/// (özyinelemeli, sıralı) döner.
///
/// # Errors
///
/// Dizin okunamazsa.
pub fn collect(path: &Path) -> io::Result<Vec<PathBuf>> {
    if !path.is_dir() {
        return Ok(vec![path.to_path_buf()]);
    }
    let mut out = Vec::new();
    let mut stack = vec![path.to_path_buf()];
    while let Some(d) = stack.pop() {
        for e in std::fs::read_dir(&d)? {
            let p = e?.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().is_some_and(|x| x == "toml") {
                out.push(p);
            }
        }
    }
    out.sort();
    Ok(out)
}

fn finite_in(v: f32, lo: f32, hi: f32) -> bool {
    v.is_finite() && (lo..=hi).contains(&v)
}

impl Scenario {
    fn validate(&self) -> Result<(), String> {
        let h = &self.scenario;
        if h.name.trim().is_empty() {
            return Err("scenario.name boş".into());
        }
        if !(h.duration_s.is_finite() && h.duration_s > 0.0 && h.duration_s <= MAX_DURATION_S) {
            return Err(format!(
                "scenario.duration_s (0, {MAX_DURATION_S}] aralığında olmalı: {}",
                h.duration_s
            ));
        }
        if !finite_in(h.initial_alt_m, 0.0, 10_000.0) {
            return Err(format!(
                "scenario.initial_alt_m [0, 10000] aralığında olmalı: {}",
                h.initial_alt_m
            ));
        }
        if h.wind_ned_mps.iter().any(|w| !finite_in(*w, -100.0, 100.0)) {
            return Err("scenario.wind_ned_mps bileşenleri [-100, 100] m/s olmalı".into());
        }
        if let Some(r) = h.rate_hz
            && !finite_in(r, 10.0, 10_000.0)
        {
            return Err(format!(
                "scenario.rate_hz [10, 10000] aralığında olmalı: {r}"
            ));
        }
        for (i, e) in self.events.iter().enumerate() {
            e.validate(h.duration_s)
                .map_err(|m| format!("events[{i}]: {m}"))?;
        }
        for (i, a) in self.asserts.iter().enumerate() {
            a.validate().map_err(|m| format!("assert[{i}]: {m}"))?;
        }
        Ok(())
    }
}

impl FaultEvent {
    fn validate(&self, duration_s: f32) -> Result<(), String> {
        if !finite_in(self.t_s, 0.0, duration_s) {
            return Err(format!(
                "t_s [0, {duration_s}] aralığında olmalı: {}",
                self.t_s
            ));
        }
        match (self.kind, self.mode, self.prob) {
            (EventKind::SensorRestore, None, None) => Ok(()),
            (EventKind::SensorRestore, ..) => Err("sensor_restore mode/prob almaz".into()),
            (EventKind::SensorFault, None, _) => Err("sensor_fault için mode zorunlu".into()),
            (EventKind::SensorFault, Some(FaultMode::Dropout), Some(p)) => {
                if finite_in(p, 0.0, 1.0) {
                    Ok(())
                } else {
                    Err(format!("prob [0, 1] aralığında olmalı: {p}"))
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Dropout), None) => {
                Err("dropout için prob zorunlu".into())
            }
            (EventKind::SensorFault, Some(_), Some(_)) => {
                Err("prob yalnızca dropout ile kullanılır".into())
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt), None)
                if self.target != Target::Imu0 =>
            {
                Err("corrupt şimdilik yalnızca imu0 için modelleniyor".into())
            }
            (EventKind::SensorFault, Some(_), None) => Ok(()),
        }
    }

    fn apply(&self, sim: &mut Sim) {
        let s = sim.sensors_mut();
        let c = match self.target {
            Target::Imu0 => &mut s.imu.cfg.common,
            Target::Baro0 => &mut s.baro.cfg.common,
            Target::Gnss0 => &mut s.gnss.cfg.common,
            Target::Mag0 => &mut s.mag.cfg.common,
        };
        match (self.kind, self.mode) {
            (EventKind::SensorRestore, _) => {
                c.enabled = true;
                c.dropout_prob = 0.0;
                if self.target == Target::Imu0 {
                    sim.set_imu_corrupt(false);
                }
            }
            (EventKind::SensorFault, Some(FaultMode::Off)) => c.enabled = false,
            (EventKind::SensorFault, Some(FaultMode::Dropout)) => {
                c.dropout_prob = self.prob.unwrap_or(0.0);
            }
            (EventKind::SensorFault, Some(FaultMode::Corrupt)) => sim.set_imu_corrupt(true),
            // Denetim bunu reddeder.
            (EventKind::SensorFault, None) => {}
        }
    }
}

impl Assert {
    fn validate(&self) -> Result<(), String> {
        let c = self.check;
        let reject = |field: &str, present: bool| {
            if present {
                Err(format!("{} için {field} kullanılmaz", c.name()))
            } else {
                Ok(())
            }
        };
        reject("equals", self.equals.is_some() && c != Check::Mode)?;
        reject("sensor", self.sensor.is_some() && c != Check::Samples)?;
        reject("severity", self.severity.is_some() && c != Check::Events)?;
        reject("event", self.event.is_some() && c != Check::Events)?;
        reject(
            "min/max",
            !c.takes_range() && (self.min.is_some() || self.max.is_some()),
        )?;
        if c == Check::Mode && self.equals.is_none() {
            return Err("mode için equals zorunlu".into());
        }
        if c == Check::Samples && self.sensor.is_none() {
            return Err("samples için sensor zorunlu".into());
        }
        if c.takes_range() && self.min.is_none() && self.max.is_none() {
            return Err(format!("{} için min veya max zorunlu", c.name()));
        }
        if [self.min, self.max, self.from_s, self.to_s]
            .into_iter()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return Err("sayısal alanlar sonlu olmalı".into());
        }
        if let (Some(a), Some(b)) = (self.min, self.max)
            && a > b
        {
            return Err(format!("min > max: {a} > {b}"));
        }
        if let (Some(a), Some(b)) = (self.from_s, self.to_s)
            && a > b
        {
            return Err(format!("from_s > to_s: {a} > {b}"));
        }
        Ok(())
    }

    fn in_window(&self, t_s: f32) -> bool {
        self.from_s.is_none_or(|a| t_s >= a) && self.to_s.is_none_or(|b| t_s <= b)
    }

    fn describe(&self) -> String {
        let mut s = String::from(self.check.name());
        if let Some(m) = self.equals {
            s += &format!(" == {m:?}");
        }
        if let Some(x) = self.sensor {
            s += &format!(" [{}]", x.name());
        }
        if let Some(x) = self.event {
            s += &format!(" [{x:?}]");
        }
        if let Some(x) = self.severity {
            s += &format!(" [{x:?}]");
        }
        match (self.min, self.max) {
            (Some(a), Some(b)) => s += &format!(" ∈ [{a}, {b}]"),
            (Some(a), None) => s += &format!(" ≥ {a}"),
            (None, Some(b)) => s += &format!(" ≤ {b}"),
            (None, None) => {}
        }
        if self.from_s.is_some() || self.to_s.is_some() {
            let f = |v: Option<f32>, d: &str| v.map_or_else(|| d.to_string(), |x| format!("{x}"));
            s += &format!(
                " @ {}..{} s",
                f(self.from_s, "başlangıç"),
                f(self.to_s, "son")
            );
        }
        s
    }
}

// ------------------------------------------------------------- koşu

/// Bir doğrulamanın penceresinde biriken ölçümler.
#[derive(Clone, Copy, Debug, Default)]
struct Acc {
    steps: u64,
    count: u64,
    max: Option<f32>,
    min: Option<f32>,
    touchdown: Option<(f32, f32)>,
    mode_violation: Option<(f32, FlightMode)>,
    last_mode: Option<FlightMode>,
}

fn fmax(a: Option<f32>, b: f32) -> Option<f32> {
    Some(a.map_or(b, |a| a.max(b)))
}

fn fmin(a: Option<f32>, b: f32) -> Option<f32> {
    Some(a.map_or(b, |a| a.min(b)))
}

impl Acc {
    #[allow(clippy::cast_precision_loss, reason = "zaman küçük")]
    fn update(&mut self, a: &Assert, rec: &StepRecord) {
        let t_s = rec.t_us as f32 * 1e-6;
        if !a.in_window(t_s) {
            return;
        }
        let o = &rec.outputs;
        self.steps += 1;
        self.last_mode = Some(o.mode);
        match a.check {
            Check::Mode => {
                if self.mode_violation.is_none()
                    && a.equals.is_some_and(|m| m != ModeName::of(o.mode))
                {
                    self.mode_violation = Some((t_s, o.mode));
                }
            }
            Check::Events => {
                let n = o
                    .events
                    .iter()
                    .filter(|(_, e)| {
                        a.event.is_none_or(|x| x == EventName::of(e))
                            && a.severity
                                .is_none_or(|x| x == SeverityName::of(e.severity()))
                    })
                    .count();
                self.count += n as u64;
            }
            Check::DroppedEvents => self.count += u64::from(o.events.dropped()),
            Check::Samples => {
                if let Some(s) = a.sensor {
                    self.count += u64::from(rec.sampled[s.index()]);
                }
            }
            Check::MaxAltM => self.max = fmax(self.max, rec.truth.altitude_m()),
            Check::MinAltM => self.min = fmin(self.min, rec.truth.altitude_m()),
            Check::TouchdownTimeS | Check::TouchdownSpeedMps | Check::NoTouchdown => {
                if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
                    self.touchdown = Some((t_s, v));
                }
            }
            Check::MaxMotorCmd => {
                self.max = o.actuators.motors.iter().fold(self.max, |m, &x| fmax(m, x));
            }
        }
    }

    /// `(geçti mi, ölçülen değerin metni)`.
    #[allow(clippy::cast_precision_loss, reason = "sayaçlar 2^24'ün altında")]
    fn verdict(&self, a: &Assert) -> (bool, String) {
        if self.steps == 0 {
            return (false, "pencerede hiç adım yok".into());
        }
        let range = |v: f32| a.min.is_none_or(|m| v >= m) && a.max.is_none_or(|m| v <= m);
        let num = |v: Option<f32>| match v {
            Some(v) => (range(v), format!("{v:.3}")),
            None => (false, "ölçüm yok".into()),
        };
        match a.check {
            Check::Mode => match (self.mode_violation, self.last_mode) {
                // Pencere verilmişse her adım; verilmemişse yalnızca son adım.
                (Some((t, m)), _) if a.from_s.is_some() || a.to_s.is_some() => {
                    (false, format!("t = {t:.3} s'de {:?}", ModeName::of(m)))
                }
                (_, Some(m)) => (
                    a.equals == Some(ModeName::of(m)),
                    format!("{:?}", ModeName::of(m)),
                ),
                (_, None) => (false, "ölçüm yok".into()),
            },
            Check::Events | Check::DroppedEvents | Check::Samples => {
                (range(self.count as f32), self.count.to_string())
            }
            Check::MaxAltM | Check::MaxMotorCmd => num(self.max),
            Check::MinAltM => num(self.min),
            Check::TouchdownTimeS => num(self.touchdown.map(|(t, _)| t)),
            Check::TouchdownSpeedMps => num(self.touchdown.map(|(_, v)| v)),
            Check::NoTouchdown => match self.touchdown {
                None => (true, "yere değmedi".into()),
                Some((t, v)) => (false, format!("t = {t:.3} s, {v:.2} m/s")),
            },
        }
    }
}

/// Bir doğrulamanın sonucu.
#[derive(Clone, Debug)]
pub struct AssertResult {
    /// Okunaklı tanım.
    pub description: String,
    /// Geçti mi.
    pub passed: bool,
    /// Ölçülen değer.
    pub measured: String,
}

/// Bir senaryonun koşu raporu.
#[derive(Clone, Debug)]
pub struct Report {
    /// Senaryo adı.
    pub name: String,
    /// Uygulanan olay sayısı.
    pub events_applied: usize,
    /// Koşu özeti.
    pub summary: Summary,
    /// Doğrulama sonuçları, dosyadaki sırayla.
    pub results: Vec<AssertResult>,
}

impl Report {
    /// Tüm doğrulamalar geçti mi.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.results.iter().all(|r| r.passed)
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = &self.summary;
        writeln!(
            f,
            "{} — {:.3} s ({} adım), {} olay uygulandı",
            self.name, s.sim_time_s, s.steps, self.events_applied
        )?;
        writeln!(
            f,
            "  örnekler (imu/baro/gnss/mag): {:?}, olaylar (bilgi/uyarı/kritik): {:?}",
            s.samples, s.events
        )?;
        for r in &self.results {
            let tag = if r.passed { "GEÇTİ" } else { "KALDI" };
            writeln!(f, "  [{tag}] {} → {}", r.description, r.measured)?;
        }
        Ok(())
    }
}

impl Header {
    /// Koşucu yapılandırması.
    #[must_use]
    pub fn sim_config(&self) -> SimConfig {
        let d = SimConfig::default();
        let [n, e, dn] = self.wind_ned_mps;
        SimConfig {
            duration_s: self.duration_s,
            seed: self.seed,
            initial_alt_m: self.initial_alt_m,
            rate_hz: self.rate_hz.unwrap_or(d.rate_hz),
            env: sim_physics::Environment {
                wind_ned_mps: V3::new(n, e, dn),
                ..d.env
            },
            quad: match self.vehicle {
                Vehicle::QuadX2kg => sim_vehicles::QuadParams::quad_x_2kg(),
            },
            ..d
        }
    }
}

/// Senaryoyu koşar; `log` verilirse girdi-tam log yazar.
///
/// # Errors
///
/// Log yazılamazsa.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "süre ve zamanlar denetimden geçti: pozitif ve sınırlı"
)]
pub fn run(sc: &Scenario, log: Option<Box<dyn Write>>) -> io::Result<Report> {
    let cfg = sc.scenario.sim_config();
    let mut sim = Sim::new(cfg);
    if let Some(w) = log {
        sim.set_log(w)?;
    }
    let steps = (cfg.duration_s * cfg.rate_hz) as u64;
    let event_us: Vec<u64> = sc
        .events
        .iter()
        .map(|e| (e.t_s * 1e6).round() as u64)
        .collect();
    let mut next = 0;
    let mut accs = vec![Acc::default(); sc.asserts.len()];
    let mut sum = Summary::start(&sim);
    for k in 0..steps {
        let t_us = k * sim.period_us;
        while next < sc.events.len() && event_us[next] <= t_us {
            sc.events[next].apply(&mut sim);
            next += 1;
        }
        let rec = sim.step();
        sum.record(&rec);
        for (acc, a) in accs.iter_mut().zip(&sc.asserts) {
            acc.update(a, &rec);
        }
    }
    sum.finish(&sim);
    sim.finish_log()?;
    let results = accs
        .iter()
        .zip(&sc.asserts)
        .map(|(acc, a)| {
            let (passed, measured) = acc.verdict(a);
            AssertResult {
                description: a.describe(),
                passed,
                measured,
            }
        })
        .collect();
    Ok(Report {
        name: sc.scenario.name.clone(),
        events_applied: next,
        summary: sum,
        results,
    })
}

#[cfg(test)]
#[path = "scenario_tests.rs"]
mod tests;
