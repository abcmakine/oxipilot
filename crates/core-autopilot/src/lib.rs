// SPDX-License-Identifier: GPL-3.0-or-later
//! Otopilot çekirdeğinin tek giriş noktası.
//!
//! ```text
//! impl Autopilot {
//!     pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs;
//! }
//! ```
//!
//! SITL, SIH, HIL ve gerçek uçuş bu fonksiyonu çağırır; aralarındaki tek fark
//! `step`'i kimin çağırdığı ve `Inputs`'u kimin doldurduğudur (ADR-0003).
//!
//! # Faz 0 iskeleti
//!
//! Bu sürümde kestirimci (`core-estimator`, InEKF) vardır; kontrolcü ve
//! tahsis katmanı **yoktur**. İskelet bilinçli olarak dürüsttür: arm ve tüm
//! uçuş komutları reddedilir ve aktüatörler daima güvenli durumdadır. Red
//! nedeni kestirim hazır değilken [`RejectReason::EstimatorNotReady`],
//! hazırken [`RejectReason::ModeUnsupportedForVehicle`]'dir (kontrol katmanı
//! olmadığı için bu araçta hiçbir uçuş modu desteklenmiyor). Motorun
//! kontrolcü olmadan dönmemesi bir eksiklik değil, korunması gereken bir
//! güvenlik özelliğidir; katmanlar eklendikçe yalnızca bu reddin koşulu
//! daralır.
//!
//! İskeletin şimdiden garanti ettikleri:
//! - Zaman geri giderse durum ilerlemez ve kritik olay üretilir.
//! - Makul olmayan sensör örneği sessizce geçmez, olay üretir ve kestirime
//!   girmez.
//! - Kestirimci ıraksarsa [`Event::EstimatorDiverged`] üretilir ve filtre
//!   sıfırdan başlar; ıraksamış durum kontrol katmanına hiçbir zaman çıkmaz.
//! - Her red bir olay üretir; kapasiteyi aşan komutlar da sessizce düşmez.
//! - Disarm ve onaylı acil durdurma her koşulda kabul edilir; saat geri
//!   gittiği adım da buna dahildir.
//! - Çıkıştaki aktüatör komutları koşulsuz temizlenir (`NaN` ESC'ye ulaşmaz).
//! - Global durum yok: iki örnek aynı süreçte birbirini etkilemeden koşar.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use core_estimator::{Estimator, EstimatorConfig};
use core_types::{
    ActuatorSet, Command, CommandSource, DofSpec, Event, EventQueue, FlightMode, Inputs,
    MAX_COMMANDS_PER_STEP, MAX_PARAM_UPDATES_PER_STEP, Outputs, RejectReason, SensorKind,
    StampedCommand, Timestamp,
};

/// Otopilot örneğinin başlangıç yapılandırması.
///
/// Yalnızca derleme/başlatma anında belli olan ve uçuş boyunca değişmeyen
/// bilgiler burada durur. Uçuşta değişebilen her şey parametre tablosuna aittir.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Config {
    /// Kontrol döngüsünün nominal frekansı, Hz.
    pub loop_rate_hz: f32,
    /// Araç tipinin serbestlik tanımı.
    pub dof: DofSpec,
    /// Deterministik RNG tohumu. Log başlığına yazılır (ADR-0006): replay'in
    /// aynı sonucu üretmesi için rastgelelik içeren her bileşen bu tohumdan
    /// türetilir.
    pub rng_seed: u64,
}

impl Config {
    /// 1 kHz döngülü multikopter varsayılanı.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            loop_rate_hz: 1000.0,
            dof: DofSpec::multirotor(),
            rng_seed: 0,
        }
    }
}

/// Otopilot çekirdeği. Tüm durum bu yapının içindedir; `static` yoktur.
#[derive(Clone, Debug)]
pub struct Autopilot {
    config: Config,
    mode: FlightMode,
    last_t: Option<Timestamp>,
    steps: u64,
    estimator: Estimator,
}

impl Autopilot {
    /// Yeni örnek. Başlangıç modu daima [`FlightMode::Disarmed`].
    #[must_use]
    pub const fn new(config: Config) -> Self {
        Self {
            config,
            mode: FlightMode::Disarmed,
            last_t: None,
            steps: 0,
            estimator: Estimator::new(EstimatorConfig::multirotor_default()),
        }
    }

    /// Başlangıç yapılandırması.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// Geçerli mod.
    #[must_use]
    pub const fn mode(&self) -> FlightMode {
        self.mode
    }

    /// Kabul edilmiş (zamanı ilerletmiş) adım sayısı.
    #[must_use]
    pub const fn step_count(&self) -> u64 {
        self.steps
    }

    /// Kestirimci (tanılama ve testler için salt okunur).
    #[must_use]
    pub const fn estimator(&self) -> &Estimator {
        &self.estimator
    }

    /// Bir kontrol adımı.
    ///
    /// Yan etki yok, I/O yok, uyku yok, tahsis yok, panik yok. Aynı `t` ve
    /// `input` dizisi daima aynı `Outputs` dizisini üretir.
    pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs {
        let mut out = Outputs::safe(t);

        // 1. Zaman. Eşit zaman damgası kabul edilir (aynı anda iki olay
        //    işlenebilir); geri giden zaman kabul edilmez: durum ilerlemez.
        //    Ama durdurma yolu kapanmaz. Saat bozulduğunda aracı durdurmanın
        //    da engellenmesi, bozuk saati uçuş kaybına çevirir.
        if let Some(prev) = self.last_t
            && t < prev
        {
            let by = prev.duration_since(t).as_micros();
            out.events.push(
                t,
                Event::TimeRegression {
                    by_us: u32::try_from(by).unwrap_or(u32::MAX),
                },
            );
            Self::reject_params(t, input, &mut out.events);
            self.handle_commands(t, input, true, &mut out.events);
            out.mode = self.mode;
            return out;
        }
        self.last_t = Some(t);
        self.steps = self.steps.saturating_add(1);

        // 2. Sensör sağlığı. Makul olmayan örnek olay üretir; kestirimci aynı
        //    testi uygular ve örneği filtreye almaz.
        for s in input.imu {
            if !s.is_plausible() {
                out.events.push(
                    t,
                    Event::SensorRejected {
                        id: s.id,
                        kind: SensorKind::Imu,
                    },
                );
            }
        }

        // 3. Kestirim. Iraksama olay üretir; filtre kendini sıfırlar ve
        //    bayraklar düşer, yani aşağıdaki komut kararları da bunu görür.
        if self.estimator.update(t, input).diverged {
            out.events.push(t, Event::EstimatorDiverged);
        }
        out.state = self.estimator.state(t);

        // 4. Parametreler. Parametre tablosu henüz yok: değişiklik reddedilir,
        //    sessizce yutulmaz.
        Self::reject_params(t, input, &mut out.events);

        // 5. Komutlar.
        self.handle_commands(t, input, false, &mut out.events);

        // 6. Çıktı. Kontrol katmanı yokken aktüatörler güvenli durumda kalır.
        out.mode = self.mode;
        out.actuators = ActuatorSet::disarmed();
        out.actuators.sanitize();
        out
    }

    /// Bu adımdaki parametre değişikliklerini reddeder (parametre tablosu
    /// henüz yok). Saatin geri gittiği adımda da çağrılır: değişiklik orada da
    /// sessizce yutulmaz.
    fn reject_params(t: Timestamp, input: &Inputs<'_>, events: &mut EventQueue) {
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Bu adımın komutlarını işler. Kapasite üstü komutlar tek bir red
    /// olayıyla bildirilir.
    ///
    /// `clock_fault` ise yalnızca aracı durduran komutlar işlenir, diğerleri
    /// [`RejectReason::ClockFault`] ile reddedilir.
    fn handle_commands(
        &mut self,
        t: Timestamp,
        input: &Inputs<'_>,
        clock_fault: bool,
        events: &mut EventQueue,
    ) {
        for c in input.commands.iter().take(MAX_COMMANDS_PER_STEP) {
            if clock_fault && !is_stop_command(c.command) {
                events.push(
                    t,
                    Event::CommandRejected {
                        reason: RejectReason::ClockFault,
                    },
                );
            } else {
                self.handle_command(t, c, events);
            }
        }
        if input.commands.len() > MAX_COMMANDS_PER_STEP {
            events.push(
                t,
                Event::CommandRejected {
                    reason: RejectReason::OutOfRange,
                },
            );
        }
    }

    fn handle_command(&mut self, t: Timestamp, c: &StampedCommand, events: &mut EventQueue) {
        match c.command {
            Command::Disarm | Command::SetMode(FlightMode::Disarmed) => {
                if self.mode == FlightMode::Disarmed {
                    events.push(
                        t,
                        Event::CommandRejected {
                            reason: RejectReason::AlreadyInState,
                        },
                    );
                } else {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::EmergencyStop { confirm } => {
                if !confirm {
                    events.push(
                        t,
                        Event::CommandRejected {
                            reason: RejectReason::ConfirmationRequired,
                        },
                    );
                } else if !matches!(c.source, CommandSource::Rc | CommandSource::GroundStation) {
                    events.push(
                        t,
                        Event::CommandRejected {
                            reason: RejectReason::UnauthorizedSource,
                        },
                    );
                } else if self.mode != FlightMode::Disarmed {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::Arm => {
                events.push(
                    t,
                    Event::ArmRejected {
                        reason: self.flight_reject_reason(),
                    },
                );
            }
            Command::SetMode(_)
            | Command::Takeoff { .. }
            | Command::Land
            | Command::ReturnToLaunch
            | Command::MissionStart { .. }
            | Command::MissionPause => {
                events.push(
                    t,
                    Event::CommandRejected {
                        reason: self.flight_reject_reason(),
                    },
                );
            }
        }
    }

    /// Arm ve uçuş komutlarının red nedeni. Kontrol katmanı olmadığı için
    /// bu komutlar **her koşulda** reddedilir; yalnızca neden değişir:
    /// kestirim yönelim kontrolüne yetmiyorsa `EstimatorNotReady`, yetiyorsa
    /// `ModeUnsupportedForVehicle` (bu yazılım sürümünde hiçbir uçuş modu
    /// desteklenmiyor).
    fn flight_reject_reason(&self) -> RejectReason {
        if self
            .estimator
            .state(Timestamp::ZERO)
            .flags
            .supports_attitude_control()
        {
            RejectReason::ModeUnsupportedForVehicle
        } else {
            RejectReason::EstimatorNotReady
        }
    }

    fn set_mode(&mut self, t: Timestamp, to: FlightMode, events: &mut EventQueue) {
        let from = self.mode;
        self.mode = to;
        events.push(t, Event::ModeChanged { from, to });
    }
}

/// Aracı durduran komut mu. Bu komutların kabul yolu hiçbir koşulda
/// kapanmaz; yetki ve onay kontrolleri yine `handle_command` içinde yapılır.
fn is_stop_command(c: Command) -> bool {
    matches!(
        c,
        Command::Disarm | Command::SetMode(FlightMode::Disarmed) | Command::EmergencyStop { .. }
    )
}

#[cfg(test)]
mod tests;
