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
//! # Faz 1: Stabilize
//!
//! Zincir: InEKF kestirimi → yönelim (P) + açısal hız (INDI) kontrolü →
//! X-quad tahsisi. Desteklenen tek uçuş modu [`FlightMode::Stabilize`]'dır:
//! RC çubukları eğim açısı, yaw hızı ve kolektif itkiyi verir.
//!
//! **Arm koşulları** (her red bir olay üretir): kestirim yönelim kontrolüne
//! yeterli, uyum kararı arm'a izin veriyor, RC bağlı ve gaz kolu en altta.
//!
//! **RC kaybı** (0.5 s çerçeve yok veya alıcı failsafe bayrağı):
//! [`FlightMode::SafetyOverride`] — yatay yönelim, 0.7 m/s kontrollü iniş,
//! yere değdikten 1 s sonra otomatik disarm. Operatör RC geri geldiğinde
//! Stabilize'ı yeniden seçebilir. Yönelim kestirimi uçuşta kaybolursa aynı
//! moda geçilir; yönelim olmadan araç yalnızca açısal hız sönümlemesiyle ve
//! hover itkisinin %90'ıyla alçalır (tam failsafe matrisi Faz 1 sonu).
//!
//! **Compliance** (`core-compliance`, F13) is evaluated every step after the
//! estimator and before commands, so arming sees the current decision:
//! - Arming is refused outside the geofence and while a required Remote ID
//!   broadcast is not confirmed. The firmware default
//!   ([`Config::multirotor_default`]) requires Remote ID; [`Config::sitl`]
//!   does not.
//! - In AltHold, PositionHold and Return the climb rate and the outward
//!   horizontal speed are limited so the vehicle stops inside the fence.
//! - A breach (possible in Stabilize, or by wind/overshoot) forces the
//!   configured action (Return, else Land). While the vehicle is outside,
//!   the operator cannot switch to a manual mode; back inside, control is
//!   handed back on request.
//!
//! Değişmeyen garantiler:
//! - Zaman geri giderse durum ilerlemez ve kritik olay üretilir; o adımda
//!   aktüatörler son komutta kalır (uçuşta 1 ms'lik motor kesintisi yok).
//! - Makul olmayan sensör örneği sessizce geçmez, olay üretir ve kestirime
//!   girmez.
//! - Her red bir olay üretir; kapasiteyi aşan komutlar da sessizce düşmez.
//! - Disarm ve onaylı acil durdurma her koşulda kabul edilir.
//! - Çıkıştaki aktüatör komutları koşulsuz temizlenir (`NaN` ESC'ye ulaşmaz);
//!   disarm çıkışı tüm motor kanallarını açıkça sıfıra yazar.
//! - Global durum yok: iki örnek aynı süreçte birbirini etkilemeden koşar.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use core_allocation::allocate_quad_x;
use core_compliance::{Compliance, FenceInput, StepResult};
use core_control::{
    AttitudeController, AttitudeGains, AttitudeSetpoint, ClimbRateController,
    HorizontalVelocityController, attitude_from_euler, tilt_compensate, tilt_from_accel,
};
use core_estimator::{Estimator, EstimatorConfig};
use core_math::QuatExt;
use core_math::ext::wrap_pi;
use core_mission::Mission;
use core_types::{
    ActuatorSet, Command, CommandSource, ComplianceConfig, ControlMode, DofSpec, Duration, Event,
    EventQueue, FenceAction, FlightMode, Inputs, MAX_COMMANDS_PER_STEP, MAX_PARAM_UPDATES_PER_STEP,
    Outputs, RcInput, RejectReason, ResetCause, SaturationFlags, SensorKind, StampedCommand,
    Timestamp, Vec3, Wrench,
};
use core_types::{MissionError, MissionItem};
use core_vehicle::{MotorModel, MultirotorParams, Vehicle};
use params::Params;

mod accel_cal;
pub mod params;

/// RC kanal sırası (AETR): roll, pitch, gaz, yaw.
const RC_ROLL: usize = 0;
const RC_PITCH: usize = 1;
const RC_THROTTLE: usize = 2;
const RC_YAW: usize = 3;
/// Arm için ve "rölanti" sayılmak için gaz üst sınırı (`[0, 1]`).
const THROTTLE_IDLE_MAX: f32 = 0.05;
/// Arm iken motorların düşmeyeceği komut.
const IDLE_CMD: f32 = 0.08;
/// İniş sayılmak için "iniş isteniyor ama dikey hız ~0" koşulunun süresi.
const LANDING_CONFIRM: Duration = Duration::from_millis(300);
/// After the confirm time the thrust is ramped to zero over this long
/// before the vehicle counts as landed (see `update_landed`).
const TOUCHDOWN_RAMP_S: f32 = 0.7;
/// The thrust comes back this fast when the vehicle turns out to be flying.
const TOUCHDOWN_RECOVER_S: f32 = 0.15;
/// Time constant of the thrust gain estimate, s.
const THRUST_GAIN_TC_S: f32 = 1.0;
/// Bounds of the thrust gain (real thrust-to-weight over the model's).
const THRUST_GAIN_MIN: f32 = 0.3;
const THRUST_GAIN_MAX: f32 = 5.0;
/// The gain is learned only above this fraction of the model's hover
/// thrust: below it the ratio is noise over a small number.
const THRUST_GAIN_MIN_HOVER_FRACTION: f32 = 0.1;
/// Bench profile: motor command cap (`[0, 1]`). Enough to spin props-off
/// motors and check direction and ESC response, not to lift a vehicle.
pub const BENCH_MOTOR_MAX: f32 = 0.3;
/// Bench profile: armed time after which the vehicle disarms.
pub const BENCH_ARM_LIMIT: Duration = Duration::from_millis(60_000);
/// Kontrollü inişte (failsafe) yere değdikten sonra disarm gecikmesi.
const FAILSAFE_DISARM_AFTER: Duration = Duration::from_millis(1000);
/// Bu dikey hızın altı "durağan" sayılır, m/s.
const STILL_CLIMB_MPS: f32 = 0.15;
/// Manual throttle: a rise this far above the height the vehicle last
/// idled at on the ground is a take-off, however slow the climb, m.
const TAKEOFF_RISE_M: f32 = 0.5;
/// Arming is refused beyond this tilt (not level, or upside down). Fixed,
/// not `STAB_TILT_MAX`: that one is how far the stick tilts the vehicle, a
/// handling choice that says nothing about the ground being level; tuned
/// down to a few degrees it would block arming on any slope. 30 degrees
/// passes uneven ground and refuses a board mounted the wrong way round.
const ARM_TILT_MAX_RAD: f32 = 30.0 * core::f32::consts::PI / 180.0;
/// Manual (rate) mode needs only the gyro: without a plausible IMU sample
/// for this long the gyro counts as lost and the failsafe takes over.
const GYRO_LOSS_T: Duration = Duration::from_millis(100);
/// How long a gyro calibration averages (Betaflight and PX4 take 1-2 s).
const GYRO_CAL_T: Duration = Duration::from_millis(2000);
/// Largest spread (max - min) of one gyro axis over the window that still
/// counts as "not moved", rad/s (about 3 deg/s: well above sensor noise,
/// well below a hand on the frame).
const GYRO_CAL_SPREAD_RPS: f32 = 0.05;
/// Largest mean that is still a bias and not a rotation, rad/s (the
/// estimator's own limit on the gyro bias).
const GYRO_CAL_MAX_RPS: f32 = 0.2;
/// Fewest samples a calibration accepts.
const GYRO_CAL_MIN_SAMPLES: u32 = 50;

/// A gyro calibration in progress: the still window's sum and extremes.
#[derive(Clone, Copy, Debug)]
struct GyroCal {
    start: Timestamp,
    sum: Vec3,
    lo: Vec3,
    hi: Vec3,
    n: u32,
}

impl GyroCal {
    fn new(start: Timestamp) -> Self {
        Self {
            start,
            sum: Vec3::ZERO,
            lo: Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
            hi: Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
            n: 0,
        }
    }

    fn add(&mut self, g: Vec3) {
        self.sum += g;
        self.lo = Vec3::new(self.lo.x.min(g.x), self.lo.y.min(g.y), self.lo.z.min(g.z));
        self.hi = Vec3::new(self.hi.x.max(g.x), self.hi.y.max(g.y), self.hi.z.max(g.z));
        self.n = self.n.saturating_add(1);
    }

    /// The bias when the vehicle stayed still over the window.
    fn bias(&self) -> Option<Vec3> {
        if self.n < GYRO_CAL_MIN_SAMPLES {
            return None;
        }
        let d = self.hi - self.lo;
        let still =
            d.x < GYRO_CAL_SPREAD_RPS && d.y < GYRO_CAL_SPREAD_RPS && d.z < GYRO_CAL_SPREAD_RPS;
        #[allow(clippy::cast_precision_loss, reason = "a few thousand samples")]
        let mean = self.sum * (1.0 / self.n as f32);
        (still && mean.is_finite() && mean.norm_squared() < GYRO_CAL_MAX_RPS * GYRO_CAL_MAX_RPS)
            .then_some(mean)
    }
}
/// AltHold: gaz çubuğu ölü bölgesi (`[-1, 1]` ölçeğinde).
const ALT_DEADBAND: f32 = 0.1;
/// AltHold: irtifa hatası → dikey hız kazancı, 1/s.
const ALT_P: f32 = 1.5;
/// AltHold: irtifa tutarken dikey hız hedefi sınırı, m/s.
const ALT_HOLD_MAX_MPS: f32 = 1.0;
const GRAVITY_MPS2: f32 = 9.806_65;
/// PositionHold: konum hatası → yatay hız kazancı, 1/s.
const POS_P: f32 = 1.0;
/// PositionHold: konum tutarken yatay hız hedefi sınırı, m/s.
const POS_HOLD_MAX_MPS: f32 = 3.0;
/// Return: eve varış yarıçapı, m.
const RTL_ARRIVE_RADIUS_M: f32 = 1.0;
/// Return: varışta bu hızın altına inilmiş olmalı, m/s.
const RTL_ARRIVE_SPEED_MPS: f32 = 0.5;

/// Return (RTL) aşamaları.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum RtlPhase {
    /// Dönüş irtifasına tırman (yatayda yerinde).
    Climb,
    /// Dönüş irtifasında eve git.
    Return,
    /// Evin üstünde bekle.
    Loiter,
    /// Eve in; yerde disarm.
    Descend,
}

/// Otopilot örneğinin başlangıç yapılandırması.
///
/// Yalnızca derleme/başlatma anında belli olan ve uçuş boyunca değişmeyen
/// bilgiler burada durur. Uçuşta değişebilen her şey parametre tablosuna aittir.
/// Tamamı log başlığına yazılır: replay çekirdeği birebir aynı kurar.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Config {
    /// Kontrol döngüsünün nominal frekansı, Hz.
    pub loop_rate_hz: f32,
    /// Deterministik RNG tohumu (ADR-0006).
    pub rng_seed: u64,
    /// Araç eklentisi.
    pub vehicle: Vehicle,
    /// Compliance module configuration (geofence, Remote ID policy).
    pub compliance: ComplianceConfig,
    /// Parameter values at start-up (from storage or defaults); changes in
    /// flight arrive through `Inputs::params`.
    pub params: Params,
    /// Why the processor started (from the platform's reset flags). A fault
    /// reset blocks arming until a deliberate restart.
    pub reset_cause: ResetCause,
    /// Motor outputs the board has (0: not known; SITL). A motor assigned
    /// to an output beyond them blocks arming.
    pub board_outputs: u8,
    /// The platform found a fault at boot that makes the vehicle unsafe to
    /// arm: the firmware image check failed, the board setup is incomplete,
    /// or the parameter store did not give the last saved table (defaults
    /// or an older table in effect). Blocks arming
    /// ([`RejectReason::PlatformFault`]) for the whole run; in the log
    /// header, so a replay refuses the same arms.
    pub platform_fault: bool,
}

impl Config {
    /// 1 kHz 2 kg X-quad with regulated compliance: geofence on and Remote ID
    /// required, so it **does not arm** until a transmitter reports healthy.
    /// The firmware uses this.
    #[must_use]
    pub fn multirotor_default() -> Self {
        Self {
            loop_rate_hz: 1000.0,
            rng_seed: 0,
            vehicle: Vehicle::Multirotor(MultirotorParams::quad_x_2kg()),
            compliance: ComplianceConfig::regulated(),
            params: Params::new(&params::DEFS),
            reset_cause: ResetCause::PowerOn,
            board_outputs: 0,
            platform_fault: false,
        }
    }

    /// Simulation: geofence on, no Remote ID transmitter required.
    #[must_use]
    pub fn sitl() -> Self {
        Self {
            compliance: ComplianceConfig::sitl(),
            ..Self::multirotor_default()
        }
    }

    /// Araç tipinin serbestlik tanımı.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        self.vehicle.dof()
    }

    fn dt_s(&self) -> f32 {
        if self.loop_rate_hz > 0.0 {
            1.0 / self.loop_rate_hz
        } else {
            0.0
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
    att_ctrl: AttitudeController,
    climb_ctrl: ClimbRateController,
    vel_ctrl: HorizontalVelocityController,
    /// PositionHold yatay konum hedefi, yerel NED `[kuzey, doğu]`, m.
    pos_sp_ne: [f32; 2],
    /// Önceki adımda konum kontrolü eğim sınırına dayandı mı (windup).
    tilt_sat: bool,
    motors: MotorModel,
    last_actuators: ActuatorSet,
    last_sat: SaturationFlags,
    rc: Option<RcInput>,
    rc_t: Option<Timestamp>,
    rc_lost: bool,
    att_was_valid: bool,
    yaw_sp: f32,
    /// Araç yerde mi (iniş/kalkış tespiti). Arm anında `true`.
    landed: bool,
    /// Failsafe'in başladığı an ve öncesindeki mod (RC dönerse iade).
    fs_since: Option<Timestamp>,
    fs_prior: FlightMode,
    /// Failsafe Hold aşamasında mı (eylemden önce bekleme).
    fs_hold: bool,
    /// "İniş isteniyor, dikey hız ~0" koşulunun başladığı an.
    landing_since: Option<Timestamp>,
    /// Thrust scale during a suspected touchdown, 1 (normal) to 0.
    touchdown: f32,
    /// Arm switch state (`None` until the first reading).
    arm_sw: Option<bool>,
    /// Return switch state (`None` until the first reading).
    rtl_sw: Option<bool>,
    /// Mode switch position acted on (`None`: act on the next reading).
    mode_pos: Option<usize>,
    /// Real thrust per commanded thrust, learned in flight: the vehicle's
    /// thrust-to-weight ratio over the model's. 1 until first airborne.
    thrust_gain: f32,
    /// Latest specific force along body z (down), m/s^2.
    accel_z_mps2: f32,
    /// When the last plausible IMU sample arrived (gyro health, Manual).
    imu_ok_t: Option<Timestamp>,
    /// A gyro calibration in progress (`Command::CalibrateGyro`).
    gyro_cal: Option<GyroCal>,
    /// A six-side accelerometer calibration in progress.
    accel_cal: Option<accel_cal::AccelCal>,
    /// Height the vehicle last idled at on the ground (manual throttle
    /// take-off detection), m.
    landed_alt_m: f32,
    /// Yerde ve düşük itkide kalınan sürenin başladığı an (otomatik disarm).
    idle_since: Option<Timestamp>,
    /// When the vehicle was armed (bench profile time limit).
    armed_at: Option<Timestamp>,
    /// AltHold irtifa hedefi, m.
    alt_sp: f32,
    /// Ev konumu, yerel NED `[kuzey, doğu]`, m. Arm anında (konum geçerliyse)
    /// veya yerdeyken konum ilk geçerli olduğunda kaydedilir.
    home_ne: Option<[f32; 2]>,
    /// Ev irtifası (yerel), m.
    home_alt_m: f32,
    /// Return aşaması, aşamanın başladığı an ve dönüş irtifası.
    rtl_phase: RtlPhase,
    rtl_phase_since: Timestamp,
    rtl_alt_m: f32,
    compliance: Compliance,
    /// Active parameter values.
    params: Params,
    /// Stored mission and the item being flown.
    mission: Mission,
    mis_index: usize,
    /// When the current waypoint was reached (hold timer).
    mis_reached: Option<Timestamp>,
    /// The last item is done; the vehicle holds where it is.
    mis_done: bool,
    /// This step's compliance decision and transitions.
    fence_step: StepResult,
    /// Where the vehicle is relative to home (compliance input).
    fence_input: FenceInput,
    /// The fence action is in force: manual modes are refused until the
    /// vehicle is back inside.
    fence_forced: bool,
}

impl Autopilot {
    /// Yeni örnek. Başlangıç modu daima [`FlightMode::Disarmed`].
    #[must_use]
    pub fn new(config: Config) -> Self {
        Self {
            mode: FlightMode::Disarmed,
            last_t: None,
            steps: 0,
            estimator: Estimator::new(EstimatorConfig {
                drag_coeff_per_s: config.vehicle.drag_coeff_per_s(),
                ..EstimatorConfig::multirotor_default()
            }),
            att_ctrl: AttitudeController::new(
                AttitudeGains::multirotor_default(),
                config.loop_rate_hz,
            ),
            climb_ctrl: ClimbRateController::multirotor_default(),
            motors: MotorModel::new(),
            last_actuators: config.vehicle.safe_state(),
            last_sat: SaturationFlags::default(),
            rc: None,
            rc_t: None,
            rc_lost: false,
            att_was_valid: false,
            yaw_sp: 0.0,
            landed: true,
            fs_since: None,
            fs_prior: FlightMode::Disarmed,
            fs_hold: false,
            landing_since: None,
            touchdown: 1.0,
            arm_sw: None,
            rtl_sw: None,
            mode_pos: None,
            thrust_gain: 1.0,
            accel_z_mps2: f32::NAN,
            imu_ok_t: None,
            gyro_cal: None,
            accel_cal: None,
            landed_alt_m: 0.0,
            idle_since: None,
            armed_at: None,
            alt_sp: 0.0,
            vel_ctrl: HorizontalVelocityController::multirotor_default(),
            pos_sp_ne: [0.0; 2],
            tilt_sat: false,
            home_ne: None,
            home_alt_m: 0.0,
            rtl_phase: RtlPhase::Climb,
            rtl_phase_since: Timestamp::ZERO,
            rtl_alt_m: 0.0,
            compliance: Compliance::new(config.compliance),
            params: config.params,
            mission: Mission::new(),
            mis_index: 0,
            mis_reached: None,
            mis_done: false,
            fence_step: StepResult::default(),
            fence_input: FenceInput::default(),
            fence_forced: false,
            config,
        }
    }

    /// Başlangıç yapılandırması.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// Real thrust per commanded thrust, learned in flight (1 until the
    /// vehicle has been airborne): its thrust-to-weight ratio over the
    /// model's.
    #[must_use]
    pub const fn thrust_gain(&self) -> f32 {
        self.thrust_gain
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
        out.compliance = self.fence_step.verdict;

        // 1. Zaman. Geri giden zaman kabul edilmez: durum ilerlemez, ama
        //    durdurma yolu kapanmaz ve aktüatörler son komutta kalır.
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
            out.actuators = if self.mode.allows_armed() {
                self.last_actuators
            } else {
                self.config.vehicle.safe_state()
            };
            out.actuators.sanitize();
            return out;
        }
        self.last_t = Some(t);
        self.steps = self.steps.saturating_add(1);

        // Bench profile: arming is timed.
        if self.config.compliance.bench_profile
            && self.mode.allows_armed()
            && self
                .armed_at
                .is_some_and(|a| t.duration_since(a).as_micros() >= BENCH_ARM_LIMIT.as_micros())
        {
            self.set_mode(t, FlightMode::Disarmed, &mut out.events);
        }

        // 2. Sensör sağlığı.
        for s in input.imu {
            self.accel_z_mps2 = s.accel_mps2.z;
            if s.is_plausible() {
                self.imu_ok_t = Some(t);
                if let Some(c) = self.gyro_cal.as_mut() {
                    c.add(s.gyro_rps);
                }
                if let Some(c) = self.accel_cal.as_mut() {
                    let p = c.add(t, s.accel_mps2, s.gyro_rps);
                    self.accel_cal_progress(t, p, &mut out.events);
                }
            } else {
                out.events.push(
                    t,
                    Event::SensorRejected {
                        id: s.id,
                        kind: SensorKind::Imu,
                    },
                );
            }
        }

        // Gyro calibration: ends after its window, or at once when the
        // vehicle arms. Only a still window changes the bias.
        if let Some(c) = self.gyro_cal {
            let armed = self.mode.allows_armed();
            if armed || t.duration_since(c.start) >= GYRO_CAL_T {
                let bias = if armed { None } else { c.bias() };
                if let Some(b) = bias {
                    self.estimator.set_gyro_bias(b);
                }
                self.gyro_cal = None;
                out.events
                    .push(t, Event::GyroCalibration { ok: bias.is_some() });
            }
        }

        // Accelerometer calibration: arming ends it. The estimator uses
        // the stored calibration, which a finished one has just changed.
        if self.accel_cal.is_some() && self.mode.allows_armed() {
            self.accel_cal = None;
            out.events.push(t, Event::AccelCalibration { ok: false });
        }
        self.estimator.set_accel_cal(
            params::vec3(&self.params, params::ACC_OFF_FIRST),
            params::vec3(&self.params, params::ACC_SCALE_FIRST),
        );

        // 3. Kestirim. "Yerde" ipucu: yardımcı ölçüm yokken sıfır hız sahte
        //    ölçümü yalnızca yerde yapılır (hover da IMU'ya durağan görünür).
        self.estimator
            .set_ground_hint(!self.mode.allows_armed() || self.landed);
        let rep = self.estimator.update(t, input);
        if rep.diverged {
            out.events.push(t, Event::EstimatorDiverged);
        }
        if rep.heading_reset {
            out.events.push(t, Event::HeadingReset);
        }
        out.state = self.estimator.state(t);

        // 3b. Compliance, before commands: arming sees the current decision.
        self.fence_input = self.fence_input_from(&out.state);
        self.fence_step = self
            .compliance
            .evaluate(t, &self.fence_input, input.remote_id);
        out.compliance = self.fence_step.verdict;
        if self.fence_step.remote_id_failed {
            out.events.push(t, Event::RemoteIdFailed);
        }

        // 4. RC girdisi komutlardan önce: aynı adımdaki arm güncel gazı görür.
        if let Some(rc) = input.rc {
            self.rc = Some(rc);
            self.rc_t = Some(t);
        }

        // 5. Parameters, mission upload, then commands.
        self.apply_params(t, input, &mut out.events);
        if let Some(items) = input.mission {
            self.upload_mission(t, items, &mut out.events);
        }
        self.handle_commands(t, input, false, &mut out.events);
        if input.rc.is_some() {
            self.rc_switches(t, &mut out.events);
        }

        // 6. Failsafe geçişleri.
        self.supervise(t, &mut out.events);

        // 7. Kontrol ve tahsis.
        self.control(t, &mut out);
        out.mode = self.mode;
        out
    }

    /// RC kaybı ve kestirim kaybı geçişleri (yalnızca arm iken).
    fn supervise(&mut self, t: Timestamp, events: &mut EventQueue) {
        let att_ok = self.attitude_ok(t);
        if !self.mode.allows_armed() {
            self.rc_lost = false;
            self.att_was_valid = att_ok;
            return;
        }
        let rc_ok = self.rc_ok(t);
        if !rc_ok && !self.rc_lost {
            self.rc_lost = true;
            events.push(t, Event::RcLost);
            if is_operator_mode(self.mode) || self.mode == FlightMode::Mission {
                // PX4: önce Hold (RC'nin dönmesi beklenir), sonra eylem.
                self.enter_failsafe(t, true, events);
            }
        } else if rc_ok && self.rc_lost {
            self.rc_lost = false;
            events.push(t, Event::RcRestored);
            // Hold süresinde RC döndü: kontrol önceki moda iade edilir.
            if self.mode == FlightMode::SafetyOverride && self.fs_hold && !self.fence_forced {
                let prior = self.fs_prior;
                self.fs_since = None;
                self.fs_hold = false;
                self.set_mode(t, prior, events);
            }
        }
        if self.mode == FlightMode::SafetyOverride
            && self.fs_hold
            && self.fs_since.is_some_and(|s| {
                t.duration_since(s) >= params::seconds(&self.params, params::FS_HOLD_T)
            })
        {
            // Hold bitti: eylem. PX4 sırası: Return; yapılamıyorsa (ev veya
            // konum yok) yerinde Land; konum da yoksa Descend.
            self.fs_hold = false;
            if self.can_return(t) && !self.landed {
                self.enter_return(t, events);
            }
        }
        if self.att_was_valid
            && !att_ok
            && self.mode != FlightMode::Manual
            && (is_operator_mode(self.mode)
                || matches!(self.mode, FlightMode::ReturnToLaunch | FlightMode::Mission))
        {
            // Yönelim gitti: beklemeden alçalma.
            self.enter_failsafe(t, false, events);
        }
        if self.mode == FlightMode::Manual
            && self
                .imu_ok_t
                .is_none_or(|at| t.duration_since(at) >= GYRO_LOSS_T)
        {
            // Manual (rate mode, as PX4 Acro) flies on the gyro alone and
            // keeps going without an attitude estimate; without the gyro
            // nothing can fly it.
            self.enter_failsafe(t, false, events);
        }
        let flags = self.estimator.state(t).flags;
        if self.home_ne.is_none() && self.landed && flags.supports_position_control() {
            // Arm anında konum yoktu: yerdeyken ilk geçerli konum ev olur.
            let st = self.estimator.state(t);
            self.home_ne = Some([st.pos_ned_m.x, st.pos_ned_m.y]);
            self.home_alt_m = st.altitude_m();
        }
        if matches!(self.mode, FlightMode::ReturnToLaunch | FlightMode::Mission)
            && !flags.supports_position_control()
        {
            // Dönüşte konum gitti: olduğu yerde alçalma (beklemeden).
            self.enter_failsafe(t, false, events);
        }
        if self.mode == FlightMode::PositionHold && !flags.supports_position_control() {
            // Yatay konum gitti: dikey hâlâ varsa irtifa tutmaya düşülür
            // (operatör yatayı çubukla sürer), yoksa failsafe.
            // PX4 ile aynı: yükseklik kestirimi varsa Altitude, yoksa
            // Stabilized (operatör gazı ve yatayı çubukla sürer).
            if flags.vertical_valid {
                self.alt_sp = self.estimator.state(t).altitude_m();
                self.set_mode(t, FlightMode::AltHold, events);
            } else {
                self.set_mode(t, FlightMode::Stabilize, events);
            }
        }
        if self.mode == FlightMode::AltHold && !flags.vertical_valid {
            self.set_mode(t, FlightMode::Stabilize, events);
        }
        self.supervise_fence(t, events);
        self.att_was_valid = att_ok;
    }

    /// Geofence breach and restore (armed only).
    ///
    /// On a breach in the air the configured action is forced; on the
    /// ground only the event is raised and the landed vehicle disarms as
    /// usual.
    fn supervise_fence(&mut self, t: Timestamp, events: &mut EventQueue) {
        if let Some(zone) = self.fence_step.breached {
            events.push(t, Event::GeofenceBreach { zone });
            let action = self.compliance.config().geofence.action;
            if !self.landed && action != FenceAction::Warn {
                self.fence_forced = true;
                if action == FenceAction::Return && self.can_return(t) {
                    if self.mode != FlightMode::ReturnToLaunch {
                        self.enter_return(t, events);
                    }
                } else if self.mode != FlightMode::SafetyOverride || self.fs_hold {
                    self.enter_failsafe(t, false, events);
                }
            }
        }
        if self.fence_step.restored {
            events.push(t, Event::GeofenceRestored);
            self.fence_forced = false;
        }
    }

    /// Compliance input from the estimate and home.
    fn fence_input_from(&self, st: &core_types::State) -> FenceInput {
        let home = self.home_ne;
        FenceInput {
            home_set: home.is_some(),
            horizontal_valid: st.flags.supports_position_control(),
            vertical_valid: st.flags.vertical_valid,
            offset_ne_m: home.map_or([0.0; 2], |h| [st.pos_ned_m.x - h[0], st.pos_ned_m.y - h[1]]),
            height_m: st.altitude_m() - self.home_alt_m,
        }
    }

    /// Failsafe'e girer. `hold`: eylemden önce `FS_HOLD_T` boyunca
    /// konum/irtifa tutulur (yükseklik kestirimi yoksa beklenmez).
    fn enter_failsafe(&mut self, t: Timestamp, hold: bool, events: &mut EventQueue) {
        // Konum kestirimi varsa olduğu yerde tutar ve oraya iner.
        let st = self.estimator.state(t);
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.alt_sp = st.altitude_m();
        self.fs_prior = self.mode;
        self.fs_since = Some(t);
        self.fs_hold = hold && st.flags.vertical_valid;
        self.vel_ctrl.reset();
        self.climb_ctrl.reset();
        self.landing_since = None;
        self.idle_since = None;
        self.set_mode(t, FlightMode::SafetyOverride, events);
    }

    /// Return'e girilebilir mi: ev konumu ve yatay konum kestirimi gerekir.
    fn can_return(&self, t: Timestamp) -> bool {
        self.home_ne.is_some() && self.estimator.state(t).flags.supports_position_control()
    }

    /// Return'e girer: olduğu yerde dönüş irtifasına tırmanır, sonra eve
    /// gider, üstünde bekler, iner ve yerde disarm olur.
    ///
    /// Dönüş irtifası ev irtifasının `RTL_RETURN_ALT` üstüdür; araç zaten
    /// daha yüksekteyse alçalmadan mevcut irtifada döner. Dikey hız
    /// integratörü sıfırlanmaz (hover itkisi korunur, giriş anında sarkma
    /// olmaz).
    fn enter_return(&mut self, t: Timestamp, events: &mut EventQueue) {
        let st = self.estimator.state(t);
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.rtl_alt_m = st
            .altitude_m()
            .max(self.home_alt_m + self.params.f32(params::RTL_RETURN_ALT));
        if let Some(ceiling) = self.compliance.ceiling_m() {
            // Never return above the fence ceiling.
            self.rtl_alt_m = self.rtl_alt_m.min(self.home_alt_m + ceiling);
        }
        self.alt_sp = self.rtl_alt_m;
        self.rtl_phase = RtlPhase::Climb;
        self.rtl_phase_since = t;
        self.vel_ctrl.reset();
        self.landing_since = None;
        self.idle_since = None;
        self.set_mode(t, FlightMode::ReturnToLaunch, events);
    }

    /// Return aşama geçişleri.
    fn advance_return(&mut self, t: Timestamp, st: &core_types::State) {
        let Some(home) = self.home_ne else {
            return;
        };
        let next = match self.rtl_phase {
            RtlPhase::Climb if st.altitude_m() >= self.rtl_alt_m - 0.5 => {
                self.pos_sp_ne = home;
                Some(RtlPhase::Return)
            }
            RtlPhase::Return => {
                let d = libm::sqrtf(
                    (st.pos_ned_m.x - home[0]) * (st.pos_ned_m.x - home[0])
                        + (st.pos_ned_m.y - home[1]) * (st.pos_ned_m.y - home[1]),
                );
                let v = libm::sqrtf(st.ground_speed_squared());
                (d < RTL_ARRIVE_RADIUS_M && v < RTL_ARRIVE_SPEED_MPS).then_some(RtlPhase::Loiter)
            }
            RtlPhase::Loiter
                if t.duration_since(self.rtl_phase_since)
                    >= params::seconds(&self.params, params::RTL_LOITER_T) =>
            {
                Some(RtlPhase::Descend)
            }
            _ => None,
        };
        if let Some(n) = next {
            self.rtl_phase = n;
            self.rtl_phase_since = t;
        }
    }

    fn control(&mut self, t: Timestamp, out: &mut Outputs) {
        let Vehicle::Multirotor(mut p) = self.config.vehicle;
        let dt = self.config.dt_s();
        let st = out.state;
        let inertia = self.config.vehicle.inertia_kgm2();
        let mass = self.config.vehicle.mass_kg();
        // The model's motors, corrected by what the vehicle showed in
        // flight: everything below works in real newtons.
        p.max_thrust_n *= self.thrust_gain;

        // Motorların şu an fiilen ürettiği moment (önceki komut + gecikme).
        let thrust_now = self
            .motors
            .update(&p, self.last_actuators.active_motors(), dt);
        let torque_est = p.torque_from_thrusts(&thrust_now);

        let hover = mass * GRAVITY_MPS2;
        self.learn_thrust_gain(&thrust_now, st.accel_bias_mps2.z, hover, dt);
        let climb = st.climb_rate_mps();
        let (collective, torque, control_mode) = match self.mode {
            FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold => {
                let sp = if self.mode == FlightMode::PositionHold {
                    self.position_attitude_setpoint(&st, dt, true)
                } else {
                    self.stick_attitude_setpoint(dt)
                };
                let (collective, mode, wants_up, wants_down) = if self.manual_throttle() {
                    let thr = self.stick(RC_THROTTLE).map_or(0.0, |v| 0.5 * (v + 1.0));
                    let at_min = thr < THROTTLE_IDLE_MAX;
                    #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
                    let full = p.motors() as f32 * p.max_thrust_n;
                    let c = if at_min {
                        0.0
                    } else if self.mode == FlightMode::Manual {
                        // Rate mode (as PX4 Acro): the stick is the thrust,
                        // whatever the attitude.
                        let c = thr * full;
                        if c.is_finite() { c.max(0.0) } else { 0.0 }
                    } else {
                        tilt_compensate(thr * full, st.att)
                    };
                    let (up, down) = self.manual_takeoff_landing(&st, climb, at_min, c, hover);
                    (
                        c,
                        if self.mode == FlightMode::Manual {
                            ControlMode::RateControl
                        } else {
                            ControlMode::AttitudeControl
                        },
                        up,
                        down,
                    )
                } else {
                    let v_sp = self.althold_climb_setpoint(st.altitude_m());
                    let v_sp = self.compliance.limit_climb(&self.fence_input, v_sp);
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let c = tilt_compensate(mass * (GRAVITY_MPS2 + a), st.att);
                    let m = if self.mode == FlightMode::PositionHold {
                        ControlMode::PositionControl
                    } else {
                        ControlMode::VelocityControl
                    };
                    (c, m, v_sp > 0.3, v_sp < -0.3)
                };
                self.update_landed(t, climb, wants_up, wants_down);
                if self.landed
                    && self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_none_or(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX)
                {
                    // Idling on the ground: the take-off reference follows
                    // the height estimate (baro drift is not a climb).
                    self.landed_alt_m = st.altitude_m();
                }
                // On the ground with an automatic throttle the motors idle
                // whatever the climb controller asks for. With a manual
                // throttle only the stick at the bottom is idle: the
                // thrust in newtons says nothing before the gain is learned.
                let low = if self.manual_throttle() {
                    collective <= 0.0
                } else {
                    collective < 0.6 * hover || self.landed
                };
                self.update_idle_disarm(
                    t,
                    low,
                    params::seconds(&self.params, params::DISARM_IDLE_T),
                    &mut out.events,
                );
                if self.landed {
                    // Yerde: moment yok (yerde INDI birikir), yaw hedefi mevcut
                    // yön. AltHold'da kalkış isteği yoksa motorlar rölantide.
                    self.hold_idle(st.gyro_rps, torque_est, st.att);
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    let c = if self.manual_throttle() {
                        collective
                    } else {
                        0.0
                    };
                    (c, Vec3::ZERO, mode)
                } else if self.mode == FlightMode::Manual {
                    // Rate mode: the sticks command body rates; nothing
                    // levels the vehicle.
                    let rate = params::radians(&self.params, params::ACRO_RATE);
                    let yaw_rate = params::radians(&self.params, params::ACRO_YAW_RATE);
                    let e = self.params.f32(params::ACRO_EXPO);
                    let ey = self.params.f32(params::ACRO_EXPO_Y);
                    let s = |axis| self.stick(axis).unwrap_or(0.0);
                    let w_sp = Vec3::new(
                        expo(s(RC_ROLL), e) * rate,
                        -expo(s(RC_PITCH), e) * rate,
                        expo(s(RC_YAW), ey) * yaw_rate,
                    );
                    let tq = self
                        .att_ctrl
                        .update_rate(st.gyro_rps, w_sp, torque_est, inertia);
                    (collective, tq, mode)
                } else {
                    let tq = self
                        .att_ctrl
                        .update(st.att, st.gyro_rps, &sp, torque_est, inertia);
                    (collective, tq, mode)
                }
            }
            FlightMode::ReturnToLaunch => {
                // Yalnızca iniş aşamasında iniş istenir. Return yerdeyken
                // seçilirse araç yerde kalır ve disarm olur (ev zaten burası).
                let descending = self.rtl_phase == RtlPhase::Descend;
                self.update_landed(t, climb, false, descending);
                if self.landed {
                    self.hold_idle(st.gyro_rps, torque_est, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_return(t, &st);
                    let sp = self.position_attitude_setpoint(&st, dt, false);
                    let tq = self
                        .att_ctrl
                        .update(st.att, st.gyro_rps, &sp, torque_est, inertia);
                    let v_sp = if descending {
                        -self.params.f32(params::FS_DESCENT_VEL)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.f32(params::RTL_CLIMB_VEL))
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(mass * (GRAVITY_MPS2 + a), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::Mission => {
                let item = self.current_item();
                let landing = matches!(item, Some(MissionItem::Land));
                let taking_off = matches!(item, Some(MissionItem::Takeoff { .. }));
                self.update_landed(t, climb, taking_off, landing);
                if self.landed {
                    self.hold_idle(st.gyro_rps, torque_est, st.att);
                    let after = params::seconds(&self.params, params::DISARM_IDLE_T)
                        .min(Duration::from_millis(1000));
                    self.update_idle_disarm(t, true, after, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_mission(t, &st, &mut out.events);
                    let sp = self.position_attitude_setpoint(&st, dt, false);
                    let tq = self
                        .att_ctrl
                        .update(st.att, st.gyro_rps, &sp, torque_est, inertia);
                    let v_sp = if landing {
                        -self.params.f32(params::FS_DESCENT_VEL)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.f32(params::RTL_CLIMB_VEL))
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(mass * (GRAVITY_MPS2 + a), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::SafetyOverride => {
                // Hold aşamasında iniş istenmez; eylemde (Land/Descend) istenir.
                // Without a vertical estimate the climb rate means nothing:
                // "still" would be read as "on the ground" in the air and
                // the motors cut. Landing is then not detected; the
                // operator disarms.
                self.update_landed(t, climb, false, !self.fs_hold && st.flags.vertical_valid);
                if self.landed {
                    // Yere değdi: moment kesilir, motorlar rölantiye iner.
                    self.hold_idle(st.gyro_rps, torque_est, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::VelocityControl)
                } else if st.flags.supports_attitude_control() && !st.flags.vertical_valid {
                    // Attitude but no height: level the vehicle (it would
                    // otherwise keep the tilt it had and drift away) and
                    // descend open-loop at slightly less than hover thrust.
                    let sp = AttitudeSetpoint {
                        att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                        yaw_rate_ff_rps: 0.0,
                    };
                    let tq = self
                        .att_ctrl
                        .update(st.att, st.gyro_rps, &sp, torque_est, inertia);
                    (
                        tilt_compensate(0.9 * hover, st.att),
                        tq,
                        ControlMode::AttitudeControl,
                    )
                } else if st.flags.supports_attitude_control() {
                    let sp = if st.flags.supports_position_control() {
                        self.position_attitude_setpoint(&st, dt, false)
                    } else {
                        AttitudeSetpoint {
                            att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                            yaw_rate_ff_rps: 0.0,
                        }
                    };
                    let tq = self
                        .att_ctrl
                        .update(st.att, st.gyro_rps, &sp, torque_est, inertia);
                    let v_sp = if self.fs_hold {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
                        } else {
                            0.0
                        }
                    } else {
                        -self.params.f32(params::FS_DESCENT_VEL)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(mass * (GRAVITY_MPS2 + a), st.att);
                    (collective, tq, ControlMode::VelocityControl)
                } else {
                    // Yönelim yok: yalnızca açısal hız sönümlemesi.
                    let tq =
                        self.att_ctrl
                            .update_rate(st.gyro_rps, Vec3::ZERO, torque_est, inertia);
                    (0.9 * hover, tq, ControlMode::RateControl)
                }
            }
            _ => {
                // Disarmed (veya bu sürümde ulaşılamayan bir mod): güvenli çıkış.
                self.motors.reset();
                self.att_ctrl.reset(st.gyro_rps, Vec3::ZERO);
                self.climb_ctrl.reset();
                self.yaw_sp = st.att.to_euler().z;
                self.last_sat = SaturationFlags::default();
                self.last_actuators = self.config.vehicle.safe_state();
                out.actuators = self.last_actuators;
                out.control_mode = ControlMode::Passthrough;
                return;
            }
        };

        // Arm iken kontrol mantığı disarm'a geçmiş olabilir (iniş tespiti).
        if !self.mode.allows_armed() {
            self.last_actuators = self.config.vehicle.safe_state();
            out.actuators = self.last_actuators;
            out.control_mode = ControlMode::Passthrough;
            return;
        }

        // A suspected touchdown lowers the thrust before it is believed.
        // Not with a manual throttle: the pilot's hand is the thrust.
        let collective = if self.manual_throttle() {
            collective
        } else {
            collective * self.touchdown
        };
        let alloc = allocate_quad_x(&p, collective, torque, IDLE_CMD);
        if alloc.actuators.saturation.any_torque() {
            out.events.push(t, Event::ActuatorSaturated);
        }
        self.last_sat = alloc.actuators.saturation;
        let mut act = alloc.actuators;
        if self.config.compliance.bench_profile {
            for m in &mut act.motors {
                *m = bench_scale(*m);
            }
        }
        self.last_actuators = act;
        out.actuators = act;
        out.actuators.sanitize();
        out.control_mode = control_mode;
        out.demanded_wrench = Wrench {
            force_n: Vec3::new(0.0, 0.0, -collective),
            torque_nm: torque,
        };
    }

    fn hold_idle(&mut self, gyro: Vec3, torque_est: Vec3, att: core_types::Quat) {
        self.att_ctrl.reset(gyro, torque_est);
        self.yaw_sp = att.to_euler().z;
    }

    /// RC çubuklarından yönelim hedefi (Stabilize ve AltHold ortak).
    fn stick_attitude_setpoint(&mut self, dt: f32) -> AttitudeSetpoint {
        let roll = self.stick(RC_ROLL).unwrap_or(0.0)
            * params::radians(&self.params, params::STAB_TILT_MAX);
        let pitch = -self.stick(RC_PITCH).unwrap_or(0.0)
            * params::radians(&self.params, params::STAB_TILT_MAX);
        let yaw_rate = self.stick(RC_YAW).unwrap_or(0.0)
            * params::radians(&self.params, params::STAB_YAW_RATE);
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// PositionHold yönelim hedefi: konum → hız → ivme → eğim.
    ///
    /// `sticks` ise roll/pitch çubukları ölü bölge dışındayken yaw
    /// çerçevesinde hız komutlar (ileri/sağ, en çok `POS_VEL_MAX`) ve
    /// konum hedefi mevcut konumu izler; çubuk bırakılınca araç durup orayı
    /// tutar. `sticks == false` (failsafe) yalnızca hedefi tutar.
    fn position_attitude_setpoint(
        &mut self,
        st: &core_types::State,
        dt: f32,
        sticks: bool,
    ) -> AttitudeSetpoint {
        let yaw_rate = if sticks {
            self.stick(RC_YAW).unwrap_or(0.0) * params::radians(&self.params, params::STAB_YAW_RATE)
        } else {
            0.0
        };
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let (sr, sp) = if sticks {
            (
                self.stick(RC_ROLL).unwrap_or(0.0),
                self.stick(RC_PITCH).unwrap_or(0.0),
            )
        } else {
            (0.0, 0.0)
        };
        let yaw = st.att.to_euler().z;
        let v_sp = if sr.abs() > ALT_DEADBAND || sp.abs() > ALT_DEADBAND {
            self.pos_sp_ne = pos;
            // Çubuk: ileri = pitch çubuğu yukarı, sağ = roll çubuğu sağa.
            let (fwd, right) = (
                sp * self.params.f32(params::POS_VEL_MAX),
                sr * self.params.f32(params::POS_VEL_MAX),
            );
            let (s, c) = (libm::sinf(yaw), libm::cosf(yaw));
            [c * fwd - s * right, s * fwd + c * right]
        } else {
            let v = [
                POS_P * (self.pos_sp_ne[0] - pos[0]),
                POS_P * (self.pos_sp_ne[1] - pos[1]),
            ];
            let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
            if n > POS_HOLD_MAX_MPS && n.is_finite() {
                [v[0] * POS_HOLD_MAX_MPS / n, v[1] * POS_HOLD_MAX_MPS / n]
            } else if n.is_finite() {
                v
            } else {
                [0.0; 2]
            }
        };
        // Geofence: the outward speed is capped so the vehicle stops inside.
        let v_sp = self.compliance.limit_velocity_ne(&self.fence_input, v_sp);
        let a = self.vel_ctrl.update(v_sp, vel, dt, self.tilt_sat);
        let (roll, pitch, sat) = tilt_from_accel(
            a,
            yaw,
            GRAVITY_MPS2,
            params::radians(&self.params, params::POS_TILT_MAX),
        );
        self.tilt_sat = sat;
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// AltHold dikey hız hedefi (yukarı pozitif), m/s.
    ///
    /// Gaz çubuğu ölü bölgedeyken irtifa tutulur (P döngüsü); dışındayken
    /// çubuk hız verir ve irtifa hedefi mevcut irtifayı izler, böylece araç
    /// çubuğun bırakıldığı yerde tutulur.
    fn althold_climb_setpoint(&mut self, alt_m: f32) -> f32 {
        let s = self.stick(RC_THROTTLE).unwrap_or(0.0);
        if s.abs() <= ALT_DEADBAND {
            let v = ALT_P * (self.alt_sp - alt_m);
            if v.is_finite() {
                v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
            } else {
                0.0
            }
        } else {
            self.alt_sp = alt_m;
            let k = (s.abs() - ALT_DEADBAND) / (1.0 - ALT_DEADBAND);
            if s > 0.0 {
                k * self.params.f32(params::ALT_VEL_UP)
            } else {
                -k * self.params.f32(params::ALT_VEL_DOWN)
            }
        }
    }

    /// Learns the thrust gain: the specific force the motors produced over
    /// the one the model expected for the same commands.
    ///
    /// The accelerometer's body z axis sees the thrust alone (gravity is
    /// not a specific force, drag is small along z), whatever the tilt, so
    /// `gain = -accel_z * mass / thrust`. Not on the ground, where the
    /// ground carries the vehicle and the accelerometer reads 1 g for any
    /// thrust. This replaces asking the user for mass and motor thrust
    /// (PX4 and ArduPilot learn a hover throttle for the same reason).
    fn learn_thrust_gain(&mut self, thrust_now: &[f32], accel_bias_z: f32, hover: f32, dt: f32) {
        // Nor while a touchdown is suspected with an automatic throttle:
        // the ground may already be carrying the vehicle. With a manual
        // throttle a suspected touchdown needs the stick at the bottom,
        // where the idle thrust is below the learning floor anyway; a
        // pending touchdown must not freeze the gain in the air (a strong
        // vehicle at a low hover stick looked "down and still" and never
        // learned what would have shown it is flying).
        if self.landed
            || self.touchdown < 1.0
            || (self.landing_since.is_some() && !self.manual_throttle())
        {
            return;
        }
        // `thrust_now` already carries the current gain; take it out.
        let model: f32 = thrust_now.iter().sum::<f32>() / self.thrust_gain;
        let up = -(self.accel_z_mps2 - accel_bias_z);
        // Above 3 g it is an impact, not the motors.
        if !(model > THRUST_GAIN_MIN_HOVER_FRACTION * hover
            && up.is_finite()
            && up > 0.0
            && up < 3.0 * GRAVITY_MPS2)
        {
            return;
        }
        let meas = (up * hover / (GRAVITY_MPS2 * model)).clamp(THRUST_GAIN_MIN, THRUST_GAIN_MAX);
        self.thrust_gain += dt / (dt + THRUST_GAIN_TC_S) * (meas - self.thrust_gain);
    }

    /// Landing and take-off detection.
    ///
    /// **Take-off:** a take-off request (`wants_up`) or a clear climb ends
    /// the landed state. **Landing:** while a descent is wanted
    /// (`wants_down`: low thrust or a negative climb setpoint), a vertical
    /// speed of about zero for `LANDING_CONFIRM` *suggests* the ground is
    /// holding the vehicle. It is not proof: a vehicle whose climb is
    /// turning into a descent is just as still for a moment (measured:
    /// with a model 50 % off, AltHold cut the motors at the top of an
    /// overshoot). So with an automatic throttle the thrust is then ramped
    /// to zero over `TOUCHDOWN_RAMP_S`: in the air the vehicle starts to
    /// sink within a few centimetres, is no longer still, and gets its
    /// thrust back; on the ground it stays still and is landed when the
    /// ramp ends. PX4 (ground contact, maybe landed, landed) and ArduPilot
    /// (motors at the lower limit before land complete) stage it the same
    /// way. With a manual throttle (Stabilize, Manual) landed does not cut
    /// the motors, so the confirm time alone decides; what counts as a
    /// take-off or landing request there is in
    /// [`Self::manual_takeoff_landing`].
    /// The thrust itself is not looked at: on the ground INDI accumulates
    /// torque and the allocation may raise the thrust to make room.
    fn update_landed(&mut self, t: Timestamp, climb: f32, wants_up: bool, wants_down: bool) {
        // A NaN vertical speed is not "still".
        let still = !climb.is_nan() && climb.abs() < STILL_CLIMB_MPS;
        let dt = self.config.dt_s();
        if self.landed {
            self.touchdown = 1.0;
            if wants_up || climb > 2.0 * STILL_CLIMB_MPS {
                self.landed = false;
                self.landing_since = None;
            }
            return;
        }
        if !(wants_down && still) {
            self.landing_since = None;
            self.touchdown = (self.touchdown + dt / TOUCHDOWN_RECOVER_S).min(1.0);
            return;
        }
        let since = *self.landing_since.get_or_insert(t);
        if t.duration_since(since) < LANDING_CONFIRM {
            return;
        }
        if !self.manual_throttle() && self.touchdown > 0.0 {
            self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
            return;
        }
        self.landed = true;
        self.landing_since = None;
        self.touchdown = 1.0;
    }

    /// Take-off and landing requests with a manual throttle, as
    /// `(wants_up, wants_down)` for [`Self::update_landed`].
    ///
    /// The core does not know the vehicle's thrust-to-weight until it has
    /// learned the thrust gain in flight, so the thrust `c` in newtons is
    /// no guide to "below hover": a thrust-to-weight 6.5 quad hovers at
    /// 15 % stick, which the reference model reads as 40 % of hover, and a
    /// level hover looked like "wants down and still" and latched landed in
    /// the air. So, as PX4 and ArduPilot effectively require:
    /// - **Landing** needs the stick at the bottom (`at_min`) and a
    ///   vertical estimate (without it "still" means nothing, as in
    ///   SafetyOverride).
    /// - **Take-off** needs the stick above the bottom and one of: the
    ///   thrust at 90 % of the (learned) hover, a climb above
    ///   `STILL_CLIMB_MPS`, or a rise of `TAKEOFF_RISE_M` over the height
    ///   the vehicle last idled at. Without a vertical estimate nothing
    ///   can tell the ground from the air; the stick above the bottom is
    ///   then a take-off, because losing the torque in the air is the worse
    ///   mistake (on the ground INDI may build up some torque).
    fn manual_takeoff_landing(
        &self,
        st: &core_types::State,
        climb: f32,
        at_min: bool,
        c: f32,
        hover: f32,
    ) -> (bool, bool) {
        let vertical = st.flags.vertical_valid;
        let rise = st.altitude_m() - self.landed_alt_m;
        let up = !at_min
            && (c >= 0.9 * hover || !vertical || climb > STILL_CLIMB_MPS || rise > TAKEOFF_RISE_M);
        (up, at_min && vertical)
    }

    /// Yerde ve düşük itkide `after` boyunca kalınırsa disarm eder.
    fn update_idle_disarm(
        &mut self,
        t: Timestamp,
        low_thrust: bool,
        after: Duration,
        events: &mut EventQueue,
    ) {
        if !(self.landed && low_thrust) {
            self.idle_since = None;
            return;
        }
        let since = *self.idle_since.get_or_insert(t);
        if t.duration_since(since) >= after {
            self.idle_since = None;
            self.set_mode(t, FlightMode::Disarmed, events);
        }
    }

    /// Angle between the body's z axis and the vertical, rad.
    fn tilt_rad(&self, t: Timestamp) -> f32 {
        let z = self
            .estimator
            .state(t)
            .att
            .rotate(Vec3::new(0.0, 0.0, 1.0))
            .z
            .clamp(-1.0, 1.0);
        libm::acosf(z)
    }

    /// The pilot's stick is the thrust (Stabilize, Manual).
    fn manual_throttle(&self) -> bool {
        matches!(self.mode, FlightMode::Stabilize | FlightMode::Manual)
    }

    fn attitude_ok(&self, t: Timestamp) -> bool {
        self.estimator.state(t).flags.supports_attitude_control()
    }

    fn rc_ok(&self, t: Timestamp) -> bool {
        match (self.rc, self.rc_t) {
            (Some(rc), Some(at)) => {
                !rc.link.failsafe
                    && t.duration_since(at) <= params::seconds(&self.params, params::RC_TIMEOUT_T)
            }
            _ => false,
        }
    }

    /// An RC stick `[-1, 1]`; `axis` is `RC_ROLL` .. `RC_YAW`, the
    /// receiver channel comes from `RC_MAP_*`. `None` without the channel.
    fn stick(&self, axis: usize) -> Option<f32> {
        let ch = self.params.i32(params::RC_MAP_FIRST + axis) - 1;
        self.rc
            .and_then(|r| r.normalized(usize::try_from(ch).ok()?))
    }

    /// A raw receiver channel, 1-based as in the parameters; `None` for 0,
    /// a missing channel, or a lost link.
    fn rc_channel_us(&self, ch: i32) -> Option<u16> {
        let rc = self.rc?;
        if rc.link.failsafe {
            return None;
        }
        rc.raw(usize::try_from(ch - 1).ok()?)
    }

    /// The kill switch is high (above 1700 us). Off without the channel or
    /// with a lost link.
    fn kill_switch_on(&self) -> bool {
        self.rc_channel_us(self.params.i32(params::RC_KILL_CH))
            .is_some_and(|us| us >= 1700)
    }

    /// The arm and mode switches (ADR-0015), on every fresh RC frame. They
    /// act through `handle_command`, so a switch gets exactly the checks a
    /// ground station command gets.
    fn rc_switches(&mut self, t: Timestamp, events: &mut EventQueue) {
        let cmd = |command| StampedCommand {
            t,
            source: CommandSource::Rc,
            command,
        };
        // Kill switch (PX4's kill switch): high stops the motors at once,
        // wherever the vehicle is; `arm_reject_reason` keeps it from
        // arming, whoever asks.
        if self.kill_switch_on() && self.mode.allows_armed() {
            self.handle_command(t, &cmd(Command::EmergencyStop { confirm: true }), events);
        }
        // Arm switch: high above 1700 us, low below 1300 us, unchanged in
        // between (no chatter at the edge).
        if let Some(us) = self.rc_channel_us(self.params.i32(params::RC_ARM_CH)) {
            let high = match us {
                0..1300 => false,
                1700.. => true,
                _ => self.arm_sw.unwrap_or(false),
            };
            // The first reading sets the state without an edge: a switch
            // already high at boot must be cycled.
            let rising = self.arm_sw == Some(false) && high;
            self.arm_sw = Some(high);
            if rising && self.mode == FlightMode::Disarmed {
                self.handle_command(t, &cmd(Command::Arm), events);
                // A refused arm keeps the switch high: cycle it to retry.
            } else if !high && self.mode.allows_armed() {
                // A bumped switch does not cut the motors in flight: low
                // disarms on the ground, or in Stabilize with the throttle
                // at the bottom (the motors are at idle then anyway). With
                // an automatic throttle the stick at the bottom is a normal
                // descent, so only the ground counts.
                let throttle_low = self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_some_and(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX);
                if self.landed || throttle_low {
                    self.handle_command(t, &cmd(Command::Disarm), events);
                }
            }
        }
        // Return switch: tracked on every frame, armed or not, and the
        // first reading sets the state without an edge (as the arm switch):
        // arming with it already high does not start Return.
        let rtl = self
            .rc_channel_us(self.params.i32(params::RC_RTL_CH))
            .map(|us| {
                let high = match us {
                    0..1300 => false,
                    1700.. => true,
                    _ => self.rtl_sw.unwrap_or(false),
                };
                (high, self.rtl_sw.replace(high))
            });
        // Mode switch: acts on a change of position, and once after arming.
        if !self.mode.allows_armed() || self.mode == FlightMode::SafetyOverride {
            self.mode_pos = None;
            return;
        }
        // Return switch: a rising edge starts Return; back to low hands the
        // mode back to the mode switch's position. While Return flies, the
        // mode switch waits; a refused Return does not take it away.
        if let Some((high, was)) = rtl {
            if high && was == Some(false) {
                self.handle_command(t, &cmd(Command::ReturnToLaunch), events);
            } else if !high && was == Some(true) {
                self.mode_pos = None;
            }
            if high && self.mode == FlightMode::ReturnToLaunch {
                return;
            }
        }
        let Some(us) = self.rc_channel_us(self.params.i32(params::RC_MODE_CH)) else {
            return;
        };
        let pos = mode_switch_position(us);
        if self.mode_pos == Some(pos) {
            return;
        }
        self.mode_pos = Some(pos);
        if let Some(m) = params::mode_from_code(self.params.i32(params::RC_MODE_FIRST + pos))
            && m != self.mode
        {
            self.handle_command(t, &cmd(Command::SetMode(m)), events);
        }
    }

    /// Bu adımdaki parametre değişikliklerini reddeder (parametre tablosu
    /// henüz yok). Saatin geri gittiği adımda da çağrılır: değişiklik orada da
    /// sessizce yutulmaz.
    /// Acts on what a sample did to the accelerometer calibration: a
    /// measured side is reported; the end writes `ACC_OFF_*` and
    /// `ACC_SCALE_*` (in effect at once, stored by the next save).
    fn accel_cal_progress(
        &mut self,
        t: Timestamp,
        p: accel_cal::Progress,
        events: &mut EventQueue,
    ) {
        use accel_cal::Progress;
        match p {
            Progress::None => {}
            Progress::Side { side, done } => events.push(t, Event::AccelCalSide { side, done }),
            Progress::Finished(r) => {
                self.accel_cal = None;
                let ok = r.is_some_and(|r| {
                    params::set_vec3(&mut self.params, params::ACC_OFF_FIRST, r.offset)
                        && params::set_vec3(&mut self.params, params::ACC_SCALE_FIRST, r.scale)
                });
                events.push(t, Event::AccelCalibration { ok });
            }
            Progress::TimedOut => {
                self.accel_cal = None;
                events.push(t, Event::AccelCalibration { ok: false });
            }
        }
    }

    /// Applies this step's parameter changes; a refused change raises
    /// `ParamRejected` and leaves the value as it was.
    fn apply_params(&mut self, t: Timestamp, input: &Inputs<'_>, events: &mut EventQueue) {
        let armed = self.mode.allows_armed();
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            if self.params.set(&p.id, p.value, armed).is_err() {
                events.push(t, Event::ParamRejected { id: p.id });
            }
        }
        for p in input.params.iter().skip(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Replaces the stored mission (atomic); not while it is being flown.
    fn upload_mission(&mut self, t: Timestamp, items: &[MissionItem], events: &mut EventQueue) {
        let result = if self.mode == FlightMode::Mission {
            Err(MissionError::Busy)
        } else {
            self.mission.replace(items)
        };
        match result {
            Ok(()) => {
                self.mis_index = 0;
                self.mis_done = false;
                events.push(
                    t,
                    Event::MissionAccepted {
                        count: u16::try_from(items.len()).unwrap_or(u16::MAX),
                    },
                );
            }
            Err(reason) => events.push(t, Event::MissionRejected { reason }),
        }
    }

    /// Stored mission (ground station download, tests).
    #[must_use]
    pub const fn mission(&self) -> &Mission {
        &self.mission
    }

    /// Index of the item being flown.
    #[must_use]
    pub const fn mission_index(&self) -> usize {
        self.mis_index
    }

    fn current_item(&self) -> Option<MissionItem> {
        if self.mis_done {
            None
        } else {
            self.mission.get(self.mis_index)
        }
    }

    /// Enters Mission at item `from` if everything an autonomous flight
    /// needs is there.
    fn start_mission(&mut self, t: Timestamp, from: usize, events: &mut EventQueue) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        let first = self.mission.get(from);
        if !self.attitude_ok(t) {
            reject(events, RejectReason::EstimatorNotReady);
        } else if !self.mode.allows_armed() {
            reject(events, RejectReason::NotArmed);
        } else if self.mode == FlightMode::Mission {
            reject(events, RejectReason::AlreadyInState);
        } else if first.is_none() {
            reject(events, RejectReason::OutOfRange);
        } else if !self.can_return(t) {
            reject(events, RejectReason::MissingSensorForMode);
        } else if self.fence_forced || !self.fence_step.verdict.geofence.allows_autonomous() {
            reject(events, RejectReason::ComplianceDenied);
        } else if self.landed && !matches!(first, Some(MissionItem::Takeoff { .. })) {
            // PX4: a mission started on the ground must begin with a take-off.
            reject(events, RejectReason::OutOfRange);
        } else {
            self.vel_ctrl.reset();
            self.landing_since = None;
            self.idle_since = None;
            self.set_mode(t, FlightMode::Mission, events);
            self.begin_item(t, from, events);
        }
    }

    /// Sets the targets of item `i`.
    fn begin_item(&mut self, t: Timestamp, i: usize, events: &mut EventQueue) {
        self.mis_index = i;
        self.mis_reached = None;
        self.mis_done = false;
        events.push(
            t,
            Event::MissionItemStarted {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            },
        );
        let st = self.estimator.state(t);
        match self.mission.get(i) {
            Some(MissionItem::Takeoff { alt_m }) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                self.alt_sp = self.home_alt_m + alt_m;
            }
            Some(MissionItem::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                ..
            }) => match core_mission::local_target(&st, self.home_alt_m, lat_1e7, lon_1e7, alt_m) {
                Some(p) => {
                    self.pos_sp_ne = [p.x, p.y];
                    self.alt_sp = -p.z;
                }
                None => self.enter_failsafe(t, false, events),
            },
            Some(MissionItem::Land) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
            }
            Some(MissionItem::ReturnToLaunch) => self.enter_return(t, events),
            None => {}
        }
        if let Some(c) = self.compliance.ceiling_m() {
            self.alt_sp = self.alt_sp.min(self.home_alt_m + c);
        }
    }

    /// Moves to the next item when the current one is done.
    fn advance_mission(&mut self, t: Timestamp, st: &core_types::State, events: &mut EventQueue) {
        let done = match self.current_item() {
            Some(MissionItem::Takeoff { .. }) => st.altitude_m() >= self.alt_sp - 0.5,
            Some(MissionItem::Waypoint {
                hold_s,
                accept_radius_m,
                ..
            }) => {
                let dn = st.pos_ned_m.x - self.pos_sp_ne[0];
                let de = st.pos_ned_m.y - self.pos_sp_ne[1];
                let there = libm::sqrtf(dn * dn + de * de)
                    < core_mission::accept_radius(accept_radius_m)
                    && (st.altitude_m() - self.alt_sp).abs() < 1.0;
                if there && self.mis_reached.is_none() {
                    self.mis_reached = Some(t);
                }
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "validated hold, at most an hour"
                )]
                let hold = Duration::from_micros((hold_s * 1e6) as i64);
                self.mis_reached
                    .is_some_and(|r| t.duration_since(r) >= hold)
            }
            // Land ends on the ground (disarm); nothing to advance.
            _ => false,
        };
        if !done {
            return;
        }
        let next = self.mis_index + 1;
        if next < self.mission.len() {
            self.begin_item(t, next, events);
        } else {
            self.mis_done = true;
            events.push(t, Event::MissionFinished);
        }
    }

    /// Active parameter values (ground station readback, tests).
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }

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
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        match c.command {
            Command::CalibrateAccel => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if self.accel_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.accel_cal = Some(accel_cal::AccelCal::new(t));
                }
            }
            Command::CalibrateGyro => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if !self.estimator.is_initialized() {
                    // The start-up is measuring the bias itself.
                    reject(events, RejectReason::EstimatorNotReady);
                } else if self.gyro_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.gyro_cal = Some(GyroCal::new(t));
                }
            }
            Command::Disarm | Command::SetMode(FlightMode::Disarmed) => {
                if self.mode == FlightMode::Disarmed {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.landed
                    && matches!(
                        c.source,
                        CommandSource::GroundStation | CommandSource::Onboard
                    )
                {
                    // As PX4 and ArduPilot: a ground station disarm in the
                    // air drops the vehicle, so it must be forced
                    // (`EmergencyStop`, MAVLink param2 21196). The RC
                    // switches are the pilot's own cut and stay as they are.
                    reject(events, RejectReason::NotLanded);
                } else {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::SetMode(
                FlightMode::Manual
                | FlightMode::Stabilize
                | FlightMode::AltHold
                | FlightMode::PositionHold,
            ) if self.fence_forced && self.mode.allows_armed() => {
                // SHT-İHA: the geofence action cannot be overridden while
                // the vehicle is outside, by any operator mode, whether the
                // action is Return or the SafetyOverride landing.
                reject(events, RejectReason::ComplianceDenied);
            }
            Command::EmergencyStop { confirm } => {
                if !confirm {
                    reject(events, RejectReason::ConfirmationRequired);
                } else if !matches!(c.source, CommandSource::Rc | CommandSource::GroundStation) {
                    reject(events, RejectReason::UnauthorizedSource);
                } else if self.mode != FlightMode::Disarmed {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::Arm => match self.arm_reject_reason(t) {
                Some(reason) => events.push(t, Event::ArmRejected { reason }),
                None => {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.climb_ctrl.reset();
                    self.motors.reset();
                    self.att_ctrl.reset(st.gyro_rps, Vec3::ZERO);
                    self.rc_lost = false;
                    self.landed = true;
                    self.landing_since = None;
                    self.idle_since = None;
                    self.home_ne = st
                        .flags
                        .supports_position_control()
                        .then_some([st.pos_ned_m.x, st.pos_ned_m.y]);
                    self.home_alt_m = st.altitude_m();
                    self.landed_alt_m = st.altitude_m();
                    self.armed_at = Some(t);
                    self.set_mode(t, FlightMode::Stabilize, events);
                }
            },
            Command::SetMode(FlightMode::PositionHold) => {
                let flags = self.estimator.state(t).flags;
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::PositionHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !flags.supports_position_control() {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::SetMode(FlightMode::AltHold) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::AltHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !self.estimator.state(t).flags.vertical_valid {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.climb_ctrl.reset();
                    self.set_mode(t, FlightMode::AltHold, events);
                }
            }
            Command::SetMode(FlightMode::Manual) => {
                if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Manual {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    // The INDI filters are not reset: they hold the trim
                    // torque the vehicle needs now, and Manual runs the
                    // same rate loop. Reset to zero, the trim was lost for
                    // a filter time constant (a torque step at the switch).
                    self.set_mode(t, FlightMode::Manual, events);
                }
            }
            Command::SetMode(FlightMode::Stabilize) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Stabilize {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.set_mode(t, FlightMode::Stabilize, events);
                }
            }
            Command::ReturnToLaunch | Command::SetMode(FlightMode::ReturnToLaunch) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::ReturnToLaunch {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.can_return(t) {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    self.enter_return(t, events);
                }
            }
            Command::MissionStart { from_item } => {
                self.start_mission(t, usize::from(from_item), events);
            }
            Command::SetMode(FlightMode::Mission) => {
                // PX4: switching to Mission resumes at the current item.
                let from = if self.mis_index < self.mission.len() {
                    self.mis_index
                } else {
                    0
                };
                self.start_mission(t, from, events);
            }
            Command::MissionPause => {
                if self.mode != FlightMode::Mission {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.alt_sp = st.altitude_m();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::SetMode(_) | Command::Takeoff { .. } | Command::Land => {
                let reason = if self.attitude_ok(t) {
                    RejectReason::ModeUnsupportedForVehicle
                } else {
                    RejectReason::EstimatorNotReady
                };
                reject(events, reason);
            }
        }
    }

    /// Arm reddi nedeni; `None` arm'a izin var demektir.
    fn arm_reject_reason(&self, t: Timestamp) -> Option<RejectReason> {
        if self.mode != FlightMode::Disarmed {
            Some(RejectReason::AlreadyInState)
        } else if self.kill_switch_on() {
            // ADR-0017: the kill switch blocks every arm, the ground
            // station's too, not only the arm switch's.
            Some(RejectReason::KillSwitch)
        } else if self.config.reset_cause.is_fault() {
            Some(RejectReason::UnexpectedReset)
        } else if self.config.platform_fault {
            Some(RejectReason::PlatformFault)
        } else if !params::motor_outputs_valid(
            &self.params,
            self.config.vehicle.frame(),
            self.config.board_outputs,
        ) {
            Some(RejectReason::MotorOutputs)
        } else if !self.attitude_ok(t) {
            Some(RejectReason::EstimatorNotReady)
        } else if self.tilt_rad(t) > ARM_TILT_MAX_RAD {
            // Not on a level surface, or upside down (as PX4 and
            // ArduPilot refuse): a wrong board rotation shows up here too.
            Some(RejectReason::NotLevel)
        } else if !self.fence_step.verdict.allows_arm() {
            Some(RejectReason::ComplianceDenied)
        } else if !self.rc_ok(t) {
            Some(RejectReason::RcMissing)
        } else if !params::rc_channels_valid(&self.params) {
            Some(RejectReason::RcChannels)
        } else if self
            .stick(RC_THROTTLE)
            .is_none_or(|v| 0.5 * (v + 1.0) >= THROTTLE_IDLE_MAX)
        {
            Some(RejectReason::ThrottleNotLow)
        } else {
            None
        }
    }

    fn set_mode(&mut self, t: Timestamp, to: FlightMode, events: &mut EventQueue) {
        if to == FlightMode::Disarmed {
            self.fence_forced = false;
        }
        let from = self.mode;
        self.mode = to;
        events.push(t, Event::ModeChanged { from, to });
    }
}

/// The bench profile's motor limit: the command between idle and full is
/// squeezed into idle .. `BENCH_MOTOR_MAX`, not cut there. Cutting made
/// every motor sit at the limit at mid throttle, so the differences the
/// controller asks for (roll, pitch, yaw) could not be seen on the bench;
/// scaling keeps them, and the highest output is the same.
/// A non-finite command (NaN, infinity) is 0, not the limit.
fn bench_scale(m: f32) -> f32 {
    if !m.is_finite() {
        return 0.0;
    }
    if m <= IDLE_CMD {
        return m.min(BENCH_MOTOR_MAX);
    }
    let k = (BENCH_MOTOR_MAX - IDLE_CMD) / (1.0 - IDLE_CMD);
    (IDLE_CMD + (m.min(1.0) - IDLE_CMD) * k).min(BENCH_MOTOR_MAX)
}

/// Stick expo as in PX4: `(1 - e) x + e x^3`, so the full stick still
/// gives the full rate while the centre is softer. `e` outside 0..=1 is
/// clamped.
fn expo(x: f32, e: f32) -> f32 {
    let e = if e.is_finite() {
        e.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = x.clamp(-1.0, 1.0);
    (1.0 - e) * x + e * x * x * x
}

/// Position 0..=5 of a six-position mode switch. The boundaries are the
/// midpoints between the pulse widths six-position switches commonly send
/// (1165, 1295, 1425, 1555, 1685, 1815 us), so a 3-position switch lands
/// on 0, 3 and 5.
const fn mode_switch_position(us: u16) -> usize {
    match us {
        0..1230 => 0,
        1230..1360 => 1,
        1360..1490 => 2,
        1490..1620 => 3,
        1620..1750 => 4,
        _ => 5,
    }
}

/// Operatörün RC ile sürdüğü mod mu (RC/kestirim kaybında failsafe'e düşer).
fn is_operator_mode(m: FlightMode) -> bool {
    matches!(
        m,
        FlightMode::Manual | FlightMode::Stabilize | FlightMode::AltHold | FlightMode::PositionHold
    )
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
