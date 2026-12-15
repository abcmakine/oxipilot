// SPDX-License-Identifier: BSD-3-Clause
//! Sensor behaviour models.
//!
//! Each model produces a measurement from the true state (ground truth) and adds noise,
//! constant and random-walk bias, its own sampling rate and data loss (dropout)
//! on top. For fault injection the configuration of each model can be
//! changed at run time (`enabled`, `dropout_prob`); the scenario runner (A7)
//! uses this.
//!
//! # Determinism
//!
//! Each sensor has **its own** seeded generator, and its seed is derived from the master seed with a fixed
//! constant. The result: the same seed gives the same measurement sequence, and switching a
//! sensor on or off does not change the noise sequence of the others. If a single
//! shared generator were used, switching off the magnetometer would also change the IMU noise
//! and make regression comparisons meaningless.
//!
//! # Not yet modelled
//!
//! Scale error, quantisation, temperature-dependent bias and GNSS latency (typically
//! 50-150 ms) are left to later packages; they will be added when the scenario format (A7)
//! arrives.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use sim_physics::{BodyState, Environment, V3};

/// Seeded, deterministic generator (xorshift64*). Not cryptographic.
#[derive(Clone, Debug)]
pub struct SimRng {
    state: u64,
    spare: Option<f32>,
}

impl SimRng {
    /// Constructs from a seed; a zero seed is turned into a fixed value.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
            spare: None,
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniformly distributed in `[0, 1)`.
    #[allow(
        clippy::cast_precision_loss,
        reason = "the upper 24 bits fit the f32 mantissa exactly"
    )]
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Standard normal distribution (Box-Muller).
    pub fn gaussian(&mut self) -> f32 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let u1 = 1.0 - self.uniform(); // (0, 1]: so that there is no log(0)
        let u2 = self.uniform();
        let r = libm::sqrtf(-2.0 * libm::logf(u1));
        let (s, c) = libm::sincosf(2.0 * core::f32::consts::PI * u2);
        self.spare = Some(r * s);
        r * c
    }

    fn gaussian_v3(&mut self, sigma: f32) -> V3 {
        V3::new(
            self.gaussian() * sigma,
            self.gaussian() * sigma,
            self.gaussian() * sigma,
        )
    }
}

/// Fixed-rate sampling scheduler.
///
/// If the call interval is longer than the sampling period, the missed samples are not
/// produced back to back; the scheduler jumps ahead (similar to a real driver's FIFO
/// overflow).
#[derive(Clone, Debug)]
pub struct Schedule {
    period_us: u64,
    next_us: u64,
}

impl Schedule {
    /// At the given rate; produces no samples if `hz <= 0`.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the period is positive and fits in u64"
    )]
    pub fn new(hz: f32) -> Self {
        let period_us = if hz > 0.0 {
            (1e6 / hz) as u64
        } else {
            u64::MAX
        };
        Self {
            period_us,
            next_us: 0,
        }
    }

    /// Whether it is sample time at `t_us`.
    pub fn due(&mut self, t_us: u64) -> bool {
        if self.period_us == u64::MAX || t_us < self.next_us {
            return false;
        }
        while self.next_us <= t_us {
            self.next_us = self.next_us.saturating_add(self.period_us);
        }
        true
    }
}

/// Geographic position of the local NED origin.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct GeoOrigin {
    /// Latitude, 1e-7 degrees.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_1e7: i32,
    /// Height above sea level, mm.
    pub alt_mm: i32,
}

impl Default for GeoOrigin {
    /// Near Ankara (39.93° N, 32.86° E, 938 m).
    fn default() -> Self {
        Self {
            lat_1e7: 399_334_000,
            lon_1e7: 328_597_000,
            alt_mm: 938_000,
        }
    }
}

// ---------------------------------------------------------------- measurements

/// IMU measurement (body frame).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuReading {
    /// Time, µs.
    pub t_us: u64,
    /// Angular rate, rad/s.
    pub gyro_rps: V3,
    /// Specific force, m/s².
    pub accel_mps2: V3,
    /// Temperature, °C.
    pub temp_c: f32,
}

/// Barometer measurement.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BaroReading {
    /// Time, µs.
    pub t_us: u64,
    /// Absolute pressure, Pa.
    pub pressure_pa: f32,
    /// Temperature, °C.
    pub temp_c: f32,
}

/// GNSS measurement.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GnssReading {
    /// Time, µs.
    pub t_us: u64,
    /// Latitude, 1e-7 degrees.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_1e7: i32,
    /// Height above sea level, mm.
    pub alt_mm: i32,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: V3,
    /// Horizontal accuracy, m.
    pub h_acc_m: f32,
    /// Vertical accuracy, m.
    pub v_acc_m: f32,
    /// Speed accuracy, m/s.
    pub s_acc_mps: f32,
    /// Number of satellites.
    pub satellites: u8,
}

/// Magnetometer measurement (body frame).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagReading {
    /// Time, µs.
    pub t_us: u64,
    /// Field, Gauss.
    pub field_gauss: V3,
}

/// Measurements produced at one instant.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Readings {
    /// IMU.
    pub imu: Option<ImuReading>,
    /// Barometer.
    pub baro: Option<BaroReading>,
    /// GNSS.
    pub gnss: Option<GnssReading>,
    /// Magnetometer.
    pub mag: Option<MagReading>,
}

// ---------------------------------------------------------------- models

/// Fault/timing settings common to all models.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Common {
    /// Sampling rate, Hz.
    pub rate_hz: f32,
    /// Probability that a sample is lost, `[0, 1]`.
    pub dropout_prob: f32,
    /// If `false`, the sensor produces no measurements (total failure).
    pub enabled: bool,
}

impl Common {
    const fn at(rate_hz: f32) -> Self {
        Self {
            rate_hz,
            dropout_prob: 0.0,
            enabled: true,
        }
    }
}

/// Whether a sample that is due and not lost will be produced. The scheduler advances
/// in every case: a lost sample "does not arrive later".
fn gate(c: &Common, sch: &mut Schedule, rng: &mut SimRng, t_us: u64) -> bool {
    if !sch.due(t_us) || !c.enabled {
        return false;
    }
    !(c.dropout_prob > 0.0 && rng.uniform() < c.dropout_prob)
}

/// IMU model configuration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuConfig {
    /// Common settings.
    pub common: Common,
    /// Per-sample gyro noise (1σ), rad/s.
    pub gyro_noise_rps: f32,
    /// Per-sample accelerometer noise (1σ), m/s².
    pub accel_noise_mps2: f32,
    /// Distribution of the gyro bias drawn at start-up (1σ), rad/s.
    pub gyro_bias_sigma_rps: f32,
    /// Gyro bias random walk, rad/s/√s.
    pub gyro_bias_walk: f32,
    /// Distribution of the accelerometer bias drawn at start-up (1σ), m/s².
    pub accel_bias_sigma_mps2: f32,
    /// A fixed accelerometer offset on top of the drawn bias, m/s² (an
    /// uncalibrated sensor: 0.05 m/s² along x reads as about 0.3 degrees
    /// of pitch). Zero by default.
    pub accel_offset_mps2: V3,
}

impl Default for ImuConfig {
    /// Values close to an ICM-42688-P class MEMS IMU, 1 kHz.
    fn default() -> Self {
        Self {
            common: Common::at(1000.0),
            gyro_noise_rps: 0.003,
            accel_noise_mps2: 0.03,
            gyro_bias_sigma_rps: 0.005,
            gyro_bias_walk: 1e-4,
            accel_bias_sigma_mps2: 0.05,
            accel_offset_mps2: V3::ZERO,
        }
    }
}

/// IMU model.
#[derive(Clone, Debug)]
pub struct ImuModel {
    /// Configuration (can be changed at run time).
    pub cfg: ImuConfig,
    gyro_bias: V3,
    accel_bias: V3,
    sch: Schedule,
    rng: SimRng,
    last_t_us: Option<u64>,
}

impl ImuModel {
    /// Constructs from a seed; the start-up biases are drawn from this seed.
    #[must_use]
    pub fn new(cfg: ImuConfig, seed: u64) -> Self {
        let mut rng = SimRng::new(seed);
        let gyro_bias = rng.gaussian_v3(cfg.gyro_bias_sigma_rps);
        let accel_bias = rng.gaussian_v3(cfg.accel_bias_sigma_mps2);
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            gyro_bias,
            accel_bias,
            rng,
            last_t_us: None,
        }
    }

    /// True gyro bias (for estimator validation).
    #[must_use]
    pub const fn true_gyro_bias(&self) -> V3 {
        self.gyro_bias
    }

    /// True accelerometer bias (for estimator validation).
    #[must_use]
    pub const fn true_accel_bias(&self) -> V3 {
        self.accel_bias
    }

    /// Produces a sample.
    #[allow(clippy::cast_precision_loss, reason = "the µs difference is small")]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, env: &Environment) -> Option<ImuReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        if let Some(prev) = self.last_t_us {
            let dt = (t_us - prev) as f32 * 1e-6;
            self.gyro_bias += self
                .rng
                .gaussian_v3(self.cfg.gyro_bias_walk * libm::sqrtf(dt));
        }
        self.last_t_us = Some(t_us);
        Some(ImuReading {
            t_us,
            gyro_rps: s.omega_body_rps
                + self.gyro_bias
                + self.rng.gaussian_v3(self.cfg.gyro_noise_rps),
            accel_mps2: s.specific_force_body(env)
                + self.accel_bias
                + self.cfg.accel_offset_mps2
                + self.rng.gaussian_v3(self.cfg.accel_noise_mps2),
            temp_c: 25.0,
        })
    }
}

/// Barometer configuration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BaroConfig {
    /// Common settings.
    pub common: Common,
    /// Noise (1σ), Pa. 3 Pa ≈ 25 cm.
    pub noise_pa: f32,
    /// Constant offset, Pa.
    pub bias_pa: f32,
}

impl Default for BaroConfig {
    fn default() -> Self {
        Self {
            common: Common::at(50.0),
            noise_pa: 3.0,
            bias_pa: 0.0,
        }
    }
}

/// International Standard Atmosphere: pressure at a height (m) above sea level.
#[must_use]
pub fn isa_pressure_pa(alt_msl_m: f32) -> f32 {
    101_325.0 * libm::powf(1.0 - 2.255_77e-5 * alt_msl_m, 5.255_88)
}

/// Barometer model.
#[derive(Clone, Debug)]
pub struct BaroModel {
    /// Configuration.
    pub cfg: BaroConfig,
    sch: Schedule,
    rng: SimRng,
}

impl BaroModel {
    /// Constructs.
    #[must_use]
    pub fn new(cfg: BaroConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
        }
    }

    /// Produces a sample.
    #[allow(clippy::cast_precision_loss, reason = "the mm height fits in f32")]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, origin: &GeoOrigin) -> Option<BaroReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        let alt_msl = origin.alt_mm as f32 * 1e-3 + s.altitude_m();
        Some(BaroReading {
            t_us,
            pressure_pa: isa_pressure_pa(alt_msl)
                + self.cfg.bias_pa
                + self.rng.gaussian() * self.cfg.noise_pa,
            temp_c: 25.0,
        })
    }
}

/// GNSS configuration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GnssConfig {
    /// Common settings.
    pub common: Common,
    /// Horizontal position noise (1σ), m.
    pub h_noise_m: f32,
    /// Vertical position noise (1σ), m.
    pub v_noise_m: f32,
    /// Velocity noise (1σ), m/s.
    pub vel_noise_mps: f32,
    /// Reported number of satellites.
    pub satellites: u8,
    /// Slowly wandering horizontal position error (1σ per axis), m: a
    /// first-order Gauss-Markov process on top of the white noise, as a
    /// real receiver's solution wanders with the satellite geometry and the
    /// atmosphere. 0: none (the default).
    pub drift_sigma_m: f32,
    /// Correlation time of that wander, s.
    pub drift_tau_s: f32,
    /// A step in the reported horizontal position, north and east, m (a
    /// multipath jump or a receiver that changed its solution); zero by
    /// default. Not covered by the reported accuracy.
    pub offset_m: [f32; 2],
    /// A slow walk of that offset, north and east, m/s: it grows by this
    /// at every sample (a solution creeping away under multipath, its
    /// Doppler velocity still right); zero by default.
    pub offset_rate_mps: [f32; 2],
}

impl Default for GnssConfig {
    /// Single-band u-blox M8/M9 class receiver, 10 Hz.
    fn default() -> Self {
        Self {
            common: Common::at(10.0),
            h_noise_m: 0.5,
            v_noise_m: 0.8,
            vel_noise_mps: 0.1,
            satellites: 14,
            drift_sigma_m: 0.0,
            drift_tau_s: 60.0,
            offset_m: [0.0; 2],
            offset_rate_mps: [0.0; 2],
        }
    }
}

/// Earth radius (WGS84 semi-major axis), m.
const EARTH_RADIUS_M: f32 = 6_378_137.0;

/// GNSS model.
#[derive(Clone, Debug)]
pub struct GnssModel {
    /// Configuration.
    pub cfg: GnssConfig,
    sch: Schedule,
    rng: SimRng,
    /// Its own generator, so that switching the wander on does not change
    /// the white noise sequence.
    drift_rng: SimRng,
    /// Current wander, north and east, m (`None` before the first sample).
    drift_m: Option<[f32; 2]>,
}

impl GnssModel {
    /// Constructs.
    #[must_use]
    pub fn new(cfg: GnssConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
            drift_rng: SimRng::new(seed ^ 0x0D21_F700_0000_0001),
            drift_m: None,
        }
    }

    /// The current horizontal wander, north and east, m (zero without one).
    #[must_use]
    pub fn drift_m(&self) -> [f32; 2] {
        self.drift_m.unwrap_or([0.0; 2])
    }

    /// Advances the wander by one sample period: `x ← a·x + σ·√(1−a²)·n`,
    /// `a = exp(−Δt/τ)`, which keeps its spread at `σ`; the first sample
    /// starts from that stationary spread. Draws nothing when `σ` is 0.
    fn advance_drift(&mut self) -> [f32; 2] {
        let c = self.cfg;
        if !(c.drift_sigma_m > 0.0 && c.drift_tau_s > 0.0 && c.common.rate_hz > 0.0) {
            return [0.0; 2];
        }
        let s = c.drift_sigma_m;
        let d = match self.drift_m {
            None => [self.drift_rng.gaussian() * s, self.drift_rng.gaussian() * s],
            Some([n, e]) => {
                let a = libm::expf(-1.0 / (c.common.rate_hz * c.drift_tau_s));
                let b = s * libm::sqrtf((1.0 - a * a).max(0.0));
                [
                    a * n + b * self.drift_rng.gaussian(),
                    a * e + b * self.drift_rng.gaussian(),
                ]
            }
        };
        self.drift_m = Some(d);
        d
    }

    /// Produces a sample.
    ///
    /// The local NED displacement is converted to latitude/longitude with the small-angle approximation;
    /// `f64` is not used, the difference is added as an integer in units of `1e-7` degrees
    /// (over a simulation area of a few km the error is below a cm).
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "unit conversion, the values are within the i32 range"
    )]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, origin: &GeoOrigin) -> Option<GnssReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        if self.cfg.common.rate_hz > 0.0 {
            let k = 1.0 / self.cfg.common.rate_hz;
            self.cfg.offset_m[0] += self.cfg.offset_rate_mps[0] * k;
            self.cfg.offset_m[1] += self.cfg.offset_rate_mps[1] * k;
        }
        let c = self.cfg;
        let [dn, de] = self.advance_drift();
        let north = s.pos_ned_m.x + dn + c.offset_m[0] + self.rng.gaussian() * c.h_noise_m;
        let east = s.pos_ned_m.y + de + c.offset_m[1] + self.rng.gaussian() * c.h_noise_m;
        let up = s.altitude_m() + self.rng.gaussian() * c.v_noise_m;
        let rad_to_1e7deg = 180.0 / core::f32::consts::PI * 1e7;
        let lat0_rad = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
        let dlat = north / EARTH_RADIUS_M * rad_to_1e7deg;
        let dlon = east / (EARTH_RADIUS_M * libm::cosf(lat0_rad)) * rad_to_1e7deg;
        Some(GnssReading {
            t_us,
            lat_1e7: origin.lat_1e7.saturating_add(libm::roundf(dlat) as i32),
            lon_1e7: origin.lon_1e7.saturating_add(libm::roundf(dlon) as i32),
            alt_mm: origin
                .alt_mm
                .saturating_add(libm::roundf(up * 1000.0) as i32),
            vel_ned_mps: s.vel_ned_mps + self.rng.gaussian_v3(c.vel_noise_mps),
            // A receiver's reported accuracy covers its wander too.
            h_acc_m: libm::sqrtf(c.h_noise_m * c.h_noise_m + c.drift_sigma_m * c.drift_sigma_m),
            v_acc_m: c.v_noise_m,
            s_acc_mps: c.vel_noise_mps,
            satellites: c.satellites,
        })
    }
}

/// Magnetometer configuration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagConfig {
    /// Common settings.
    pub common: Common,
    /// Earth magnetic field, NED, Gauss.
    pub earth_field_ned_gauss: V3,
    /// Noise (1σ), Gauss.
    pub noise_gauss: f32,
    /// The field the compass sees turned about the vertical by this, rad
    /// (steel or a power lead next to it); zero by default.
    pub heading_offset_rad: f32,
}

impl Default for MagConfig {
    /// The world magnetic model's field at the default origin near Ankara
    /// (`core_estimator::magmodel`: declination 6.1°, inclination 58.2°,
    /// 0.48 G), 100 Hz: the estimator turns its heading by the model's
    /// declination at the GNSS position, so the simulated field has it too.
    fn default() -> Self {
        Self {
            common: Common::at(100.0),
            earth_field_ned_gauss: V3::new(0.253, 0.0272, 0.410),
            noise_gauss: 0.005,
            heading_offset_rad: 0.0,
        }
    }
}

/// Magnetometer model.
#[derive(Clone, Debug)]
pub struct MagModel {
    /// Configuration.
    pub cfg: MagConfig,
    sch: Schedule,
    rng: SimRng,
}

impl MagModel {
    /// Constructs.
    #[must_use]
    pub fn new(cfg: MagConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
        }
    }

    /// Produces a sample.
    pub fn sample(&mut self, t_us: u64, s: &BodyState) -> Option<MagReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        let f = self.cfg.earth_field_ned_gauss;
        let (sn, cs) = (
            libm::sinf(self.cfg.heading_offset_rad),
            libm::cosf(self.cfg.heading_offset_rad),
        );
        let turned = V3::new(cs * f.x - sn * f.y, sn * f.x + cs * f.y, f.z);
        Some(MagReading {
            t_us,
            field_gauss: s.att.rotate_inv(turned) + self.rng.gaussian_v3(self.cfg.noise_gauss),
        })
    }
}

/// A vehicle's sensor suite.
#[derive(Clone, Debug)]
pub struct SensorSuite {
    /// IMU.
    pub imu: ImuModel,
    /// Barometer.
    pub baro: BaroModel,
    /// GNSS.
    pub gnss: GnssModel,
    /// Magnetometer.
    pub mag: MagModel,
    /// Local NED origin.
    pub origin: GeoOrigin,
}

impl SensorSuite {
    /// With the default models; each sensor's seed is derived from the master seed.
    #[must_use]
    pub fn new(seed: u64, origin: GeoOrigin) -> Self {
        Self {
            imu: ImuModel::new(ImuConfig::default(), seed ^ 0x1A1A_0000_0000_0001),
            baro: BaroModel::new(BaroConfig::default(), seed ^ 0x2B2B_0000_0000_0002),
            gnss: GnssModel::new(GnssConfig::default(), seed ^ 0x3C3C_0000_0000_0003),
            mag: MagModel::new(MagConfig::default(), seed ^ 0x4D4D_0000_0000_0004),
            origin,
        }
    }

    /// Produces the measurements that are due at `t_us`.
    pub fn sample(&mut self, t_us: u64, s: &BodyState, env: &Environment) -> Readings {
        Readings {
            imu: self.imu.sample(t_us, s, env),
            baro: self.baro.sample(t_us, s, &self.origin),
            gnss: self.gnss.sample(t_us, s, &self.origin),
            mag: self.mag.sample(t_us, s),
        }
    }
}

#[cfg(test)]
mod tests;
