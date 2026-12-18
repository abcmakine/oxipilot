// SPDX-License-Identifier: BSD-3-Clause
//! Estimator unit tests: numerical verification of the Jacobians and
//! behaviour tests with synthetic (analytic) sensor data. End-to-end
//! verification with realistic physics is in the `sim-runner` tests.
//!
//! This file holds the synthetic scenario the tests share; the tests are
//! in `tests/`, one file per topic.

use super::*;
use core_math::Se23;
use core_types::{GnssFixType, SensorId};

const G: f32 = 9.806_65;
const LAT0: i32 = 399_334_000;
const LON0: i32 = 328_597_000;
const ALT0: i32 = 938_000;

/// The Earth field at the scenario's position (`LAT0`, `LON0`), NED,
/// Gauss: the world magnetic model's, so the declination the filter takes
/// from the model at the GNSS origin is the field's own.
fn field() -> Vec3 {
    let m = magmodel::lookup(LAT0, LON0);
    let h = m.strength_gauss * libm::cosf(m.inclination_rad);
    Vec3::new(
        h * libm::cosf(m.declination_rad),
        h * libm::sinf(m.declination_rad),
        m.strength_gauss * libm::sinf(m.inclination_rad),
    )
}

/// The default configuration with the declination at the scenario's
/// position configured (`EKF_MAG_DECL`, the saved value): the filter has it
/// before any GNSS position, and without one.
fn cfg() -> EstimatorConfig {
    EstimatorConfig {
        mag_declination_rad: magmodel::lookup(LAT0, LON0).declination_rad,
        ..EstimatorConfig::default()
    }
}

/// Deterministic noise generator (no external dependency).
struct Lcg(u32);
impl Lcg {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        #[allow(clippy::cast_precision_loss, reason = "test generator")]
        let u = (self.0 >> 8) as f32 / (1u32 << 24) as f32;
        2.0 * u - 1.0
    }
    /// Approximately normal (sum of four uniform draws), σ ≈ s.
    fn n(&mut self, s: f32) -> f32 {
        (self.f() + self.f() + self.f() + self.f()) * s * 0.866
    }
    fn v(&mut self, s: f32) -> Vec3 {
        Vec3::new(self.n(s), self.n(s), self.n(s))
    }
}

/// Analytic true trajectory + sensor generator.
struct Scenario {
    truth: Nav,
    k: u64,
    rng: Lcg,
    noise: bool,
    gnss_offset: Vec3,
    /// Turns the field the magnetometer sees (a local disturbance).
    mag_disturbance: Quat,
    /// Replaces the magnetometer reading when set.
    mag_override: Option<Vec3>,
    /// Added to the magnetometer reading in the body frame (an
    /// uncalibrated hard iron offset), Gauss.
    mag_offset_body: Vec3,
    /// The gyro reads this fraction more than the true rate (a scale
    /// factor error; a MEMS gyro is within a few percent).
    gyro_scale_err: f32,
    /// No GNSS fix arrives (the receiver is gone).
    gnss_off: bool,
    /// No magnetometer sample arrives (no compass).
    mag_off: bool,
    /// Added to the GNSS velocity (a receiver that contradicts the IMU).
    gnss_vel_offset: Vec3,
    /// The receiver has a 2D fix only (no height).
    gnss_2d: bool,
    /// Added to the barometer's altitude, m (a drifting barometer).
    baro_offset_m: f32,
}

const DT_US: u64 = 1000;

impl Scenario {
    fn new(q: Quat, bg: Vec3, ba: Vec3, noise: bool) -> Self {
        Self {
            truth: Nav {
                q,
                bg,
                ba,
                ..Nav::ZERO
            },
            k: 0,
            rng: Lcg(42),
            noise,
            gnss_offset: Vec3::ZERO,
            mag_disturbance: Quat::IDENTITY,
            mag_override: None,
            mag_offset_body: Vec3::ZERO,
            gyro_scale_err: 0.0,
            gnss_off: false,
            mag_off: false,
            gnss_vel_offset: Vec3::ZERO,
            gnss_2d: false,
            baro_offset_m: 0.0,
        }
    }

    fn t(&self) -> Timestamp {
        Timestamp::from_micros(self.k * DT_US)
    }

    /// One step: advances the true state with `omega` (body) and `a_ned` (kinematic
    /// acceleration), and feeds the filter with the samples of that step.
    fn step(&mut self, est: &mut Estimator, omega: Vec3, a_ned: Vec3) -> Report {
        let t = self.t();
        let sf = self.truth.q.rotate_inv(a_ned - Vec3::new(0.0, 0.0, G));
        let (gn, an, mn, bn, pn, vn) = if self.noise {
            (
                self.rng.v(0.003),
                self.rng.v(0.03),
                self.rng.v(0.005),
                self.rng.n(0.25),
                self.rng.v(0.5),
                self.rng.v(0.1),
            )
        } else {
            (
                Vec3::ZERO,
                Vec3::ZERO,
                Vec3::ZERO,
                0.0,
                Vec3::ZERO,
                Vec3::ZERO,
            )
        };
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: omega * (1.0 + self.gyro_scale_err) + self.truth.bg + gn,
            accel_mps2: sf + self.truth.ba + an,
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let mag = [MagSample {
            t,
            id: SensorId(0),
            field_gauss: self.mag_override.unwrap_or(
                self.truth
                    .q
                    .rotate_inv(self.mag_disturbance.rotate(field()))
                    + self.mag_offset_body
                    + mn,
            ),
        }];
        let alt = -self.truth.p.z + bn + 938.0 + self.baro_offset_m;
        let baro = [BaroSample {
            t,
            id: SensorId(0),
            pressure_pa: 101_325.0 * libm::powf(1.0 - 2.255_77e-5 * alt, 5.255_88),
            temp_c: 25.0,
        }];
        let gnss = [self.gnss(
            t,
            self.truth.p + pn + self.gnss_offset,
            self.truth.v + vn + self.gnss_vel_offset,
        )];
        let k = self.k;
        let input = Inputs {
            imu: &imu,
            mag: if k.is_multiple_of(10) && !self.mag_off {
                &mag
            } else {
                &[]
            },
            baro: if k.is_multiple_of(20) { &baro } else { &[] },
            gnss: if k.is_multiple_of(100) && !self.gnss_off {
                &gnss
            } else {
                &[]
            },
            ..Inputs::empty()
        };
        let rep = est.update(t, &input);
        let dt = DT_US as f32 * 1e-6;
        let q = self
            .truth
            .q
            .compose(Quat::from_rotvec(omega * dt))
            .normalize();
        self.truth.p = self.truth.p + self.truth.v * dt + a_ned * (0.5 * dt * dt);
        self.truth.v += a_ned * dt;
        self.truth.q = q;
        self.k += 1;
        rep
    }

    #[allow(clippy::cast_possible_truncation, reason = "test conversion")]
    fn gnss(&self, t: Timestamp, p: Vec3, v: Vec3) -> GnssFix {
        let o = Origin::new(LAT0, LON0, ALT0);
        GnssFix {
            t,
            id: SensorId(0),
            fix_type: if self.gnss_2d {
                GnssFixType::Fix2d
            } else {
                GnssFixType::Fix3d
            },
            lat_1e7: LAT0 + libm::roundf(p.x / o.m_per_lat) as i32,
            lon_1e7: LON0 + libm::roundf(p.y / o.m_per_lon) as i32,
            alt_mm: ALT0 - libm::roundf(p.z * 1000.0) as i32,
            vel_ned_mps: v,
            h_acc_m: 0.5,
            v_acc_m: 0.8,
            s_acc_mps: 0.1,
            satellites: 14,
            utc_us: 0,
        }
    }

    fn run(&mut self, est: &mut Estimator, n: u64) {
        for _ in 0..n {
            let _ = self.step(est, Vec3::ZERO, Vec3::ZERO);
        }
    }

    /// `n` steps in which the vehicle moves as in [`Self::step`] but no
    /// sample reaches the filter (an IMU gap; the filter is not stepped).
    fn skip(&mut self, omega: Vec3, a_ned: Vec3, n: u64) {
        let dt = DT_US as f32 * 1e-6;
        for _ in 0..n {
            self.truth.q = self
                .truth
                .q
                .compose(Quat::from_rotvec(omega * dt))
                .normalize();
            self.truth.p = self.truth.p + self.truth.v * dt + a_ned * (0.5 * dt * dt);
            self.truth.v += a_ned * dt;
            self.k += 1;
        }
    }
}

fn heading_error(est: &Estimator, truth: &Nav) -> f32 {
    est.nav.q.angle_to(truth.q)
}

mod baro_drift;
mod clipping;
mod convergence;
mod covariance;
mod declination;
mod fixed_wing;
mod ground_effect;
mod imu_faults;
mod initialization;
mod jacobians;
mod mag_frozen;
mod mag_reset;
mod magnetometer;
mod scheduling;
mod turned_by_hand;
