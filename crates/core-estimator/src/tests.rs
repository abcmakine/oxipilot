// SPDX-License-Identifier: BSD-3-Clause
//! Estimator unit tests: numerical verification of the Jacobians and
//! behaviour tests with synthetic (analytic) sensor data. End-to-end
//! verification with realistic physics is in the `sim-runner` tests.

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

// ------------------------------------------------------- Jacobian verification

/// `ξ = Log(X̂·X⁻¹)` and the bias error.
fn error_state(est: &Nav, truth: &Nav) -> [f32; N] {
    let eta = est.group().compose(&truth.group().inverse()).log();
    let mut e = [0.0; N];
    e[..9].copy_from_slice(&eta);
    let (zg, za) = (est.bg - truth.bg, est.ba - truth.ba);
    e[IBG..IBG + 3].copy_from_slice(&zg.to_array());
    e[IBA..IBA + 3].copy_from_slice(&za.to_array());
    e
}

/// Builds an estimate that deviates from the true state by `ξ`: `X̂ = Exp(ξ)·X`.
fn perturbed(truth: &Nav, xi: &[f32; N]) -> Nav {
    let mut tan = [0.0; 9];
    tan.copy_from_slice(&xi[..9]);
    let x: Se23 = Se23::exp(&tan).compose(&truth.group());
    Nav {
        q: Quat::from_mat3(&x.rot),
        v: x.vel,
        p: x.pos,
        bg: truth.bg + Vec3::new(xi[IBG], xi[IBG + 1], xi[IBG + 2]),
        ba: truth.ba + Vec3::new(xi[IBA], xi[IBA + 1], xi[IBA + 2]),
    }
}

#[test]
fn error_dynamics_jacobian_matches_the_numerical_derivative() {
    // Velocity and position far from zero: so the v̂^R̂ and p̂^R̂ terms get tested.
    let truth = Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1),
        v: Vec3::new(3.0, -2.0, 1.0),
        p: Vec3::new(5.0, -3.0, -10.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, 0.05, -0.08),
    };
    let gyro = Vec3::new(0.4, -0.3, 0.2);
    let accel = Vec3::new(0.5, 0.2, -9.0);
    let g = Vec3::new(0.0, 0.0, G);
    let dt = 1e-3;
    let eps = 1e-2;
    for k in 0..N {
        let mut xi0 = [0.0; N];
        xi0[k] = eps;
        let est = perturbed(&truth, &xi0);
        let phi = nav::transition(&est, g, dt);
        let predicted = phi.mul_vec(&xi0);
        // The real sensor (with the real biases) feeds both trajectories.
        let t1 = nav::propagate(&truth, gyro, accel, g, dt);
        let e1 = nav::propagate(&est, gyro, accel, g, dt);
        let measured = error_state(&e1, &t1);
        for i in 0..N {
            // Derivative comparison: (ξ(dt) - ξ0)/dt ≈ A·ξ0.
            let d_measured = (measured[i] - xi0[i]) / dt;
            let d_predicted = (predicted[i] - xi0[i]) / dt;
            let tol = 0.02 + 0.05 * d_predicted.abs();
            assert!(
                (d_measured - d_predicted).abs() < tol,
                "column {k}, row {i}: numerical {d_measured}, analytic {d_predicted}"
            );
        }
    }
}

#[test]
fn gnss_jacobians_match_the_numerical_derivative() {
    let truth = Nav {
        q: Quat::from_euler(-0.2, 0.1, 2.0),
        v: Vec3::new(4.0, 1.0, -0.5),
        p: Vec3::new(20.0, -8.0, -15.0),
        ..Nav::ZERO
    };
    let eps = 1e-3;
    for k in 0..9 {
        let mut xi = [0.0; N];
        xi[k] = eps;
        let est = perturbed(&truth, &xi);
        let rp = est.p - truth.p;
        let rv = est.v - truth.v;
        for i in 0..3 {
            let hp = dot(&pos_row(&est, i), &xi);
            let hv = dot(&vel_row(&est, i), &xi);
            assert!((rp.to_array()[i] - hp).abs() < 2e-4, "position k={k} i={i}");
            assert!((rv.to_array()[i] - hv).abs() < 2e-4, "velocity k={k} i={i}");
        }
    }
}

// -------------------------------------------------------------- initialization

#[test]
fn starts_when_still_with_correct_tilt_and_yaw() {
    let q = Quat::from_euler(0.1, -0.05, 1.0);
    let mut sc = Scenario::new(q, Vec3::new(0.004, -0.003, 0.002), Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 150);
    assert!(
        !est.is_initialized(),
        "must not start before the window fills"
    );
    sc.run(&mut est, 100);
    assert!(est.is_initialized());
    assert!(
        heading_error(&est, &sc.truth) < 2e-3,
        "{}",
        heading_error(&est, &sc.truth)
    );
    assert!((est.nav.bg - sc.truth.bg).max_abs() < 1e-5);
    let f = est.state(sc.t()).flags;
    assert!(f.attitude_valid && f.heading_valid && f.initialized);
}

#[test]
fn does_not_start_while_moving() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    for _ in 0..1000 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 1.0), Vec3::ZERO);
    }
    assert!(!est.is_initialized());
    assert!(!est.state(sc.t()).flags.supports_attitude_control());
}

#[test]
fn initialization_without_a_magnetometer_has_invalid_heading_and_valid_tilt() {
    let mut est = Estimator::new(cfg());
    for k in 0..300u64 {
        let t = Timestamp::from_micros(k * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
    }
    let f = est.state(Timestamp::from_micros(300_000)).flags;
    assert!(f.initialized && f.attitude_valid);
    assert!(!f.heading_valid);
    assert!(!f.horizontal_position_valid && !f.vertical_valid);
}

/// The yaw of the estimate, rad.
fn est_yaw(est: &Estimator) -> f32 {
    est.nav.q.to_euler().z
}

/// A board on the bench without a compass: still, a small tilt, a gyro
/// bias, sensor noise, the barometer, no GNSS, on the ground.
fn no_compass_bench(yaw_true: f32) -> (Scenario, Estimator) {
    let q = Quat::from_euler(0.04, -0.03, yaw_true);
    let bg = Vec3::new(0.004, -0.003, 0.002);
    let ba = Vec3::new(0.05, -0.04, 0.08);
    let mut sc = Scenario::new(q, bg, ba, true);
    sc.mag_off = true;
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    (sc, est)
}

#[test]
fn without_a_compass_the_yaw_starts_at_zero_and_only_the_gyro_moves_it() {
    // Bench, 2026-11-27: each boot of a board without a compass reported
    // another yaw. PX4's EKF2 starts at a yaw of about zero and, with no
    // heading source, only integrates the gyro.
    for yaw_true in [-2.5, 0.0, 1.3] {
        let (mut sc, mut est) = no_compass_bench(yaw_true);
        sc.run(&mut est, 300);
        assert!(est.is_initialized());
        let start = est_yaw(&est);
        assert!(start.abs() < 1e-3, "start yaw {start}");
        // What the gyro alone turns the yaw by: the rest of the gyro bias
        // the start window's mean left (the vehicle does not turn; at this
        // tilt the body z is the world z within 0.1 %).
        let mut by_gyro = 0.0;
        #[allow(clippy::cast_precision_loss, reason = "test constant")]
        let dt = DT_US as f32 * 1e-6;
        for k in 1..=60_000u32 {
            by_gyro += (sc.truth.bg.z - est.nav.bg.z) * dt;
            let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
            if k % 1000 == 0 {
                // Beyond the gyro, nothing turns it: the barometer, the
                // zero-velocity and fixed-position pseudo-measurements
                // turned it by 0.05 rad in 60 s and 0.15 rad in 100 s
                // before (2026-11-27).
                let other = wrap_pi(est_yaw(&est) - start) - by_gyro;
                assert!(
                    other.abs() < 0.003,
                    "yaw {} from {start}, {by_gyro} of it the gyro's, at {} s",
                    est_yaw(&est),
                    k / 1000
                );
            }
        }
        // The gyro's own part stays small.
        assert!(by_gyro.abs() < 0.05, "{by_gyro}");
        let f = est.state(sc.t()).flags;
        assert!(f.attitude_valid && !f.heading_valid);
        assert!(!est.yaw_aligned());
    }
}

#[test]
fn a_compass_at_the_start_aligns_the_yaw_at_once() {
    let q = Quat::from_euler(0.02, -0.01, 2.0);
    let mut sc = Scenario::new(q, Vec3::ZERO, Vec3::ZERO, false);
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 300);
    assert!(est.yaw_aligned());
    assert!(est.state(sc.t()).flags.heading_valid);
    assert!(heading_error(&est, &sc.truth) < 2e-3);
}

#[test]
fn a_compass_that_starts_late_resets_the_yaw_to_its_heading_and_aligns_it() {
    let (mut sc, mut est) = no_compass_bench(1.3);
    sc.run(&mut est, 5000);
    assert!(est.is_initialized() && !est.yaw_aligned());
    assert!(est_yaw(&est).abs() < 0.01);
    sc.mag_off = false;
    let mut reset = None;
    for _ in 0..20 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.heading_reset {
            reset = Some(rep.heading_delta_rad);
        }
    }
    // The core turns its held heading by the reported change.
    let d = reset.expect("the first compass sample resets the yaw");
    assert!((d - 1.3).abs() < 0.05, "change {d}");
    assert!(est.yaw_aligned());
    assert!(est.state(sc.t()).flags.heading_valid);
    assert!(
        wrap_pi(est_yaw(&est) - 1.3).abs() < 0.05,
        "{}",
        est_yaw(&est)
    );
}

#[test]
fn without_a_compass_gnss_at_rest_does_not_turn_the_heading() {
    let q = Quat::from_euler(0.03, 0.02, 0.9);
    let mut sc = Scenario::new(q, Vec3::new(0.003, 0.002, -0.001), Vec3::ZERO, true);
    sc.mag_off = true;
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    sc.run(&mut est, 2000);
    let start = est_yaw(&est);
    sc.run(&mut est, 30_000);
    // The gyro bias left after the start window is under 1e-3 rad/s here.
    assert!(wrap_pi(est_yaw(&est) - start).abs() < 0.03);
    assert!(!est.yaw_aligned());
    let f = est.state(sc.t()).flags;
    assert!(f.horizontal_position_valid && !f.heading_valid);
}

#[test]
fn without_a_compass_gnss_in_motion_corrects_the_heading_but_does_not_align_it() {
    // PX4's EKF2: GNSS aiding while moving makes the heading observable
    // (it is corrected), but only a heading source, or its yaw estimator
    // (GNSS velocity against the IMU, not here), sets `yaw_align`; the
    // position modes stay unavailable.
    let q = Quat::from_euler(0.0, 0.0, 0.9);
    let mut sc = Scenario::new(q, Vec3::ZERO, Vec3::ZERO, false);
    sc.mag_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    assert!(est.is_initialized() && !est.yaw_aligned());
    for k in 0..20_000u32 {
        // Accelerate north and west in turn, then back (enough not to
        // look still): a heading error shows in the GNSS velocity.
        let a = match (k / 1000) % 4 {
            0 => Vec3::new(3.0, 0.0, 0.0),
            1 => Vec3::new(0.0, -3.0, 0.0),
            2 => Vec3::new(-3.0, 0.0, 0.0),
            _ => Vec3::new(0.0, 3.0, 0.0),
        };
        let _ = sc.step(&mut est, Vec3::ZERO, a);
    }
    let err = heading_error(&est, &sc.truth);
    assert!(err < 0.1, "heading error {err}");
    assert!(!est.yaw_aligned());
    let f = est.state(sc.t()).flags;
    assert!(!f.heading_valid && !f.supports_position_control());
    assert!(f.horizontal_position_valid);
}

// -------------------------------------------------------- convergence, health

#[test]
fn bias_converges_and_covariance_stays_healthy_over_a_long_still_run() {
    let bg = Vec3::new(0.006, -0.004, 0.003);
    let ba = Vec3::new(0.05, -0.04, 0.08);
    let mut sc = Scenario::new(Quat::from_euler(0.02, 0.03, -0.7), bg, ba, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 60_000);
    assert!(est.is_initialized());
    let e = est.nav.bg - bg;
    assert!(e.max_abs() < 1e-3, "gyro bias error {e:?}");
    // While still, only the vertical accelerometer bias is observable (the horizontal component
    // cannot be told apart from tilt).
    assert!((est.nav.ba.z - ba.z).abs() < 0.03, "{:?}", est.nav.ba);
    assert!(heading_error(&est, &sc.truth) < 0.02);
    assert!(
        est.nav.p.max_abs() < 1.0 && est.nav.v.max_abs() < 0.2,
        "{:?} {:?} {}",
        est.nav.p,
        est.nav.v,
        est.baro_bias_m()
    );
    let p = est.covariance();
    assert_eq!(p.asymmetry(), 0.0, "covariance is not symmetric");
    assert!(
        p.cholesky().is_some(),
        "covariance is not positive definite"
    );
    let f = est.state(sc.t()).flags;
    assert!(f.supports_position_control() && f.heading_valid);
}

#[test]
fn tracks_constant_acceleration_motion() {
    let mut sc = Scenario::new(
        Quat::IDENTITY,
        Vec3::new(0.003, 0.0, -0.002),
        Vec3::ZERO,
        true,
    );
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // 1 m/s² acceleration to the north for 10 s and slow yaw rotation.
    for _ in 0..10_000 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 0.2), Vec3::new(1.0, 0.0, 0.0));
    }
    assert!(
        (est.nav.v - sc.truth.v).max_abs() < 0.3,
        "{:?} vs {:?}",
        est.nav.v,
        sc.truth.v
    );
    assert!((est.nav.p - sc.truth.p).max_abs() < 1.5);
    assert!(heading_error(&est, &sc.truth) < 0.03);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn nan_sample_does_not_enter_the_filter() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 1000);
    let once = est.nav;
    let t = Timestamp::from_micros(1_000_500);
    let imu = [ImuSample {
        t,
        id: SensorId(0),
        gyro_rps: Vec3::new(f32::NAN, 0.0, 0.0),
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [MagSample {
        t,
        id: SensorId(0),
        field_gauss: Vec3::new(f32::NAN, 0.0, 0.0),
    }];
    let baro = [BaroSample {
        t,
        id: SensorId(0),
        pressure_pa: f32::NAN,
        temp_c: 25.0,
    }];
    let mut fix = sc.gnss(t, Vec3::ZERO, Vec3::ZERO);
    fix.vel_ned_mps.x = f32::INFINITY;
    let gnss = [fix];
    let input = Inputs {
        imu: &imu,
        mag: &mag,
        baro: &baro,
        gnss: &gnss,
        ..Inputs::empty()
    };
    let rep = est.update(t, &input);
    assert!(!rep.diverged);
    assert_eq!(est.nav, once, "an invalid sample changed the state");
    assert!(est.state(t).is_finite());
}

#[test]
fn corrupt_covariance_reports_divergence_and_resets() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 1000);
    assert!(est.is_initialized());
    let _ = est.cov.set(IV, IP, f32::NAN);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert!(rep.diverged);
    assert!(!est.is_initialized(), "a diverging filter must be reset");
    let s = est.state(sc.t());
    assert!(s.is_finite());
    assert!(!s.flags.supports_attitude_control());
    // It starts again because it stays still.
    sc.run(&mut est, 500);
    assert!(est.is_initialized());
}

#[test]
fn position_resets_when_gnss_is_rejected_continuously() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // The GNSS solution suddenly jumps 1 km (e.g. spoofed signal or receiver fault).
    sc.gnss_offset = Vec3::new(1000.0, 0.0, 0.0);
    let mut divergences = 0;
    for _ in 0..6900 {
        divergences += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).diverged);
    }
    assert_eq!(divergences, 0, "must not reset before 7 s have passed");
    assert!(est.nav.p.x.abs() < 5.0, "the gate must reject the jump");
    // ADR-0037: the velocity still fuses, so the position stays valid on
    // it (PX4) while the jump is refused.
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    let mut delta = None;
    for _ in 0..300 {
        let before = est.nav.p;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        divergences += u32::from(rep.diverged);
        if let Some(d) = rep.pos_reset_ned_m {
            // The reported delta is the jump itself (F3: the caller shifts
            // its setpoints by it), within the step's own prediction.
            let moved = est.nav.p - before;
            assert!((moved - d).max_abs() < 0.05, "{d:?} vs {moved:?}");
            delta = Some(d);
        }
    }
    assert_eq!(divergences, 1);
    assert!(
        delta.is_some_and(|d| (d.x - 1000.0).abs() < 5.0),
        "{delta:?}"
    );
    assert!((est.nav.p.x - 1000.0).abs() < 3.0);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_2d_fix_reset_keeps_the_height_and_its_uncertainty() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // The receiver drops to 2D and jumps 1 km north; its altitude field
    // (meaningless in 2D) is 50 m off.
    sc.gnss_2d = true;
    sc.gnss_offset = Vec3::new(1000.0, 0.0, -50.0);
    let mut reset = false;
    for _ in 0..7300 {
        let pz_before = est.covariance().get(IP + 2, IP + 2);
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.pos_reset_ned_m.is_some() {
            reset = true;
            let pz = est.covariance().get(IP + 2, IP + 2);
            let (Some(a), Some(b)) = (pz_before, pz) else {
                panic!("no covariance");
            };
            assert!((b - a).abs() <= 0.1 * a, "{a} -> {b}");
        }
    }
    assert!(reset, "the horizontal position was reset");
    assert!((est.nav.p.x - 1000.0).abs() < 3.0);
    assert!(est.nav.p.z.abs() < 1.0, "height kept: {}", est.nav.p.z);
    assert!(est.nav.v.z.abs() < 0.5);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_refused_position_is_flown_on_the_fused_velocity_with_a_growing_uncertainty() {
    // ADR-0037 (PX4 EKF2): a GNSS jump the gate refuses while its velocity
    // still fuses keeps the position valid; its uncertainty grows honestly.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    let before = est.horizontal_pos_var();
    sc.gnss_offset = Vec3::new(15.0, 0.0, 0.0);
    for _ in 0..6000 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(!rep.diverged, "no reset within the reset time");
        let f = est.state(sc.t()).flags;
        assert!(f.horizontal_position_valid && f.horizontal_velocity_valid);
    }
    assert!(est.nav.p.x.abs() < 3.0, "the jump is not followed");
    assert!(
        est.horizontal_pos_var() > before,
        "{} vs {before}",
        est.horizontal_pos_var()
    );
}

#[test]
fn without_any_gnss_the_position_is_valid_for_the_dead_reckoning_time_only() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.gnss_off = true;
    // The last fix was at most 0.1 s before; 4.8 s later still valid.
    sc.run(&mut est, 4800);
    let f = est.state(sc.t()).flags;
    assert!(f.horizontal_position_valid && f.horizontal_velocity_valid);
    sc.run(&mut est, 400);
    let f = est.state(sc.t()).flags;
    assert!(!f.horizontal_position_valid && !f.horizontal_velocity_valid);
    // A fix that fuses again makes it valid at once.
    sc.gnss_off = false;
    sc.run(&mut est, 300);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
}

#[test]
fn a_receiver_whose_position_and_velocity_are_both_refused_ends_the_dead_reckoning_in_a_second() {
    // Not silence: the estimate contradicts a receiver that keeps
    // reporting (a wrong heading), so it is not flown on for 5 s.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.gnss_offset = Vec3::new(40.0, 0.0, 0.0);
    sc.gnss_vel_offset = Vec3::new(5.0, 0.0, 0.0);
    sc.run(&mut est, 800);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    sc.run(&mut est, 1000);
    let f = est.state(sc.t()).flags;
    assert!(!f.horizontal_position_valid && !f.horizontal_velocity_valid);
}

#[test]
fn the_position_uncertainty_check_has_hysteresis() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    let set_sd = |est: &mut Estimator, sd: f32| {
        let _ = est.cov.set(IP, IP, 0.5 * sd * sd);
        let _ = est.cov.set(IP + 1, IP + 1, 0.5 * sd * sd);
    };
    // Steps without a fix (k is not a multiple of 100 here).
    let step = |sc: &mut Scenario, est: &mut Estimator| {
        while sc.k.is_multiple_of(100) {
            let _ = sc.step(est, Vec3::ZERO, Vec3::ZERO);
        }
        let _ = sc.step(est, Vec3::ZERO, Vec3::ZERO);
        est.state(sc.t()).flags.horizontal_position_valid
    };
    set_sd(&mut est, 6.0);
    assert!(
        step(&mut sc, &mut est),
        "6 m is kept once valid (7.5 m limit)"
    );
    set_sd(&mut est, 8.0);
    assert!(!step(&mut sc, &mut est), "8 m is beyond the keep limit");
    set_sd(&mut est, 4.0);
    assert!(!step(&mut sc, &mut est), "4 m does not make it valid again");
    set_sd(&mut est, 2.0);
    assert!(step(&mut sc, &mut est), "under 3 m it is valid again");
}

#[test]
fn same_input_same_estimate() {
    let run_once = || {
        let mut sc = Scenario::new(
            Quat::from_euler(0.1, 0.0, 0.5),
            Vec3::splat(0.003),
            Vec3::ZERO,
            true,
        );
        let mut est = Estimator::new(cfg());
        sc.run(&mut est, 3000);
        est.state(sc.t())
    };
    assert_eq!(run_once(), run_once());
}

#[test]
fn global_position_conversion_is_consistent() {
    let o = Origin::new(LAT0, LON0, ALT0);
    let sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let p = Vec3::new(123.4, -56.7, -8.9);
    let f = sc.gnss(Timestamp::ZERO, p, Vec3::ZERO);
    let back = o.to_ned(f.lat_1e7, f.lon_1e7, f.alt_mm);
    assert!((back - p).max_abs() < 0.02, "{back:?}");
    // Longitude wrap at ±180°.
    let o = Origin::new(0, 1_799_999_000, 0);
    let e = o.to_ned(0, -1_799_999_000, 0).y;
    assert!(e > 0.0 && e < 30.0, "{e}");
}

#[test]
fn numerical_jacobian_matches_the_analytic_velocity_row() {
    use core_math::QuatExt;
    let nav = Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1).normalize(),
        v: Vec3::new(2.0, -1.0, 0.5),
        p: Vec3::new(10.0, -4.0, -3.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, -0.05, 0.02),
    };
    let num = numeric_rows(&nav, |x| x.v.to_array());
    for (i, row) in num.iter().enumerate() {
        let analytic = vel_row(&nav, i);
        for j in 0..N {
            assert!(
                (row[j] - analytic[j]).abs() < 5e-3,
                "row {i} column {j}: {} / {}",
                row[j],
                analytic[j]
            );
        }
    }
}

#[test]
fn a_disturbed_magnetometer_is_rejected_and_does_not_turn_the_heading() {
    // Roadmap D2: "rejected when inconsistent". A field turned by 60
    // degrees for 2 s (a power lead or steel next to the compass) is
    // refused by the innovation gate; the heading follows the gyro and no
    // reset happens before the 5 s limit.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    sc.mag_disturbance = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.05));
    let mut resets = 0;
    for _ in 0..2000 {
        resets += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
    }
    assert_eq!(resets, 0);
    assert!(
        heading_error(&est, &sc.truth) < 0.05,
        "heading moved to the disturbance: {}",
        heading_error(&est, &sc.truth)
    );
    // The field is clean again: nothing to undo.
    sc.mag_disturbance = Quat::IDENTITY;
    sc.run(&mut est, 2000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    assert!(est.state(sc.t()).flags.heading_valid);
}

#[test]
fn a_non_finite_or_zero_magnetometer_reading_does_not_enter_the_filter() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    for bad in [
        Vec3::new(f32::NAN, 0.0, 0.3),
        Vec3::ZERO,
        Vec3::new(f32::INFINITY, 0.0, 0.0),
    ] {
        sc.mag_override = Some(bad);
        for _ in 0..500 {
            assert!(!sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
        }
    }
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    assert!(heading_error(&est, &sc.truth) < 0.05);
}

#[test]
fn heading_resets_when_the_magnetometer_is_rejected_continuously() {
    use core_math::QuatExt;
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    // Heading is off by 90° (e.g. wrong initialization next to an iron structure before takeoff).
    // On the ground: with GNSS, a reset needs the vehicle at rest there.
    est.set_ground_hint(true);
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.57))
        .compose(est.nav.q)
        .normalize();
    let mut resets = 0;
    for _ in 0..4900 {
        resets += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
    }
    assert_eq!(resets, 0, "must not reset before 5 s have passed");
    assert!(
        heading_error(&est, &sc.truth) > 1.0,
        "the gate cannot correct a large error"
    );
    for _ in 0..300 {
        let before = est.nav.q.to_euler().z;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        resets += u32::from(rep.heading_reset);
        if rep.heading_reset {
            // The reported change is the yaw's own (about -90 degrees here),
            // within the gyro's drift over one step.
            let moved = wrap_pi(est.nav.q.to_euler().z - before);
            assert!((moved - rep.heading_delta_rad).abs() < 0.01, "{moved}");
            assert!((rep.heading_delta_rad + 1.57).abs() < 0.2);
        } else {
            assert!(rep.heading_delta_rad == 0.0);
        }
    }
    assert_eq!(resets, 1);
    assert!(
        heading_error(&est, &sc.truth) < 0.1,
        "heading {}",
        heading_error(&est, &sc.truth)
    );
    assert!(est.covariance().cholesky().is_some());
    assert!(est.state(sc.t()).flags.supports_attitude_control());
}

#[test]
fn gyro_saturation_invalidates_attitude_then_it_converges_again() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    // Clipped for 20 ms (e.g. a hard impact): the driver says so.
    for _ in 0..20 {
        let t = sc.t();
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::new(34.9, 0.0, 0.0),
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: true,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        sc.k += 1;
    }
    let f = est.state(sc.t()).flags;
    assert!(
        !f.attitude_valid,
        "attitude must not stay valid after saturation"
    );
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    // It converges again with normal measurements.
    sc.run(&mut est, 10_000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    assert!(heading_error(&est, &sc.truth) < 0.05);
}

/// One still, level IMU sample stamped `stamp_us`, given to the filter in
/// the step at `step_us`.
fn still_sample(est: &mut Estimator, step_us: u64, stamp_us: u64) {
    let imu = [ImuSample {
        t: Timestamp::from_micros(stamp_us),
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let _ = est.update(Timestamp::from_micros(step_us), &Inputs::with_imu(&imu));
}

#[test]
fn a_silent_imu_is_silent_after_50_ms_and_its_attitude_stale_after_a_second() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    assert!(est.imu_silent(sc.t()), "never seen is silent");
    sc.run(&mut est, 5000);
    let last = sc.k - 1;
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    assert!(!est.imu_silent(sc.t()));
    // The steps go on, the samples do not: silent past the gap the filter
    // integrates sample by sample (50 ms); the attitude is the last one,
    // valid until it is a second old (PX4's stale attitude), not after.
    let before = est.nav;
    for k in 1..=1100u64 {
        let t = Timestamp::from_micros((last + k) * DT_US);
        let _ = est.update(t, &Inputs::empty());
        let f = est.state(t).flags;
        assert_eq!(f.attitude_valid, k <= 1000, "{k} ms after the last sample");
        assert_eq!(est.imu_silent(t), k > 50);
        assert_eq!(est.imu_age_us(t), i64::try_from(k * DT_US).unwrap_or(0));
    }
    assert_eq!(est.nav.q, before.q, "silence turns nothing");
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_short_gap_at_rest_keeps_the_attitude_and_a_long_one_does_not() {
    let gap = |ms: u64| {
        let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
        let mut est = Estimator::new(cfg());
        sc.run(&mut est, 5000);
        assert!(est.state(sc.t()).flags.supports_attitude_control());
        sc.k += ms;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(!rep.diverged);
        assert!(!est.imu_silent(sc.t()), "the sensor answers again");
        assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
        (est, sc)
    };
    // A gap the filter integrates across (40 ms), and gaps at rest up to
    // about 350 ms: what they may hide (5 deg/s for their length) leaves
    // the tilt within its limit. The flight goes on.
    for ms in [40, 60, 100, 150, 300] {
        let (est, sc) = gap(ms);
        assert!(
            est.state(sc.t()).flags.supports_attitude_control(),
            "{ms} ms"
        );
    }
    // Close to half a second may hide more than the limit: not valid, and
    // the filter's own check brings it back, on measurements.
    let (mut est, mut sc) = gap(450);
    assert!(!est.state(sc.t()).flags.attitude_valid);
    sc.run(&mut est, 10_000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
}

/// A vehicle flying a level circle at 5 m/s, turning at `w0` rad/s, loses
/// its IMU samples for `gap_ms` while its rate goes linearly to `w1`, then
/// flies on at `w1`. Returns whether the attitude is valid on the first
/// sample after the gap, and how many ms it then takes to be valid again.
fn gap_in_a_turn(w0: f32, w1: f32, gap_ms: u64) -> (bool, Option<u64>) {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.truth.v = Vec3::new(5.0, 0.0, 0.0);
    let circ = |sc: &Scenario, w: f32| Vec3::new(-w * sc.truth.v.y, w * sc.truth.v.x, 0.0);
    for _ in 0..10_000 {
        let a = circ(&sc, w0);
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w0), a);
    }
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    for i in 0..gap_ms {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let w = w0 + (w1 - w0) * (i as f32 + 0.5) / gap_ms as f32;
        let a = circ(&sc, w);
        sc.skip(Vec3::new(0.0, 0.0, w), a, 1);
    }
    let a = circ(&sc, w1);
    let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w1), a);
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    let valid = est.state(sc.t()).flags.attitude_valid;
    if valid {
        return (true, Some(0));
    }
    for k in 1..30_000u64 {
        let a = circ(&sc, w1);
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w1), a);
        if est.state(sc.t()).flags.supports_attitude_control() {
            return (false, Some(k));
        }
    }
    (false, None)
}

#[test]
fn in_a_turn_a_gap_costs_what_the_change_of_rate_in_it_may_hide() {
    // A steady turn: the gap is turned through at the measured rate, and
    // only the margin counts, as at rest.
    assert_eq!(gap_in_a_turn(1.0, 1.0, 60), (true, Some(0)));
    assert_eq!(gap_in_a_turn(1.0, 1.0, 300), (true, Some(0)));
    // The rate changed by 1 rad/s across 100 ms: half of it, plus the
    // margin, over the gap is more than the tilt's limit.
    assert!(!gap_in_a_turn(0.0, 1.0, 100).0);
}

#[test]
fn after_a_long_gap_in_a_turn_the_attitude_is_back_within_a_quarter_second() {
    // In motion (5 m/s on a circle), the measurements bring the attitude
    // back; the longest of these took about 100 ms when written (DL267).
    for (w0, w1, ms) in [
        (1.0, 1.0, 500),
        (1.0, 1.0, 900),
        (0.0, 1.0, 300),
        (0.0, 1.0, 900),
        (1.0, 0.0, 600),
    ] {
        let (valid, back) = gap_in_a_turn(w0, w1, ms);
        assert!(!valid, "{w0} -> {w1} rad/s over {ms} ms");
        let back = back.expect("it comes back");
        assert!(back <= 250, "{w0} -> {w1} rad/s over {ms} ms: {back} ms");
    }
}

#[test]
fn a_sample_stamped_in_the_future_is_refused_and_does_not_mute_the_imu() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let now = sc.k * DT_US;
    let before = est.nav;
    // Stamped ten seconds ahead of the step that brings it.
    still_sample(&mut est, now, now + 10_000_000);
    assert_eq!(est.nav, before, "the future sample did not enter");
    assert_eq!(est.imu_future_stamps(), 1, "and it is counted");
    // The samples after it are taken as before: the attitude stays valid
    // and the filter keeps integrating (a turn shows).
    sc.k += 1;
    for _ in 0..200 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 0.5), Vec3::ZERO);
    }
    let t = sc.t();
    assert!(!est.imu_silent(t));
    assert!(est.state(t).flags.supports_attitude_control());
    assert!(heading_error(&est, &sc.truth) < 0.02);
}

#[test]
fn a_stamp_that_does_not_advance_is_not_a_sign_of_life() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let last = (sc.k - 1) * DT_US;
    // A driver that repeats its last sample for ever: silent after 50 ms,
    // and its attitude stale after a second, as with no sample at all.
    for k in 1..=1001u64 {
        still_sample(&mut est, last + k * DT_US, last);
        let t = Timestamp::from_micros(last + k * DT_US);
        assert_eq!(est.imu_silent(t), k > 50);
    }
    let t = Timestamp::from_micros(last + 1001 * DT_US);
    assert!(!est.state(t).flags.attitude_valid);
}

#[test]
fn a_restart_of_the_filter_does_not_forget_when_the_imu_answered() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let _ = est.cov.set(0, 0, f32::NAN);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert!(rep.diverged);
    assert!(!est.imu_silent(sc.t()), "the sensor did not go silent");
    assert!(!est.state(sc.t()).flags.attitude_valid);
}

fn some_nav() -> Nav {
    Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1),
        v: Vec3::new(4.0, -1.5, 0.7),
        p: Vec3::new(120.0, -35.0, -18.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.05, 0.0, -0.03),
    }
}

/// A full, symmetric, positive covariance with every entry non-zero.
fn dense_cov() -> nav::Cov {
    let mut p = nav::Cov::ZERO;
    for i in 0..N {
        for j in 0..N {
            #[allow(clippy::cast_precision_loss, reason = "small indices")]
            let v = 0.01 * ((i * 7 + j * 3) % 11) as f32 + if i == j { 1.0 } else { 0.0 };
            p.m[i][j] = v;
            p.m[j][i] = v;
        }
    }
    p
}

#[test]
fn block_sparse_covariance_prediction_equals_the_dense_product() {
    let x = some_nav();
    let g = Vec3::new(0.0, 0.0, 9.806_65);
    let p = dense_cov();
    for dt in [0.001, 0.004, 0.02] {
        let phi = nav::transition(&x, g, dt);
        let dense = phi.mul_mat(&p).mul_transpose(&phi);
        let sparse = nav::propagate_cov(&p, &nav::transition_blocks(&x, g, dt));
        for i in 0..N {
            for j in 0..N {
                let (a, b) = (dense.m[i][j], sparse.m[i][j]);
                assert!(
                    (a - b).abs() <= 1e-5 * (1.0 + a.abs()),
                    "dt {dt} [{i}][{j}] {a} vs {b}"
                );
            }
        }
    }
}

#[test]
fn in_place_process_noise_equals_the_dense_q() {
    let x = some_nav();
    let (qg, qa, qbg, qba, dt) = (3e-6, 2e-4, 1e-10, 4e-8, 0.001);
    let mut p = dense_cov();
    let expected = p + nav::process_noise(&x, qg, qa, qbg, qba, dt);
    nav::add_process_noise(&mut p, &x, qg, qa, qbg, qba, dt);
    for i in 0..N {
        for j in 0..N {
            let (a, b) = (expected.m[i][j], p.m[i][j]);
            assert!(
                (a - b).abs() <= 1e-6 * (1.0 + a.abs()),
                "[{i}][{j}] {a} vs {b}"
            );
        }
    }
}

// ------------------------------------------------ rate split (ADR-0012)

/// Same accelerating, turning flight with the covariance predicted every
/// sample and every fourth: the decimated filter tracks as well and its
/// covariance stays within a few percent of the per-sample one.
#[test]
fn covariance_every_fourth_sample_matches_every_sample() {
    let run = |k: u8| {
        let mut sc = Scenario::new(
            Quat::IDENTITY,
            Vec3::new(0.003, 0.0, -0.002),
            Vec3::ZERO,
            true,
        );
        let mut est = Estimator::new(EstimatorConfig {
            cov_every_n_imu: k,
            ..cfg()
        });
        sc.run(&mut est, 5000);
        for _ in 0..10_000 {
            let _ = sc.step(
                &mut est,
                Vec3::new(0.1, -0.05, 0.2),
                Vec3::new(1.0, 0.3, 0.0),
            );
        }
        (est, sc)
    };
    let (one, _) = run(1);
    let (four, sc) = run(4);
    assert!((four.nav.v - sc.truth.v).max_abs() < 0.3);
    assert!(heading_error(&four, &sc.truth) < 0.03);
    let (d1, d4) = (one.covariance().diagonal(), four.covariance().diagonal());
    for i in 0..N {
        let rel = (d4[i] - d1[i]).abs() / d1[i].max(1e-12);
        assert!(rel < 0.05, "state {i}: {} vs {}", d4[i], d1[i]);
    }
    assert!(four.covariance().cholesky().is_some());
}

/// The analytic drag rows equal the numeric derivative of the prediction,
/// in a tilted, turned, moving state with biases.
#[test]
fn drag_jacobian_matches_the_numeric_derivative() {
    let nav = Nav {
        q: Quat::from_euler(0.2, -0.15, 1.1),
        v: Vec3::new(4.0, -2.0, 0.5),
        p: Vec3::new(10.0, 5.0, -20.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, -0.05, 0.02),
    };
    let k = 0.35;
    let num = numeric_rows(&nav, |x| drag_prediction(x, k));
    let analytic = drag_rows(&nav, k);
    for (a, n) in analytic.iter().zip(num.iter()) {
        for j in 0..N {
            assert!(
                (a[j] - n[j]).abs() < 2e-2,
                "column {j}: {} vs {}",
                a[j],
                n[j]
            );
        }
    }
}

/// Waiting real measurements as a weight: a fix counts 2 (position, then
/// velocity), a barometer or magnetometer sample 1. One fusion lowers the
/// weight by exactly 1.
fn waiting_weight(est: &Estimator) -> i32 {
    let p = &est.pending;
    2 * i32::from(p.gnss_pos.is_some())
        + i32::from(p.gnss_vel.is_some())
        + i32::from(p.baro_m.is_some())
        + i32::from(p.mag.is_some())
}

#[test]
fn sources_that_arrive_together_fuse_one_per_step() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 400);
    assert!(est.is_initialized());
    let mut most_waiting = 0;
    for _ in 0..1000 {
        let k = sc.k;
        let before = if k.is_multiple_of(100) {
            2
        } else {
            2 * i32::from(est.pending.gnss_pos.is_some())
                + i32::from(est.pending.gnss_vel.is_some())
        } + i32::from(k.is_multiple_of(20) || est.pending.baro_m.is_some())
            + i32::from(k.is_multiple_of(10) || est.pending.mag.is_some());
        let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        let fused = before - waiting_weight(&est);
        assert!((0..=1).contains(&fused), "step {k}: {fused} fusions");
        most_waiting = most_waiting.max(waiting_weight(&est));
    }
    // Fix, barometer and magnetometer arrive together every 100 steps.
    assert!(most_waiting >= 3, "the sources never had to wait");
}

#[test]
fn a_waiting_source_is_served_within_a_few_steps() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 401);
    // Step 400 brought a fix, a barometer and a magnetometer sample. Up
    // to step 409 nothing new arrives: all of it must be fused by then
    // (four fusions, the pseudo-measurements' turn and a prediction).
    assert!(waiting_weight(&est) >= 3);
    sc.run(&mut est, 9);
    assert_eq!(waiting_weight(&est), 0);
}

#[test]
fn fusions_do_not_starve_the_covariance_prediction() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let cfg = cfg();
    let mut est = Estimator::new(cfg);
    sc.run(&mut est, 400);
    for _ in 0..2000 {
        let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(est.cov_n < cfg.cov_every_n_imu * 2);
    }
}

/// Still and level, IMU only (no GNSS, no compass: a nano on the floor),
/// the ground hint on; the gyro reads `gyro` in the first `k` of `n`
/// samples, with the driver's clip flag `clipped` on them.
fn on_the_floor(est: &mut Estimator, t0: &mut u64, n: u64, k: u64, gyro: Vec3, clipped: bool) {
    for i in 0..n {
        let t = Timestamp::from_micros(*t0 * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: if i < k { gyro } else { Vec3::ZERO },
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: i < k && clipped,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        *t0 += 1;
    }
}

#[test]
fn a_gyro_clipped_at_its_full_scale_is_saturation_not_a_rotation() {
    // The largest reading of a gyro at +-2000 deg/s (BMI088, ICM-42688-P):
    // 32767 LSB at 16.384 LSB per deg/s, under the old 35 rad/s threshold:
    // only the driver can tell it clipped.
    let clipped = f32::from(i16::MAX) / 16.384 * core::f32::consts::PI / 180.0;
    assert!(clipped < 35.0);
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    let mut t0 = 0;
    on_the_floor(&mut est, &mut t0, 5000, 0, Vec3::ZERO, false);
    assert!(
        est.state(Timestamp::from_micros(t0 * DT_US))
            .flags
            .attitude_valid
    );
    // 10 ms at full scale in pitch (a leg striking the floor): the true
    // rotation is unknown, not 20 degrees.
    on_the_floor(
        &mut est,
        &mut t0,
        10,
        10,
        Vec3::new(0.0, clipped, 0.0),
        true,
    );
    let t = Timestamp::from_micros(t0 * DT_US);
    assert!(
        !est.state(t).flags.attitude_valid,
        "a clipped gyro must not leave the attitude valid"
    );
    // Still on the floor, the tilt is found again within seconds.
    on_the_floor(&mut est, &mut t0, 3000, 0, Vec3::ZERO, false);
    let t = Timestamp::from_micros(t0 * DT_US);
    let pitch = est.nav.q.to_euler().y;
    assert!(est.state(t).flags.attitude_valid);
    assert!(pitch.abs() < 0.02, "pitch {pitch} rad after 3 s still");
}

/// `n` samples still on the floor, the accelerometer reading `accel` with
/// the driver's clip flag `clipped`.
fn floor_accel(est: &mut Estimator, t0: &mut u64, n: u64, accel: Vec3, clipped: bool) {
    for _ in 0..n {
        let t = Timestamp::from_micros(*t0 * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: accel,
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: clipped,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        *t0 += 1;
    }
}

#[test]
fn a_clipped_accelerometer_sample_is_trusted_less_and_is_not_still() {
    // A hard touchdown: 10 ms at the full scale of a 16 g part. The same
    // samples unflagged (a wider part that did not clip) are believed.
    let run = |clipped: bool| {
        let mut est = Estimator::new(cfg());
        est.set_ground_hint(true);
        let mut t0 = 0;
        floor_accel(&mut est, &mut t0, 5000, Vec3::new(0.0, 0.0, -G), false);
        est.flush_cov();
        let before = est.covariance().get(IV + 2, IV + 2).unwrap_or(0.0);
        floor_accel(&mut est, &mut t0, 10, Vec3::new(0.0, 0.0, -156.9), clipped);
        est.flush_cov();
        let after = est.covariance().get(IV + 2, IV + 2).unwrap_or(0.0);
        (after - before, est.still_since.is_some())
    };
    let (plain, plain_still) = run(false);
    let (clip, clip_still) = run(true);
    // 10 samples of (4.9 m/s^2 * 1 ms)^2: 2.4e-4 (m/s)^2 more.
    let owed = 10.0 * (ACCEL_CLIP_SD_MPS2 * 1e-3) * (ACCEL_CLIP_SD_MPS2 * 1e-3);
    assert!(
        clip - plain > 0.9 * owed,
        "clipped {clip} vs plain {plain}, owed {owed}"
    );
    assert!(!clip_still, "a clipped sample is not still");
    assert!(!plain_still, "16 g is not still either way");
}

#[test]
fn the_same_rate_unclipped_is_a_rotation_whatever_the_range() {
    // A wider-range gyro (or one that did not clip) reading 2000 deg/s:
    // integrated as it is, the core assumes no full scale. 5 ms at
    // 34.9 rad/s is 0.17 rad of pitch (one sample either way: 0.035).
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    let mut t0 = 0;
    on_the_floor(&mut est, &mut t0, 5000, 0, Vec3::ZERO, false);
    let before = est.nav.q.to_euler().y;
    on_the_floor(&mut est, &mut t0, 5, 5, Vec3::new(0.0, 34.9, 0.0), false);
    let turned = est.nav.q.to_euler().y - before;
    assert!((turned - 0.1745).abs() < 0.04, "turned {turned} rad");
    assert!(
        est.state(Timestamp::from_micros(t0 * DT_US))
            .flags
            .attitude_valid
    );
}

/// Still and level, IMU at 1 kHz, a barometer at 50 Hz; on the ground (the
/// zero-speed hint) for 3 s, then off it with the barometer reading `low_m`
/// below the start for `n` ms, ground effect `expected` meanwhile. The
/// height estimate at the end, m above the start.
fn baro_low(expected: bool, low_m: f32, n: u64) -> f32 {
    let mut est = Estimator::new(cfg());
    let p = |h: f32| 101_325.0 * libm::powf(1.0 - 2.255_77e-5 * h, 5.255_88);
    let mut start = 0.0;
    let mut height = 0.0;
    for k in 0..(3000 + n) {
        let t = Timestamp::from_micros(k * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let h = if k < 3000 { 0.0 } else { -low_m };
        let baro = [BaroSample {
            t,
            id: SensorId(0),
            pressure_pa: p(100.0 + h),
            temp_c: 25.0,
        }];
        est.set_ground_hint(k < 3000);
        est.set_ground_effect(expected && k >= 3000);
        let input = Inputs {
            imu: &imu,
            baro: if k % 20 == 0 { &baro } else { &[] },
            ..Inputs::empty()
        };
        let _ = est.update(t, &input);
        height = est.state(t).altitude_m();
        if k == 2999 {
            start = height;
        }
    }
    height - start
}

#[test]
fn rotor_wash_on_the_barometer_is_not_followed_while_ground_effect_is_expected() {
    // 2 m low for 3 s (the bench's prop wash): followed without the hint...
    let free = baro_low(false, 2.0, 3000);
    assert!(free < -1.0, "free {free}");
    // ...held inside the 4 m dead zone with it.
    let held = baro_low(true, 2.0, 3000);
    assert!(held.abs() < 0.2, "held {held}");
    // Beyond the dead zone it is believed again (only the part beyond it
    // drives the estimate; the speed that builds keeps it going inside
    // the zone, where nothing corrects it).
    let beyond = baro_low(true, 6.0, 3000);
    assert!(beyond < -1.0 && beyond > -5.5, "beyond {beyond}");
    // Reading high is always believed.
    let high = baro_low(true, -1.0, 3000);
    assert!(high > 0.5, "high {high}");
}

mod baro_drift;
mod declination;
mod mag_frozen;
mod mag_reset;
mod turned_by_hand;
