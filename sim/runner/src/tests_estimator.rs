// SPDX-License-Identifier: BSD-3-Clause
//! Validation of the estimator in SITL against the ground truth.
//!
//! Scenarios: stationary on the ground, hover with fixed motors (no controller: the motors
//! are held at the hover command with `set_motor_override`), free
//! fall from hover. In every scenario the attitude, velocity and position error; in the long stationary run
//! bias convergence is measured. The limits are chosen according to the noise of the sensor models
//! (GNSS 0.5 m / 0.1 m/s, baro 3 Pa ≈ 0.25 m).
//!
//! The tilt limit is 1°: on a vehicle that is not subjected to acceleration (stationary/hover) the horizontal
//! accelerometer bias cannot be told apart from tilt (an unobservable direction); if the sim's initial
//! bias is σ = 0.05 m/s², that means a tilt error of ~0.3° per axis. This is not a
//! filter error but a limit of the measurement setup.
//!
//! Magnetic declination is not yet a parameter in the core (Phase 1,
//! parameter table). The sim's default field has a declination of ~4.4°; the accuracy
//! tests use a field without declination, and the effect of the declination is documented
//! in a separate test.

use super::*;
use core_math::QuatExt;
use core_types::{Event, Quat};

const NO_DECLINATION_FIELD: V3 = V3::new(0.26, 0.0, 0.37);

/// Estimation errors of one step.
#[derive(Clone, Copy, Debug, Default)]
struct Errors {
    /// Total attitude error, rad.
    attitude: f32,
    /// Tilt (roll/pitch) error, rad.
    tilt: f32,
    /// Yaw error, rad.
    yaw: f32,
    /// Velocity error (infinity norm), m/s.
    velocity: f32,
    /// Position error (infinity norm), m; `None` before the GNSS origin is set.
    position: Option<f32>,
}

fn quat(q: sim_physics::Quat) -> Quat {
    Quat::new(q.w, q.x, q.y, q.z)
}

/// Compares the estimate with the true state. The estimator's local NED
/// origin (fixed at the first GNSS solution) differs from the sim origin; the true
/// position is compared after being moved into the estimator's frame.
#[allow(
    clippy::cast_precision_loss,
    reason = "the origin differences are small"
)]
fn errors_vs_truth(rec: &StepRecord, origin: &GeoOrigin) -> Errors {
    let s = &rec.outputs.state;
    let gq = quat(rec.truth.att);
    let ge = gq.to_euler();
    let ke = s.att.to_euler();
    let tilt = Quat::from_euler(ge.x, ge.y, 0.0).angle_to(Quat::from_euler(ke.x, ke.y, 0.0));
    let position = (s.origin_lat_1e7 != 0).then(|| {
        let m_per_lat = 6_378_137.0 * core::f32::consts::PI / 180.0 * 1e-7;
        let lat0 = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
        let d = Vec3::new(
            (s.origin_lat_1e7 - origin.lat_1e7) as f32 * m_per_lat,
            (s.origin_lon_1e7 - origin.lon_1e7) as f32 * m_per_lat * lat0.cos(),
            -((s.origin_alt_mm - origin.alt_mm) as f32) * 1e-3,
        );
        let p = rec.truth.pos_ned_m;
        (Vec3::new(p.x, p.y, p.z) - d - s.pos_ned_m).max_abs()
    });
    let v = rec.truth.vel_ned_mps;
    Errors {
        attitude: s.att.angle_to(gq),
        tilt,
        yaw: core_math::ext::wrap_pi(ke.z - ge.z).abs(),
        velocity: (Vec3::new(v.x, v.y, v.z) - s.vel_ned_mps).max_abs(),
        position,
    }
}

/// The worst errors over a time interval.
#[derive(Clone, Copy, Debug, Default)]
struct Worst {
    h: Errors,
    invalid_flags: u32,
}

impl Worst {
    fn add(&mut self, e: Errors, rec: &StepRecord) {
        self.h.attitude = self.h.attitude.max(e.attitude);
        self.h.tilt = self.h.tilt.max(e.tilt);
        self.h.yaw = self.h.yaw.max(e.yaw);
        self.h.velocity = self.h.velocity.max(e.velocity);
        self.h.position = Some(
            self.h
                .position
                .unwrap_or(0.0)
                .max(e.position.unwrap_or(f32::INFINITY)),
        );
        let f = rec.outputs.state.flags;
        self.invalid_flags += u32::from(!(f.supports_position_control() && f.heading_valid));
    }
}

fn divergence_count(rec: &StepRecord) -> u32 {
    u32::from(
        rec.outputs
            .events
            .iter()
            .any(|(_, e)| matches!(e, Event::EstimatorDiverged { .. })),
    )
}

fn sim(alt: f32, seed: u64) -> Sim {
    let mut s = Sim::new(SimConfig {
        initial_alt_m: alt,
        seed,
        ..SimConfig::default()
    });
    s.sensors_mut().mag.cfg.earth_field_ned_gauss = NO_DECLINATION_FIELD;
    s
}

/// Starts the motors at hover speed and holds them there.
fn hover(s: &mut Sim) {
    let h = s.vehicle().hover_command(&Environment::default());
    s.vehicle_mut().set_motor_speeds(&[h; 4]);
    s.set_motor_override(Some([h, h, h, h, 0.0, 0.0, 0.0, 0.0]));
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations"
)]
fn steps(s: f32) -> u64 {
    (s * 1000.0) as u64
}

#[test]
fn stationary_on_the_ground_attitude_velocity_position_correct_and_bias_converges() {
    let mut s = sim(0.0, 11);
    let mut worst = Worst::default();
    let mut divergences = 0;
    let mut last = None;
    for k in 0..steps(60.0) {
        let rec = s.step();
        divergences += divergence_count(&rec);
        // The first 10 s are a convergence allowance.
        if k >= steps(10.0) {
            worst.add(errors_vs_truth(&rec, &s.cfg.origin), &rec);
        }
        last = Some(rec);
    }
    let last = last.expect("the run is not empty");
    assert_eq!(divergences, 0);
    assert_eq!(
        worst.invalid_flags, 0,
        "flags must stay valid after convergence"
    );
    let h = worst.h;
    assert!(h.tilt < 1.0f32.to_radians(), "{h:?}");
    assert!(h.yaw < 2.0f32.to_radians(), "{h:?}");
    assert!(h.velocity < 0.15, "{h:?}");
    assert!(h.position.is_some_and(|p| p < 1.0), "{h:?}");

    let bg = s.sensors_mut().imu.true_gyro_bias();
    let ba = s.sensors_mut().imu.true_accel_bias();
    let st = last.outputs.state;
    let eg = st.gyro_bias_rps - Vec3::new(bg.x, bg.y, bg.z);
    assert!(
        eg.max_abs() < 1.5e-3,
        "gyro bias error {eg:?} (true {bg:?})"
    );
    // While stationary only the vertical accelerometer bias is observable.
    assert!(
        (st.accel_bias_mps2.z - ba.z).abs() < 0.03,
        "{:?} vs {ba:?}",
        st.accel_bias_mps2
    );
}

#[test]
fn hover_with_fixed_motors_attitude_velocity_position_correct() {
    let mut s = sim(20.0, 5);
    hover(&mut s);
    let mut worst = Worst::default();
    let mut divergences = 0;
    for k in 0..steps(30.0) {
        let rec = s.step();
        divergences += divergence_count(&rec);
        if k >= steps(10.0) {
            worst.add(errors_vs_truth(&rec, &s.cfg.origin), &rec);
        }
    }
    // Hover is open loop: the vehicle must have stayed in the air for the scenario to be meaningful.
    assert!(s.truth().altitude_m() > 15.0, "{}", s.truth().altitude_m());
    assert_eq!(divergences, 0);
    assert_eq!(worst.invalid_flags, 0);
    let h = worst.h;
    assert!(h.tilt < 1.0f32.to_radians(), "{h:?}");
    assert!(h.yaw < 2.0f32.to_radians(), "{h:?}");
    assert!(h.velocity < 0.2, "{h:?}");
    assert!(h.position.is_some_and(|p| p < 1.2), "{h:?}");
}

#[test]
fn estimate_tracks_free_fall_from_hover() {
    let mut s = sim(60.0, 9);
    hover(&mut s);
    let cut_step = steps(10.0);
    let mut worst = Worst::default();
    let mut fall_steps = 0;
    let mut divergences = 0;
    for k in 0..steps(20.0) {
        if k == cut_step {
            s.set_motor_override(Some([0.0; 8]));
        }
        let rec = s.step();
        divergences += divergence_count(&rec);
        if rec.truth.on_ground || rec.impact_speed_mps.is_some() {
            break;
        }
        // Transition while the motors slow down (half a second); then the fall.
        if k >= cut_step + 500 {
            worst.add(errors_vs_truth(&rec, &s.cfg.origin), &rec);
            fall_steps += 1;
        }
    }
    assert!(
        fall_steps > 2000,
        "the fall must last at least 2 s: {fall_steps}"
    );
    assert_eq!(divergences, 0);
    let h = worst.h;
    assert!(h.attitude < 1.5f32.to_radians(), "{h:?}");
    assert!(h.velocity < 0.5, "{h:?}");
    assert!(h.position.is_some_and(|p| p < 2.0), "{h:?}");
}

#[test]
fn same_seed_same_estimate() {
    let run_seed = |seed| {
        let mut s = sim(20.0, seed);
        hover(&mut s);
        let mut v = Vec::new();
        for _ in 0..steps(5.0) {
            v.push(s.step().outputs.state);
        }
        v
    };
    let a = run_seed(4);
    assert!(a.last().is_some_and(|s| s.flags.initialized));
    assert_eq!(a, run_seed(4));
    assert_ne!(a, run_seed(5));
}

#[test]
fn without_a_declination_parameter_yaw_drifts_by_the_declination() {
    // The sim's default field (0.26, 0.02, 0.37): ~4.4° east declination.
    // The core does not know the declination yet; the yaw error should settle at this angle, but
    // the filter must not diverge and the tilt must be unaffected.
    let mut s = Sim::new(SimConfig {
        seed: 3,
        ..SimConfig::default()
    });
    let declination = 0.02f32.atan2(0.26);
    let mut last = Errors::default();
    let mut divergences = 0;
    for _ in 0..steps(20.0) {
        let rec = s.step();
        divergences += divergence_count(&rec);
        last = errors_vs_truth(&rec, &s.cfg.origin);
    }
    assert_eq!(divergences, 0);
    assert!(
        (last.yaw - declination).abs() < 1.5f32.to_radians(),
        "{last:?}, declination {declination}"
    );
    assert!(last.tilt < 0.5f32.to_radians(), "{last:?}");
}

/// ADR-0041 package E2's end point: the EKF2 filter (`core_estimator::ekf`,
/// not yet in the core) fed with the simulated IMU and a barometer only,
/// through its boundary of part 6 (one delayed unit per step), holds the
/// height of an open-loop hover. The core and the simulator run as in the
/// hover test above; the filter only reads the record and its own
/// barometer model, sampled on the true state.
#[test]
fn ekf2_filter_with_imu_and_barometer_holds_the_height_of_a_hover() {
    use core_estimator::ekf::filter::{Config, Ekf};
    use core_estimator::ekf::imu::ImuInput;
    let mut s = sim(20.0, 5);
    hover(&mut s);
    let mut baro = sim_sensors::BaroModel::new(sim_sensors::BaroConfig::default(), 77);
    let mut f: Ekf<24> = Ekf::new(Config::EKF2);
    let mut prev = None;
    let h0 = s.truth().altitude_m();
    let (mut worst, mut sum2, mut n, mut worst_vz) = (0.0f32, 0.0f64, 0u32, 0.0f32);
    let (mut h_min, mut h_max) = (f32::MAX, f32::MIN);
    for k in 0..steps(40.0) {
        let rec = s.step();
        if let Some(imu) = rec.imu {
            if let Some(i) = ImuInput::from_sample(&imu, prev) {
                f.on_imu(&i);
            }
            prev = Some(imu.t);
        }
        if let Some(b) = baro.sample(rec.t_us, &rec.truth, &s.cfg.origin) {
            f.push_baro(b.t_us, b.pressure_pa);
        }
        if k % 20 == 0 {
            f.push_flags(rec.t_us, true, false);
        }
        let _ = f.run_delayed_unit();
        let o = f.output();
        if k >= steps(10.0) {
            let h_true = rec.truth.altitude_m() - h0;
            let e = -o.pos_ned_m.z - h_true;
            worst = worst.max(e.abs());
            sum2 += f64::from(e * e);
            n += 1;
            worst_vz = worst_vz.max((o.vel_ned_mps.z - rec.truth.vel_ned_mps.z).abs());
            h_min = h_min.min(h_true);
            h_max = h_max.max(h_true);
        }
    }
    let st = f.status();
    let rms = (sum2 / f64::from(n.max(1))).sqrt();
    println!(
        "EKF2 E2 hover: height error worst {worst:.3} m, rms {rms:.3} m, vz worst {worst_vz:.3} m/s; \
         true height {h_min:.2}..{h_max:.2} m; {st:?}"
    );
    assert!(s.truth().altitude_m() > 15.0, "{}", s.truth().altitude_m());
    assert!(st.delayed.baro_hgt, "{st:?}");
    assert_eq!(st.delayed.faults.negative_variance, 0, "{st:?}");
    assert_eq!(st.delayed.faults.innovation_variance, 0, "{st:?}");
    assert_eq!(st.delayed.time_slip_us, 0, "{st:?}");
    // EKF2's height reference is GNSS (E3b): without a receiver the
    // barometer is the reference by fallback and starts through its bias,
    // without a height reset.
    assert_eq!(st.resets.pos_d_count, 0, "no height reset: {st:?}");
    assert!(worst < 1.0, "height error {worst} m");
    assert!(worst_vz < 0.5, "vertical speed error {worst_vz} m/s");
}

/// Package E3 (ADR-0041): the new filter with IMU, barometer and GNSS in a
/// hover with the motors held, the receiver model of the simulator
/// (10 Hz, no delay), the heading given once (E5 brings the compass).
#[test]
#[allow(clippy::cast_precision_loss, reason = "test statistics")]
fn ekf2_filter_with_gnss_holds_position_and_velocity_in_a_hover() {
    use core_estimator::ekf::checks::{CheckContext, GnssInput};
    use core_estimator::ekf::filter::{Config, Ekf};
    use core_estimator::ekf::imu::ImuInput;
    use core_types::geo::LocalOrigin;
    let mut s = sim(20.0, 7);
    hover(&mut s);
    let mut baro = sim_sensors::BaroModel::new(sim_sensors::BaroConfig::default(), 78);
    let mut gnss = sim_sensors::GnssModel::new(sim_sensors::GnssConfig::default(), 79);
    let mut cfg = Config::EKF2;
    // The simulator's receiver reports the truth of the sample's time.
    cfg.gnss_delay_ms = 0.0;
    let mut f: Ekf<24> = Ekf::new(cfg);
    let mut prev = None;
    let mut yaw_given = false;
    let sim_origin = LocalOrigin::new(
        s.cfg.origin.lat_1e7,
        s.cfg.origin.lon_1e7,
        s.cfg.origin.alt_mm,
    );
    let (mut worst_p, mut worst_v, mut sum2, mut n) = (0.0f32, 0.0f32, 0.0f64, 0u32);
    for k in 0..steps(40.0) {
        let rec = s.step();
        if let Some(imu) = rec.imu {
            if let Some(i) = ImuInput::from_sample(&imu, prev) {
                f.on_imu(&i);
            }
            prev = Some(imu.t);
        }
        if let Some(b) = baro.sample(rec.t_us, &rec.truth, &s.cfg.origin) {
            f.push_baro(b.t_us, b.pressure_pa);
        }
        if let Some(g) = gnss.sample(rec.t_us, &rec.truth, &s.cfg.origin) {
            let v = g.vel_ned_mps;
            let input = GnssInput {
                t_us: g.t_us,
                fix_type: 3,
                lat_1e7: g.lat_1e7,
                lon_1e7: g.lon_1e7,
                alt_mm: g.alt_mm,
                vel_ned_mps: Vec3::new(v.x, v.y, v.z),
                hacc_m: g.h_acc_m,
                vacc_m: g.v_acc_m,
                sacc_mps: g.s_acc_mps,
                nsats: g.satellites,
                pdop: f32::NAN,
                spoofed: false,
                jammed: false,
            };
            let ctx = CheckContext {
                armed: true,
                in_air: true,
                at_rest: false,
            };
            let _ = f.push_gnss(&input, ctx);
        }
        if k % 20 == 0 {
            f.push_flags(rec.t_us, true, false);
        }
        if !yaw_given && f.status().delayed.initialised {
            f.align_yaw(quat(rec.truth.att).to_euler().z, 0.01);
            yaw_given = true;
        }
        let _ = f.run_delayed_unit();
        let o = f.output();
        if k >= steps(20.0) {
            let st = f.status().delayed;
            let origin = st.origin.expect("the origin is set by 20 s");
            let shift = sim_origin.to_ned(origin.lat_1e7, origin.lon_1e7, origin.alt_mm);
            let p = rec.truth.pos_ned_m;
            let truth = Vec3::new(p.x, p.y, p.z) - shift;
            let e = Vec3::new(o.pos_ned_m.x - truth.x, o.pos_ned_m.y - truth.y, 0.0).max_abs();
            let tv = rec.truth.vel_ned_mps;
            let ev = (o.vel_ned_mps - Vec3::new(tv.x, tv.y, tv.z)).max_abs();
            worst_p = worst_p.max(e);
            worst_v = worst_v.max(ev);
            sum2 += f64::from(e * e);
            n += 1;
        }
    }
    let st = f.status();
    let rms = (sum2 / f64::from(n.max(1))).sqrt();
    println!(
        "EKF2 E3 hover: horizontal position error worst {worst_p:.3} m, rms {rms:.3} m, \
         velocity error worst {worst_v:.3} m/s; {st:?}"
    );
    let d = st.delayed;
    assert!(
        d.gnss_pos && d.gnss_vel && d.baro_hgt && d.gnss_hgt,
        "{d:?}"
    );
    assert!(
        d.horizontal_position_valid && d.horizontal_velocity_valid,
        "{d:?}"
    );
    assert_eq!(
        d.faults.negative_variance + d.faults.innovation_variance,
        0,
        "{d:?}"
    );
    assert_eq!(d.time_slip_us, 0, "{d:?}");
    assert!(!d.gnss_fault, "{d:?}");
    assert!(worst_p < 1.5, "horizontal position error {worst_p} m");
    assert!(worst_v < 0.5, "velocity error {worst_v} m/s");
}

/// Package E3b (ADR-0041): the new filter's height in a hover with IMU,
/// barometer and GNSS. GNSS is the height reference (EKF2's default) and
/// the barometer fuses through its bias; at 30 s the receiver goes silent
/// and the barometer takes the reference over (the fallback) with the
/// bias it learnt; at 36 s the receiver returns and takes it back.
#[test]
#[allow(clippy::cast_precision_loss, reason = "test statistics")]
fn ekf2_filter_with_gnss_height_holds_the_height_and_falls_back_to_the_barometer() {
    use core_estimator::ekf::checks::{CheckContext, GnssInput};
    use core_estimator::ekf::filter::{Config, Ekf, HeightRef};
    use core_estimator::ekf::imu::ImuInput;
    let mut s = sim(20.0, 11);
    hover(&mut s);
    let mut baro = sim_sensors::BaroModel::new(sim_sensors::BaroConfig::default(), 80);
    let mut gnss = sim_sensors::GnssModel::new(sim_sensors::GnssConfig::default(), 81);
    let mut cfg = Config::EKF2;
    cfg.gnss_delay_ms = 0.0;
    let mut f: Ekf<24> = Ekf::new(cfg);
    let mut prev = None;
    let mut yaw_given = false;
    let origin_alt_m = s.cfg.origin.alt_mm as f32 * 1e-3;
    let (mut worst_gnss, mut worst_baro, mut worst_back) = (0.0f32, 0.0f32, 0.0f32);
    let (mut ref_during_cut, mut ref_after) = (None, None);
    let mut resets_before_cut = 0;
    for k in 0..steps(45.0) {
        let rec = s.step();
        if let Some(imu) = rec.imu {
            if let Some(i) = ImuInput::from_sample(&imu, prev) {
                f.on_imu(&i);
            }
            prev = Some(imu.t);
        }
        if let Some(b) = baro.sample(rec.t_us, &rec.truth, &s.cfg.origin) {
            f.push_baro(b.t_us, b.pressure_pa);
        }
        let silent = (steps(30.0)..steps(36.0)).contains(&k);
        if let Some(g) = gnss.sample(rec.t_us, &rec.truth, &s.cfg.origin)
            && !silent
        {
            let v = g.vel_ned_mps;
            let input = GnssInput {
                t_us: g.t_us,
                fix_type: 3,
                lat_1e7: g.lat_1e7,
                lon_1e7: g.lon_1e7,
                alt_mm: g.alt_mm,
                vel_ned_mps: Vec3::new(v.x, v.y, v.z),
                hacc_m: g.h_acc_m,
                vacc_m: g.v_acc_m,
                sacc_mps: g.s_acc_mps,
                nsats: g.satellites,
                pdop: f32::NAN,
                spoofed: false,
                jammed: false,
            };
            let ctx = CheckContext {
                armed: true,
                in_air: true,
                at_rest: false,
            };
            let _ = f.push_gnss(&input, ctx);
        }
        if k % 20 == 0 {
            f.push_flags(rec.t_us, true, false);
        }
        if !yaw_given && f.status().delayed.initialised {
            f.align_yaw(quat(rec.truth.att).to_euler().z, 0.01);
            yaw_given = true;
        }
        let _ = f.run_delayed_unit();
        let o = f.output();
        let st = f.status();
        if k == steps(30.0) {
            resets_before_cut = st.resets.pos_d_count;
        }
        if k >= steps(20.0) {
            // The local height zero is the height origin, in GNSS's scale.
            let h0 = st.delayed.hgt_origin_m.expect("set by the GNSS start");
            let h_true = origin_alt_m + rec.truth.altitude_m() - h0;
            let e = (-o.pos_ned_m.z - h_true).abs();
            if k < steps(30.0) {
                worst_gnss = worst_gnss.max(e);
            } else if (steps(32.0)..steps(36.0)).contains(&k) {
                worst_baro = worst_baro.max(e);
                ref_during_cut = st.delayed.height_ref;
            } else if k >= steps(38.0) {
                worst_back = worst_back.max(e);
                ref_after = st.delayed.height_ref;
            }
        }
    }
    let st = f.status();
    println!(
        "EKF2 E3b hover: height error worst {worst_gnss:.3} m on GNSS, {worst_baro:.3} m on the \
         barometer after the receiver stopped, {worst_back:.3} m after it returned; {st:?}"
    );
    let d = st.delayed;
    assert!(d.gnss_hgt && d.baro_hgt && !d.gnss_hgt_fault, "{d:?}");
    assert_eq!(ref_during_cut, Some(HeightRef::Baro));
    assert_eq!(ref_after, Some(HeightRef::Gnss));
    assert_eq!(
        st.resets.pos_d_count, resets_before_cut,
        "the receiver returned inside its gate: no height reset"
    );
    assert_eq!(
        d.faults.negative_variance + d.faults.innovation_variance,
        0,
        "{d:?}"
    );
    assert_eq!(d.time_slip_us, 0, "{d:?}");
    assert!(worst_gnss < 1.0, "height error on GNSS {worst_gnss} m");
    assert!(
        worst_baro < 1.0,
        "height error on the barometer {worst_baro} m"
    );
    assert!(
        worst_back < 1.0,
        "height error after the return {worst_back} m"
    );
}
