// SPDX-License-Identifier: BSD-3-Clause
//! Touchdown handling (ADR-0036, HL2) at the `step()` contract: the level
//! target and the cleared horizontal integrators from a suspected
//! touchdown on, the way back when it was not one, the tilt limit near the
//! ground, the slow ramp of a landing without a height, the ground-effect
//! expectation of a stick take-off and landing, the accelerometer clip in
//! the land detector. No plant: the vehicle stands still, which the land
//! detector reads as a touchdown. The flights are in the SITL scenarios
//! (`land_touchdown_in_wind`, `poshold_touch_and_go`, `rc_loss_no_height`,
//! `althold_stick_baro_wash`, `thrust_hop_touchdown_torque`).

use crate::*;
use core_types::{GnssFix, GnssFixType, ImuSample, MagSample, RcInput, SensorId};

const G: f32 = 9.806_65;

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn still_imu(ts: Timestamp, accel_clipped: bool) -> ImuSample {
    ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped,
    }
}

/// Sticks centred, throttle, arm switch (channel 5), mode switch (6).
fn rc8(throttle_us: u16, arm_us: u16, mode_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..6].copy_from_slice(&[1500, 1500, throttle_us, 1500, arm_us, mode_us]);
    r.channel_count = 8;
    r
}

/// One still step at `k` ms with GNSS (10 Hz) and a compass: a position
/// and a height estimate.
fn step(a: &mut Autopilot, k: u64, r: RcInput, commands: &[StampedCommand]) -> Outputs {
    let ts = t(k * 1000);
    let imu = [still_imu(ts, false)];
    let mag = [MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let gnss = [GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: 399_334_000,
        lon_1e7: 328_597_000,
        alt_mm: 938_000,
        vel_ned_mps: Vec3::ZERO,
        h_acc_m: 0.5,
        v_acc_m: 0.8,
        s_acc_mps: 0.1,
        satellites: 14,
        utc_us: 0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            rc: Some(r),
            commands,
            ..Inputs::empty()
        },
    )
}

/// A SITL autopilot with position, armed with the mode switch at
/// `mode_us`, counted in the air from step 3003.
fn flying(mode_us: u16) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    let idle = rc8(1000, 1000, mode_us);
    let mut o = Outputs::default();
    for k in 0..3000 {
        o = step(&mut a, k, idle, &[]);
    }
    assert!(o.state.flags.supports_position_control());
    let _ = step(&mut a, 3000, idle, &[]);
    let _ = step(&mut a, 3001, rc8(1000, 2000, mode_us), &[]);
    let _ = step(&mut a, 3002, rc8(1500, 2000, mode_us), &[]);
    assert!(a.mode().allows_armed());
    a.landed = false;
    a
}

/// The tilt of the attitude target, degrees (`None`: no attitude loop ran).
fn tilt_sp_deg(a: &Autopilot) -> Option<f32> {
    a.attitude_setpoint().map(|q| {
        let z = (1.0 - 2.0 * (q.x * q.x + q.y * q.y)).clamp(-1.0, 1.0);
        libm::acosf(z).to_degrees()
    })
}

fn land() -> [StampedCommand; 1] {
    [StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command: Command::Land,
    }]
}

#[test]
fn a_suspected_touchdown_levels_the_target_and_clears_the_horizontal_integrators() {
    let mut a = flying(1500);
    let r = rc8(1500, 2000, 1500);
    let _ = step(&mut a, 3003, r, &land());
    assert_eq!(a.mode(), FlightMode::Land);
    // The position target 3 m north of the vehicle (wind, a displaced
    // target): the position loop leans towards it.
    let st = a.estimator.state(t(3_003_000));
    a.pos_sp_ne = [st.pos_ned_m.x + 3.0, st.pos_ned_m.y];
    let mut leaned = 0.0f32;
    for k in 3004..3300 {
        let _ = step(&mut a, k, r, &[]);
        leaned = leaned.max(tilt_sp_deg(&a).unwrap_or(0.0));
    }
    assert!(leaned > 5.0, "before the suspicion it leans: {leaned} deg");
    assert!(a.vel_ctrl.integrator()[0] > 0.0);
    // The vehicle has been still for the confirm time: suspected.
    let mut rate_i = None;
    for k in 3300..3900 {
        let o = step(&mut a, k, r, &[]);
        if !a.touchdown_suspected(t(k * 1000)) {
            continue;
        }
        assert_eq!(tilt_sp_deg(&a), Some(0.0), "step {k}: level");
        assert_eq!(a.vel_ctrl.integrator(), [0.0, 0.0]);
        let pos = [o.state.pos_ned_m.x, o.state.pos_ned_m.y];
        assert_eq!(a.pos_sp_ne, pos, "the target is where it stands");
        // The rate integrator is frozen, not grown.
        let i = a.att_ctrl.integrator();
        assert_eq!(*rate_i.get_or_insert(i), i, "step {k}");
    }
    assert!(rate_i.is_some(), "a touchdown was suspected");
}

#[test]
fn a_touchdown_that_was_not_one_resumes_from_where_the_vehicle_is() {
    // PositionHold, the stick down: a stick landing on the still IMU.
    let mut a = flying(2000);
    assert_eq!(a.mode(), FlightMode::PositionHold);
    let down = rc8(1100, 2000, 2000);
    let _ = step(&mut a, 3003, down, &[]);
    let st = a.estimator.state(t(3_003_000));
    a.pos_sp_ne = [st.pos_ned_m.x + 3.0, st.pos_ned_m.y];
    let mut k = 3004;
    while !a.touchdown_suspected(t(k * 1000)) {
        let _ = step(&mut a, k, down, &[]);
        k += 1;
        assert!(k < 3400, "never suspected");
    }
    for _ in 0..200 {
        let _ = step(&mut a, k, down, &[]);
        k += 1;
    }
    assert!(!a.landed, "still in the thrust ramp");
    assert!(a.touchdown < 1.0);
    // The stick goes up: it was not a touchdown (or it bounced).
    let up = rc8(1900, 2000, 2000);
    let o = step(&mut a, k, up, &[]);
    assert!(!a.touchdown_suspected(t((k + 1) * 1000)));
    // No jump back to the old target 3 m away: the target is here, the
    // integrators start from zero, the attitude target stays near level.
    let pos = [o.state.pos_ned_m.x, o.state.pos_ned_m.y];
    let d = libm::hypotf(a.pos_sp_ne[0] - pos[0], a.pos_sp_ne[1] - pos[1]);
    assert!(d < 0.01, "target {d} m from the vehicle");
    let mut worst = 0.0f32;
    for j in 1..500 {
        let _ = step(&mut a, k + j, up, &[]);
        worst = worst.max(tilt_sp_deg(&a).unwrap_or(0.0));
    }
    assert!(worst < 1.0, "tilt target {worst} deg after the way back");
    assert!((a.touchdown - 1.0).abs() < 1e-6, "the thrust is back");
}

#[test]
fn the_tilt_is_limited_near_the_ground_in_a_landing_and_not_above_it() {
    for (up_m, cap) in [(0.0f32, true), (5.0, false)] {
        let mut a = flying(1500);
        let r = rc8(1500, 2000, 1500);
        // Armed `up_m` below where it now is.
        a.nav.home_alt_m -= up_m;
        let _ = step(&mut a, 3003, r, &land());
        let st = a.estimator.state(t(3_003_000));
        a.pos_sp_ne = [st.pos_ned_m.x + 30.0, st.pos_ned_m.y];
        let mut worst = 0.0f32;
        for k in 3004..3250 {
            let _ = step(&mut a, k, r, &[]);
            worst = worst.max(tilt_sp_deg(&a).unwrap_or(0.0));
        }
        if cap {
            assert!(worst <= 12.01, "near the ground: {worst} deg");
            assert!(worst > 11.0, "the limit is reached: {worst} deg");
        } else {
            assert!(worst > 13.0, "5 m up, POS_TILT_MAX: {worst} deg");
        }
    }
}

/// A SITL autopilot on the IMU alone (an attitude, never a height), in
/// the air in Stabilize from step 1500 with the RC link gone at once: the
/// failsafe's descent without a height. From then on the accelerometer
/// reads `accel(k, thrust)` m/s², `thrust` the last mean motor command over
/// the hover estimate (1 g: the floor or a terminal sink; less: in the
/// air below hover, following the thrust). Returns the steps from the failsafe to the disarm and
/// the lowest and highest mean motor command flown before it.
fn blind_landing(
    accel: impl Fn(u64, f32) -> f32,
    until: u64,
) -> (Option<u64>, f32, f32, Autopilot) {
    blind_landing_from(None, accel, until, u64::MAX)
}

/// [`blind_landing`] with `last_height_m` as the last valid height above
/// home (`None`: never known); the lowest command counts only the steps
/// before `air_until`.
fn blind_landing_from(
    last_height_m: Option<f32>,
    accel: impl Fn(u64, f32) -> f32,
    until: u64,
    air_until: u64,
) -> (Option<u64>, f32, f32, Autopilot) {
    let mut a = Autopilot::new(Config::sitl());
    let one = |a: &mut Autopilot, k: u64, g: f32| {
        let ts = t(k * 1000);
        let mut s = still_imu(ts, false);
        s.accel_mps2 = Vec3::new(0.0, 0.0, -g);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        )
    };
    let mut o = Outputs::default();
    for k in 0..1500 {
        o = one(&mut a, k, G);
    }
    assert!(o.state.flags.supports_attitude_control());
    assert!(!o.state.flags.vertical_valid);
    a.mode = FlightMode::Stabilize;
    a.landed = false;
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, 1600, 1500]);
    r.channel_count = 4;
    a.rc = Some(r);
    a.rc_t = Some(t(1_000_000));
    a.last_height_m = last_height_m;
    let (mut lo, mut hi) = (f32::INFINITY, 0.0f32);
    let mut started = None;
    let mut share = 1.0;
    for k in 1500..until {
        o = one(&mut a, k, accel(k, share));
        let m = o.actuators.active_motors();
        #[allow(clippy::cast_precision_loss, reason = "four motors")]
        let mean = m.iter().sum::<f32>() / m.len() as f32;
        share = mean / a.hover.get();
        if !o.is_armed() {
            return (started.map(|s| k - s), lo, hi, a);
        }
        if a.mode() != FlightMode::SafetyOverride || a.landed {
            continue;
        }
        started.get_or_insert(k);
        if k < air_until {
            lo = lo.min(mean);
        }
        hi = hi.max(mean);
    }
    (None, lo, hi, a)
}

#[test]
fn a_landing_without_a_height_holds_a_sink_thrust_in_the_air_past_its_bound() {
    // In the air the accelerometer reads thrust over mass: below hover,
    // never the floor's 1 g. No height was ever known: the 60 s bound
    // passes, and the final ramp to idle is called off each time the
    // force falls with it (DL-new): no idle while airborne.
    let (took, lo, hi, a) = blind_landing(|_, share| share * G, 80_000);
    assert_eq!(took, None, "still flying 78.5 s after the failsafe");
    assert!(a.mode().allows_armed() && !a.landed);
    let hover = a.hover.get();
    let band = 2.0 * blind::HOVER_SIGMA;
    assert!(hi <= hover + band + 0.01, "highest {hi}");
    let (_, floor) = blind::BlindDescent::sink_range(hover);
    assert!(lo > floor - 0.05, "lowest {lo}, sink floor {floor}");
}

#[test]
fn a_wrong_last_height_does_not_cut_the_thrust_in_the_air_when_its_bound_runs_out() {
    // Finding 005: the last valid height read 1.3 m where the vehicle was
    // 10.1 m up (a drifting barometer, 8.8 m low). Its bound (1.5 x 1.3 m
    // at the landing speed, plus 5 s) runs out long before the ground.
    // The sink thrust stays until the floor carries the vehicle at 40 s;
    // then the final ramp, which the floor does not call off, ends it.
    let touch = 1500 + 40_000;
    let (took, lo, _, a) = blind_landing_from(
        Some(1.3),
        |k, share| if k < touch { share * G } else { G },
        touch + 10_000,
        touch,
    );
    let (_, floor) = blind::BlindDescent::sink_range(a.hover.get());
    assert!(
        lo > floor - 0.05,
        "lowest in the air {lo}, sink floor {floor}"
    );
    let took = took.expect("disarmed on the floor");
    assert!(
        (40_000..46_500).contains(&took),
        "disarmed {took} ms after the failsafe (touchdown at 40 000)"
    );
}

#[test]
fn a_landing_without_a_height_on_the_ground_ends_within_three_seconds() {
    // The floor's 1 g from the start (armed, never took off): settled 1 s,
    // the 0.5 s probe to idle, landed, the failsafe's disarm 1 s later.
    let (took, lo, _, _) = blind_landing(|_, _| G, 10_000);
    let took = took.expect("disarmed");
    assert!(
        (2400..2700).contains(&took),
        "disarmed {took} ms after the failsafe"
    );
    assert!(lo < 0.2, "the probe went to idle: {lo}");
}

#[test]
fn one_bad_sample_does_not_restart_a_blind_landing() {
    // As above, with one non-finite sample 0.5 s into the settling: it is
    // no reading, so the settling and the probe go on from where they were.
    let (clean, _, _, _) = blind_landing(|_, _| G, 10_000);
    let (bad, _, _, _) = blind_landing(|k, _| if k == 2000 { f32::NAN } else { G }, 10_000);
    let (clean, bad) = (clean.expect("disarmed"), bad.expect("disarmed"));
    assert!(
        bad.abs_diff(clean) <= 2,
        "{clean} ms clean, {bad} ms with one bad sample"
    );
}

#[test]
fn a_blind_landing_does_not_take_a_bump_in_the_air_for_the_ground() {
    // An impact-like spike at 3 s in the air (a hand, a gust): a probe,
    // called off when the accelerometer follows the thrust down.
    let (took, lo, _, a) =
        blind_landing(|k, share| if k == 4500 { 3.0 * G } else { share * G }, 8000);
    assert_eq!(took, None, "still flying");
    assert!(a.mode().allows_armed() && !a.landed);
    assert!(lo > motor_idle(&a.params) + 0.1, "lowest {lo}");
}

#[test]
fn ground_effect_is_expected_when_landed_in_any_mode_and_in_a_slow_stick_landing() {
    // Armed in Stabilize on the ground: a stick take-off is coming.
    let mut a = flying(1000);
    a.landed = true;
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(a.ground_effect_expected());
    a.landed = false;
    assert!(!a.ground_effect_expected(), "flying in Stabilize");
    // AltHold near the ground, the stick a little down: a slow descent.
    let mut a = flying(1500);
    assert_eq!(a.mode(), FlightMode::AltHold);
    let _ = step(&mut a, 3003, rc8(1500, 2000, 1500), &[]);
    let _ = step(&mut a, 3004, rc8(1500, 2000, 1500), &[]);
    assert!(!a.ground_effect_expected(), "holding the height");
    let _ = step(&mut a, 3005, rc8(1350, 2000, 1500), &[]);
    let _ = step(&mut a, 3006, rc8(1350, 2000, 1500), &[]);
    assert!(
        a.ground_effect_expected(),
        "a slow stick descent near the ground"
    );
    // The same 5 m above where it was armed: not near the ground.
    a.nav.home_alt_m -= 5.0;
    let _ = step(&mut a, 3007, rc8(1350, 2000, 1500), &[]);
    let _ = step(&mut a, 3008, rc8(1350, 2000, 1500), &[]);
    assert!(!a.ground_effect_expected(), "5 m up");
    // A fast descent asked for and measured still is still a slow one
    // (ArduPilot: a descent asked for with at most 0.6 m/s measured).
    a.nav.home_alt_m += 5.0;
    let _ = step(&mut a, 3009, rc8(1000, 2000, 1500), &[]);
    let _ = step(&mut a, 3010, rc8(1000, 2000, 1500), &[]);
    assert!(
        a.ground_effect_expected(),
        "full stick down, standing still"
    );
}

#[test]
fn an_accelerometer_clip_neither_unlands_nor_ends_or_starts_a_suspicion() {
    let mut a = flying(1500);
    // The flag reaches the land detector from the IMU sample.
    let ts = t(3_003_000);
    let _ = a.step(
        ts,
        &Inputs {
            imu: &[still_imu(ts, true)],
            ..Inputs::empty()
        },
    );
    assert_eq!(a.accel_clip_t, Some(ts));
    let now = t(3_003_100);
    // Landed: a false climb right after the clip does not un-land it.
    a.landed = true;
    a.update_landed(now, 1.0, false, false);
    assert!(a.landed);
    // A take-off asked for still does.
    a.update_landed(now, 1.0, true, false);
    assert!(!a.landed);
    // A suspicion under way carries on through the false climb.
    a.landed = false;
    a.landing_since = Some(t(3_002_000));
    a.update_landed(now, 1.0, false, true);
    assert_eq!(a.landing_since, Some(t(3_002_000)));
    // None starts on a clipped sample, however still it reads.
    a.landing_since = None;
    a.update_landed(now, 0.0, false, true);
    assert_eq!(a.landing_since, None);
    // After the hold the vertical speed counts again.
    let later = ts.saturating_add(ACCEL_CLIP_HOLD);
    a.landed = true;
    a.update_landed(later, 1.0, false, false);
    assert!(!a.landed, "a climb after the hold is a take-off");
}

/// HL3: `update_landed` stepped at 2 ms from `from` for `n` steps with the
/// vertical speed `climb` and a descent wanted, the IMU's ground cue fed
/// `accel(k)` m/s² with the rotation quiet.
fn imu_landing(a: &mut Autopilot, from: u64, n: u64, climb: f32, accel: impl Fn(u64) -> f32) {
    for k in from..from + n {
        let ts = t(k * 2000);
        a.imu_ground.update(ts, 0.002, accel(k), false, 0.0);
        a.update_landed(ts, climb, false, true);
    }
}

#[test]
fn the_imu_lands_a_vehicle_whose_height_estimate_runs_off_under_the_floor() {
    // The bench case of 2026-11-21: on the floor, but the estimate 1.6 m
    // under it and sinking at 0.4 m/s, so it never reads still.
    let mut a = flying(1500);
    let _ = step(&mut a, 3003, rc8(1500, 2000, 1500), &land());
    a.below_arming = true;
    // The floor carries it: 1 g (here with an uncalibrated offset) whatever
    // the thrust. Settled 1 s, then the 0.7 s touchdown ramp as the probe.
    imu_landing(&mut a, 2000, 300, 0.4, |_| G - 0.4);
    assert!(!a.landed, "settling");
    imu_landing(&mut a, 2300, 600, 0.4, |_| G - 0.4);
    assert!(a.landed && a.landed_by_imu, "landed by the IMU");
    // The vertical speed that kept the estimate from seeing it does not
    // un-land it; a take-off asked for does.
    a.update_landed(t(2900 * 2000), 0.6, false, true);
    assert!(a.landed);
    a.update_landed(t(2901 * 2000), 0.6, true, false);
    assert!(!a.landed);
}

#[test]
fn an_imu_probe_in_the_air_is_called_off_and_the_thrust_comes_back() {
    // In a steady descent the accelerometer also reads 1 g; the probe
    // (the touchdown ramp) lowers the thrust, and in the air the specific
    // force follows it down.
    let mut a = flying(1500);
    let _ = step(&mut a, 3003, rc8(1500, 2000, 1500), &land());
    // Settled first (the estimate above the floor: no probe yet), then
    // the estimate under it: the probe starts.
    a.below_arming = false;
    imu_landing(&mut a, 2000, 519, 0.7, |_| G);
    assert!(!a.imu_probe);
    a.below_arming = true;
    imu_landing(&mut a, 2519, 1, 0.7, |_| G);
    assert!(a.imu_probe, "a probe runs");
    let at = a.touchdown;
    // The air: the force falls with the thrust (the share given up).
    let mut k = 2520;
    while a.imu_probe && k < 2700 {
        let share = a.touchdown;
        imu_landing(&mut a, k, 1, 0.7, |_| G * share);
        k += 1;
    }
    assert!(!a.imu_probe && !a.landed, "called off at step {k}");
    assert!(
        a.touchdown > 0.7 && at > a.touchdown - 0.3,
        "the thrust dipped to {}",
        a.touchdown
    );
    assert!(a.imu_ground.aborted == 1);
    // The thrust comes back, and no new probe for the back-off.
    imu_landing(&mut a, k, 500, 0.7, |_| G);
    assert!((a.touchdown - 1.0).abs() < 1e-6);
    assert!(!a.imu_probe);
}

#[test]
fn with_the_estimate_above_the_floor_only_a_long_low_thrust_lets_the_imu_decide() {
    let mut a = flying(1500);
    let _ = step(&mut a, 3003, rc8(1500, 2000, 1500), &land());
    a.below_arming = false;
    a.low_thrust_s = 0.0;
    imu_landing(&mut a, 2000, 1500, 0.7, |_| G);
    assert!(
        !a.imu_probe && !a.landed,
        "a normal descent: the estimate decides"
    );
    a.low_thrust_s = LOW_THRUST_CUE_S;
    imu_landing(&mut a, 3500, 1000, 0.7, |_| G);
    assert!(
        a.landed && a.landed_by_imu,
        "2 s of low thrust: the IMU's probe"
    );
}
