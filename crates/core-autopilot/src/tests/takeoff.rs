// SPDX-License-Identifier: BSD-3-Clause
//! The commanded take-off (`Command::Takeoff`, MAVLink `NAV_TAKEOFF`), at
//! the `step()` contract: with a position the Takeoff mode's climb in
//! place, then Hold; without one (indoors) AltHold's. The flight itself
//! (climb, wind, hover) is in the SITL tests and `scenarios/`.

use crate::*;
use core::ops::{Deref, DerefMut};
use core_types::{ImuSample, ParamId, ParamValue, RcInput, SensorId};

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn gcs(command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command,
    }
}

fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

fn rejected(o: &Outputs) -> Option<RejectReason> {
    events(o).find_map(|e| match e {
        Event::ArmRejected { reason } | Event::CommandRejected { reason } => Some(reason),
        _ => None,
    })
}

/// The SITL core with `RC_NEED` 0 (the ground station flies it), on a
/// site with or without GNSS, and where the GNSS puts the vehicle.
struct Site {
    a: Autopilot,
    gnss: bool,
    /// The GNSS antenna's offset from the start, north and up, m.
    north_m: f32,
    up_m: f32,
    /// Its velocity, north and down, m/s.
    vn_mps: f32,
    vd_mps: f32,
    /// The transmitter's frame every step, if one is on.
    rc: Option<RcInput>,
}

impl Deref for Site {
    type Target = Autopilot;
    fn deref(&self) -> &Autopilot {
        &self.a
    }
}

impl DerefMut for Site {
    fn deref_mut(&mut self) -> &mut Autopilot {
        &mut self.a
    }
}

fn site(gnss: bool) -> Site {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    Site {
        a,
        gnss,
        north_m: 0.0,
        up_m: 0.0,
        vn_mps: 0.0,
        vd_mps: 0.0,
        rc: None,
    }
}

/// Indoors: a barometer and no GNSS, so a height and no horizontal
/// position.
fn indoors() -> Site {
    site(false)
}

/// Outdoors: a 10 Hz GNSS fix (and no barometer: the height is the
/// fix's, so a test can climb it).
fn outdoors() -> Site {
    site(true)
}

/// One still step at `k` ms: IMU, compass and, outdoors, every 100th a
/// GNSS fix at the site's offset, indoors every 20th a barometer; plus
/// what `extra` adds.
#[allow(clippy::cast_possible_truncation, reason = "test")]
fn still<'a>(a: &mut Site, k: u64, extra: Inputs<'a>) -> Outputs {
    let ts = t(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let gnss = [core_types::GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: core_types::GnssFixType::Fix3d,
        lat_1e7: 399_334_000 + (a.north_m * 89.83) as i32,
        lon_1e7: 328_597_000,
        alt_mm: 938_000 + (a.up_m * 1000.0) as i32,
        vel_ned_mps: Vec3::new(a.vn_mps, 0.0, a.vd_mps),
        h_acc_m: 0.5,
        v_acc_m: 0.8,
        s_acc_mps: 0.1,
        satellites: 14,
        utc_us: 0,
    }];
    let baro = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
        temp_c: 25.0,
    }];
    let fix = a.gnss && k.is_multiple_of(100);
    let pressure = !a.gnss && k.is_multiple_of(20);
    let rc = a.rc.map(|mut r| {
        r.t = ts;
        r
    });
    a.a.step(
        ts,
        &Inputs {
            rc: if extra.rc.is_some() { extra.rc } else { rc },
            imu: &imu,
            mag: &mag,
            gnss: if fix { &gnss } else { &[] },
            baro: if pressure { &baro } else { &[] },
            ..extra
        },
    )
}

/// Still steps from `k0` for `n` ms with a 1 Hz ground-station heartbeat
/// (at every whole second) while `heartbeat` is set; the last output.
fn run(a: &mut Site, k0: u64, n: u64, heartbeat: bool) -> Outputs {
    let mut o = Outputs::default();
    for k in k0..k0 + n {
        o = still(
            a,
            k,
            Inputs {
                gcs_heartbeat: heartbeat && k.is_multiple_of(1000),
                ..Inputs::empty()
            },
        );
    }
    o
}

/// Arms at `k` ms with a heartbeat in the same step; the output.
fn arm(a: &mut Site, k: u64) -> Outputs {
    command(a, k, Command::Arm)
}

/// A command at `k` ms, heartbeat in the same step.
fn command(a: &mut Site, k: u64, c: Command) -> Outputs {
    let c = [gcs(c)];
    still(
        a,
        k,
        Inputs {
            commands: &c,
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    )
}

/// Outdoors, armed on the ground with a position and home; the time, ms.
fn armed_outdoors(a: &mut Site) -> u64 {
    let o = run(a, 0, 3000, true);
    assert!(o.state.flags.supports_position_control());
    let o = arm(a, 3000);
    assert_eq!(rejected(&o), None);
    assert!(a.nav.home_ne.is_some());
    3001
}

#[test]
fn takeoff_is_refused_with_the_reason_that_applies() {
    let mut a = indoors();
    // Before the estimate: not ready, whatever else.
    let o = command(&mut a, 0, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::EstimatorNotReady));
    let _ = run(&mut a, 1, 500, true);
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::NotArmed));
    let _ = arm(&mut a, 502);
    for alt_m in [0.0, -1.0, f32::INFINITY] {
        let o = command(&mut a, 503, Command::Takeoff { alt_m });
        assert_eq!(rejected(&o), Some(RejectReason::OutOfRange), "{alt_m}");
        assert_eq!(a.mode(), FlightMode::Stabilize);
    }
    // In the air already (set directly: the flight is the SITL's).
    a.landed = false;
    let o = command(&mut a, 504, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::AlreadyInState));
    a.landed = true;
    // Not from a landing, the failsafe or Manual.
    let o = command(&mut a, 505, Command::Land);
    assert_eq!(a.mode(), FlightMode::Land, "{:?}", rejected(&o));
    let o = command(&mut a, 506, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::ModeUnsupportedForVehicle));
}

#[test]
fn takeoff_is_refused_without_a_height_estimate() {
    // IMU only: attitude, no height.
    let mut a = indoors();
    let mut o = Outputs::default();
    for k in 0..1500 {
        let ts = t(k * 1000);
        let imu = [ImuSample {
            t: ts,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let c = [gcs(Command::Arm)];
        o = a.step(
            ts,
            &Inputs {
                imu: &imu,
                commands: if k == 1400 { &c } else { &[] },
                gcs_heartbeat: true,
                ..Inputs::empty()
            },
        );
    }
    assert!(o.state.flags.supports_attitude_control());
    assert!(!o.state.flags.vertical_valid);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let c = [gcs(Command::Takeoff { alt_m: 0.3 })];
    let o = a.step(
        t(1_500_000),
        &Inputs {
            commands: &c,
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), Some(RejectReason::MissingSensorForMode));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn takeoff_climbs_in_althold_to_the_ground_reference_plus_the_height_clamped() {
    let mut a = indoors();
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let home = a.nav.home_alt_m;
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!((a.alt_sp - (home + 0.3)).abs() < 1e-4, "{}", a.alt_sp);
    // Off the ground at once; PX4's take-off ramp starts from no thrust,
    // so the motors are still at idle.
    assert!(!a.landed);
    assert!(a.takeoff_ramp.is_some());
    assert!(o.actuators.active_motors().iter().all(|m| *m < 0.1));
    // A given height is the target, however high (DL70: TKO_ALT_MAX is no
    // ceiling); no height (NaN) climbs to TKO_ALT_MAX (2.5 m).
    for (alt_m, want) in [(25.0, 25.0), (f32::NAN, 2.5)] {
        let mut a = indoors();
        let _ = run(&mut a, 0, 500, true);
        let _ = arm(&mut a, 500);
        let home = a.nav.home_alt_m;
        let o = command(&mut a, 501, Command::Takeoff { alt_m });
        assert_eq!(rejected(&o), None);
        assert!((a.alt_sp - (home + want)).abs() < 1e-4, "{}", a.alt_sp);
    }
    // A low target still leaves the ground (AltHold's own take-off
    // request needs 0.3 m/s; the command asks for the take-off itself).
    let mut a = indoors();
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let _ = command(&mut a, 501, Command::Takeoff { alt_m: 0.1 });
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(!a.landed);
}

#[test]
fn a_take_off_cut_short_by_another_mode_leaves_no_tilt_cap_behind() {
    let mut a = indoors();
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 2.0 });
    assert_eq!(a.mode(), FlightMode::AltHold, "{:?}", rejected(&o));
    assert!(a.takeoff_ramp.is_some());
    // Land within the ramp's 3 s, then the pilot takes AltHold again.
    let o = command(&mut a, 502, Command::Land);
    assert_eq!(a.mode(), FlightMode::Land, "{:?}", rejected(&o));
    assert!(a.takeoff_ramp.is_none());
    a.landed = false;
    // (Set directly: AltHold from a ground station needs RC.)
    a.set_mode(t(503_000), FlightMode::AltHold, &mut EventQueue::default());
    assert!(a.tilt_cap_rad().is_infinite());
    assert!(a.takeoff_ramp.is_none());
}

#[test]
fn take_off_with_a_position_holds_the_point_against_wind() {
    let mut a = outdoors();
    let k = armed_outdoors(&mut a);
    let here = a.estimator.state(t(k * 1000)).pos_ned_m;
    let home = a.nav.home_alt_m;
    let o = command(&mut a, k, Command::Takeoff { alt_m: 3.0 });
    assert_eq!(rejected(&o), None);
    // The Takeoff mode's climb, in place, to the height asked for.
    assert_eq!(a.mode(), FlightMode::Takeoff);
    assert!(!a.landed);
    assert!((a.alt_sp - (home + 3.0)).abs() < 1e-4, "{}", a.alt_sp);
    assert!((a.pos_sp_ne[0] - here.x).abs() < 1e-4);
    assert!((a.pos_sp_ne[1] - here.y).abs() < 1e-4);
    // The wind pushes it north at 0.5 m/s for 4 s: the point stays where
    // the climb started and the vehicle is pitched back, nose up, to fly
    // south to it (it faces north).
    a.vn_mps = 0.5;
    let mut o = Outputs::default();
    for dk in 1..4000 {
        a.north_m = 0.5 * dk as f32 / 1000.0;
        o = run(&mut a, k + dk, 1, true);
        assert!(!events(&o).any(|e| matches!(e, Event::PositionReset { .. })));
    }
    let st = o.state;
    assert!(st.pos_ned_m.x - here.x > 0.5, "{}", st.pos_ned_m.x);
    assert_eq!(a.mode(), FlightMode::Takeoff);
    assert!((a.pos_sp_ne[0] - here.x).abs() < 1e-4);
    assert!(o.rate_sp_rps.y > 0.0, "{:?}", o.rate_sp_rps);
}

#[test]
fn take_off_without_a_position_still_climbs_in_althold() {
    let mut a = indoors();
    let o = run(&mut a, 0, 3000, true);
    assert!(o.state.flags.vertical_valid);
    assert!(!o.state.flags.supports_position_control());
    let _ = arm(&mut a, 3000);
    let home = a.nav.home_alt_m;
    let o = command(&mut a, 3001, Command::Takeoff { alt_m: 3.0 });
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(!a.landed);
    assert!(a.takeoff_ramp.is_some());
    assert!((a.alt_sp - (home + 3.0)).abs() < 1e-4, "{}", a.alt_sp);
}

#[test]
fn take_off_ends_in_hold_at_the_requested_height() {
    let mut a = outdoors();
    let k = armed_outdoors(&mut a);
    let home = a.nav.home_alt_m;
    let _ = command(&mut a, k, Command::Takeoff { alt_m: 2.0 });
    assert_eq!(a.mode(), FlightMode::Takeoff);
    // The GNSS climbs 1 m/s to 2.5 m (the height comes from it here).
    a.vd_mps = -1.0;
    let mut hold_at = None;
    for dk in 1..10_000 {
        if a.up_m < 2.5 {
            a.up_m = dk as f32 / 1000.0;
        } else {
            a.vd_mps = 0.0;
        }
        let _ = run(&mut a, k + dk, 1, true);
        if a.mode() == FlightMode::Hold {
            hold_at.get_or_insert(a.estimator.state(t((k + dk) * 1000)).altitude_m() - home);
        }
    }
    let at = hold_at.expect("in Hold");
    assert!((1.5..=2.1).contains(&at), "{at}");
    assert_eq!(a.mode(), FlightMode::Hold);
    // Hold keeps the take-off's height.
    assert!((a.alt_sp - (home + 2.0)).abs() < 1e-4, "{}", a.alt_sp);
    // No height given: TKO_ALT_MAX (2.5 m).
    let mut a = outdoors();
    let k = armed_outdoors(&mut a);
    let home = a.nav.home_alt_m;
    let _ = command(&mut a, k, Command::Takeoff { alt_m: f32::NAN });
    assert_eq!(a.mode(), FlightMode::Takeoff);
    assert!((a.alt_sp - (home + 2.5)).abs() < 1e-4, "{}", a.alt_sp);
}

#[test]
fn a_low_take_off_with_a_position_is_not_done_on_the_ground() {
    // Done 0.5 m under the height would be done at 0.3 m before leaving.
    let mut a = outdoors();
    let k = armed_outdoors(&mut a);
    let _ = command(&mut a, k, Command::Takeoff { alt_m: 0.3 });
    let _ = run(&mut a, k + 1, 200, true);
    assert_eq!(a.mode(), FlightMode::Takeoff);
}

/// A centred-stick RC frame with the throttle at `throttle_us`.
fn sticks(throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, throttle_us, 1500]);
    r.channel_count = 4;
    r
}

/// Indoors with a transmitter, the throttle at the bottom: armed, a
/// take-off command, and the stick at the bottom for 20 ms more, which
/// calls the take-off off (AltHold's height set point back to the
/// ground), then centred, as a pilot who arms with the stick down and
/// lets the ground station take off (DL-new-liftoff). The time, ms.
fn aborted_take_off(a: &mut Site) -> u64 {
    a.rc = Some(sticks(1000));
    let _ = run(a, 0, 3000, true);
    let o = arm(a, 3000);
    assert_eq!(rejected(&o), None);
    let o = command(a, 3001, Command::Takeoff { alt_m: 10.0 });
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(!a.landed);
    let _ = run(a, 3002, 20, true);
    a.rc = Some(sticks(1500));
    3022
}

#[test]
fn a_take_off_that_never_leaves_the_ground_disarms_after_disarm_idle_t() {
    let mut a = indoors();
    let k = aborted_take_off(&mut a);
    // The take-off is not flown again (the stick called it off) and the
    // vehicle sits still: landed again within the lift-off timeout (5 s)
    // and disarmed DISARM_IDLE_T (2 s) after.
    let mut landed_at = None;
    let mut disarmed_at = None;
    for dk in 0..10_000 {
        let o = run(&mut a, k + dk, 1, true);
        if a.landed {
            landed_at.get_or_insert(dk);
        }
        if !o.mode.allows_armed() {
            disarmed_at.get_or_insert(dk);
            break;
        }
    }
    let landed_at = landed_at.expect("landed again");
    assert!(landed_at <= 5100, "{landed_at}");
    let disarmed_at = disarmed_at.expect("disarmed");
    assert!(disarmed_at <= landed_at + 2100, "{landed_at} {disarmed_at}");
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn rc_loss_on_the_ground_after_an_aborted_take_off_disarms_and_never_climbs() {
    let mut a = indoors();
    // A long idle disarm, so the RC loss comes first.
    a.params
        .set(
            &ParamId::from_name("DISARM_IDLE_T"),
            ParamValue::F32(30.0),
            false,
        )
        .unwrap();
    let k = aborted_take_off(&mut a);
    let _ = run(&mut a, k, 6000, true);
    assert!(a.landed);
    assert!(a.mode().allows_armed());
    // The transmitter goes silent: on the ground the failsafe disarms;
    // no Return, no climb.
    a.rc = None;
    for dk in 0..5000 {
        let o = run(&mut a, k + 6000 + dk, 1, true);
        assert_ne!(a.mode(), FlightMode::ReturnToLaunch);
        assert!(
            a.alt_sp <= a.nav.home_alt_m + 0.5 || a.landed,
            "{}",
            a.alt_sp
        );
        if !o.mode.allows_armed() {
            break;
        }
    }
    assert_eq!(a.mode(), FlightMode::Disarmed);
}
