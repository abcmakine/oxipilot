// SPDX-License-Identifier: BSD-3-Clause
//! The fence without a position, its memory, the estimator reset carried
//! into the setpoints and the stick nudge during a forced action
//! (ADR-0035 amendment, review items F1, F3, F4, F5), at the `step()`
//! contract and on the setpoint paths. The flights are in the SITL
//! scenarios (`scenarios/position/*.toml`).
//!
//! This file holds the steps the tests share; the tests are in `fence/`,
//! one file per topic.

use crate::*;
use core_estimator::Report;
use core_types::{GeofenceConfig, ImuSample, ParamId, ParamValue, RcInput, SensorId};

mod escalation;
mod no_position;
mod plan;
mod setpoints;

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

/// The ground station supervises (`RC_NEED` 0), so arming needs no
/// transmitter; `ARM_POS_REQ` as given.
fn ap(strict: bool) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    a.params
        .set(
            &ParamId::from_name("ARM_POS_REQ"),
            ParamValue::I32(if strict { 0 } else { 1 }),
            false,
        )
        .unwrap();
    a
}

/// One still step at `k` ms: IMU, compass, barometer every 20 ms, GNSS at
/// 10 Hz when `gnss`, a heartbeat, the transmitter with its sticks centred
/// and the throttle low, `commands`.
fn step(a: &mut Autopilot, k: u64, gnss: bool, commands: &[StampedCommand]) -> Outputs {
    step_with(a, k, gnss, true, commands)
}

/// [`step`], with the compass fitted or not.
fn step_with(
    a: &mut Autopilot,
    k: u64,
    gnss: bool,
    compass: bool,
    commands: &[StampedCommand],
) -> Outputs {
    step_full(a, k, gnss, compass, 1000, None, commands)
}

/// [`step_with`], with the throttle stick at `throttle_us` and a fence
/// plan uploaded in this step when `fence` is given.
fn step_full(
    a: &mut Autopilot,
    k: u64,
    gnss: bool,
    compass: bool,
    throttle_us: u16,
    fence: Option<&[core_types::FenceItem]>,
    commands: &[StampedCommand],
) -> Outputs {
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
    let baro = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 92_000.0,
        temp_c: 25.0,
    }];
    let fix = [core_types::GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: core_types::GnssFixType::Fix3d,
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
            mag: if compass { &mag } else { &[] },
            baro: if k.is_multiple_of(20) { &baro } else { &[] },
            gnss: if gnss && k.is_multiple_of(100) {
                &fix
            } else {
                &[]
            },
            commands,
            fence,
            gcs_heartbeat: true,
            rc: Some(rc_thr(1500, 1500, throttle_us)),
            ..Inputs::empty()
        },
    )
}

/// Runs still for `n` steps from `k0`; the last output.
fn run(a: &mut Autopilot, k0: u64, n: u64, gnss: bool) -> Outputs {
    let mut last = Outputs::default();
    for k in k0..k0 + n {
        last = step(a, k, gnss, &[]);
    }
    last
}

fn rc_thr(roll_us: u16, pitch_us: u16, throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[roll_us, pitch_us, throttle_us, 1500]);
    r.channel_count = 4;
    r
}

fn rc(roll_us: u16, pitch_us: u16) -> RcInput {
    rc_thr(roll_us, pitch_us, 1500)
}

/// Armed with a position, in the air.
fn flying() -> Autopilot {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 3000, true);
    let o = step(&mut a, 3000, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    a.landed = false;
    a
}

/// A forced fence landing 40 m north of home, hovering still there.
fn forced_landing(roll_us: u16, pitch_us: u16) -> (Autopilot, core_types::State) {
    let mut a = flying();
    a.rc = Some(rc(roll_us, pitch_us));
    a.rc_t = Some(t(3_000_000));
    a.fence_forced = true;
    a.enter_failsafe(t(3_000_000), false, &mut EventQueue::default());
    a.nav.home_ne = Some([0.0, 0.0]);
    a.fence_input = FenceInput {
        home_set: true,
        horizontal_valid: true,
        vertical_valid: true,
        offset_ne_m: [40.0, 0.0],
        height_m: 8.0,
        plan: core_compliance::PlanDistance::NoZones,
    };
    let st = core_types::State {
        pos_ned_m: Vec3::new(40.0, 0.0, -8.0),
        att: core_types::Quat::IDENTITY,
        ..Default::default()
    };
    (a, st)
}
