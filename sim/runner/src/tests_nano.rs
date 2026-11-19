// SPDX-License-Identifier: GPL-3.0-or-later
//! The nano class vehicle (ADR-0024 D3, roadmap CF6) at a 500 Hz loop:
//! a 30 g brushed quad (`QuadParams::quad_nano`), barometer-only height
//! (no GNSS, no compass: D5), flown only through MAVLink. D2 option A,
//! virtual sticks: `COMMAND_LONG` arm, `SET_MODE` AltHold, a stream of
//! `MANUAL_CONTROL` (throttle up, then centred), then `NAV_LAND`; and a
//! link loss with `FS_HOLD_T = 0`, after which the RC-loss chain lands the
//! vehicle by itself. D2 option B (2026-11-19), commanded: `RC_NEED` 0, no
//! RC at all, the ground station's heartbeat, arm, `NAV_TAKEOFF`,
//! `NAV_LAND`; and the heartbeat stopping in the hover or the climb.
//!
//! The core is told only the parameters a user sets on such a vehicle
//! ([`nano_params`]); nothing here names a board. The numbers each test
//! prints are measured in the simulation, not on a vehicle.

use core_autopilot::params::{self, Params};
use core_types::{FlightMode, ParamId, ParamValue};
use oxi_mavlink::{
    CommandAck, CommandLong, Endpoint, Frame, GlobalPositionInt, Heartbeat, MAX_FRAME_LEN,
    ManualControl, Message, Parser, SetMode, cmd, custom_mode, encode, mode_flag, result,
};
use sim_physics::V3;
use sim_vehicles::QuadParams;

use crate::mavlink_link::MavlinkBridge;
use crate::{GustConfig, Sim, SimConfig, StepRecord};
use sim_physics::BodyState;

/// The loop rate of the nano vehicle's board (its board file's `loop_hz`).
const RATE_HZ: f32 = 500.0;
/// Ground station joystick rate, Hz (`MANUAL_CONTROL`).
const STICK_HZ: f32 = 50.0;
/// Take-off height of the first hop (ADR-0024 bench procedure), m.
const HOP_M: f32 = 0.3;

const GCS: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

/// The parameters to set on a nano vehicle (book: "Values to set on a
/// nano vehicle"): the propeller size picks the nano class model, and
/// the failsafe acts at once (no hold over a small indoor area).
fn nano_params() -> Params {
    let mut p = Params::new(&params::DEFS);
    for (name, v) in [("VEH_PROP_IN", 1.77), ("FS_HOLD_T", 0.0)] {
        p.set(&ParamId::from_name(name), ParamValue::F32(v), false)
            .expect("nano parameter refused");
    }
    p
}

/// Indoor air: small gusts (0.2 m/s, 1 s), so the hover has something to
/// hold against.
const INDOOR_AIR: GustConfig = GustConfig {
    sigma_mps: 0.2,
    tau_s: 1.0,
};

/// The nano plant at 500 Hz, the core built from [`nano_params`] the way
/// the firmware builds it, barometer the only height source.
fn nano_sim(seed: u64, quad: QuadParams) -> Sim {
    nano_sim_with(seed, quad, nano_params())
}

fn nano_sim_with(seed: u64, quad: QuadParams, table: Params) -> Sim {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        rate_hz: RATE_HZ,
        quad,
        gust: INDOOR_AIR,
        controller_prop_in: Some(table.f32(params::VEH_PROP_IN)),
        params: Some(table),
        ..SimConfig::default()
    });
    s.sensors_mut().gnss.cfg.common.enabled = false;
    s.sensors_mut().mag.cfg.common.enabled = false;
    // The vehicle's barometer as its driver configures it (BMP388, x8
    // pressure oversampling, IIR 3: about 11 cm RMS, 1.3 Pa), not the
    // generic 3 Pa one.
    s.sensors_mut().baro.cfg.noise_pa = 1.3;
    s
}

fn frame_of<M: Message>(m: &M) -> Frame {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(m, 0, GCS, &mut b);
    let mut p = Parser::new();
    b[..n].iter().find_map(|&x| p.push(x)).expect("frame")
}

/// A joystick with only the throttle (`z`, 0..1000) off centre.
const fn throttle(z: i16) -> ManualControl {
    ManualControl {
        x: 0,
        y: 0,
        z,
        r: 0,
        buttons: 0,
        target: 1,
    }
}

/// A ground station's HEARTBEAT (`MAV_TYPE_GCS`).
const GCS_HEARTBEAT: Heartbeat = Heartbeat {
    custom_mode: 0,
    mav_type: crate::mavlink_link::MAV_TYPE_GCS,
    autopilot: 8,
    base_mode: 0,
    system_status: 4,
    mavlink_version: 3,
};

fn command(command: u16, param1: f32) -> CommandLong {
    CommandLong {
        param1,
        command,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

/// Angle of the body z axis from vertical, degrees.
fn tilt_deg(b: &BodyState) -> f32 {
    let z = b.att.rotate(V3::new(0.0, 0.0, 1.0)).z.clamp(-1.0, 1.0);
    libm::acosf(z).to_degrees()
}

/// A fake ground station on the bridge: it sends the joystick at
/// [`STICK_HZ`] (or nothing, `None`: the link is gone) and reads the
/// height telemetry back.
struct Gcs {
    br: MavlinkBridge,
    parser: Parser,
    /// Last `GLOBAL_POSITION_INT.relative_alt`, m.
    telemetry_alt_m: Option<f32>,
    /// Last `LOCAL_POSITION_NED` (the board's height message): height, m,
    /// and whether it carried north and east.
    local: Option<(f32, bool)>,
    /// The ground station sends its 1 Hz HEARTBEAT (the supervising link
    /// with `RC_NEED` 0); `false`: it is closed.
    heartbeat: bool,
    /// Every `COMMAND_ACK` received: `(command, result)`.
    acks: Vec<(u16, u8)>,
    k: u64,
}

impl Gcs {
    fn new() -> Self {
        Self {
            br: MavlinkBridge::new(),
            parser: Parser::new(),
            telemetry_alt_m: None,
            local: None,
            heartbeat: true,
            acks: Vec::new(),
            k: 0,
        }
    }

    fn send<M: Message>(&mut self, m: &M, s: &mut Sim) {
        self.br.handle(&frame_of(m), s);
    }

    /// One step with the joystick `js`.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "small step counts"
    )]
    fn step(&mut self, s: &mut Sim, js: Option<ManualControl>) -> StepRecord {
        let every = (RATE_HZ / STICK_HZ) as u64;
        if let Some(j) = js
            && self.k.is_multiple_of(every)
        {
            self.send(&j, s);
        }
        if self.heartbeat && self.k.is_multiple_of(RATE_HZ as u64) {
            self.send(&GCS_HEARTBEAT, s);
        }
        self.k += 1;
        let rec = s.step();
        self.br.after_step(&rec, s);
        for d in self.br.take_outbox() {
            for &b in &d {
                let Some(f) = self.parser.push(b) else {
                    continue;
                };
                if let Some(p) = f.parse::<GlobalPositionInt>() {
                    self.telemetry_alt_m = Some(p.relative_alt as f32 * 1e-3);
                } else if let Some(p) = f.parse::<oxi_mavlink::LocalPositionNed>() {
                    self.local = Some((-p.z, p.x.is_finite() && p.y.is_finite()));
                } else if let Some(a) = f.parse::<CommandAck>() {
                    self.acks.push((a.command, a.result));
                }
            }
        }
        rec
    }

    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "small step counts"
    )]
    fn run(
        &mut self,
        s: &mut Sim,
        seconds: f32,
        js: Option<ManualControl>,
        mut each: impl FnMut(&StepRecord),
    ) {
        for _ in 0..(seconds * RATE_HZ) as u64 {
            let r = self.step(s, js);
            each(&r);
        }
    }
}

/// Settle on the ground, arm, AltHold, throttle up until the telemetry
/// height reaches [`HOP_M`], then centre the stick. Returns the take-off
/// time, s.
#[allow(clippy::cast_precision_loss, reason = "small step counts")]
fn hop(s: &mut Sim, g: &mut Gcs) -> f32 {
    g.run(s, 5.0, Some(throttle(0)), |_| {});
    g.send(&command(cmd::COMPONENT_ARM_DISARM, 1.0), s);
    g.run(s, 0.3, Some(throttle(0)), |_| {});
    assert!(s.autopilot().mode().allows_armed(), "did not arm");
    g.send(
        &SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            target_system: 1,
            base_mode: mode_flag::CUSTOM_MODE_ENABLED,
        },
        s,
    );
    g.run(s, 0.1, Some(throttle(0)), |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold, "no AltHold");
    // Throttle up (70 %: a climb of about 1 m/s) until the ground station
    // reads the hop height, then centred.
    let mut n = 0u32;
    while g.telemetry_alt_m.is_none_or(|h| h < HOP_M) {
        let _ = g.step(s, Some(throttle(700)));
        n += 1;
        assert!(n < 10_000, "did not climb to {HOP_M} m in 20 s");
    }
    n as f32 / RATE_HZ
}

/// The hold after centring: largest height error from [`HOP_M`] (true
/// height), largest tilt, both over `seconds` after 1 s of settling.
fn hold(s: &mut Sim, g: &mut Gcs, seconds: f32) -> (f32, f32, f32) {
    g.run(s, 1.0, Some(throttle(500)), |_| {});
    let (mut err, mut tilt, mut sum, mut n): (f32, f32, f32, f32) = (0.0, 0.0, 0.0, 0.0);
    g.run(s, seconds, Some(throttle(500)), |r| {
        let h = r.truth.altitude_m();
        err = err.max((h - HOP_M).abs());
        tilt = tilt.max(tilt_deg(&r.truth));
        sum += h;
        n += 1.0;
    });
    (err, tilt, sum / n)
}

/// Runs until disarmed (at most `seconds`); the first touchdown speed and
/// the largest tilt on the way down.
fn until_disarmed(
    s: &mut Sim,
    g: &mut Gcs,
    seconds: f32,
    js: Option<ManualControl>,
) -> (Option<f32>, f32) {
    let (mut impact, mut tilt) = (None, 0.0f32);
    g.run(s, seconds, js, |r| {
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
        if impact.is_none() {
            tilt = tilt.max(tilt_deg(&r.truth));
        }
    });
    (impact, tilt)
}

#[test]
fn the_nano_parameters_give_the_nano_model_on_the_board_path() {
    let table = nano_params();
    let m = params::vehicle(&table);
    assert_eq!(m, core_vehicle::MultirotorParams::quad_x_nano());
    let s = nano_sim(1, QuadParams::quad_nano());
    let c = s.autopilot().config();
    assert_eq!(c.vehicle, core_vehicle::Vehicle::Multirotor(m));
    assert!((c.loop_rate_hz - 500.0).abs() < f32::EPSILON);
    // The plant is the vehicle the core's anchor describes.
    let p = QuadParams::quad_nano();
    assert_eq!(
        [p.mass_kg, p.arm_m, p.max_thrust_n, p.motor_tau_s],
        [m.mass_kg, m.arm_m, m.max_thrust_n, m.motor_tau_s]
    );
    assert_eq!(
        [p.inertia_kgm2.x, p.inertia_kgm2.y, p.inertia_kgm2.z],
        m.inertia_kgm2.to_array()
    );
    assert_eq!(p.yaw_moment_per_thrust_m, m.yaw_moment_per_thrust_m);
    assert_eq!(p.drag_ns_per_m, m.drag_ns_per_m);
}

/// Take-off, a 0.3 m hover and a landing, driven only by MAVLink at
/// 500 Hz on barometer height.
#[test]
fn nano_hops_to_30_cm_hovers_and_lands_on_virtual_sticks_at_500_hz() {
    let mut s = nano_sim(41, QuadParams::quad_nano());
    let mut g = Gcs::new();
    let up_s = hop(&mut s, &mut g);
    let (err, tilt, mean) = hold(&mut s, &mut g, 5.0);
    // The height message the board sends on the radio: the hover height,
    // and no north/east without GNSS.
    let (h, xy) = g.local.expect("no LOCAL_POSITION_NED");
    assert!(
        (h - HOP_M).abs() < 0.15,
        "LOCAL_POSITION_NED height {h:.3} m"
    );
    assert!(!xy, "north/east sent without a horizontal position");
    g.send(&command(cmd::NAV_LAND, 0.0), &mut s);
    let (impact, land_tilt) = until_disarmed(&mut s, &mut g, 20.0, Some(throttle(500)));
    let v = impact.expect("did not land");
    println!(
        "nano hop: climb {up_s:.2} s, hover 5 s: height error max {err:.3} m (mean height {mean:.3} m), tilt max {tilt:.2} deg; land: tilt max {land_tilt:.2} deg, touchdown {v:.2} m/s"
    );
    assert!(err < 0.15, "height error {err:.3} m");
    assert!(tilt < 3.0, "tilt {tilt:.2} deg");
    assert!(land_tilt < 5.0, "tilt on the way down {land_tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
    assert!(s.vehicle().motor_speeds().iter().all(|m| *m < 0.05));
}

/// The link goes silent in the hover: the bridge stops the RC frames as
/// the firmware's virtual sticks stop, the core's RC timeout starts the
/// failsafe, and with `FS_HOLD_T = 0` it descends at once (no position: a
/// landing in place) and disarms on the ground.
#[test]
fn nano_lands_by_itself_when_the_link_is_lost() {
    let mut s = nano_sim(42, QuadParams::quad_nano());
    let mut g = Gcs::new();
    let _ = hop(&mut s, &mut g);
    let _ = hold(&mut s, &mut g, 2.0);
    let lost_at = s.step_index_us();
    let mut rc_lost_s = None;
    let (mut impact, mut tilt) = (None, 0.0f32);
    #[allow(clippy::cast_precision_loss, reason = "test times")]
    g.run(&mut s, 20.0, None, |r| {
        if rc_lost_s.is_none()
            && r.outputs
                .events
                .iter()
                .any(|(_, e)| e == core_types::Event::RcLost)
        {
            rc_lost_s = Some((r.t_us - lost_at) as f32 * 1e-6);
        }
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
        if impact.is_none() {
            tilt = tilt.max(tilt_deg(&r.truth));
        }
    });
    let after = rc_lost_s.expect("no RcLost event");
    let v = impact.expect("did not land");
    println!(
        "nano link loss: RcLost {after:.2} s after the last stick, tilt max {tilt:.2} deg, touchdown {v:.2} m/s"
    );
    assert!(after < 1.5, "RC loss seen after {after:.2} s");
    assert!(tilt < 5.0, "tilt {tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
}

/// The same hop on a nano vehicle the model does not describe exactly:
/// 20 % heavier, 15 % less thrust, 30 % more inertia, 50 % slower motors.
#[test]
fn nano_hop_survives_model_error() {
    let n = QuadParams::quad_nano();
    let quad = QuadParams {
        mass_kg: n.mass_kg * 1.2,
        max_thrust_n: n.max_thrust_n * 0.85,
        inertia_kgm2: n.inertia_kgm2 * 1.3,
        motor_tau_s: n.motor_tau_s * 1.5,
        ..n
    };
    let mut s = nano_sim(43, quad);
    let mut g = Gcs::new();
    let _ = hop(&mut s, &mut g);
    let (err, tilt, _) = hold(&mut s, &mut g, 5.0);
    g.send(&command(cmd::NAV_LAND, 0.0), &mut s);
    let (impact, _) = until_disarmed(&mut s, &mut g, 20.0, Some(throttle(500)));
    let v = impact.expect("did not land");
    println!(
        "nano hop, model error: height error max {err:.3} m, tilt max {tilt:.2} deg, touchdown {v:.2} m/s"
    );
    assert!(err < 0.2, "height error {err:.3} m");
    assert!(tilt < 5.0, "tilt {tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

/// Half roll stick for 1.5 s in the hover, then centred: the largest roll,
/// the overshoot past the stick's tilt, and the largest roll from 0.5 s
/// after the release (what is left of the step), degrees.
fn roll_step(s: &mut Sim, g: &mut Gcs) -> (f32, f32, f32) {
    let roll = |b: &BodyState| {
        libm::asinf(b.att.rotate(V3::new(0.0, 1.0, 0.0)).z.clamp(-1.0, 1.0)).to_degrees()
    };
    let half_right = ManualControl {
        y: 500,
        ..throttle(500)
    };
    let mut peak = 0.0f32;
    g.run(s, 1.5, Some(half_right), |r| {
        peak = peak.max(roll(&r.truth))
    });
    let held = roll(s.truth());
    g.run(s, 0.5, Some(throttle(500)), |_| {});
    let mut rest = 0.0f32;
    g.run(s, 1.0, Some(throttle(500)), |r| {
        rest = rest.max(roll(&r.truth).abs())
    });
    (peak, peak - held, rest)
}

/// Why the nano class exists: on the nano plant the class model follows a
/// roll stick step cleanly. The brushless law at 2 inches (what the old
/// lower bound of `VEH_PROP_IN` gave such a vehicle: about 13 times its
/// effectiveness and 50 times its thrust) is measured beside it: the
/// learned thrust gain (bounded 0.3..5) cannot bridge that, so it does not
/// even leave the ground.
#[test]
fn nano_follows_a_roll_stick_step_and_the_brushless_law_is_measured_beside_it() {
    let mut s = nano_sim(44, QuadParams::quad_nano());
    let mut g = Gcs::new();
    let _ = hop(&mut s, &mut g);
    let _ = hold(&mut s, &mut g, 1.0);
    let (peak, over, rest) = roll_step(&mut s, &mut g);
    println!(
        "nano roll step (half stick): peak {peak:.2} deg, overshoot {over:.2} deg, after release {rest:.2} deg"
    );
    // Half stick is 15 degrees (as on the other vehicles); gusts on top.
    assert!((peak - 15.0).abs() < 2.0, "peak {peak:.2} deg");
    assert!(over < 1.5, "overshoot {over:.2} deg");
    assert!(rest < 2.5, "after release {rest:.2} deg");

    let mut table = nano_params();
    table
        .set(
            &ParamId::from_name("VEH_PROP_IN"),
            ParamValue::F32(2.0),
            false,
        )
        .expect("2 inches");
    let mut s = nano_sim_with(44, QuadParams::quad_nano(), table);
    let mut g = Gcs::new();
    let mut tilt = 0.0f32;
    let mut flew = true;
    let mut cmd_max = 0.0f32;
    g.run(&mut s, 5.0, Some(throttle(0)), |_| {});
    g.send(&command(cmd::COMPONENT_ARM_DISARM, 1.0), &mut s);
    g.run(&mut s, 0.3, Some(throttle(0)), |_| {});
    g.send(
        &SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            target_system: 1,
            base_mode: mode_flag::CUSTOM_MODE_ENABLED,
        },
        &mut s,
    );
    g.run(&mut s, 3.0, Some(throttle(700)), |r| {
        tilt = tilt.max(tilt_deg(&r.truth));
        flew &= r.truth.altitude_m() < 5.0;
        cmd_max = r.outputs.actuators.motors[..4]
            .iter()
            .fold(cmd_max, |a, &m| a.max(m));
    });
    let h = s.truth().altitude_m();
    println!(
        "nano plant on the 2-inch brushless model: 3 s of 70 % stick in AltHold: height {h:.2} m, motor command max {cmd_max:.2}, tilt max {tilt:.1} deg"
    );
    assert!(flew, "ran away");
    assert!(h < 0.05, "the 2-inch model lifted the nano plant: {h:.2} m");
}

/// The nano parameters with the ground station as the supervising link.
fn nano_params_no_rc() -> Params {
    let mut p = nano_params();
    p.set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .expect("RC_NEED 0");
    p
}

/// `NAV_TAKEOFF` with the height in param7 (relative, as ArduPilot and PX4
/// ground stations send it).
fn takeoff_cmd(alt_m: f32) -> CommandLong {
    CommandLong {
        param7: alt_m,
        ..command(cmd::NAV_TAKEOFF, 0.0)
    }
}

/// Settles 5 s on the ground with the ground station's heartbeat and no
/// RC at all, arms by command; asserts the arm was acknowledged.
fn arm_without_rc(s: &mut Sim, g: &mut Gcs) {
    g.run(s, 5.0, None, |_| {});
    assert!(!s.rc_on(), "an RC transmitter is on");
    g.send(&command(cmd::COMPONENT_ARM_DISARM, 1.0), s);
    g.run(s, 0.1, None, |_| {});
    assert_eq!(
        g.acks.last(),
        Some(&(cmd::COMPONENT_ARM_DISARM, result::ACCEPTED)),
        "arm: {:?}",
        s.autopilot()
            .arm_refusal(core_types::Timestamp::from_micros(s.step_index_us()))
    );
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

/// The commanded first hop (ADR-0024 D2 option B): with `RC_NEED` 0 and no
/// RC transmitter at all, MAVLink arm, `NAV_TAKEOFF` to 0.3 m, a 5 s hover
/// on barometer height, `NAV_LAND`; the height loop is closed on board.
#[test]
#[allow(clippy::cast_precision_loss, reason = "small step counts")]
fn nano_takes_off_by_command_hovers_and_lands_without_any_rc() {
    let mut s = nano_sim_with(51, QuadParams::quad_nano(), nano_params_no_rc());
    let mut g = Gcs::new();
    arm_without_rc(&mut s, &mut g);
    // Out of range is refused (DENIED), nothing moves.
    g.send(&takeoff_cmd(0.0), &mut s);
    g.run(&mut s, 0.05, None, |_| {});
    assert_eq!(g.acks.last(), Some(&(cmd::NAV_TAKEOFF, result::DENIED)));
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    g.send(&takeoff_cmd(HOP_M), &mut s);
    g.run(&mut s, 0.05, None, |_| {});
    assert_eq!(g.acks.last(), Some(&(cmd::NAV_TAKEOFF, result::ACCEPTED)));
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    // The climb: until the telemetry reads 90 % of the hop.
    let mut n = 0u32;
    let mut highest = 0.0f32;
    while g.telemetry_alt_m.is_none_or(|h| h < 0.9 * HOP_M) {
        let r = g.step(&mut s, None);
        highest = highest.max(r.truth.altitude_m());
        n += 1;
        assert!(n < 5_000, "did not climb to {HOP_M} m in 10 s");
    }
    let up_s = n as f32 / RATE_HZ;
    // Settle 2 s, then 5 s of hover: true height, tilt, drift.
    g.run(&mut s, 2.0, None, |r| {
        highest = highest.max(r.truth.altitude_m());
    });
    let (mut err, mut tilt, mut drift): (f32, f32, f32) = (0.0, 0.0, 0.0);
    let start = s.truth().pos_ned_m;
    g.run(&mut s, 5.0, None, |r| {
        err = err.max((r.truth.altitude_m() - HOP_M).abs());
        tilt = tilt.max(tilt_deg(&r.truth));
        let d = r.truth.pos_ned_m - start;
        drift = drift.max(libm::sqrtf(d.x * d.x + d.y * d.y));
        assert_eq!(r.outputs.mode, FlightMode::AltHold);
    });
    let (h, _) = g.local.expect("no LOCAL_POSITION_NED");
    g.send(&command(cmd::NAV_LAND, 0.0), &mut s);
    let (impact, land_tilt) = until_disarmed(&mut s, &mut g, 20.0, None);
    let v = impact.expect("did not land");
    println!(
        "nano commanded hop: climb to 90 % {up_s:.2} s, highest {highest:.3} m; hover 5 s: height error max {err:.3} m, tilt max {tilt:.2} deg, drift {drift:.2} m; telemetry {h:.3} m; land: tilt max {land_tilt:.2} deg, touchdown {v:.2} m/s"
    );
    assert!(highest < HOP_M + 0.15, "overshoot to {highest:.3} m");
    assert!(err < 0.15, "height error {err:.3} m");
    assert!(tilt < 3.0, "tilt {tilt:.2} deg");
    assert!(land_tilt < 5.0, "tilt on the way down {land_tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert!(g.acks.contains(&(cmd::NAV_LAND, result::ACCEPTED)));
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
    assert!(s.vehicle().motor_speeds().iter().all(|m| *m < 0.05));
}

/// Runs until disarmed (at most 20 s) with the ground station closed:
/// when the core said `GroundStationLost` (s after `from_us`), the true
/// height then, the touchdown speed and the largest tilt before it.
#[allow(clippy::cast_precision_loss, reason = "test times")]
fn after_link_loss(s: &mut Sim, g: &mut Gcs, from_us: u64) -> (f32, f32, f32, f32) {
    let (mut lost, mut h_lost, mut impact, mut tilt) = (None, 0.0f32, None, 0.0f32);
    g.heartbeat = false;
    g.run(s, 20.0, None, |r| {
        if lost.is_none()
            && r.outputs
                .events
                .iter()
                .any(|(_, e)| e == core_types::Event::GroundStationLost)
        {
            lost = Some((r.t_us - from_us) as f32 * 1e-6);
            h_lost = r.truth.altitude_m();
        }
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
        if impact.is_none() {
            tilt = tilt.max(tilt_deg(&r.truth));
        }
    });
    (
        lost.expect("no GroundStationLost"),
        h_lost,
        impact.expect("did not land"),
        tilt,
    )
}

/// The ground station closes during the commanded hover: within the 3 s
/// heartbeat timeout the core sees the loss, and with `FS_HOLD_T` 0 lands
/// at once (no position: in place) and disarms on the ground.
#[test]
fn nano_lands_by_itself_when_the_ground_station_goes_silent_in_the_hover() {
    let mut s = nano_sim_with(52, QuadParams::quad_nano(), nano_params_no_rc());
    let mut g = Gcs::new();
    arm_without_rc(&mut s, &mut g);
    g.send(&takeoff_cmd(HOP_M), &mut s);
    g.run(&mut s, 6.0, None, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    let h = s.truth().altitude_m();
    assert!((h - HOP_M).abs() < 0.15, "not hovering: {h:.3} m");
    let from = s.step_index_us();
    let (lost, h_lost, v, tilt) = after_link_loss(&mut s, &mut g, from);
    println!(
        "nano ground station silent in the hover: lost after {lost:.2} s at {h_lost:.2} m, tilt max {tilt:.2} deg, touchdown {v:.2} m/s"
    );
    // At most 1 s since the last heartbeat at the close, plus 3 s.
    assert!(lost <= 4.01, "seen after {lost:.2} s");
    assert!(h_lost > 0.15, "landed before the loss was seen");
    assert!(tilt < 5.0, "tilt {tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
}

/// The ground station is already silent when the take-off starts (its
/// last heartbeat 2.5 s before): the loss comes in the climb, which turns
/// into a landing.
#[test]
fn nano_lands_when_the_ground_station_goes_silent_in_the_climb() {
    let mut table = nano_params_no_rc();
    // A higher hop, so the climb lasts past the loss.
    table
        .set(
            &ParamId::from_name("TKO_ALT_MAX"),
            ParamValue::F32(1.5),
            false,
        )
        .expect("TKO_ALT_MAX");
    let mut s = nano_sim_with(53, QuadParams::quad_nano(), table);
    let mut g = Gcs::new();
    arm_without_rc(&mut s, &mut g);
    // The ground station's last heartbeat: the latest whole second.
    let last_hb = s.step_index_us() / 1_000_000 * 1_000_000;
    g.heartbeat = false;
    #[allow(clippy::cast_precision_loss, reason = "test times")]
    let wait = 2.5 - (s.step_index_us() - last_hb) as f32 * 1e-6;
    g.run(&mut s, wait, None, |_| {});
    g.send(&takeoff_cmd(5.0), &mut s);
    g.run(&mut s, 0.05, None, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    let (lost, h_lost, v, tilt) = after_link_loss(&mut s, &mut g, last_hb);
    println!(
        "nano ground station silent in the climb: lost {lost:.2} s after the last heartbeat at {h_lost:.2} m, tilt max {tilt:.2} deg, touchdown {v:.2} m/s"
    );
    assert!(lost > 2.9 && lost < 3.1, "lost after {lost:.2} s");
    assert!(
        h_lost > 0.05 && h_lost < 1.2,
        "not in the climb: {h_lost:.2} m"
    );
    assert!(s.truth().altitude_m() < 0.05);
    assert!(tilt < 5.0, "tilt {tilt:.2} deg");
    assert!(v < 1.0, "touchdown {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
}
