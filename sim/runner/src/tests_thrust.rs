// SPDX-License-Identifier: BSD-3-Clause
//! Thrust and torque: low stick hover, Manual, the learned thrust gain, the yaw torque low-pass.

use super::*;

/// A small, strong quad (thrust-to-weight 6.5) hovers at about 15 % stick;
/// the core does not know where hover is before it learns the hover
/// thrust (`THR_HOVER`, ADR-0030). Before the hover thrust was learned, a level hover in Stabilize was "wants down and
/// still" and latched `landed` in the air within 300 ms, and a gentle
/// take-off never left `landed` at all: no torque, no hover learning, and
/// the vehicle fell over at 1 m. Manual throttle now needs the stick at the
/// bottom to land, and a climb or a rise to take off.
#[test]
fn stabilize_hover_at_a_low_stick_keeps_torque_and_a_real_landing_is_seen() {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 31,
        quad: other_vehicle(0.25, 0.065, 4.0),
        params: Some(table_for(0.25, 0.065, 4.0)),
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Hover stick: the motor command (ADR-0030), sqrt(2.45 N / 16 N).
    let hover_us = 1000.0 + 1000.0 * libm::sqrtf((0.25 * 9.806_65) / 16.0);
    // A gentle take-off (0.25 m/s, below the old 0.3 m/s take-off
    // threshold) to a level hover at 1 m, nothing learned: the stick never
    // reaches `THR_HOVER` (0.5 by default).
    let mut zero_torque = 0;
    let mut tilt: f32 = 0.0;
    let mut low: f32 = f32::MAX;
    for i in 0..8000 {
        let thr = pilot_throttle(s.truth(), hover_us, 1.0);
        s.set_rc(Some([MID, MID, thr, MID]));
        let r = s.step();
        let airborne = r.truth.altitude_m() > 0.05;
        zero_torque +=
            usize::from(airborne && r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0);
        tilt = tilt.max(tilt_deg(&r.truth));
        if i > 2000 {
            low = low.min(r.truth.altitude_m());
        }
    }
    assert_eq!(zero_torque, 0, "landed latched in the air");
    assert!(tilt < 5.0, "tilt {tilt:.1} deg in hover");
    assert!(low > 0.3, "sank to {low:.2} m");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Down gently to the ground, then the stick to the bottom: landed.
    let mut n = 0;
    while !s.truth().on_ground {
        let thr = pilot_throttle(s.truth(), hover_us, -1.0);
        s.set_rc(Some([MID, MID, thr, MID]));
        let _ = s.step();
        n += 1;
        assert!(n < 20_000, "did not come down");
    }
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    let mut landed = false;
    run_for(&mut s, 3.0, |r| {
        landed = r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0;
    });
    assert!(landed, "a real landing was not detected");
    assert!(s.truth().on_ground);
}

/// Stabilize to Manual in the air: the rate loop's integrator keeps its trim
/// (a weak motor needs a steady torque), so the switch gives no step.
#[test]
fn stabilize_to_manual_in_the_air_gives_no_torque_step() {
    let mut q = QuadParams::quad_x_2kg();
    q.thrust_scale[0] = 0.85;
    let mut s = sim_with(32, q, V3::ZERO, GustConfig::default());
    take_off(&mut s, 3.0);
    run_for(&mut s, 3.0, |_| {});
    let mut before = core_types::Vec3::ZERO;
    run_for(&mut s, 0.05, |r| {
        before = r.outputs.demanded_wrench.torque_nm
    });
    // Normalised torque (ADR-0030): the weak motor's trim is the integrator.
    assert!(before.max_abs() > 0.01, "no trim torque: {before:?}");
    s.send_command(Command::SetMode(FlightMode::Manual));
    let mut step: f32 = 0.0;
    run_for(&mut s, 0.05, |r| {
        assert_eq!(r.outputs.mode, FlightMode::Manual);
        step = step.max((r.outputs.demanded_wrench.torque_nm - before).max_abs());
    });
    assert!(
        step < 0.3 * before.max_abs(),
        "torque step {step:.3} N m from {before:?}"
    );
}

/// B5: AltHold take-off to 3 m, 5 s hold, stick down to land and disarm.
/// Returns the highest altitude of the climb-and-hold part and whether the
/// disarm raised `HoverThrustLearned`.
fn hop(s: &mut Sim) -> (f32, Option<f32>) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(s, 0.5, |_| {});
    s.send_command(Command::SetMode(FlightMode::AltHold));
    s.set_rc(Some([MID, MID, 1650, MID]));
    let mut top: f32 = 0.0;
    let mut n = 0;
    while s.truth().altitude_m() < 3.0 {
        let r = s.step();
        top = top.max(r.truth.altitude_m());
        n += 1;
        assert!(n < 20_000, "did not reach 3 m in 20 s");
    }
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(s, 5.0, |r| top = top.max(r.truth.altitude_m()));
    s.set_rc(Some([MID, MID, 1100, MID]));
    let mut learned = None;
    let mut i = 0;
    while s.autopilot().mode() != FlightMode::Disarmed {
        let r = s.step();
        for (_, e) in r.outputs.events.iter() {
            if let Event::HoverThrustLearned { hover: gain } = e {
                learned = Some(gain);
            }
        }
        i += 1;
        assert!(i < 20_000, "did not land and disarm in 20 s");
    }
    (top, learned)
}

/// B5: the hover thrust learned in a flight is written to `THR_HOVER` at
/// disarm; an autopilot built from that table (a restart: the board loads
/// the saved table) starts from it instead of the default.
#[test]
fn the_learned_thrust_gain_survives_a_restart() {
    let cfg = SimConfig {
        duration_s: 0.0,
        seed: 15,
        quad: other_vehicle(2.0, 0.25, 24.0),
        params: Some(core_autopilot::params::Params::DEFAULT),
        ..SimConfig::default()
    };
    let mut first = Sim::new(cfg);
    assert_eq!(
        first.autopilot().hover_thrust(),
        core_autopilot::params::THR_HOVER_DEFAULT
    );
    let (top1, learned) = hop(&mut first);
    let gain = first.autopilot().hover_thrust();
    assert_eq!(learned, Some(gain));
    // The vehicle hovers at a command of sqrt(19.6 / 96) = 0.452.
    assert!(
        (gain - 0.452).abs() < 0.03,
        "learned {gain:.3}, vehicle 0.452"
    );
    let saved = *first.autopilot().params();
    assert_eq!(saved.hover.thr_hover, gain);

    let mut second = Sim::new(SimConfig {
        params: Some(saved),
        ..cfg
    });
    assert_eq!(second.autopilot().hover_thrust(), gain);
    let (top2, _) = hop(&mut second);
    println!("climb-and-hold top: first boot {top1:.3} m, after restart {top2:.3} m");
    assert!(top2 < 3.5, "after restart: overshoot to {top2:.2} m");
}

/// The yaw torque's low-pass (DL353). On the 3-inch vehicle, whose
/// rotor momentum is large against its yaw inertia, a Stabilize hover kept a
/// fast yaw limit cycle, with the motors swinging between idle and full and
/// the vehicle turning at up to 4 rad/s. Filtered, the hover holds its yaw
/// and the motors stay together; a yaw stick still turns the vehicle, and
/// the 2 kg quad as well.
#[test]
fn the_yaw_torque_low_pass_stops_the_small_vehicles_yaw_limit_cycle_and_keeps_the_stick() {
    for (name, mass, arm, thrust) in [("3 inch", 0.25, 0.065, 4.0), ("2 kg", 2.0, 0.25, 12.0)] {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 31,
            quad: other_vehicle(mass, arm, thrust),
            params: Some(table_for(mass, arm, thrust)),
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        let hover_us = 1000.0 + 1000.0 * libm::sqrtf((mass * 9.806_65) / (4.0 * thrust));
        let mut wz_max: f32 = 0.0;
        let mut spread_max: f32 = 0.0;
        for i in 0..8000 {
            let thr = pilot_throttle(s.truth(), hover_us, 1.0);
            s.set_rc(Some([MID, MID, thr, MID]));
            let r = s.step();
            if i > 3000 {
                wz_max = wz_max.max(r.truth.omega_body_rps.z.abs());
                let m = &r.outputs.actuators.motors[..4];
                let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
                let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
                spread_max = spread_max.max(hi - lo);
            }
        }
        assert!(
            wz_max < 0.3,
            "{name}: yaw rate up to {wz_max:.2} rad/s in hover"
        );
        assert!(
            spread_max < 0.3,
            "{name}: motor spread up to {spread_max:.2} in hover"
        );
        // Full yaw stick for 1 s: at least half the stick's 150 deg/s.
        let mut peak: f32 = 0.0;
        for _ in 0..1000 {
            let thr = pilot_throttle(s.truth(), hover_us, 1.0);
            s.set_rc(Some([MID, MID, thr, 2000]));
            let r = s.step();
            peak = peak.max(r.truth.omega_body_rps.z.abs());
        }
        assert!(
            peak > 0.5 * 150.0_f32.to_radians(),
            "{name}: yaw rate {peak:.2} rad/s on the stick"
        );
    }
}
