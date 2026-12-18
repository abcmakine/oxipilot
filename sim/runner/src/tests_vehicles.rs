// SPDX-License-Identifier: BSD-3-Clause
//! Vehicles the core's model does not describe, and every frame.

use super::*;

/// The core is told nothing of the vehicle's size, mass or motor thrust
/// (ADR-0030; the frame and the spin only). It learns the hover thrust in
/// flight (PX4's estimator), so a height mode works on all of these. Before
/// the hover thrust was learned and before a touchdown had to survive a
/// thrust ramp, AltHold cut the motors in the air at thrust-to-weight 3.6
/// and ran away to 90 m at 6.5.
#[test]
fn vehicles_the_model_does_not_describe_fly_and_land_in_althold() {
    for (name, mass, arm, thrust, _prop) in [
        ("reference", 2.0f32, 0.25f32, 12.0f32, None),
        ("weak, thrust-to-weight 1.6", 2.0, 0.25, 8.0, None),
        ("strong, thrust-to-weight 4.9", 2.0, 0.25, 24.0, None),
        (
            "5 inch, 0.6 kg, thrust-to-weight 6.1",
            0.6,
            0.11,
            9.0,
            Some(5.0),
        ),
        (
            "3 inch, 0.25 kg, thrust-to-weight 6.5",
            0.25,
            0.065,
            4.0,
            Some(3.0),
        ),
        (
            "heavy, 4 kg, thrust-to-weight 2.0",
            4.0,
            0.35,
            20.0,
            Some(14.0),
        ),
    ] {
        // The defaults only (a table of its own, not the SITL airframe's
        // hover thrust): nothing about the vehicle is told to the core.
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 14,
            quad: other_vehicle(mass, arm, thrust),
            params: Some(table_for(mass, arm, thrust)),
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        // Take off from the ground in AltHold: the worst case, nothing
        // learned yet.
        s.set_rc(Some([MID, MID, 1650, MID]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "{name}: did not reach 3 m in 20 s");
        }
        s.set_rc(Some([MID, MID, MID, MID]));
        let mut top: f32 = 0.0;
        run_for(&mut s, 4.0, |r| top = top.max(r.truth.altitude_m()));
        assert!(top < 3.5, "{name}: overshoot to {top:.2} m");
        let hold = s.truth().altitude_m();
        assert!(hold > 2.5, "{name}: sank to {hold:.2} m");
        let mut dev: f32 = 0.0;
        run_for(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs())
        });
        assert!(dev < 0.15, "{name}: height wanders {dev:.3} m");
        // What was learned is the vehicle's hover command, within PX4's
        // range of the default 0.5 +- 0.2 (a vehicle outside it stops at
        // the bound: known behaviour of the base values, ADR-0030).
        let truth = libm::sqrtf(mass * 9.806_65 / (4.0 * thrust));
        let want = truth;
        let learned = s.autopilot().hover_thrust();
        assert!(
            (learned - want).abs() < 0.05,
            "{name}: hover {learned:.3}, vehicle {truth:.3}"
        );
        // The attitude loop does not mind the size either.
        s.set_rc(Some([1700, MID, MID, MID]));
        run_for(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((12.0..15.5).contains(&roll), "{name}: roll {roll:.1} deg");
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 2.0, |_| {});
        // Down with the stick: lands, and the touchdown does not teach the
        // gain anything (the ground, not the motors, carries the vehicle).
        s.set_rc(Some([MID, MID, 1100, MID]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "{name}: did not land and disarm in 20 s");
        }
        assert!(s.truth().altitude_m() < 0.05, "{name}: disarmed in the air");
        let after = s.autopilot().hover_thrust();
        assert!(
            (after / learned - 1.0).abs() < 0.1,
            "{name}: touchdown moved the hover thrust {learned:.3} -> {after:.3}"
        );
    }
}

/// One firmware, every frame (ADR-0016): the core is told the frame, the
/// simulator flies that geometry. Each takes off in AltHold from the
/// ground, holds height, follows a roll step and lands.
#[test]
fn every_frame_takes_off_holds_height_and_lands() {
    for code in 0..6u8 {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 21,
            quad: QuadParams {
                frame: code,
                ..QuadParams::quad_x_2kg()
            },
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        s.set_rc(Some([MID, MID, 1650, MID]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "frame {code}: did not reach 3 m");
        }
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 4.0, |_| {});
        let hold = s.truth().altitude_m();
        let mut dev: f32 = 0.0;
        let mut tilt: f32 = 0.0;
        run_for(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs());
            tilt = tilt.max(tilt_deg(&r.truth));
        });
        assert!(dev < 0.15, "frame {code}: height wanders {dev:.3} m");
        assert!(tilt < 3.0, "frame {code}: tilt {tilt:.2} deg in hover");
        s.set_rc(Some([1700, MID, MID, MID]));
        run_for(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((12.0..15.5).contains(&roll), "frame {code}: roll {roll:.1}");
        s.set_rc(Some([MID, MID, 1100, MID]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "frame {code}: did not land");
        }
        assert!(s.truth().altitude_m() < 0.05);
    }
}
