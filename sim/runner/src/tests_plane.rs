// SPDX-License-Identifier: BSD-3-Clause
//! The plane plant against the core (ADR-0052 FW4): the plant's layout
//! table is the core's, and the core boots the plant's layout.

use super::*;
use core_vehicle::airframe::{AIRFRAMES, Role};
use sim_vehicles::plane::{PlaneAirframe, PlaneParams, airframes};

#[test]
fn the_plant_layouts_are_the_core_airframes() {
    assert_eq!(AIRFRAMES.len(), airframes::AIRFRAMES.len());
    for core in &AIRFRAMES {
        let plant = PlaneAirframe::from_code(core.code)
            .unwrap_or_else(|| panic!("{}: no plant layout", core.name));
        assert_eq!(plant.motors, core.motors(), "{}", core.name);
        let surfaces: Vec<_> = core
            .actuators
            .iter()
            .filter(|a| matches!(a.role, Role::Surface(_)))
            .collect();
        assert_eq!(plant.surfaces.len(), surfaces.len(), "{}", core.name);
        for (k, (p, c)) in plant.surfaces.iter().zip(&surfaces).enumerate() {
            assert_eq!(
                (p.roll, p.pitch, p.yaw),
                (c.roll, c.pitch, c.yaw),
                "{} servo {}",
                core.name,
                k + 1
            );
        }
    }
}

fn plane_sim(p: PlaneParams) -> Sim {
    Sim::new(SimConfig {
        plane: Some(p),
        held: true,
        initial_alt_m: 1.8,
        duration_s: 1.0,
        ..SimConfig::default()
    })
}

#[test]
fn the_core_boots_the_plant_as_a_plane_of_its_layout() {
    for p in [
        PlaneParams::trainer_1kg(),
        PlaneParams::flying_wing_800g(),
        PlaneParams::trainer_1kg().on(&airframes::V_TAIL),
    ] {
        let sim = plane_sim(p);
        let v = sim.autopilot().config().vehicle;
        let a = v.plane().expect("a plane").airframe;
        assert_eq!(a.code, p.airframe.code, "{}", p.airframe.name);
    }
}

#[test]
fn the_quad_stays_the_default_and_flies_no_plane() {
    let sim = Sim::new(SimConfig::default());
    assert!(sim.plane().is_none());
    assert!(sim.autopilot().config().vehicle.plane().is_none());
}

#[test]
fn a_held_plane_stays_in_the_hand_until_thrown_then_flies_off() {
    let mut sim = plane_sim(PlaneParams::trainer_1kg());
    for _ in 0..500 {
        let r = sim.step();
        assert_eq!(r.truth.pos_ned_m, V3::new(0.0, 0.0, -1.8));
        assert!(r.air.is_some());
    }
    sim.launch(11.0);
    for _ in 0..200 {
        sim.step();
    }
    // The 0.2 s push is over: it left the hand level at the throw speed.
    let v = sim.truth().vel_ned_mps;
    assert!((v.x - 11.0).abs() < 0.3 && v.y.abs() < 1e-6, "{v:?}");
    let x = sim.truth().pos_ned_m.x;
    assert!((x - 1.1).abs() < 0.05, "the hand's stroke {x}");
    for _ in 0..1000 {
        sim.step();
    }
    assert!(sim.truth().pos_ned_m.x > 10.0);
    assert!(!sim.truth().on_ground);
}

/// A Stabilize flight (ADR-0052 FW5): `p` held at 1.8 m (short enough
/// for the SITL's 300 m fence), the parameters `params` set, armed in Stabilize at
/// 5 s, the RC `script` (time, sticks; `None`: the transmitter silent)
/// from 5.5 s, thrown at 11 m/s at 6 s, flown to `end_s`. `each` sees
/// every step after the throw with its time and true roll and pitch,
/// degrees.
fn fly_stabilize(
    p: PlaneParams,
    seed: u64,
    params: &[(&str, f32)],
    script: &[(f32, Option<[u16; 4]>)],
    end_s: f32,
    mut each: impl FnMut(f32, &StepRecord, f32, f32),
) {
    use core_types::{Command, FlightMode, ParamId, ParamValue};
    let mut sim = Sim::new(SimConfig {
        plane: Some(p),
        held: true,
        initial_alt_m: 1.8,
        duration_s: end_s,
        seed,
        ..SimConfig::default()
    });
    for (name, v) in params {
        sim.set_param(ParamId::from_name(name), ParamValue::F32(*v));
    }
    sim.set_rc(Some([1500, 1500, 1000, 1500]));
    let (mut t, mut next) = (0.0f32, 0);
    let (mut armed, mut moded, mut thrown) = (false, false, false);
    while t < end_s {
        while next < script.len() && t >= script[next].0 {
            sim.set_rc(script[next].1);
            next += 1;
        }
        if !armed && t >= 5.0 {
            sim.send_command(Command::Arm);
            armed = true;
        }
        if !moded && t >= 5.3 {
            sim.send_command(Command::SetMode(FlightMode::Stabilize));
            moded = true;
        }
        if !thrown && t >= 6.0 {
            sim.launch(11.0);
            thrown = true;
        }
        let r = sim.step();
        #[allow(clippy::cast_precision_loss, reason = "seconds of a test")]
        {
            t = r.t_us as f32 * 1e-6;
        }
        if thrown {
            let (roll, pitch) = super::plane::roll_pitch_deg(r.truth.att);
            each(t, &r, roll, pitch);
        }
    }
}

const CENTRED_60: Option<[u16; 4]> = Some([1500, 1500, 1600, 1500]);

#[test]
fn stabilize_holds_the_wings_level_on_both_airframes_and_every_seed() {
    for p in [PlaneParams::trainer_1kg(), PlaneParams::flying_wing_800g()] {
        for seed in 1..=4 {
            let name = p.airframe.name;
            fly_stabilize(
                p,
                seed,
                &[],
                &[(5.5, CENTRED_60)],
                21.0,
                |t, r, roll, pitch| {
                    assert!(roll.abs() < 3.0, "{name} seed {seed} t {t}: roll {roll}");
                    assert!(
                        (-3.0..8.0).contains(&pitch),
                        "{name} {seed} {t}: pitch {pitch}"
                    );
                    assert!(
                        !(t > 6.5 && r.truth.on_ground),
                        "{name} {seed}: down at {t}"
                    );
                },
            );
        }
    }
}

#[test]
fn full_roll_stick_banks_to_fw_r_lim_on_both_airframes_and_every_seed() {
    let right = Some([2000, 1500, 1600, 1500]);
    for p in [PlaneParams::trainer_1kg(), PlaneParams::flying_wing_800g()] {
        for seed in 1..=3 {
            let name = p.airframe.name;
            let script = [(5.5, CENTRED_60), (12.0, right), (18.0, CENTRED_60)];
            fly_stabilize(p, seed, &[], &script, 24.0, |t, _, roll, _| {
                if (14.0..18.0).contains(&t) {
                    assert!((35.0..50.0).contains(&roll), "{name} {seed} {t}: {roll}");
                }
                if t > 20.0 {
                    assert!(roll.abs() < 3.0, "{name} {seed} {t}: not level, {roll}");
                }
            });
        }
    }
}

#[test]
fn a_lower_fw_r_lim_caps_the_stick_and_the_navigation() {
    // The limit is a parameter: FW_R_LIM 30 caps the stick's bank, and
    // the navigation's (ADR-0060): RC lost at 14 s with a position, the
    // hold circles where it was lost and Return turns home and climbs on a
    // circle, never past the limit. (FW_FS_BANK flies the circle only
    // without a position: core test `plane::tests`.)
    let right = Some([2000, 1500, 1600, 1500]);
    let script = [
        (5.5, CENTRED_60),
        (9.0, right),
        (13.0, CENTRED_60),
        (14.0, None),
    ];
    let params = [("FW_R_LIM", 30.0)];
    let (mut bank, mut circle) = (f32::MIN, (f32::MAX, f32::MIN));
    fly_stabilize(
        PlaneParams::trainer_1kg(),
        7,
        &params,
        &script,
        34.0,
        |t, _, roll, _| {
            if (9.0..13.0).contains(&t) {
                bank = bank.max(roll);
            }
            if t > 14.5 {
                circle = (circle.0.min(roll), circle.1.max(roll));
            }
        },
    );
    assert!((26.0..34.0).contains(&bank), "stick bank {bank}");
    assert!(
        circle.1 > 15.0 && circle.0 > -34.0 && circle.1 < 34.0,
        "navigation bank {circle:?}"
    );
}
