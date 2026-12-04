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
