// SPDX-License-Identifier: BSD-3-Clause
//! ADR-0037 in a mission (review item F13): a GNSS glitch of 2 s, 6 s and
//! 20 s and a permanent loss while a mission holds at a waypoint in a
//! 3.4 m/s wind with gusts. The scenario format cannot upload a mission, so
//! these flights are here; the same faults in PositionHold and Return are
//! the `scenarios/position/gnss_glitch_*` and `gnss_loss_*` files.
//!
//! A glitch is a 15 m jump north of the reported position (its Doppler
//! velocity stays right): the gate refuses the position, the velocity
//! still fuses, the estimate stays valid on it (PX4) and the mission holds
//! where it is; after 7 s of refusals the estimator resets to the receiver
//! and the waypoint, a place, stays where it was (so a glitch longer than
//! that is flown on the wrong receiver, as in PX4). A loss is the receiver
//! going silent: 5 s of dead reckoning on the IMU, then the failsafe's
//! level descent (PX4's Descend) drifts with the wind.

use core_types::geo::LocalOrigin;
use core_types::{Command, FlightMode, MissionItem};
use sim_physics::{Environment, V3};

use crate::{GustConfig, Sim, SimConfig};

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;

/// What the fault is, from 5 s after the waypoint is reached.
#[derive(Clone, Copy, Debug)]
enum Fault {
    /// The reported position jumps 15 m north for this long, s.
    Glitch(f32),
    /// The receiver goes silent for good.
    Loss,
}

/// Flies: take off to 10 m, waypoint 20 m north held 60 s, Return. The
/// fault starts 5 s after the waypoint is reached. Returns the largest
/// true distance from the waypoint over the 40 s from the fault's start,
/// whether the mission was still flying at its end, and the resets.
#[allow(clippy::cast_possible_truncation, reason = "small offsets")]
fn fly(fault: Fault) -> (f32, bool, usize) {
    let mut q = sim_vehicles::QuadParams::quad_x_2kg();
    q.drag_ns_per_m = 0.5;
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 701,
        env: Environment {
            wind_ned_mps: V3::new(3.0, 1.6, 0.0),
            ..Environment::default()
        },
        quad: q,
        gust: GustConfig {
            sigma_mps: 1.0,
            tau_s: 3.0,
        },
        ..SimConfig::default()
    });
    s.sensors_mut().gnss.cfg.drift_sigma_m = 0.5;
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    for _ in 0..5000 {
        let _ = s.step();
    }
    s.send_command(Command::Arm);
    for _ in 0..300 {
        let _ = s.step();
    }
    let st = s.step().outputs.state;
    let o = LocalOrigin::new(st.origin_lat_1e7, st.origin_lon_1e7, st.origin_alt_mm);
    let wp = (20.0_f32, 0.0_f32);
    s.upload_mission(vec![
        MissionItem::Takeoff { alt_m: 10.0 },
        MissionItem::Waypoint {
            lat_1e7: st.origin_lat_1e7 + (wp.0 / o.m_per_lat) as i32,
            lon_1e7: st.origin_lon_1e7 + (wp.1 / o.m_per_lon) as i32,
            alt_m: 10.0,
            hold_s: 60.0,
            accept_radius_m: 1.5,
        },
        MissionItem::ReturnToLaunch,
    ]);
    let _ = s.step();
    s.send_command(Command::MissionStart { from_item: 0 });
    let dist = |s: &Sim| {
        let p = s.truth().pos_ned_m;
        libm::sqrtf((p.x - wp.0) * (p.x - wp.0) + (p.y - wp.1) * (p.y - wp.1))
    };
    // Until it holds at the waypoint, then 5 s more.
    let mut k = 0;
    while dist(&s) > 1.5 {
        let _ = s.step();
        k += 1;
        assert!(k < 60_000, "waypoint not reached");
    }
    for _ in 0..5000 {
        let _ = s.step();
    }
    assert_eq!(s.autopilot().mode(), FlightMode::Mission);
    match fault {
        Fault::Glitch(_) => s.sensors_mut().gnss.cfg.offset_m = [15.0, 0.0],
        Fault::Loss => s.sensors_mut().gnss.cfg.common.enabled = false,
    }
    let mut worst: f32 = 0.0;
    let mut resets = 0;
    for i in 0..40_000u32 {
        if let Fault::Glitch(d) = fault
            && i == (d * 1000.0) as u32
        {
            s.sensors_mut().gnss.cfg.offset_m = [0.0; 2];
        }
        let r = s.step();
        resets += r
            .outputs
            .events
            .iter()
            .filter(|(_, e)| matches!(e, core_types::Event::PositionReset { .. }))
            .count();
        worst = worst.max(dist(&s));
    }
    (worst, s.autopilot().mode() == FlightMode::Mission, resets)
}

#[test]
fn a_mission_holds_its_waypoint_through_gnss_glitches_and_a_loss_ends_in_the_descent() {
    for (fault, max) in [
        (Fault::Glitch(2.0), 2.0),
        (Fault::Glitch(6.0), 2.0),
        // Longer than the reset time: the estimator resets to the wrong
        // receiver after 7 s and the waypoint, a place, is then flown 15 m
        // off (PX4 alike), until the reset back 7 s after the glitch.
        (Fault::Glitch(20.0), 16.5),
    ] {
        let (worst, flying, resets) = fly(fault);
        eprintln!("{fault:?}: worst {worst:.2} m from the waypoint, resets {resets}");
        assert!(flying, "{fault:?}: the mission must still fly");
        assert!(worst < max, "{fault:?}: {worst:.2} m from the waypoint");
    }
    // A loss: 5 s on the IMU, then the level descent with the wind.
    let (worst, flying, _) = fly(Fault::Loss);
    eprintln!("Loss: worst {worst:.2} m from the waypoint");
    assert!(!flying);
    assert!(worst > 10.0, "it drifts with the wind once descending");
}
