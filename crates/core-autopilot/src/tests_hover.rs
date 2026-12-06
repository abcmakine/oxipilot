// SPDX-License-Identifier: BSD-3-Clause
//! The stored hover thrust (B5) at the `step()` contract.

extern crate std;

use super::tests::{desk_step, events, on_the_desk, rc8};
use super::*;
use core_types::{ParamId, ParamValue};

// ------------------------------------------------ stored hover thrust (B5)

/// Off the bench, armed on the desk, throttle 1600 for `ms` steps counted
/// as in the air (the 1 m rule set aside: the desk cannot rise), then the
/// arm switch low: on a still accelerometer the estimate settles on the
/// collective that holds the desk's 1 g. Returns the disarm step's output.
fn learn_and_disarm(ms: u64) -> (Autopilot, Outputs) {
    let mut a = on_the_desk(false);
    for k in 1502..1502 + ms {
        a.in_air = true;
        let _ = desk_step(&mut a, k, rc8(1600, 2000, 1000));
    }
    assert!(!a.landed);
    let o = desk_step(&mut a, 1502 + ms, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    (a, o)
}

fn learned_hover(o: &Outputs) -> Option<f32> {
    events(o).find_map(|e| match e {
        Event::HoverThrustLearned { hover } => Some(hover),
        _ => None,
    })
}

#[test]
fn a_flight_that_learned_the_hover_thrust_writes_it_at_disarm() {
    let (a, o) = learn_and_disarm(6000);
    let h = a.hover_thrust();
    assert!(
        (h - params::THR_HOVER_DEFAULT).abs() > 0.01,
        "the desk taught nothing: {h}"
    );
    assert_eq!(learned_hover(&o), Some(h));
    assert_eq!(a.params().hover.thr_hover, h);
}

#[test]
fn a_short_hop_does_not_write_a_half_learned_hover_thrust() {
    let (a, o) = learn_and_disarm(500);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn an_arm_that_never_left_the_ground_does_not_write_the_hover_thrust() {
    let mut a = on_the_desk(false);
    for k in 1502..6000 {
        let _ = desk_step(&mut a, k, rc8(1000, 2000, 1000));
    }
    assert!(a.landed);
    let o = desk_step(&mut a, 6000, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn the_bench_profile_never_writes_the_hover_thrust() {
    let mut a = on_the_desk(true);
    for k in 1502..6000 {
        a.in_air = true;
        let _ = desk_step(&mut a, k, rc8(1500, 2000, 1000));
    }
    let o = desk_step(&mut a, 6000, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn a_new_autopilot_starts_from_the_stored_hover_thrust() {
    let (a, _) = learn_and_disarm(6000);
    let b = Autopilot::new(Config {
        params: *a.params(),
        ..Config::sitl()
    });
    assert_eq!(b.hover_thrust(), a.hover_thrust());
}

#[test]
fn every_arm_starts_from_thr_hover_so_a_reset_learns_again() {
    let (mut a, _) = learn_and_disarm(6000);
    assert!(a.hover_thrust() != params::THR_HOVER_DEFAULT);
    assert!(
        a.params
            .set(
                &ParamId::from_name("THR_HOVER"),
                ParamValue::F32(params::THR_HOVER_DEFAULT),
                false
            )
            .is_ok()
    );
    for k in 7503..7600 {
        let _ = desk_step(&mut a, k, rc8(1000, 1000, 1000));
    }
    let _ = desk_step(&mut a, 7600, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

#[test]
fn a_nonsense_stored_hover_thrust_falls_back_to_the_default() {
    // A stored image whose THR_HOVER entry is NaN, then 0.95 (beyond the
    // bound 0.8), with a valid checksum: the load skips the entry and the
    // autopilot starts from the default.
    for bad in [f32::NAN, 0.95, -1.0, f32::INFINITY] {
        let p = Params::DEFAULT;
        // Room for any build's table (the store's limit is the firmware's).
        let mut img = [0u8; 8192];
        let n = p.encode(&mut img);
        let at = oxi_params::STORAGE_OVERHEAD - 4
            + Params::DEFAULT
                .index_of(&ParamId::from_name("THR_HOVER"))
                .unwrap()
                * oxi_params::ENTRY_LEN;
        img[at + 17..at + 21].copy_from_slice(&bad.to_le_bytes());
        let crc = oxi_params::crc32(&img[..n - 4]);
        img[n - 4..n].copy_from_slice(&crc.to_le_bytes());
        let mut q = Params::DEFAULT;
        assert_eq!(
            q.load(&img[..n]).map(|(_, skipped)| skipped),
            Ok(1),
            "{bad}"
        );
        let a = Autopilot::new(Config {
            params: q,
            ..Config::sitl()
        });
        assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT, "{bad}");
    }
}
