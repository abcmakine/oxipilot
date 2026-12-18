// SPDX-License-Identifier: BSD-3-Clause
//! Fence and rally plans, plan sizes and the plans file.

use super::*;

/// GCS side of an upload of plan `ty` (ADR-0057 NP1).
fn upload_plan(sim: &mut Sim, br: &mut MavlinkBridge, ty: u8, items: &[MissionItemInt]) -> u8 {
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            mission_type: ty,
            ..MissionCount::default()
        }),
        sim,
    );
    for _ in 0..200 {
        let rec = sim.step();
        br.after_step(&rec, sim);
        let f = decode_all(&br.take_outbox());
        if let Some(a) = first::<MissionAck>(&f) {
            assert_eq!(a.mission_type, ty);
            return a.result;
        }
        if let Some(r) = first::<MissionRequestInt>(&f) {
            assert_eq!(r.mission_type, ty);
            let it = MissionItemInt {
                mission_type: ty,
                ..items[usize::from(r.seq)]
            };
            br.handle(&frame_of(&it), sim);
        }
    }
    panic!("no MISSION_ACK");
}

/// GCS side of a download of plan `ty`.
fn download_plan(sim: &mut Sim, br: &mut MavlinkBridge, ty: u8) -> Vec<MissionItemInt> {
    br.handle(
        &frame_of(&MissionRequestList {
            mission_type: ty,
            ..MissionRequestList::default()
        }),
        sim,
    );
    let n = first::<MissionCount>(&decode_all(&br.take_outbox())).expect("count");
    assert_eq!(n.mission_type, ty);
    (0..n.count)
        .map(|seq| {
            br.handle(
                &frame_of(&MissionRequestInt {
                    seq,
                    mission_type: ty,
                    ..MissionRequestInt::default()
                }),
                sim,
            );
            first::<MissionItemInt>(&decode_all(&br.take_outbox())).expect("item")
        })
        .collect()
}

fn fence_plan() -> Vec<MissionItemInt> {
    let v = |seq: u16, dx: i32| MissionItemInt {
        seq,
        command: cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
        frame: frame::GLOBAL_INT,
        param1: 3.0,
        x: 410_000_000 + dx,
        y: 290_000_000,
        ..MissionItemInt::default()
    };
    vec![
        v(0, 0),
        v(1, 1000),
        v(2, 2000),
        MissionItemInt {
            seq: 3,
            command: cmd::NAV_FENCE_CIRCLE_EXCLUSION,
            frame: frame::GLOBAL_INT,
            param1: 15.0,
            x: 410_000_500,
            y: 290_000_500,
            ..MissionItemInt::default()
        },
    ]
}

fn rally_plan() -> Vec<MissionItemInt> {
    vec![MissionItemInt {
        seq: 0,
        command: cmd::NAV_RALLY_POINT,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        x: 410_001_000,
        y: 290_001_000,
        z: 25.0,
        ..MissionItemInt::default()
    }]
}

#[test]
fn fence_and_rally_upload_and_download_by_type_without_touching_the_mission() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let ok = mission_result::ACCEPTED;
    let takeoff = [item(0, cmd::NAV_TAKEOFF, 5.0)];
    assert_eq!(upload(&mut sim, &mut br, &takeoff).result, ok);
    let fence = fence_plan();
    assert_eq!(
        upload_plan(&mut sim, &mut br, mission_type::FENCE, &fence),
        ok
    );
    let rally = rally_plan();
    assert_eq!(
        upload_plan(&mut sim, &mut br, mission_type::RALLY, &rally),
        ok
    );
    assert_eq!(sim.autopilot().mission().len(), 1);
    let fence = download_plan(&mut sim, &mut br, mission_type::FENCE);
    assert_eq!(fence.len(), 4);
    assert_eq!(
        (fence[3].command, fence[3].param1, fence[3].x),
        (cmd::NAV_FENCE_CIRCLE_EXCLUSION, 15.0, 410_000_500)
    );
    let rally = download_plan(&mut sim, &mut br, mission_type::RALLY);
    assert_eq!((rally.len(), rally[0].z), (1, 25.0));
    // A clear of the fence leaves the mission and the rally points.
    br.handle(
        &frame_of(&MissionClearAll {
            mission_type: mission_type::FENCE,
            ..MissionClearAll::default()
        }),
        &mut sim,
    );
    let ack = first::<MissionAck>(&decode_all(&br.take_outbox())).expect("ack");
    assert_eq!(ack.result, ok);
    assert!(download_plan(&mut sim, &mut br, mission_type::FENCE).is_empty());
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::RALLY).len(),
        1
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::MISSION).len(),
        1
    );
}

#[test]
fn a_mission_too_large_for_the_vehicle_is_refused_with_no_space() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(crate::SITL_MISSION_ITEMS + 1).unwrap(),
            ..MissionCount::default()
        }),
        &mut sim,
    );
    let a = first::<MissionAck>(&decode_all(&br.take_outbox())).expect("ack");
    assert_eq!(a.result, mission_result::NO_SPACE);
}

#[test]
fn a_restart_with_the_plans_file_keeps_each_plan_and_hands_the_mission_to_the_core() {
    let path = std::env::temp_dir().join(format!("oxi-plans-{}.bin", std::process::id()));
    let _ = std::fs::remove_file(&path);
    {
        let mut sim = Sim::new(SimConfig::default());
        let mut br = MavlinkBridge::new();
        br.keep_plans_in(plans::FileMedium::open(path.clone()), &mut sim);
        let ok = mission_result::ACCEPTED;
        let items = [item(0, cmd::NAV_TAKEOFF, 4.0), item(1, cmd::NAV_LAND, 0.0)];
        assert_eq!(upload(&mut sim, &mut br, &items).result, ok);
        let fence = fence_plan();
        assert_eq!(
            upload_plan(&mut sim, &mut br, mission_type::FENCE, &fence),
            ok
        );
        let rally = rally_plan();
        assert_eq!(
            upload_plan(&mut sim, &mut br, mission_type::RALLY, &rally),
            ok
        );
    }
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.keep_plans_in(plans::FileMedium::open(path.clone()), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    // The loaded mission is in the core, without an ack to anyone.
    assert_eq!(sim.autopilot().mission().len(), 2);
    assert!(first::<MissionAck>(&decode_all(&br.take_outbox())).is_none());
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::MISSION).len(),
        2
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::FENCE).len(),
        4
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::RALLY).len(),
        1
    );
    let _ = std::fs::remove_file(&path);
}
