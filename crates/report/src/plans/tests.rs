// SPDX-License-Identifier: BSD-3-Clause
//! The plans over the mission protocol: what a ground station sees.

use super::transfer::{Action, RETRIES, RETRY_MS, Reply, Transfer, core_item};
use super::*;
use core_types::{FenceShape, MissionError};
use oxi_mavlink::{
    Endpoint, Frame, Message, MissionAck, MissionClearAll, MissionCount, MissionRequestInt,
    MissionRequestList, cmd, frame, mission_result, mission_type,
};

const GCS: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

fn frame_of<M: Message>(m: &M) -> Frame {
    let mut payload = [0u8; 255];
    m.write(&mut payload);
    Frame {
        seq: 0,
        from: GCS,
        msgid: M::ID,
        payload,
        len: 255,
    }
}

/// RAM medium: survives "reboots" (a new shelf) while the test holds it.
struct Ram(std::vec::Vec<u8>);

impl Medium for Ram {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read(&mut self, at: usize, buf: &mut [u8]) -> bool {
        self.0.get(at..at + buf.len()).is_some_and(|s| {
            buf.copy_from_slice(s);
            true
        })
    }
    fn write(&mut self, at: usize, data: &[u8]) -> bool {
        self.0.get_mut(at..at + data.len()).is_some_and(|s| {
            s.copy_from_slice(data);
            true
        })
    }
}

/// Storage for a shelf: a core of 6 mission items, 5 fence items, 3
/// rally points, the upload room of 6.
struct Store {
    staging: [MissionItem; 6],
    f: [FenceItem; 5],
    r: [RallyPoint; 3],
}

impl Store {
    fn new() -> Self {
        Self {
            staging: [MissionItem::Land; 6],
            f: [FenceItem::EMPTY; 5],
            r: [RallyPoint::EMPTY; 3],
        }
    }

    fn shelf(&mut self) -> Shelf<'_> {
        Shelf::new(Room {
            mission_capacity: 6,
            staging: &mut self.staging,
            fence: &mut self.f,
            rally: &mut self.r,
        })
    }
}

fn wp(k: i32) -> MissionItemInt {
    MissionItemInt {
        command: cmd::NAV_WAYPOINT,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        x: 410_000_000 + k,
        y: 290_000_000,
        z: 15.0,
        param2: 2.0,
        ..MissionItemInt::default()
    }
}

fn vertex(k: i32) -> MissionItemInt {
    MissionItemInt {
        command: cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
        frame: frame::GLOBAL_INT,
        param1: 3.0,
        x: 410_000_000 + k,
        y: 290_000_000,
        mission_type: mission_type::FENCE,
        ..MissionItemInt::default()
    }
}

fn rally_pt(k: i32) -> MissionItemInt {
    MissionItemInt {
        command: cmd::NAV_RALLY_POINT,
        frame: frame::GLOBAL_RELATIVE_ALT,
        x: 410_000_000 + k,
        y: 290_000_000,
        z: 30.0,
        mission_type: mission_type::RALLY,
        ..MissionItemInt::default()
    }
}

fn acked(a: Action) -> u8 {
    match a {
        Action::Send(Reply::Ack(MissionAck { result, .. })) => result,
        other => panic!("not an ack: {other:?}"),
    }
}

/// Uploads `items` of type `ty`: the actions after the last item; the
/// core accepts a mission.
fn upload(
    t: &mut Transfer,
    shelf: &mut Shelf<'_>,
    mut medium: Option<&mut (dyn Medium + 'static)>,
    ty: u8,
    items: &[MissionItemInt],
) -> Action {
    let count = u16::try_from(items.len()).unwrap();
    let mut a = t.handle(
        &frame_of(&MissionCount {
            count,
            mission_type: ty,
            ..MissionCount::default()
        }),
        0,
        shelf,
        medium.as_deref_mut(),
    );
    for (k, it) in items.iter().enumerate() {
        if k == 0 && !matches!(a, Action::Send(Reply::Request(_))) {
            // Refused at the count.
            return a;
        }
        assert!(
            matches!(a, Action::Send(Reply::Request(MissionRequestInt { seq, mission_type, .. })) if usize::from(seq) == k && mission_type == ty),
            "{a:?}"
        );
        let it = MissionItemInt {
            seq: u16::try_from(k).unwrap(),
            mission_type: ty,
            ..*it
        };
        a = t.handle(&frame_of(&it), 0, shelf, medium.as_deref_mut());
    }
    if let Action::MissionToCore(n) = a {
        assert_eq!(n, count);
        let r = t.mission_answered(Ok(()), shelf, medium).unwrap();
        return Action::Send(r);
    }
    a
}

#[test]
fn each_plan_uploads_and_downloads_by_its_own_type() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    let ok = mission_result::ACCEPTED;
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 0, &[wp(0), wp(1)])),
        ok
    );
    // What the core was handed (it holds the mission in force).
    let core = shelf.staged_mission(2).to_vec();
    assert_eq!(core[1], convert::mission_from_mav(&wp(1)).unwrap());
    let fence = [vertex(0), vertex(10), vertex(20)];
    assert_eq!(acked(upload(&mut t, &mut shelf, None, 1, &fence)), ok);
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 2, &[rally_pt(5)])),
        ok
    );
    assert_eq!(
        (
            shelf.len(PlanKind::Mission),
            shelf.fence().len(),
            shelf.rally().len()
        ),
        (2, 3, 1)
    );
    assert_eq!(
        shelf.fence()[1].shape,
        FenceShape::PolygonInclusion { vertices: 3 }
    );
    for (ty, n) in [(0u8, 2u16), (1, 3), (2, 1)] {
        let a = t.handle(
            &frame_of(&MissionRequestList {
                mission_type: ty,
                ..MissionRequestList::default()
            }),
            0,
            &mut shelf,
            None,
        );
        assert!(
            matches!(a, Action::Send(Reply::Count(MissionCount { count, mission_type, .. })) if count == n && mission_type == ty),
            "{a:?}"
        );
        let mut a = t.handle(
            &frame_of(&MissionRequestInt {
                seq: n - 1,
                mission_type: ty,
                ..MissionRequestInt::default()
            }),
            0,
            &mut shelf,
            None,
        );
        if let Action::ItemFromCore { seq, peer } = a {
            assert_eq!(ty, 0);
            a = Action::Send(core_item(peer, seq, core.get(usize::from(seq)).copied()));
        }
        let Action::Send(Reply::Item(it)) = a else {
            panic!("{a:?}")
        };
        assert_eq!(
            (it.seq, it.mission_type, it.target_system),
            (n - 1, ty, 255)
        );
        let mut a = t.handle(
            &frame_of(&MissionRequestInt {
                seq: n,
                mission_type: ty,
                ..MissionRequestInt::default()
            }),
            0,
            &mut shelf,
            None,
        );
        if let Action::ItemFromCore { seq, peer } = a {
            a = Action::Send(core_item(peer, seq, core.get(usize::from(seq)).copied()));
        }
        assert_eq!(acked(a), mission_result::INVALID_SEQUENCE);
    }
    // Downloaded items read back as uploaded.
    assert_eq!(
        core_item(GCS, 1, core.get(1).copied()),
        Reply::Item(MissionItemInt {
            target_system: 255,
            target_component: 190,
            ..convert::mission_to_mav(1, core[1])
        })
    );
    assert_eq!(convert::mission_to_mav(1, core[1]).x, wp(1).x);
    assert_eq!(shelf.item(PlanKind::Rally, 0).map(|m| m.z), Some(30.0));
    assert_eq!(
        shelf.item(PlanKind::Fence, 2).map(|m| m.x),
        Some(vertex(20).x)
    );
}

#[test]
fn a_full_store_refuses_with_no_space_and_keeps_the_plan() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    upload(&mut t, &mut shelf, None, 2, &[rally_pt(1)]);
    let four = [rally_pt(1), rally_pt(2), rally_pt(3), rally_pt(4)];
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 2, &four)),
        mission_result::NO_SPACE
    );
    assert_eq!(shelf.rally().len(), 1);
    assert!(!t.busy());
}

#[test]
fn a_partial_upload_leaves_the_previous_plan_in_force() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    upload(&mut t, &mut shelf, None, 0, &[wp(0)]);
    // Three announced, one sent, then silence.
    let _ = t.handle(
        &frame_of(&MissionCount {
            count: 3,
            ..MissionCount::default()
        }),
        0,
        &mut shelf,
        None,
    );
    let _ = t.handle(
        &frame_of(&MissionItemInt { seq: 0, ..wp(7) }),
        0,
        &mut shelf,
        None,
    );
    let mut now = 0;
    let mut asked = 0;
    let last = loop {
        now += RETRY_MS;
        match t.poll(now) {
            Some(Reply::Request(r)) => {
                assert_eq!(r.seq, 1);
                asked += 1;
            }
            Some(other) => break other,
            None => panic!("no answer at {now}"),
        }
    };
    assert_eq!(asked, RETRIES);
    assert!(
        matches!(last, Reply::Ack(MissionAck { result, .. }) if result == mission_result::OPERATION_CANCELLED)
    );
    // Nothing went to the core: the mission in force is its one item.
    assert_eq!(shelf.len(PlanKind::Mission), 1);
    assert!(!t.busy());
}

#[test]
fn a_partial_fence_upload_leaves_the_fence_and_rally_in_force() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    upload(
        &mut t,
        &mut shelf,
        None,
        1,
        &[vertex(0), vertex(1), vertex(2)],
    );
    upload(&mut t, &mut shelf, None, 2, &[rally_pt(4)]);
    let fence = shelf.fence().to_vec();
    let rally = shelf.rally().to_vec();
    // Five announced (the shared upload room is overwritten), two sent.
    let _ = t.handle(
        &frame_of(&MissionCount {
            count: 5,
            mission_type: 1,
            ..MissionCount::default()
        }),
        0,
        &mut shelf,
        None,
    );
    for k in 0..2u16 {
        let _ = t.handle(
            &frame_of(&MissionItemInt {
                seq: k,
                ..vertex(100)
            }),
            0,
            &mut shelf,
            None,
        );
    }
    let mut now = 0;
    while !matches!(t.poll(now), Some(Reply::Ack(_))) {
        now += RETRY_MS;
    }
    assert_eq!(shelf.fence(), fence.as_slice());
    assert_eq!(shelf.rally(), rally.as_slice());
}

#[test]
fn an_unsupported_item_ends_the_upload_and_keeps_the_plan() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    upload(
        &mut t,
        &mut shelf,
        None,
        1,
        &[vertex(0), vertex(1), vertex(2)],
    );
    let circle_amsl_return = MissionItemInt {
        command: cmd::NAV_FENCE_RETURN_POINT,
        frame: frame::GLOBAL_INT,
        ..vertex(0)
    };
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 1, &[circle_amsl_return])),
        mission_result::UNSUPPORTED_FRAME
    );
    // A mission command in the fence plan.
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 1, &[wp(0)])),
        mission_result::UNSUPPORTED
    );
    // A two-vertex polygon.
    let two = MissionItemInt {
        param1: 2.0,
        ..vertex(0)
    };
    assert_eq!(
        acked(upload(&mut t, &mut shelf, None, 1, &[two])),
        mission_result::INVALID
    );
    assert_eq!(shelf.fence().len(), 3);
}

#[test]
fn a_clear_empties_only_its_plan_and_type_255_all() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    upload(&mut t, &mut shelf, None, 0, &[wp(0)]);
    upload(
        &mut t,
        &mut shelf,
        None,
        1,
        &[vertex(0), vertex(1), vertex(2)],
    );
    upload(&mut t, &mut shelf, None, 2, &[rally_pt(0)]);
    let clear = |ty| {
        frame_of(&MissionClearAll {
            mission_type: ty,
            ..MissionClearAll::default()
        })
    };
    assert_eq!(
        acked(t.handle(&clear(mission_type::FENCE), 0, &mut shelf, None)),
        mission_result::ACCEPTED
    );
    assert_eq!(
        (
            shelf.len(PlanKind::Mission),
            shelf.len(PlanKind::Fence),
            shelf.len(PlanKind::Rally)
        ),
        (1, 0, 1)
    );
    let a = t.handle(&clear(mission_type::ALL), 0, &mut shelf, None);
    assert_eq!(a, Action::MissionToCore(0));
    assert_eq!(shelf.staged_mission(0), &[]);
    let r = t.mission_answered(Ok(()), &mut shelf, None).unwrap();
    assert!(matches!(
        r,
        Reply::Ack(MissionAck {
            result: 0,
            mission_type: 255,
            ..
        })
    ));
    assert!(shelf.is_empty());
}

#[test]
fn a_mission_the_core_refuses_is_acked_with_its_reason_and_not_put_in_force() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    let _ = t.handle(
        &frame_of(&MissionCount {
            count: 1,
            ..MissionCount::default()
        }),
        0,
        &mut shelf,
        None,
    );
    let a = t.handle(
        &frame_of(&MissionItemInt { seq: 0, ..wp(3) }),
        0,
        &mut shelf,
        None,
    );
    assert_eq!(a, Action::MissionToCore(1));
    assert_eq!(shelf.staged_mission(1).len(), 1);
    // Another upload while the core decides is refused.
    let busy = t.handle(
        &frame_of(&MissionCount {
            count: 1,
            mission_type: 2,
            ..MissionCount::default()
        }),
        0,
        &mut shelf,
        None,
    );
    assert_eq!(acked(busy), mission_result::DENIED);
    let r = t
        .mission_answered(Err(MissionError::Busy), &mut shelf, None)
        .unwrap();
    assert!(matches!(r, Reply::Ack(MissionAck { result, .. }) if result == mission_result::DENIED));
    assert_eq!(shelf.len(PlanKind::Mission), 0);
}

#[test]
fn a_reboot_keeps_each_plan() {
    let mut ram = Ram(std::vec![0u8; 2048]);
    {
        let mut st = Store::new();
        let mut shelf = st.shelf();
        assert_eq!(shelf.load(&mut ram), &[]);
        assert_eq!(shelf.keeping(), Keeping::Kept);
        let mut t = Transfer::new();
        upload(
            &mut t,
            &mut shelf,
            Some(&mut ram),
            0,
            &[wp(0), wp(1), wp(2)],
        );
        upload(
            &mut t,
            &mut shelf,
            Some(&mut ram),
            1,
            &[vertex(0), vertex(1), vertex(2)],
        );
        upload(
            &mut t,
            &mut shelf,
            Some(&mut ram),
            2,
            &[rally_pt(0), rally_pt(1)],
        );
        // The fence is cleared again: the clear is kept too.
        let a = t.handle(
            &frame_of(&MissionClearAll {
                mission_type: 1,
                ..MissionClearAll::default()
            }),
            0,
            &mut shelf,
            Some(&mut ram),
        );
        assert_eq!(acked(a), mission_result::ACCEPTED);
    }
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mission = shelf.load(&mut ram).to_vec();
    assert_eq!(mission.len(), 3);
    assert_eq!(mission[2], convert::mission_from_mav(&wp(2)).unwrap());
    // Handed to the core: no upload overwrites it until the core answers,
    // and its answer acks no one.
    let mut t = Transfer::new();
    t.loaded(3);
    let busy = t.handle(
        &frame_of(&MissionCount {
            count: 1,
            mission_type: 2,
            ..MissionCount::default()
        }),
        0,
        &mut shelf,
        Some(&mut ram),
    );
    assert_eq!(acked(busy), mission_result::DENIED);
    assert_eq!(t.mission_answered(Ok(()), &mut shelf, Some(&mut ram)), None);
    assert_eq!(shelf.len(PlanKind::Mission), 3);
    assert!(!t.busy());
    assert_eq!(shelf.fence().len(), 0);
    assert_eq!(shelf.rally().len(), 2);
    assert_eq!(
        shelf.item(PlanKind::Rally, 1).map(|m| m.x),
        Some(rally_pt(1).x)
    );
}

#[test]
fn a_small_medium_lowers_the_capacity_so_an_accepted_plan_is_kept() {
    let mut ram = Ram(std::vec![0u8; 400]);
    let mut st = Store::new();
    let mut shelf = st.shelf();
    assert_eq!(shelf.capacity(PlanKind::Mission), 6);
    shelf.load(&mut ram);
    // 400 B: fence 5 x 13 and rally 3 x 12 in two slots each, the mission
    // gets (400 - 2 x 81 - 2 x 52) / 2 = 67 B a slot: 2 items.
    assert_eq!(shelf.capacity(PlanKind::Fence), 5);
    assert_eq!(shelf.capacity(PlanKind::Mission), 2);
    let mut t = Transfer::new();
    assert_eq!(
        acked(upload(
            &mut t,
            &mut shelf,
            Some(&mut ram),
            0,
            &[wp(0), wp(1), wp(2)]
        )),
        mission_result::NO_SPACE
    );
}

#[test]
fn a_fence_with_a_polygon_cut_short_is_refused_and_the_fence_stays() {
    let mut st = Store::new();
    let mut shelf = st.shelf();
    let mut t = Transfer::new();
    let whole = [vertex(0), vertex(1), vertex(2)];
    let a = upload(&mut t, &mut shelf, None, 1, &whole);
    assert_eq!(acked(a), mission_result::ACCEPTED);
    let v = shelf.fence_version();
    let fence = shelf.fence().to_vec();
    // A triangle announced with two vertices.
    let a = upload(&mut t, &mut shelf, None, 1, &whole[..2]);
    assert_eq!(acked(a), mission_result::INVALID);
    assert_eq!(shelf.fence(), fence.as_slice());
    assert_eq!(shelf.fence_version(), v, "the core is not handed a fence");
}

#[test]
fn a_change_of_speed_item_goes_both_ways_and_a_climb_speed_is_refused() {
    let m = convert::mission_to_mav(3, MissionItem::ChangeSpeed { speed_mps: 9.0 });
    assert_eq!(
        (m.command, m.param1, m.param2),
        (cmd::DO_CHANGE_SPEED, 1.0, 9.0)
    );
    assert_eq!(
        convert::mission_from_mav(&m),
        Ok(MissionItem::ChangeSpeed { speed_mps: 9.0 })
    );
    let climb = MissionItemInt { param1: 2.0, ..m };
    assert_eq!(
        convert::mission_from_mav(&climb),
        Err(mission_result::UNSUPPORTED)
    );
}
