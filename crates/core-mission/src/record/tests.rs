// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const LEN: usize = 4096;

/// A RAM medium that stops writing after `budget` bytes (a power cut).
struct Ram {
    b: [u8; LEN],
    budget: usize,
}

impl Ram {
    fn new() -> Self {
        Self {
            b: [0xA5; LEN],
            budget: usize::MAX,
        }
    }
}

impl Medium for Ram {
    fn len(&self) -> usize {
        LEN
    }
    fn read(&mut self, at: usize, buf: &mut [u8]) -> bool {
        match self.b.get(at..at + buf.len()) {
            Some(s) => {
                buf.copy_from_slice(s);
                true
            }
            None => false,
        }
    }
    fn write(&mut self, at: usize, data: &[u8]) -> bool {
        for (k, &v) in data.iter().enumerate() {
            if self.budget == 0 {
                return true;
            }
            self.budget -= 1;
            self.b[at + k] = v;
        }
        true
    }
}

const CAP: [usize; 3] = [100, 20, 8];

fn wp(k: i32) -> MissionItem {
    MissionItem::Waypoint {
        lat_1e7: 410_000_000 + k,
        lon_1e7: -290_000_000 - k,
        alt_m: 12.5,
        hold_s: 2.25,
        accept_radius_m: 0.0,
    }
}

fn mission(n: i32) -> [MissionItem; 7] {
    [
        MissionItem::Takeoff { alt_m: 10.0 },
        wp(n),
        wp(n + 1),
        MissionItem::Land,
        MissionItem::ReturnToLaunch,
        MissionItem::ChangeSpeed { speed_mps: 7.5 },
        wp(n + 2),
    ]
}

fn fence() -> [FenceItem; 4] {
    let v = |k: i32| FenceItem {
        shape: FenceShape::PolygonInclusion { vertices: 3 },
        lat_1e7: 410_000_000 + k,
        lon_1e7: 290_000_000,
    };
    [
        v(0),
        v(100),
        v(200),
        FenceItem {
            shape: FenceShape::CircleExclusion { radius_m: 25.5 },
            lat_1e7: 1,
            lon_1e7: 2,
        },
    ]
}

fn rally() -> [RallyPoint; 2] {
    [
        RallyPoint {
            lat_1e7: 5,
            lon_1e7: 6,
            alt_m: 30.0,
        },
        RallyPoint {
            lat_1e7: -5,
            lon_1e7: -6,
            alt_m: 0.0,
        },
    ]
}

/// What a boot loads: the three plans.
fn boot(m: &mut Ram, l: &Layout) -> (Kept, usize, usize, usize) {
    let mut kept = Kept::default();
    let mut mi = [MissionItem::Land; 100];
    let mut fi = [FenceItem::EMPTY; 20];
    let mut ri = [RallyPoint::EMPTY; 8];
    let a = load(m, l, &mut kept, &mut mi);
    let b = load(m, l, &mut kept, &mut fi);
    let c = load(m, l, &mut kept, &mut ri);
    (kept, a, b, c)
}

#[test]
fn a_reboot_keeps_each_plan_exactly() {
    let mut m = Ram::new();
    let l = Layout::new(LEN, CAP);
    let mut kept = Kept::default();
    save(&mut m, &l, &mut kept, &mission(0)).unwrap();
    save(&mut m, &l, &mut kept, &fence()).unwrap();
    save(&mut m, &l, &mut kept, &rally()).unwrap();
    let mut k2 = Kept::default();
    let mut mi = [MissionItem::Land; 100];
    let mut fi = [FenceItem::EMPTY; 20];
    let mut ri = [RallyPoint::EMPTY; 8];
    assert_eq!(load(&mut m, &l, &mut k2, &mut mi), 7);
    assert_eq!(load(&mut m, &l, &mut k2, &mut fi), 4);
    assert_eq!(load(&mut m, &l, &mut k2, &mut ri), 2);
    assert_eq!(mi[..7], mission(0));
    assert_eq!(fi[..4], fence());
    assert_eq!(ri[..2], rally());
    assert_eq!(k2, kept);
}

#[test]
fn nothing_written_or_another_programs_bytes_load_as_no_plan() {
    let mut m = Ram::new();
    let l = Layout::new(LEN, CAP);
    assert_eq!(boot(&mut m, &l), (Kept::default(), 0, 0, 0));
    m.b = [0xFF; LEN];
    assert_eq!(boot(&mut m, &l), (Kept::default(), 0, 0, 0));
}

#[test]
fn a_clear_is_kept_and_empties_only_its_plan() {
    let mut m = Ram::new();
    let l = Layout::new(LEN, CAP);
    let mut kept = Kept::default();
    save(&mut m, &l, &mut kept, &mission(0)).unwrap();
    save(&mut m, &l, &mut kept, &fence()).unwrap();
    save(&mut m, &l, &mut kept, &rally()).unwrap();
    save::<FenceItem, _>(&mut m, &l, &mut kept, &[]).unwrap();
    let (_, a, b, c) = boot(&mut m, &l);
    assert_eq!((a, b, c), (7, 0, 2));
}

#[test]
fn a_power_cut_at_any_byte_keeps_the_plan_saved_before() {
    let l = Layout::new(LEN, CAP);
    let mut base = Ram::new();
    let mut kept = Kept::default();
    save(&mut base, &l, &mut kept, &mission(0)).unwrap();
    save(&mut base, &l, &mut kept, &mission(10)).unwrap();
    let total = HEADER_LEN + 6 * <MissionItem as Item>::LEN;
    for cut in 0..total {
        let mut m = Ram {
            b: base.b,
            budget: cut,
        };
        let mut k = kept;
        save(&mut m, &l, &mut k, &mission(20)).unwrap();
        let mut out = [MissionItem::Land; 100];
        let mut k2 = Kept::default();
        assert_eq!(load(&mut m, &l, &mut k2, &mut out), 7, "cut at {cut}");
        assert_eq!(out[..7], mission(10), "cut at {cut}");
    }
    // Uncut, the new one loads.
    let mut m = Ram {
        b: base.b,
        budget: usize::MAX,
    };
    save(&mut m, &l, &mut kept, &mission(20)).unwrap();
    let mut out = [MissionItem::Land; 100];
    assert_eq!(load(&mut m, &l, &mut Kept::default(), &mut out), 7);
    assert_eq!(out[..7], mission(20));
}

#[test]
fn saves_alternate_slots_and_the_newest_loads_across_the_sequence_wrap() {
    let mut m = Ram::new();
    let l = Layout::new(LEN, CAP);
    let mut kept = Kept::default();
    kept.set(PlanKind::Rally, (1, u32::MAX - 1));
    for k in 0..4 {
        let p = [RallyPoint {
            lat_1e7: k,
            lon_1e7: 0,
            alt_m: 1.0,
        }];
        save(&mut m, &l, &mut kept, &p).unwrap();
        let mut out = [RallyPoint::EMPTY; 8];
        let mut k2 = Kept::default();
        assert_eq!(load(&mut m, &l, &mut k2, &mut out), 1);
        assert_eq!(out[0].lat_1e7, k);
        assert_eq!(k2, kept);
    }
}

#[test]
fn a_small_medium_gives_the_mission_what_is_left_and_refuses_more() {
    let small = 2 * (HEADER_LEN + 20 * 13) + 2 * (HEADER_LEN + 8 * 12) + 2 * (HEADER_LEN + 10 * 21);
    let l = Layout::new(small, CAP);
    assert_eq!(l.room(PlanKind::Fence), 20);
    assert_eq!(l.room(PlanKind::Rally), 8);
    assert_eq!(l.room(PlanKind::Mission), 10);
    let mut m = Ram::new();
    let mut kept = Kept::default();
    let many = [MissionItem::Land; 11];
    assert_eq!(save(&mut m, &l, &mut kept, &many), Err(SaveError::NoRoom));
    assert_eq!(save(&mut m, &l, &mut kept, &many[..10]), Ok(()));
    assert_eq!(Layout::new(0, CAP).room(PlanKind::Mission), 0);
}

#[test]
fn the_slots_of_the_three_plans_do_not_overlap() {
    let l = Layout::new(LEN, CAP);
    let mut spans = [(0usize, 0usize); 6];
    for kind in PlanKind::ALL {
        for s in 0..2 {
            let len = HEADER_LEN + l.room(kind) * item_len(kind);
            spans[kind.index() * 2 + s] = (l.slot(kind, s), l.slot(kind, s) + len);
        }
    }
    for (i, a) in spans.iter().enumerate() {
        assert!(a.1 <= LEN);
        for b in &spans[i + 1..] {
            assert!(a.1 <= b.0 || b.1 <= a.0, "{a:?} {b:?}");
        }
    }
}
