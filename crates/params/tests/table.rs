// SPDX-License-Identifier: BSD-3-Clause
//! Groups and tables built by `group!` and `table!` (ADR-0043, PM1), used
//! as a crate outside `oxi-params` uses them.

use oxi_params::{
    Convert, ENTRY_LEN, Flags, Group, ParamDef, ParamError, ParamId, ParamSet, ParamValue,
    StorageError, Table, image_len,
};

oxi_params::group! {
    /// Mirrors three of today's core parameters (same names and ranges).
    pub struct Flight in "Flight" {
        /// Stabilize: tilt at full roll/pitch stick.
        pub tilt_max: f32 = 35.0 as "STAB_TILT_MAX", range 5.0..=60.0, unit "deg";
        /// AltHold: climb rate at full stick.
        pub vel_up: f32 = 3.0 as "ALT_VEL_UP", range 0.5..=8.0, unit "m/s";
        /// Arming without a horizontal position.
        pub pos_req: i32 = 1 as "ARM_POS_REQ", range 0..=2,
            convert Convert::Remap { before: 2, map: &[(0, 2), (1, 0)] };
    }
}

oxi_params::group! {
    /// Rate controller, two lines of description.
    pub struct Rate in "Rate controller" {
        /// Roll and pitch rate P:
        /// normalised torque per rad/s.
        pub rp_p: f32 = 0.15 as "RATE_RP_P", range 0.01..=0.6;
    }
}

oxi_params::group! {
    /// Platform-side values.
    pub struct Platform in "Platform" {
        /// Bench profile from the next boot.
        pub bench: bool = false as "BENCH_PROFILE", flags [DISARMED_ONLY, REBOOT_REQUIRED];
        /// VTX power when armed.
        pub vtx_power: i32 = 25 as "VTX_POWER", range 0..=1000, unit "mW";
        /// Motor spin reversed, a bit per output.
        pub mot_rev: i32 = 0 as "MOT_REV", range 0..=255, flags [DISARMED_ONLY, MULTIROTOR];
    }
}

oxi_params::group! {
    /// A value the board decides.
    pub struct Board in "Board" {
        /// Roles UART1 may take (read-only).
        pub ser1_allow: i32 = 7 as "SER1_ALLOW", range 0..=255, flags [READ_ONLY];
    }
}

oxi_params::group! {
    /// A group never built.
    pub struct Absent in "Absent" {
        /// Not in any table below.
        pub x: bool = true as "ABSENT_X";
    }
}

oxi_params::table! {
    /// A table composed of the groups above.
    pub struct Params {
        /// Flight.
        pub flight: Flight,
        /// Rate controller.
        pub rate: Rate,
        /// Platform.
        pub platform: Platform,
        /// Board.
        pub board: Board,
        /// Never built.
        #[cfg(any())]
        pub absent: Absent,
    }
}

fn id(n: &str) -> ParamId {
    ParamId::from_name(n)
}

#[test]
fn a_group_round_trips_every_field() {
    let mut g = Platform::DEFAULT;
    for (i, d) in Platform::DEFS.iter().enumerate() {
        assert_eq!(g.get(i), Some(d.param.default), "{}", d.param.name);
    }
    assert!(g.put(0, ParamValue::Bool(true)));
    assert!(g.put(1, ParamValue::I32(200)));
    assert!(g.put(2, ParamValue::I32(5)));
    assert_eq!((g.bench, g.vtx_power, g.mot_rev), (true, 200, 5));
    assert_eq!(g.get(0), Some(ParamValue::Bool(true)));
    assert_eq!(g.get(1), Some(ParamValue::I32(200)));
    assert_eq!(g.get(2), Some(ParamValue::I32(5)));
}

#[test]
fn a_group_refuses_another_type_and_an_index_past_its_end() {
    let mut g = Flight::DEFAULT;
    assert!(!g.put(0, ParamValue::I32(10)));
    assert!(!g.put(3, ParamValue::F32(1.0)));
    assert_eq!(g, Flight::DEFAULT);
    assert_eq!(g.get(3), None);
    assert_eq!(Flight::default(), Flight::DEFAULT);
}

#[test]
fn a_definition_carries_its_group_flags_and_unit() {
    let d = &Platform::DEFS[0];
    assert_eq!(d.group, "Platform");
    assert!(
        d.flags
            .contains(Flags::DISARMED_ONLY.with(Flags::REBOOT_REQUIRED))
    );
    assert!(d.param.disarmed_only);
    assert_eq!(d.param.min, 0.0);
    assert_eq!(d.param.max, 1.0);
    let m = &Platform::DEFS[2];
    assert!(m.flags.contains(Flags::MULTIROTOR));
    assert!(!m.flags.contains(Flags::READ_ONLY));
    assert_eq!(Platform::DEFS[1].param.unit, "mW");
    assert!(!Platform::DEFS[1].param.disarmed_only);
    assert_eq!(Flight::DEFS[0].param.unit, "deg");
    assert_eq!(Flight::DEFS[1].param.convert, Convert::Same);
    assert!(matches!(
        Flight::DEFS[2].param.convert,
        Convert::Remap { before: 2, .. }
    ));
    assert_eq!(Rate::NAME, "Rate controller");
}

#[cfg(not(feature = "meta"))]
#[test]
fn descriptions_are_absent_without_meta() {
    for d in Params::DEFS {
        assert_eq!(d.param.doc, "", "{}", d.param.name);
    }
}

#[cfg(feature = "meta")]
#[test]
fn descriptions_are_the_field_comments_with_meta() {
    assert_eq!(
        Rate::DEFS[0].param.doc,
        "Roll and pitch rate P: normalised torque per rad/s."
    );
    assert_eq!(Platform::DEFS[1].param.doc, "VTX power when armed.");
}

#[test]
fn a_table_lists_its_groups_in_order_and_leaves_out_one_not_built() {
    let names: Vec<&str> = Params::DEFS.iter().map(|d| d.param.name).collect();
    assert_eq!(
        names,
        [
            "STAB_TILT_MAX",
            "ALT_VEL_UP",
            "ARM_POS_REQ",
            "RATE_RP_P",
            "BENCH_PROFILE",
            "VTX_POWER",
            "MOT_REV",
            "SER1_ALLOW",
        ]
    );
    assert_eq!(Params::COUNT, 8);
    let p = Params::DEFAULT;
    assert_eq!(p.len(), 8);
    assert_eq!(p.index_of(&id("ABSENT_X")), None);
    assert_eq!(Absent::DEFS.len(), 1);
}

#[test]
fn the_flat_index_and_the_name_index_agree() {
    let p = Params::DEFAULT;
    let mut seen = [false; Params::COUNT];
    for w in Params::INDEX.windows(2) {
        let (a, b) = (usize::from(w[0]), usize::from(w[1]));
        assert!(Params::DEFS[a].param.name < Params::DEFS[b].param.name);
    }
    for &k in Params::INDEX {
        seen[usize::from(k)] = true;
    }
    assert!(seen.iter().all(|&s| s));
    for (i, d) in Params::DEFS.iter().enumerate() {
        assert_eq!(p.index_of(&id(d.param.name)), Some(i), "{}", d.param.name);
        assert_eq!(p.def(i), Some(d));
        assert_eq!(p.get(i), Some(d.param.default));
    }
    assert_eq!(p.get(Params::COUNT), None);
    assert_eq!(p.def(Params::COUNT), None);
    assert_eq!(p.index_of(&id("A")), None);
    assert_eq!(p.index_of(&id("ZZZ")), None);
    assert_eq!(p.index_of(&ParamId::from_bytes([0xFF; 16])), None);
}

#[test]
fn a_change_by_name_reaches_the_field() {
    let mut p = Params::DEFAULT;
    assert_eq!(p.set(&id("RATE_RP_P"), ParamValue::F32(0.3), true), Ok(3));
    assert_eq!(p.rate.rp_p, 0.3);
    assert_eq!(p.set(&id("MOT_REV"), ParamValue::I32(9), false), Ok(6));
    assert_eq!(p.platform.mot_rev, 9);
    assert_eq!(p.get(6), Some(ParamValue::I32(9)));
}

#[test]
fn a_refused_change_leaves_the_table_untouched() {
    let mut p = Params::DEFAULT;
    let cases = [
        ("NOPE", ParamValue::F32(1.0), false, ParamError::Unknown),
        (
            "RATE_RP_P",
            ParamValue::I32(1),
            false,
            ParamError::TypeMismatch,
        ),
        (
            "RATE_RP_P",
            ParamValue::F32(0.9),
            false,
            ParamError::OutOfRange,
        ),
        (
            "RATE_RP_P",
            ParamValue::F32(f32::NAN),
            false,
            ParamError::OutOfRange,
        ),
        (
            "VTX_POWER",
            ParamValue::I32(-1),
            false,
            ParamError::OutOfRange,
        ),
        (
            "MOT_REV",
            ParamValue::I32(1),
            true,
            ParamError::NotWhileArmed,
        ),
        (
            "SER1_ALLOW",
            ParamValue::I32(1),
            false,
            ParamError::ReadOnly,
        ),
    ];
    for (name, v, armed, e) in cases {
        assert_eq!(p.set(&id(name), v, armed), Err(e), "{name}");
    }
    assert_eq!(p, Params::DEFAULT);
}

/// The table's definitions as a `ParamSet` schema.
static AS_SET: [ParamDef; Params::COUNT] = {
    let mut out = [Params::DEFS[0].param; Params::COUNT];
    let mut i = 0;
    while i < Params::COUNT {
        out[i] = Params::DEFS[i].param;
        i += 1;
    }
    out
};

fn changed() -> Params {
    let mut p = Params::DEFAULT;
    p.flight.tilt_max = 42.5;
    p.flight.pos_req = 2;
    p.rate.rp_p = 0.21;
    p.platform.bench = true;
    p.platform.vtx_power = 600;
    p.board.ser1_allow = 3;
    p
}

#[test]
fn a_table_encodes_the_same_bytes_as_a_param_set() {
    let p = changed();
    let mut s = ParamSet::new(&AS_SET);
    for (i, d) in AS_SET.iter().enumerate() {
        let v = p.get(i).unwrap();
        // `ParamSet` has no read-only rule: every value goes in.
        s.set(&id(d.name), v, false).unwrap();
    }
    let (mut a, mut b) = ([0u8; 256], [0u8; 256]);
    let n = p.encode(&mut a);
    assert_eq!(n, p.encoded_len());
    assert_eq!(s.encode(&mut b), n);
    assert_eq!(a[..n], b[..n]);
    assert_eq!(p.encode(&mut a[..n - 1]), 0);
}

#[test]
fn a_table_reloads_its_own_image_but_not_a_read_only_value() {
    let saved = changed();
    let mut buf = [0u8; 256];
    let n = saved.encode(&mut buf);
    let mut p = Params::DEFAULT;
    assert_eq!(p.load(&buf[..n]), Ok((Params::COUNT - 1, 1)));
    let mut want = saved;
    want.board.ser1_allow = Params::DEFAULT.board.ser1_allow;
    assert_eq!(p, want);
}

#[test]
fn a_damaged_image_leaves_the_table_untouched() {
    let mut buf = [0u8; 256];
    let n = changed().encode(&mut buf);
    let mut p = Params::DEFAULT;
    buf[10] ^= 1;
    assert_eq!(p.load(&buf[..n]), Err(StorageError::BadChecksum));
    assert_eq!(p.load(&buf[..n - 1]), Err(StorageError::BadFormat));
    assert_eq!(p, Params::DEFAULT);
}

/// Today's core table (100 parameters, storage format 2), every value
/// moved off its default, encoded by `ParamSet` before ADR-0043's move:
/// the image PM2 loads into the core's composed table.
const FIXTURE: &[u8] = include_bytes!("fixtures/core-table-pm1.oxp");

/// The fixture's entries, decoded by hand.
fn fixture_entries() -> Vec<(String, ParamValue)> {
    let n = image_len(FIXTURE).unwrap();
    FIXTURE[6..n - 4]
        .chunks_exact(ENTRY_LEN)
        .map(|e| {
            let end = e[..16].iter().position(|&b| b == 0).unwrap_or(16);
            let name = String::from_utf8(e[..end].to_vec()).unwrap();
            let raw = [e[17], e[18], e[19], e[20]];
            let v = match e[16] {
                0 => ParamValue::Bool(u32::from_le_bytes(raw) != 0),
                1 => ParamValue::I32(i32::from_le_bytes(raw)),
                2 => ParamValue::F32(f32::from_le_bytes(raw)),
                t => panic!("tag {t}"),
            };
            (name, v)
        })
        .collect()
}

#[test]
fn the_fixture_is_todays_core_table_in_format_2() {
    assert_eq!(&FIXTURE[..4], b"OXP2");
    assert_eq!(image_len(FIXTURE), Ok(FIXTURE.len()));
    let e = fixture_entries();
    assert_eq!(e.len(), 100);
    assert_eq!(e[0].0, "STAB_TILT_MAX");
    assert_eq!(e[99].0, "POS_JERK_MAX");
}

#[test]
fn the_saved_image_loads_into_a_composed_table() {
    let mut p = Params::DEFAULT;
    // Seven of the image's names are in this table (SER1_ALLOW is not
    // in the image); the other 93 are skipped and counted.
    assert_eq!(p.load(FIXTURE), Ok((7, 93)));
    for (name, v) in fixture_entries() {
        if let Some(i) = p.index_of(&id(&name)) {
            assert_eq!(p.get(i), Some(v), "{name}");
            assert_ne!(Some(v), Some(Params::DEFS[i].param.default), "{name}");
        }
    }
    assert_eq!(p.board, Params::DEFAULT.board);
}

oxi_params::group! {
    /// A group only planes read (ADR-0052).
    pub struct PlaneOnly in "Plane only", class PLANE {
        /// Trim airspeed.
        pub trim: f32 = 15.0 as "FW_AIRSPD_TRIM", range 5.0..=40.0, unit "m/s";
        /// Airframe.
        pub airframe: i32 = 0 as "FW_AIRFRAME", range 0..=2, flags [REBOOT_REQUIRED];
    }
}

#[test]
fn a_group_class_tags_every_field_and_keeps_their_own_flags() {
    assert_eq!(PlaneOnly::CLASS, Flags::PLANE);
    for d in PlaneOnly::DEFS {
        assert_eq!(d.flags.class(), Flags::PLANE);
        assert_eq!(d.flags.class_name(), "plane");
    }
    assert!(PlaneOnly::DEFS[1].flags.contains(Flags::REBOOT_REQUIRED));
    // A group without a class is common; a field may still carry one.
    assert_eq!(Platform::CLASS, Flags::NONE);
    assert_eq!(Platform::DEFS[0].flags.class_name(), "common");
    assert_eq!(Platform::DEFS[2].flags.class_name(), "multirotor");
    assert_eq!(Flags::MULTIROTOR.with(Flags::PLANE).class_name(), "several");
}
