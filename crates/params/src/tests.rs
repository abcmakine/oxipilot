// SPDX-License-Identifier: GPL-3.0-or-later
//! Parameter table behaviour.

use super::*;

static DEFS: [ParamDef; 3] = [
    ParamDef {
        name: "RTL_RETURN_ALT",
        default: ParamValue::F32(10.0),
        min: 2.0,
        max: 120.0,
        disarmed_only: false,
        unit: "m",
        doc: "test",
    },
    ParamDef {
        name: "FS_ACTION",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "test",
    },
    ParamDef {
        name: "GF_ENABLE",
        default: ParamValue::Bool(true),
        min: 0.0,
        max: 1.0,
        disarmed_only: true,
        unit: "",
        doc: "test",
    },
];

fn id(n: &str) -> ParamId {
    ParamId::from_name(n)
}

#[test]
fn defaults_are_loaded_and_typed() {
    let p = ParamSet::new(&DEFS);
    assert_eq!(p.len(), 3);
    assert_eq!(p.f32(0), 10.0);
    assert_eq!(p.i32(1), 1);
    assert!(p.bool(2));
    assert_eq!(p.index_of(&id("FS_ACTION")), Some(1));
    assert_eq!(p.index_of(&id("NOPE")), None);
}

#[test]
fn valid_change_is_applied() {
    let mut p = ParamSet::new(&DEFS);
    assert_eq!(
        p.set(&id("RTL_RETURN_ALT"), ParamValue::F32(25.0), true),
        Ok(0)
    );
    assert_eq!(p.f32(0), 25.0);
}

#[test]
fn wrong_type_is_never_converted() {
    let mut p = ParamSet::new(&DEFS);
    assert_eq!(
        p.set(&id("RTL_RETURN_ALT"), ParamValue::I32(25), false),
        Err(ParamError::TypeMismatch)
    );
    assert_eq!(p.f32(0), 10.0);
}

#[test]
fn out_of_range_and_nan_are_refused() {
    let mut p = ParamSet::new(&DEFS);
    for v in [1.0, 121.0, f32::NAN, f32::INFINITY] {
        assert_eq!(
            p.set(&id("RTL_RETURN_ALT"), ParamValue::F32(v), false),
            Err(ParamError::OutOfRange),
            "{v}"
        );
    }
    assert_eq!(
        p.set(&id("FS_ACTION"), ParamValue::I32(3), false),
        Err(ParamError::OutOfRange)
    );
}

#[test]
fn disarmed_only_parameter_is_refused_in_flight() {
    let mut p = ParamSet::new(&DEFS);
    assert_eq!(
        p.set(&id("FS_ACTION"), ParamValue::I32(2), true),
        Err(ParamError::NotWhileArmed)
    );
    assert_eq!(p.set(&id("FS_ACTION"), ParamValue::I32(2), false), Ok(1));
}

#[test]
fn unknown_name_is_refused() {
    let mut p = ParamSet::new(&DEFS);
    assert_eq!(
        p.set(&id("NO_SUCH"), ParamValue::F32(1.0), false),
        Err(ParamError::Unknown)
    );
}

#[test]
fn storage_round_trips() {
    let mut p = ParamSet::new(&DEFS);
    p.set(&id("RTL_RETURN_ALT"), ParamValue::F32(33.5), false)
        .unwrap();
    p.set(&id("GF_ENABLE"), ParamValue::Bool(false), false)
        .unwrap();
    let mut buf = [0u8; 128];
    let n = p.encode(&mut buf);
    assert_eq!(n, p.encoded_len());
    let mut q = ParamSet::new(&DEFS);
    assert_eq!(q.load(&buf[..n]), Ok((3, 0)));
    assert_eq!(q, p);
}

#[test]
fn corrupted_storage_is_rejected_and_table_untouched() {
    let p = ParamSet::new(&DEFS);
    let mut buf = [0u8; 128];
    let n = p.encode(&mut buf);
    buf[10] ^= 1;
    let mut q = ParamSet::new(&DEFS);
    assert_eq!(q.load(&buf[..n]), Err(StorageError::BadChecksum));
    assert_eq!(q.load(&buf[..5]), Err(StorageError::BadFormat));
    assert_eq!(q, ParamSet::new(&DEFS));
    assert_eq!(p.encode(&mut [0u8; 10]), 0);
}

#[test]
fn stored_values_of_another_schema_load_what_they_can() {
    static OLD: [ParamDef; 2] = [
        ParamDef {
            name: "RTL_RETURN_ALT",
            default: ParamValue::F32(50.0),
            min: 0.0,
            max: 500.0,
            disarmed_only: false,
            unit: "m",
            doc: "old schema, wider range",
        },
        ParamDef {
            name: "REMOVED_PARAM",
            default: ParamValue::I32(7),
            min: 0.0,
            max: 10.0,
            disarmed_only: false,
            unit: "",
            doc: "gone",
        },
    ];
    let mut old = ParamSet::new(&OLD);
    old.set(&id("RTL_RETURN_ALT"), ParamValue::F32(300.0), false)
        .unwrap();
    let mut buf = [0u8; 64];
    let n = old.encode(&mut buf);
    let mut p = ParamSet::new(&DEFS);
    // 300 m is out of the new range: skipped, default kept; unknown skipped.
    assert_eq!(p.load(&buf[..n]), Ok((0, 2)));
    assert_eq!(p.f32(0), 10.0);
}

#[test]
fn crc32_matches_the_catalogue_check_value() {
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
}
