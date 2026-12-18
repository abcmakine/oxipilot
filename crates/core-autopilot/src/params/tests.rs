// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the parameter table: its stored image, names, defaults and
//! the helpers that span groups.

use super::*;

/// The core's table before ADR-0043 (PM1's fixture): 100 parameters,
/// every value off its default.
const PM1: &[u8] = include_bytes!("../../../params/tests/fixtures/core-table-pm1.oxp");

/// The fixture's entries, decoded by hand.
fn pm1_entries() -> impl Iterator<Item = (ParamId, ParamValue)> {
    let n = oxi_params::image_len(PM1).unwrap();
    PM1[6..n - 4].chunks_exact(oxi_params::ENTRY_LEN).map(|e| {
        let mut name = [0u8; 16];
        name.copy_from_slice(&e[..16]);
        let raw = [e[17], e[18], e[19], e[20]];
        let v = match e[16] {
            0 => ParamValue::Bool(u32::from_le_bytes(raw) != 0),
            1 => ParamValue::I32(i32::from_le_bytes(raw)),
            2 => ParamValue::F32(f32::from_le_bytes(raw)),
            t => panic!("tag {t}"),
        };
        (ParamId::from_bytes(name), v)
    })
}

#[test]
fn a_table_saved_before_the_groups_loads_with_every_value() {
    let mut p = Params::DEFAULT;
    // The same names as before the move: every entry of the image found
    // a parameter but ALLOC_AIRMODE, renamed AIRMODE without its prefix
    // (DL351): not migrated, it keeps the default.
    assert_eq!(p.load(PM1), Ok((99, 1)));
    // The count is the move's 104 plus SER7_FUNC and
    // SER8_FUNC (DL317), OUT9_FUNC..OUT16_FUNC (ADR-0048 AO2) and
    // OUT_TIM1..OUT_TIM8 (AO3), LAUNCH_CTL (DL351) and CRASH_AIR and
    // CRASH_GND (DL355), RC_KILL_LO, RC_KILL_HI, RC_RTL_LO and
    // RC_RTL_HI (DL357, switch bands), RC_ARM_LO and RC_ARM_HI
    // (DL358, arm switch band), GYRO_RPM_EN, GYRO_RPM_HMC and
    // GYRO_RPM_MIN (the gyro's RPM notch), GF_PREDICT (ADR-0057
    // NP6), EKF_MAG_DECL (DL481), LAND_CRAWL_ALT and LAND_CRAWL_VEL
    // (DL487), MIS_VEL_CRUISE (DL489), BAT_EMERG_V (the battery
    // emergency level, D12), which
    // the image predates;
    // with the plane class (ADR-0052) also FW_AIRFRAME, the three
    // FW_TRIM_* and FRAME_CLASS, and FW5's 7 stabilize, 12 rate and
    // 3 failsafe FW_* parameters, FW8's 8 altitude-hold and 4 launch
    // FW_* parameters, ADR-0060's 5 navigation parameters (NAV_ACC_RAD,
    // NAV_LOITER_RAD, NAV_FW_ALT_RAD, NPFG_PERIOD, NPFG_DAMPING) and
    // PN2/PN3's 10 take-off and landing parameters (MIS_TAKEOFF_ALT,
    // FW_TKO_PITCH_MIN, FW_LND_ANG, FW_LND_FLALT, FW_LND_FL_PMIN,
    // FW_LND_FL_PMAX, FW_LND_FL_SINK, RTL_DESCEND_ALT,
    // LNDFW_VEL_XY_MAX, LNDFW_VEL_Z_MAX) and the landing's ground
    // FW_LND_HOME_AGL (finding 008 of the PX4 comparison); with
    // the neural-network door
    // (ADR-0054) the 32 NN_* parameters.
    let plane = if cfg!(feature = "plane") { 55 } else { 0 };
    let nn = if cfg!(feature = "nn") { 32 } else { 0 };
    assert_eq!(Params::COUNT, 140 + plane + nn);
    let old = ParamId::from_name("ALLOC_AIRMODE");
    assert!(p.index_of(&old).is_none());
    let i = p.index_of(&ParamId::from_name("AIRMODE")).unwrap();
    assert_eq!(p.get(i), Some(Params::DEFS[i].param.default));
    for (id, v) in pm1_entries().filter(|(id, _)| *id != old) {
        let i = p.index_of(&id).unwrap();
        assert_eq!(p.get(i), Some(v), "{id:?}");
        assert_ne!(Some(v), Some(Params::DEFS[i].param.default), "{id:?}");
    }
}

#[test]
fn a_group_field_is_the_parameter_of_its_name() {
    let mut p = Params::DEFAULT;
    p.set(
        &ParamId::from_name("RATE_RP_P"),
        ParamValue::F32(0.3),
        false,
    )
    .unwrap();
    p.set(&ParamId::from_name("RC_MODE6"), ParamValue::I32(7), false)
        .unwrap();
    p.set(&ParamId::from_name("VTX_PIT"), ParamValue::Bool(true), true)
        .unwrap();
    assert_eq!(p.rate.rp_p, 0.3);
    assert_eq!(p.rc.modes()[5], 7);
    assert!(p.vtx.pit);
}

#[test]
fn every_default_is_valid_and_names_fit_mavlink() {
    let p = Params::DEFAULT;
    for (i, d) in Params::DEFS.iter().enumerate() {
        let d = &d.param;
        assert!(d.name.len() <= 16 && d.name.is_ascii(), "{}", d.name);
        let mut q = p;
        assert_eq!(
            q.set(&ParamId::from_name(d.name), d.default, false),
            Ok(i),
            "{}",
            d.name
        );
        assert_eq!(p.get(i), Some(d.default), "{}", d.name);
    }
}

pub(super) fn set_i32(p: &mut Params, name: &str, v: i32) {
    p.set(&ParamId::from_name(name), ParamValue::I32(v), false)
        .unwrap();
}

/// A table saved by a build before storage format 2: `p` encoded with
/// the magic's last digit set to `1`.
fn saved_as_format_1(p: &Params, buf: &mut [u8]) -> usize {
    let n = p.encode(buf);
    buf[3] = b'1';
    let crc = oxi_params::crc32(&buf[..n - 4]);
    buf[n - 4..n].copy_from_slice(&crc.to_le_bytes());
    n
}

#[test]
fn arm_pos_req_saved_in_the_old_encoding_keeps_its_meaning() {
    // Before format 2: 0 allowed arming without a position, 1 refused.
    // Now PX4's COM_ARM_WO_GPS: 0 refuses, 1 allows with a warning.
    // Room for the whole table of any build (a plane build with the
    // neural-network door is past the F4 store's 4096 bytes: that limit
    // is the firmware's compile-time check, per image).
    let mut buf = [0u8; 8192];
    for (old, new) in [(0, 1), (1, 0)] {
        let mut saved = Params::DEFAULT;
        // The old number as the old build stored it.
        set_i32(&mut saved, "ARM_POS_REQ", old);
        let n = saved_as_format_1(&saved, &mut buf);
        let mut p = Params::DEFAULT;
        let (applied, skipped) = p.load(&buf[..n]).unwrap();
        assert_eq!((applied, skipped), (Params::COUNT, 0));
        assert_eq!(p.arming.pos_req, new, "saved {old}");
    }
}

#[test]
fn a_table_saved_now_loads_unchanged() {
    // Room for the whole table of any build (a plane build with the
    // neural-network door is past the F4 store's 4096 bytes: that limit
    // is the firmware's compile-time check, per image).
    let mut buf = [0u8; 8192];
    let mut saved = Params::DEFAULT;
    set_i32(&mut saved, "ARM_POS_REQ", 2);
    let n = saved.encode(&mut buf);
    let mut p = Params::DEFAULT;
    assert_eq!(p.load(&buf[..n]), Ok((Params::COUNT, 0)));
    assert_eq!(p, saved);
}

#[test]
fn a_calibration_vector_is_written_within_its_ranges() {
    let mut p = Params::DEFAULT;
    let v = Vec3::new(0.1, -0.2, 0.3);
    assert!(set_vec3(&mut p, AccelCalParams::DEFS.iter(), v));
    assert_eq!(p.accel_cal.offset(), v);
    // A scale of 2 is outside 0.8..=1.25: refused.
    assert!(!set_vec3(
        &mut p,
        MagCalParams::DEFS.iter().skip(3),
        Vec3::new(2.0, 1.0, 1.0)
    ));
    assert_eq!(p.mag_cal.scale(), Vec3::new(1.0, 1.0, 1.0));
}

#[test]
fn seconds_convert_and_a_bad_value_is_zero() {
    assert_eq!(seconds(5.0), Duration::from_millis(5000));
    assert_eq!(seconds(f32::NAN), Duration::from_micros(0));
    assert_eq!(seconds(-1.0), Duration::from_micros(0));
}
