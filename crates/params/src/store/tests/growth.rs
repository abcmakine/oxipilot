// SPDX-License-Identifier: BSD-3-Clause
//! A core record that grew (DL124, DL492): a slot saved with the smaller
//! record loads its values in a build with the larger one.

use super::*;

/// The F4 store's core record before and after it grew (DL124, DL492):
/// 4096 B, then 5120 B, each followed by the 512 B OSD record.
const F4_4096: Layout = [Region::new(0, 4096), Region::new(4096, 512)];
const F4_5120: Layout = [Region::new(0, 5120), Region::new(5120, 512)];

/// The value of `name` in a core record, as the boot would load it.
fn value_in(record: &[u8], name: &str) -> Option<ParamValue> {
    let mut t = ParamSet::new(&DEFS);
    t.load(record).ok()?;
    t.get(t.index_of(&ParamId::from_name(name))?)
}

#[test]
fn a_slot_saved_with_the_smaller_core_record_loads_its_values_in_a_larger_build() {
    // A board saved by a build whose core record kept 4096 B.
    let mut f = Fake::sectors(16384, 16384);
    let old = payload_in(&F4_4096, 42.0, 2);
    save(&mut f, F15G_LAYOUT, &old, F4_4096, true).unwrap();
    // A build that keeps 5120 B reads it where the trailer places it, not
    // where its own room would: the values come back, not the defaults.
    let sel = select(&f, F15G_LAYOUT);
    assert_eq!(sel.format, Format::Slot);
    assert_eq!(sel.records, F4_4096);
    let (core, osd) = tables_in(f.bytes(sel.slot), &sel.records);
    assert_eq!(
        (&core, &osd),
        (&tables_in(&old, &F4_4096).0, &tables_in(&old, &F4_4096).1)
    );
    assert_eq!(
        value_in(&core, "RTL_RETURN_ALT"),
        Some(ParamValue::F32(42.0))
    );
    assert_eq!(value_in(&osd, "FS_ACTION"), Some(ParamValue::I32(2)));
    // Its first save writes the other slot with the larger record, and
    // the next boot reads that one.
    let new = payload_in(&F4_5120, 43.0, 0);
    save(&mut f, F15G_LAYOUT, &new, F4_5120, true).unwrap();
    let sel = select(&f, F15G_LAYOUT);
    assert_eq!(sel.records, F4_5120);
    let (core, osd) = tables_in(f.bytes(sel.slot), &sel.records);
    assert_eq!(
        value_in(&core, "RTL_RETURN_ALT"),
        Some(ParamValue::F32(43.0))
    );
    assert_eq!(value_in(&osd, "FS_ACTION"), Some(ParamValue::I32(0)));
}
