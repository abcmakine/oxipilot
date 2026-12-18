// SPDX-License-Identifier: BSD-3-Clause
//! Component metadata and the autopilot version.

use super::*;

#[test]
fn component_metadata_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint32_t", "time_boot_ms", 0),
        ("uint32_t", "file_crc", 0),
        ("char", "uri", 100),
    ];
    assert_eq!(
        crc_extra("COMPONENT_METADATA", &f),
        ComponentMetadata::CRC_EXTRA
    );
    assert_eq!(known_crc_extra(397), Some(ComponentMetadata::CRC_EXTRA));
    let m = ComponentMetadata {
        time_boot_ms: 12_345,
        file_crc: 0xDEAD_BEEF,
        uri: Text100::from_text("general.json"),
    };
    assert_eq!(m.uri.as_str(), Some("general.json"));
    round_trip(m);
}

#[test]
fn autopilot_version_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint64_t", "capabilities", 0),
        ("uint64_t", "uid", 0),
        ("uint32_t", "flight_sw_version", 0),
        ("uint32_t", "middleware_sw_version", 0),
        ("uint32_t", "os_sw_version", 0),
        ("uint32_t", "board_version", 0),
        ("uint16_t", "vendor_id", 0),
        ("uint16_t", "product_id", 0),
        ("uint8_t", "flight_custom_version", 8),
        ("uint8_t", "middleware_custom_version", 8),
        ("uint8_t", "os_custom_version", 8),
    ];
    assert_eq!(
        crc_extra("AUTOPILOT_VERSION", &f),
        AutopilotVersion::CRC_EXTRA
    );
    assert_eq!(known_crc_extra(148), Some(AutopilotVersion::CRC_EXTRA));
    let mut uid2 = [0u8; 18];
    uid2[..12].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
    round_trip(AutopilotVersion {
        capabilities: capability::MAVLINK2 | capability::PARAM_FLOAT,
        uid: 0x0102_0304_0506_0708,
        flight_sw_version: sw_version(0, 1, 0, version_type::DEV),
        flight_custom_version: Bytes8(*b"b844767a"),
        uid2: Bytes18(uid2),
        ..AutopilotVersion::default()
    });
}

#[test]
fn autopilot_version_fields_sit_where_the_specification_puts_them() {
    let m = AutopilotVersion {
        flight_sw_version: sw_version(0, 1, 0, version_type::DEV),
        flight_custom_version: Bytes8(*b"b844767a"),
        ..AutopilotVersion::default()
    };
    let mut p = [0u8; 78];
    m.write(&mut p);
    // uint64 x2, then flight_sw_version at byte 16.
    assert_eq!(&p[16..20], &0x0001_0000u32.to_le_bytes());
    // After four uint32 and two uint16: the custom version at byte 36.
    assert_eq!(&p[36..44], b"b844767a");
}

#[test]
fn version_number_is_major_minor_patch_and_type() {
    assert_eq!(sw_version(0, 1, 0, version_type::DEV), 0x0001_0000);
    assert_eq!(sw_version(1, 2, 3, version_type::OFFICIAL), 0x0102_03FF);
}
