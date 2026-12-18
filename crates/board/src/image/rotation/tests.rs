// SPDX-License-Identifier: BSD-3-Clause

use super::mount_rotation;

/// Betaflight's `alignSensorViaRotation`, written out as a signed axis
/// permutation per code: `(source axis, sign)` for x, y, z of the result.
const BETAFLIGHT: [[(usize, f32); 3]; 8] = [
    [(0, 1.0), (1, 1.0), (2, 1.0)],    // CW0_DEG
    [(1, 1.0), (0, -1.0), (2, 1.0)],   // CW90_DEG
    [(0, -1.0), (1, -1.0), (2, 1.0)],  // CW180_DEG
    [(1, -1.0), (0, 1.0), (2, 1.0)],   // CW270_DEG
    [(0, -1.0), (1, 1.0), (2, -1.0)],  // CW0_DEG_FLIP
    [(1, 1.0), (0, 1.0), (2, -1.0)],   // CW90_DEG_FLIP
    [(0, 1.0), (1, -1.0), (2, -1.0)],  // CW180_DEG_FLIP
    [(1, -1.0), (0, -1.0), (2, -1.0)], // CW270_DEG_FLIP
];

fn expect(code: usize, v: [f32; 3]) -> [f32; 3] {
    let row = BETAFLIGHT[code];
    [
        row[0].1 * v[row[0].0],
        row[1].1 * v[row[1].0],
        row[2].1 * v[row[2].0],
    ]
}

fn check(code: u8) {
    for v in [[1.0, 2.0, 3.0], [-0.5, 9.81, -4.0]] {
        assert_eq!(
            mount_rotation(code, v),
            expect(usize::from(code), v),
            "code {code}"
        );
    }
}

#[test]
fn cw0_leaves_the_vector_alone() {
    check(0);
}
#[test]
fn cw90_matches_betaflight() {
    check(1);
}
#[test]
fn cw180_matches_betaflight_and_keeps_the_geprc_mapping() {
    check(2);
    assert_eq!(mount_rotation(2, [1.0, 2.0, 3.0]), [-1.0, -2.0, 3.0]);
}
#[test]
fn cw270_matches_betaflight() {
    check(3);
}
#[test]
fn cw0_flip_matches_betaflight() {
    check(4);
}
#[test]
fn cw90_flip_matches_betaflight() {
    check(5);
}
#[test]
fn cw180_flip_matches_betaflight() {
    check(6);
}
#[test]
fn cw270_flip_matches_betaflight() {
    check(7);
}
#[test]
fn unknown_code_leaves_the_vector_alone() {
    assert_eq!(mount_rotation(8, [1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]);
}

#[cfg(feature = "std")]
#[test]
fn board_file_names_map_to_the_betaflight_codes() {
    #[derive(serde::Deserialize)]
    struct S {
        rotation: crate::Rotation,
    }
    let names = [
        "cw0",
        "cw90",
        "cw180",
        "cw270",
        "cw0_flip",
        "cw90_flip",
        "cw180_flip",
        "cw270_flip",
    ];
    for (code, name) in names.iter().enumerate() {
        let s: S = toml::from_str(&std::format!("rotation = \"{name}\"")).unwrap();
        assert_eq!(
            usize::from(super::rotation_code(s.rotation)),
            code,
            "{name}"
        );
    }
    for old in ["yaw90", "roll180", "none"] {
        assert!(
            toml::from_str::<S>(&std::format!("rotation = \"{old}\"")).is_err(),
            "{old}"
        );
    }
}
