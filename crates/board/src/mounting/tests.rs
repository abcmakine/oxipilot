// SPDX-License-Identifier: BSD-3-Clause
//! Behaviour of the two rotations, checked against boards described
//! independently of the code under test: a board is given by where its
//! three axes point in the vehicle, and what it reads follows from that.

use super::{BoardMounting, IDENTITY, Mat3, Mounting, coarse, mul_vec};

const G: f32 = 9.806_65;
/// What an accelerometer reads on a level vehicle, vehicle frame.
const LEVEL: [f32; 3] = [0.0, 0.0, -G];

fn close(a: [f32; 3], b: [f32; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-4)
}

fn transpose(m: &Mat3) -> Mat3 {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

fn mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let bt = transpose(b);
    let row = |r: [f32; 3]| [dot(r, bt[0]), dot(r, bt[1]), dot(r, bt[2])];
    [row(a[0]), row(a[1]), row(a[2])]
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(a: [f32; 3]) -> [f32; 3] {
    let n = libm::sqrtf(dot(a, a));
    [a[0] / n, a[1] / n, a[2] / n]
}

/// What a board reads of a vehicle-frame vector, the board given by its
/// forward, right and down axes in the vehicle frame.
fn board_reads(axes: [[f32; 3]; 3], v: [f32; 3]) -> [f32; 3] {
    [dot(axes[0], v), dot(axes[1], v), dot(axes[2], v)]
}

/// A chip placed `cw0` on its board reports forward, left, up.
fn chip_reads(board: [f32; 3]) -> [f32; 3] {
    [board[0], -board[1], -board[2]]
}

const FORWARD: [f32; 3] = [1.0, 0.0, 0.0];
const BACK: [f32; 3] = [-1.0, 0.0, 0.0];
const RIGHT: [f32; 3] = [0.0, 1.0, 0.0];
const LEFT: [f32; 3] = [0.0, -1.0, 0.0];
const DOWN: [f32; 3] = [0.0, 0.0, 1.0];
const UP: [f32; 3] = [0.0, 0.0, -1.0];

fn mounted(rot: i32, roll_deg: f32, pitch_deg: f32, yaw_deg: f32) -> BoardMounting {
    BoardMounting {
        rot,
        roll_deg,
        pitch_deg,
        yaw_deg,
    }
}

#[test]
fn a_flat_board_with_zero_offsets_is_level() {
    let m = Mounting::new(0, &BoardMounting::FLAT);
    // The chip's z points up: lying flat it reads +g there.
    assert_eq!(m.apply([0.0, 0.0, G]), LEVEL);
    assert_eq!(BoardMounting::FLAT.matrix(), IDENTITY);
}

#[test]
fn a_flat_board_keeps_its_gyro_signs() {
    let m = Mounting::new(0, &BoardMounting::FLAT);
    // Rolling right, nose rising, turning clockwise seen from above.
    assert_eq!(m.apply(chip_reads([1.0, 0.0, 0.0])), [1.0, 0.0, 0.0]);
    assert_eq!(m.apply(chip_reads([0.0, 1.0, 0.0])), [0.0, 1.0, 0.0]);
    assert_eq!(m.apply(chip_reads([0.0, 0.0, 1.0])), [0.0, 0.0, 1.0]);
}

#[test]
fn the_chip_rotation_alone_is_what_the_platform_applied_before() {
    for code in 0..8u8 {
        let m = Mounting::new(code, &BoardMounting::FLAT);
        let v = [1.0, 2.0, 3.0];
        let [x, y, z] = crate::image::mount_rotation(code, v);
        assert_eq!(m.apply(v), [x, -y, -z], "code {code}");
    }
}

#[test]
fn a_board_upside_down_with_its_arrow_forward_is_level_with_cw180_flip() {
    // Rolled 180 degrees: its right is the vehicle's left, its down is up.
    let axes = [FORWARD, LEFT, UP];
    let m = Mounting::new(0, &mounted(6, 0.0, 0.0, 0.0));
    let read = |v| chip_reads(board_reads(axes, v));
    assert!(close(m.apply(read(LEVEL)), LEVEL));
    // Without the user's setting the same board reads upside down.
    let flat = Mounting::new(0, &BoardMounting::FLAT);
    assert!(close(flat.apply(read(LEVEL)), [0.0, 0.0, G]));
}

#[test]
fn a_board_upside_down_has_the_right_gyro_signs() {
    let axes = [FORWARD, LEFT, UP];
    let m = Mounting::new(0, &mounted(6, 0.0, 0.0, 0.0));
    for rate in [FORWARD, RIGHT, DOWN] {
        let got = m.apply(chip_reads(board_reads(axes, rate)));
        assert!(close(got, rate), "{rate:?} read as {got:?}");
    }
}

#[test]
fn a_board_upside_down_with_its_arrow_backward_is_cw0_flip() {
    // Pitched 180 degrees.
    let axes = [BACK, RIGHT, UP];
    let m = Mounting::new(0, &mounted(4, 0.0, 0.0, 0.0));
    for v in [LEVEL, FORWARD, RIGHT, DOWN] {
        assert!(close(m.apply(chip_reads(board_reads(axes, v))), v));
    }
}

#[test]
fn a_board_whose_arrow_points_right_is_cw90() {
    let axes = [RIGHT, BACK, DOWN];
    let m = Mounting::new(0, &mounted(1, 0.0, 0.0, 0.0));
    for v in [LEVEL, FORWARD, RIGHT, DOWN] {
        assert!(close(m.apply(chip_reads(board_reads(axes, v))), v));
    }
}

#[test]
fn the_user_setting_applies_after_the_chip_rotation() {
    // The chip sits cw180 on a board that is itself mounted upside down.
    let axes = [FORWARD, LEFT, UP];
    let m = Mounting::new(2, &mounted(6, 0.0, 0.0, 0.0));
    // A cw180 chip reports the board's (forward, left, up) as (-f, -l, up).
    let chip = |b: [f32; 3]| [-b[0], b[1], -b[2]];
    for v in [LEVEL, FORWARD, RIGHT, DOWN] {
        assert!(close(m.apply(chip(board_reads(axes, v))), v));
    }
}

#[test]
fn a_roll_offset_levels_a_board_tilted_right_side_down() {
    // Rolled +90 degrees: its right points down, its down points left.
    let axes = [FORWARD, DOWN, LEFT];
    let m = Mounting::new(0, &mounted(0, 90.0, 0.0, 0.0));
    for v in [LEVEL, FORWARD, RIGHT, DOWN] {
        assert!(close(m.apply(chip_reads(board_reads(axes, v))), v));
    }
}

#[test]
fn a_pitch_offset_levels_a_board_with_its_nose_up() {
    // Pitched +90 degrees: its arrow points up, its down points forward.
    let axes = [UP, RIGHT, FORWARD];
    let m = Mounting::new(0, &mounted(0, 0.0, 90.0, 0.0));
    for v in [LEVEL, FORWARD, RIGHT, DOWN] {
        assert!(close(m.apply(chip_reads(board_reads(axes, v))), v));
    }
}

#[test]
fn fine_offsets_compose_as_yaw_after_pitch_after_roll() {
    let both = mounted(0, 90.0, 0.0, 90.0).matrix();
    let roll = mounted(0, 90.0, 0.0, 0.0).matrix();
    let yaw = mounted(0, 0.0, 0.0, 90.0).matrix();
    let v = [1.0, 2.0, 3.0];
    assert!(close(mul_vec(&both, v), mul_vec(&yaw, mul_vec(&roll, v))));
    // The other order is a different rotation.
    assert!(!close(mul_vec(&both, v), mul_vec(&roll, mul_vec(&yaw, v))));

    let all = mounted(0, 20.0, -35.0, 50.0).matrix();
    let r = mounted(0, 20.0, 0.0, 0.0).matrix();
    let p = mounted(0, 0.0, -35.0, 0.0).matrix();
    let y = mounted(0, 0.0, 0.0, 50.0).matrix();
    assert!(close(
        mul_vec(&all, v),
        mul_vec(&y, mul_vec(&p, mul_vec(&r, v)))
    ));
}

#[test]
fn fine_offsets_apply_after_the_coarse_rotation() {
    let b = mounted(1, 0.0, 10.0, 0.0);
    let fine = mounted(0, 0.0, 10.0, 0.0).matrix();
    let v = [1.0, 2.0, 3.0];
    assert!(close(mul_vec(&b.matrix(), v), mul_vec(&fine, coarse(1, v))));
    assert!(!close(
        mul_vec(&b.matrix(), v),
        coarse(1, mul_vec(&fine, v))
    ));
}

#[test]
fn an_offset_that_is_not_a_number_counts_as_zero() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(mounted(0, bad, bad, bad).matrix(), IDENTITY);
        assert_eq!(
            mounted(1, bad, 10.0, 0.0).matrix(),
            mounted(1, 0.0, 10.0, 0.0).matrix()
        );
    }
}

#[test]
fn an_offset_beyond_half_a_turn_is_held_there() {
    assert_eq!(
        mounted(0, 500.0, 0.0, -1.0e9).matrix(),
        mounted(0, 180.0, 0.0, -180.0).matrix()
    );
}

#[test]
fn an_unknown_coarse_code_is_cw0() {
    for bad in [-1, 8, 255, 256, i32::MIN, i32::MAX] {
        assert_eq!(mounted(bad, 0.0, 0.0, 0.0).matrix(), IDENTITY, "{bad}");
    }
}

#[test]
fn every_mounting_is_a_rotation() {
    for rot in 0..8 {
        let m = mounted(rot, 33.0, -71.0, 140.0).matrix();
        let p = mul(&m, &transpose(&m));
        for (i, row) in p.iter().enumerate() {
            for (j, x) in row.iter().enumerate() {
                let want = if i == j { 1.0 } else { 0.0 };
                assert!((x - want).abs() < 1e-5, "rot {rot}: not orthogonal");
            }
        }
        // Right-handed: forward cross right is down.
        let col = |j: usize| [m[0][j], m[1][j], m[2][j]];
        assert!(close(cross(col(0), col(1)), col(2)), "rot {rot}");
    }
}

// ---- The ground station's alignment arithmetic (book: Calibration) ----

/// "Down" in the estimator's body frame from the roll and pitch of
/// `ATTITUDE`, radians.
fn down_from_attitude(roll: f32, pitch: f32) -> [f32; 3] {
    [
        -libm::sinf(pitch),
        libm::sinf(roll) * libm::cosf(pitch),
        libm::cosf(roll) * libm::cosf(pitch),
    ]
}

/// Roll and pitch an estimator shows for a "down" in its body frame.
fn attitude_from_down(d: [f32; 3]) -> (f32, f32) {
    (
        libm::atan2f(d[1], d[2]),
        -libm::asinf(d[0].clamp(-1.0, 1.0)),
    )
}

/// The two-pose solution: the board mounting that makes pose 1 level and
/// pose 2 a pure nose-up, from the "down" of both poses seen with the
/// mounting `old` in use.
fn two_pose(old: &BoardMounting, d1: [f32; 3], d2: [f32; 3]) -> BoardMounting {
    let z = unit(d1);
    let along = dot(d2, z);
    let x = unit([
        -(d2[0] - along * z[0]),
        -(d2[1] - along * z[1]),
        -(d2[2] - along * z[2]),
    ]);
    let y = cross(z, x);
    let total = mul(&[x, y, z], &old.matrix());
    // The coarse code whose rotation is nearest, then the rest as angles.
    let mut best = (0, f32::MIN, IDENTITY);
    for code in 0..8 {
        let c = mounted(code, 0.0, 0.0, 0.0).matrix();
        let rest = mul(&total, &transpose(&c));
        let trace = rest[0][0] + rest[1][1] + rest[2][2];
        if trace > best.1 {
            best = (code, trace, rest);
        }
    }
    let (rot, _, a) = best;
    mounted(
        rot,
        libm::atan2f(a[2][1], a[2][2]).to_degrees(),
        (-libm::asinf(a[2][0].clamp(-1.0, 1.0))).to_degrees(),
        libm::atan2f(a[1][0], a[0][0]).to_degrees(),
    )
}

/// The "down" an estimator sees: the vehicle's `down_vehicle`, through a
/// board truly mounted as `truth`, with the parameters `in_use`.
fn seen_down(truth: &BoardMounting, in_use: &BoardMounting, down_vehicle: [f32; 3]) -> [f32; 3] {
    let board = mul_vec(&transpose(&truth.matrix()), down_vehicle);
    let d = mul_vec(&in_use.matrix(), board);
    // Through the roll and pitch of ATTITUDE, as the ground station gets it.
    let (roll, pitch) = attitude_from_down(d);
    down_from_attitude(roll, pitch)
}

fn nose_up(deg: f32) -> [f32; 3] {
    let a = deg.to_radians();
    [-libm::sinf(a), 0.0, libm::cosf(a)]
}

#[test]
fn two_poses_find_the_mounting_from_any_starting_setting() {
    let truths = [
        mounted(0, 0.0, 0.0, 0.0),
        mounted(6, 0.0, 0.0, 0.0),
        mounted(4, 2.0, -3.0, 0.0),
        mounted(1, 4.0, -7.0, 12.0),
        mounted(3, -10.0, 5.0, -20.0),
        mounted(7, 1.0, 1.0, 30.0),
    ];
    let starts = [
        BoardMounting::FLAT,
        mounted(2, 0.0, 0.0, 0.0),
        mounted(5, 3.0, 8.0, -15.0),
    ];
    for truth in &truths {
        for start in &starts {
            let d1 = seen_down(truth, start, DOWN);
            let d2 = seen_down(truth, start, nose_up(35.0));
            let found = two_pose(start, d1, d2);
            let (want, got) = (truth.matrix(), found.matrix());
            for v in [FORWARD, RIGHT, DOWN] {
                assert!(
                    (0..3).all(|i| (mul_vec(&want, v)[i] - mul_vec(&got, v)[i]).abs() < 2e-3),
                    "truth {truth:?} from {start:?}: found {found:?}"
                );
            }
            assert!(found.roll_deg.abs() <= 45.1 && found.pitch_deg.abs() <= 45.1);
        }
    }
}

#[test]
fn level_only_keeps_the_forward_direction_and_levels_the_board() {
    // A synthetic pose 2 just behind "down" keeps the current forward.
    let truth = mounted(6, 4.0, -3.0, 0.0);
    let start = mounted(6, 0.0, 0.0, 0.0);
    let d1 = seen_down(&truth, &start, DOWN);
    let d2 = [d1[0] - 0.5, d1[1], d1[2]];
    let found = two_pose(&start, d1, d2);
    assert_eq!(found.rot, 6);
    let read = mul_vec(&transpose(&truth.matrix()), LEVEL);
    assert!(close(mul_vec(&found.matrix(), read), LEVEL));
}

#[test]
fn the_level_pose_alone_sets_roll_and_pitch() {
    // One pose: new fine = Rx(roll) Ry(pitch) seen, times the old fine;
    // for a board with no yaw offset that is the seen roll and pitch.
    let truth = mounted(0, 3.0, -4.0, 0.0);
    let d1 = seen_down(&truth, &BoardMounting::FLAT, DOWN);
    let (roll, pitch) = attitude_from_down(d1);
    let found = mounted(0, roll.to_degrees(), pitch.to_degrees(), 0.0);
    let read = mul_vec(&transpose(&truth.matrix()), LEVEL);
    let got = mul_vec(&found.matrix(), read);
    assert!(close(got, LEVEL), "{got:?}");
}
