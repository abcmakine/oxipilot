// SPDX-License-Identifier: GPL-3.0-or-later
//! Mixer tests: inverse, limits, airmodes, saturation order.

extern crate std;

use super::*;
use core_vehicle::{Frame, MultirotorParams};

const IDLE: f32 = 0.08;

fn p() -> MultirotorParams {
    MultirotorParams::quad_x_2kg()
}

fn mixer(p: &MultirotorParams) -> Mixer {
    Mixer::new(&p.effectiveness()).expect("preset frames invert")
}

fn close(a: Vec3, b: Vec3, tol: f32) -> bool {
    (a - b).max_abs() < tol
}

/// Allocates `collective_n` upwards and `torque_nm` between the idle thrust
/// and the frame's full thrust, as the mixer is used with a metric matrix.
fn alloc(
    m: &Mixer,
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    airmode: Airmode,
) -> Mixed {
    alloc_within(m, p, collective_n, torque_nm, 1.0, airmode)
}

/// [`alloc`] with the motor commands kept at or below `max_cmd`.
fn alloc_within(
    m: &Mixer,
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    max_cmd: f32,
    airmode: Airmode,
) -> Mixed {
    let demand = Wrench {
        force_n: Vec3::new(0.0, 0.0, -collective_n),
        torque_nm,
    };
    let lo = p.cmd_to_thrust(IDLE);
    let hi = p.cmd_to_thrust(max_cmd).max(lo);
    m.allocate(&demand, &Limits::uniform(lo, hi), airmode)
}

/// Small deterministic generator (xorshift64*), so the runs repeat.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f32 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        let v = self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 40;
        #[allow(clippy::cast_precision_loss, reason = "24 bits")]
        let f = v as f32 / 16_777_216.0;
        f
    }
}

#[test]
fn every_frame_produces_the_requested_torque_and_thrust() {
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let tq = Vec3::new(0.3, -0.2, 0.05);
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let collective = 5.0 * f.motors() as f32;
        let a = alloc(&mixer(&p), &p, collective, tq, Airmode::default());
        assert!(!a.saturation.any(), "{f:?}: {:?}", a.saturation);
        assert!(
            close(a.achieved.torque_nm, tq, 1e-4),
            "{f:?}: {:?}",
            a.achieved
        );
        assert!((a.achieved.force_n.z + collective).abs() < 1e-3, "{f:?}");
        assert!(a.unallocated.torque_nm.max_abs() < 1e-4, "{f:?}");
        assert!(a.unallocated.force_n.max_abs() < 1e-3, "{f:?}");
    }
}

#[test]
fn the_effectiveness_matrix_agrees_with_the_torque_of_the_thrusts() {
    let mut r = Rng(7);
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let e = p.effectiveness();
        assert_eq!(e.actuators, f.motors());
        for _ in 0..100 {
            let mut t = [0.0f32; MAX_ALLOC_ACTUATORS];
            for v in &mut t[..f.motors()] {
                *v = 12.0 * r.next();
            }
            let w = e.apply(&t[..f.motors()]);
            let tq = p.torque_from_thrusts(&t[..f.motors()]);
            assert!(close(Vec3::new(w[0], w[1], w[2]), tq, 1e-5), "{f:?}");
            let sum: f32 = t.iter().sum();
            assert!(w[3] == 0.0 && w[4] == 0.0, "{f:?}");
            assert!((w[5] + sum).abs() < 1e-4, "{f:?}");
        }
    }
}

#[test]
fn b_times_m_is_identity_on_the_controllable_axes() {
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let m = mixer(&p);
        let want = Axis::Roll.bit() | Axis::Pitch.bit() | Axis::Yaw.bit() | Axis::ForceZ.bit();
        assert_eq!(m.controllable(), want, "{f:?}");
        let b = m.effectiveness();
        for row in Axis::ALL {
            for col in Axis::ALL {
                let s: f32 = (0..f.motors())
                    .map(|j| b.b[row.row()][j] * m.mix(j, col))
                    .sum();
                let on = m.controllable() & row.bit() != 0 && m.controllable() & col.bit() != 0;
                let expect = if on && row == col { 1.0 } else { 0.0 };
                assert!((s - expect).abs() < 1e-4, "{f:?} {row:?} {col:?}: {s}");
            }
        }
    }
}

#[test]
fn every_preset_shares_the_collective_equally() {
    // `allocate` fits the roll/pitch spread against one common range; that
    // is exact only when every motor takes the same share of the thrust.
    for f in Frame::ALL {
        let m = mixer(&MultirotorParams::reference_on(f));
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let share = 1.0 / f.motors() as f32;
        for j in 0..f.motors() {
            assert!((-m.mix(j, Axis::ForceZ) - share).abs() < 1e-5, "{f:?}");
        }
    }
}

#[test]
fn a_degenerate_matrix_is_an_error_not_a_panic() {
    let good = p().effectiveness();

    let mut dead = good;
    for row in &mut dead.b {
        row[2] = 0.0;
    }
    assert_eq!(Mixer::new(&dead), Err(MixerError::DeadActuator(2)));

    let mut zero = good;
    zero.b = [[0.0; MAX_ALLOC_ACTUATORS]; CTRL_AXES];
    assert_eq!(Mixer::new(&zero), Err(MixerError::DeadActuator(0)));
    zero.required = 0;
    assert_eq!(Mixer::new(&zero), Err(MixerError::DeadActuator(0)));

    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut nan = good;
        nan.b[Axis::Yaw.row()][1] = bad;
        assert_eq!(Mixer::new(&nan), Err(MixerError::NotFinite));
    }

    let mut none = good;
    none.actuators = 0;
    assert_eq!(Mixer::new(&none), Err(MixerError::ActuatorCount));
    none.actuators = MAX_ALLOC_ACTUATORS + 1;
    assert_eq!(Mixer::new(&none), Err(MixerError::ActuatorCount));
}

#[test]
fn a_dependent_axis_is_dropped_and_the_others_still_invert() {
    // Every propeller spinning the same way: yaw is the collective scaled,
    // so it depends on the thrust row and is dropped (PX4's order).
    let mut e = p().effectiveness();
    for j in 0..4 {
        e.b[Axis::Yaw.row()][j] = 0.016;
    }
    assert_eq!(Mixer::new(&e), Err(MixerError::MissingAxis(Axis::Yaw)));
    e.required &= !Axis::Yaw.bit();
    let m = Mixer::new(&e).expect("roll, pitch and thrust remain");
    assert_eq!(m.controllable() & Axis::Yaw.bit(), 0);
    let r = m.allocate(
        &Wrench {
            force_n: Vec3::new(0.0, 0.0, -20.0),
            torque_nm: Vec3::new(0.3, 0.2, 0.0),
        },
        &Limits::uniform(0.0, 12.0),
        Airmode::default(),
    );
    assert!(close(r.achieved.torque_nm, Vec3::new(0.3, 0.2, 0.32), 1e-4));
    assert!((r.achieved.force_n.z + 20.0).abs() < 1e-4);
}

#[test]
fn limits_hold_for_any_input() {
    let bad = [
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::MAX,
        -f32::MAX,
        1e30,
        -1e30,
        0.0,
        5.0,
        -5.0,
    ];
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let m = mixer(&p);
        let t_min = p.cmd_to_thrust(IDLE);
        for mode in [Airmode::Off, Airmode::RollPitch, Airmode::RollPitchYaw] {
            for &c in &bad {
                for &x in &bad {
                    for &z in &bad {
                        let a = alloc(&m, &p, c, Vec3::new(x, -x, z), mode);
                        for &t in &a.value[..f.motors()] {
                            assert!(t.is_finite() && t >= t_min && t <= 12.0, "{f:?} {t}");
                        }
                        assert!(a.achieved.torque_nm.is_finite());
                        assert!(a.unallocated.torque_nm.is_finite());
                    }
                }
            }
        }
    }
    // Broken limits: still finite, never above a finite maximum.
    let m = mixer(&p());
    for (lo, hi) in [
        (f32::NAN, 12.0),
        (1.0, f32::NAN),
        (5.0, 1.0),
        (f32::INFINITY, 2.0),
    ] {
        let r = m.allocate(
            &Wrench {
                force_n: Vec3::new(0.0, 0.0, -20.0),
                torque_nm: Vec3::new(1.0, 0.0, 0.2),
            },
            &Limits::uniform(lo, hi),
            Airmode::default(),
        );
        for &t in &r.value[..4] {
            assert!(t.is_finite() && t <= 12.0, "{lo} {hi}: {t}");
        }
    }
}

#[test]
fn non_finite_demands_count_as_zero() {
    let m = mixer(&p());
    let a = alloc(
        &m,
        &p(),
        f32::NAN,
        Vec3::new(f32::INFINITY, 0.0, f32::NAN),
        Airmode::default(),
    );
    assert!(a.value.iter().all(|m| m.is_finite()));
    let t_min = p().cmd_to_thrust(IDLE);
    assert!(a.value[..4].iter().all(|t| (t - t_min).abs() < 1e-6));
}

fn quad(mode: Airmode, collective: f32, tq: Vec3) -> Mixed {
    alloc(&mixer(&p()), &p(), collective, tq, mode)
}

#[test]
fn without_airmode_roll_gives_way_at_zero_throttle() {
    let roll = Vec3::new(0.5, 0.0, 0.0);
    let off = quad(Airmode::Off, 0.0, roll);
    assert!(
        off.achieved.torque_nm.max_abs() < 1e-6,
        "{:?}",
        off.achieved
    );
    assert!(off.saturation.roll && off.saturation.thrust_lower);
    assert!((off.unallocated.torque_nm.x - 0.5).abs() < 1e-5);
    // Airmode raises the thrust instead and gives the full roll.
    let on = quad(Airmode::RollPitch, 0.0, roll);
    assert!((on.achieved.torque_nm.x - 0.5).abs() < 1e-4);
    assert!(on.saturation.thrust_lower && !on.saturation.roll);
}

#[test]
fn without_airmode_thrust_is_only_lowered() {
    // Near full thrust a roll fits by lowering the collective.
    let a = quad(Airmode::Off, 46.0, Vec3::new(1.0, 0.0, 0.0));
    assert!((a.achieved.torque_nm.x - 1.0).abs() < 1e-4);
    assert!(a.saturation.thrust_upper && !a.saturation.roll);
    assert!(-a.achieved.force_n.z < 46.0);
    // At low thrust part of the roll is taken, the thrust not raised.
    let a = quad(Airmode::Off, 4.0, Vec3::new(1.0, 0.0, 0.0));
    assert!(a.achieved.torque_nm.x > 0.1 && a.achieved.torque_nm.x < 1.0);
    assert!(
        (a.achieved.force_n.z + 4.0).abs() < 1e-4,
        "{:?}",
        a.achieved
    );
    assert!(a.saturation.roll);
}

#[test]
fn roll_pitch_airmode_never_raises_thrust_for_yaw() {
    let a = quad(Airmode::RollPitch, 0.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(a.saturation.yaw);
    assert!(a.achieved.torque_nm.z.abs() < 1e-5, "{:?}", a.achieved);
    let t_min = p().cmd_to_thrust(IDLE);
    assert!((-a.achieved.force_n.z - 4.0 * t_min).abs() < 1e-4);
}

#[test]
fn full_airmode_raises_thrust_for_yaw() {
    let a = quad(Airmode::RollPitchYaw, 0.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(!a.saturation.yaw);
    assert!((a.achieved.torque_nm.z - 0.3).abs() < 1e-4);
    assert!(a.saturation.thrust_lower);
    // Near full thrust it lowers the thrust for yaw; the default only
    // shrinks the yaw.
    let full = quad(Airmode::RollPitchYaw, 47.0, Vec3::new(0.0, 0.0, 0.3));
    assert!((full.achieved.torque_nm.z - 0.3).abs() < 1e-4);
    assert!(full.saturation.thrust_upper);
    let rp = quad(Airmode::RollPitch, 47.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(rp.saturation.yaw && rp.achieved.torque_nm.z < 0.3);
}

#[test]
fn roll_pitch_comes_before_yaw_in_every_mode() {
    for mode in [Airmode::Off, Airmode::RollPitch, Airmode::RollPitchYaw] {
        let a = quad(mode, 44.0, Vec3::new(1.5, 0.0, 1.0));
        let s = a.saturation;
        assert!(s.yaw && !s.roll, "{mode:?}: {s:?}");
        assert!((a.achieved.torque_nm.x - 1.5).abs() < 1e-3, "{mode:?}");
        assert!(a.achieved.torque_nm.z < 1.0 && a.achieved.torque_nm.z >= 0.0);
        assert!(a.unallocated.torque_nm.z > 0.0);
    }
}

#[test]
fn excessive_roll_request_is_scaled_down_keeping_direction() {
    for mode in [Airmode::Off, Airmode::RollPitch, Airmode::RollPitchYaw] {
        let a = quad(mode, 20.0, Vec3::new(50.0, 25.0, 0.0));
        let s = a.saturation;
        assert!(s.roll && s.pitch, "{mode:?}");
        let m = a.achieved.torque_nm;
        assert!((m.x / m.y - 2.0).abs() < 1e-3, "{mode:?}: {m:?}");
        assert!(a.value.iter().all(|t| *t >= 0.0 && *t <= 12.0));
    }
}

#[test]
fn airmode_codes_round_trip() {
    for m in [Airmode::Off, Airmode::RollPitch, Airmode::RollPitchYaw] {
        assert_eq!(Airmode::from_code(m as i32), Some(m));
    }
    assert_eq!(Airmode::from_code(3), None);
    assert_eq!(Airmode::default(), Airmode::RollPitch);
}

#[test]
fn a_command_ceiling_keeps_every_motor_under_it_and_the_torque_inside() {
    let p = p();
    let m = mixer(&p);
    // Level at 0.45 of the motor range, a small roll torque: everything
    // fits under 0.5, the torque is produced; at 0.5 itself the torque is
    // made by lowering one side, not by a motor above the ceiling.
    let n = 4.0;
    for level in [0.45f32, 0.5] {
        let collective = n * p.cmd_to_thrust(level);
        let tq = Vec3::new(0.2, 0.0, 0.0);
        let a = alloc_within(&m, &p, collective, tq, 0.5, Airmode::RollPitch);
        for &t in &a.value[..4] {
            let c = p.thrust_to_cmd(t);
            assert!((IDLE - 1e-6..=0.5 + 1e-5).contains(&c), "{level}: {c}");
        }
        assert!(
            (a.achieved.torque_nm.x - 0.2).abs() < 1e-3,
            "{level}: {:?}",
            a.achieved
        );
    }
    // A ceiling at the full command is the plain allocation.
    let tq = Vec3::new(0.3, -0.2, 0.05);
    let x = alloc(&m, &p, 20.0, tq, Airmode::default());
    let y = alloc_within(&m, &p, 20.0, tq, 1.0, Airmode::default());
    assert_eq!(x, y);
}
