// SPDX-License-Identifier: GPL-3.0-or-later
//! Mixer tests: inverse, equivalence with the old mixer, limits, airmodes.

extern crate std;

use super::*;
use core_vehicle::Frame;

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

    /// Uniform in `[-a, a]`.
    fn sym(&mut self, a: f32) -> f32 {
        (2.0 * self.next() - 1.0) * a
    }
}

#[test]
fn every_frame_produces_the_requested_torque_and_thrust() {
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let tq = Vec3::new(0.3, -0.2, 0.05);
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let collective = 5.0 * f.motors() as f32;
        let a = allocate_multirotor(&mixer(&p), &p, collective, tq, IDLE, Airmode::default());
        assert!(
            !a.actuators.saturation.any(),
            "{f:?}: {:?}",
            a.actuators.saturation
        );
        assert!(
            close(a.achieved.torque_nm, tq, 1e-4),
            "{f:?}: {:?}",
            a.achieved
        );
        assert!((a.achieved.force_n.z + collective).abs() < 1e-3, "{f:?}");
        assert!(a.unallocated.torque_nm.max_abs() < 1e-4, "{f:?}");
        assert!(a.unallocated.force_n.max_abs() < 1e-3, "{f:?}");
        assert_eq!(usize::from(a.actuators.motor_count), f.motors());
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

/// Demands for the equivalence runs: thrust from zero to beyond full,
/// torques from small to far beyond what the motors can give.
fn demand(r: &mut Rng, f: Frame, big: bool) -> (f32, Vec3) {
    #[allow(clippy::cast_precision_loss, reason = "test")]
    let full = 12.0 * f.motors() as f32;
    let tq = if big {
        Vec3::new(r.sym(8.0), r.sym(8.0), r.sym(1.5))
    } else {
        Vec3::new(r.sym(0.8), r.sym(0.8), r.sym(0.15))
    };
    (r.next() * 1.2 * full, tq)
}

#[test]
fn the_default_airmode_gives_the_old_mixers_motors() {
    // Seeded pseudo-random demands, 20 000 per frame (about two thirds
    // saturate). The old mixer's order (roll/pitch scaled to fit,
    // collective clamped, yaw scaled into the room left) is the sequential
    // desaturation's order in this airmode, so the two differ only by
    // rounding: M from an inverse instead of a closed form, a two-pass gain
    // instead of a clamp. Measured: at most 6e-6 N in either region, no
    // flag different. Asserted: 1e-4 N everywhere (a few float steps of a
    // 12 N range, with margin) and the same flags. A flag could in
    // principle flip where a motor sits within rounding of a limit; this
    // seed has none, and a new seed that finds one should look there
    // first.
    let mut r = Rng(0x0dd5_eed5);
    let mut worst_free = 0.0f32;
    let mut worst_sat = 0.0f32;
    let mut saturated = 0u32;
    let mut flag_diff = 0u32;
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let m = mixer(&p);
        let n = f.motors();
        for k in 0..20_000 {
            let (c, tq) = demand(&mut r, f, k % 2 == 1);
            let old = oracle::allocate_quad_x(&p, c, tq, IDLE);
            let new = allocate_multirotor(&m, &p, c, tq, IDLE, Airmode::RollPitch);
            let diff = (0..n).fold(0.0f32, |w, i| {
                w.max((old.thrust_n[i] - new.thrust_n[i]).abs())
            });
            if old.sat.any() {
                saturated += 1;
                worst_sat = worst_sat.max(diff);
                flag_diff += u32::from(old.sat != new.actuators.saturation);
                assert!(diff < 1e-4, "{f:?} c={c} tq={tq:?}: {diff}");
            } else {
                worst_free = worst_free.max(diff);
                assert!(!new.actuators.saturation.any(), "{f:?} c={c} tq={tq:?}");
                assert!(diff < 1e-4, "{f:?} c={c} tq={tq:?}: {diff}");
            }
        }
    }
    // The same flags everywhere, and both regions were exercised.
    assert_eq!(flag_diff, 0);
    assert!(saturated > 30_000 && saturated < 100_000, "{saturated}");
    std::println!(
        "{saturated} saturated, {flag_diff} flag differences; max difference: unsaturated {worst_free} N, saturated {worst_sat} N"
    );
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
                        let a = allocate_multirotor(&m, &p, c, Vec3::new(x, -x, z), IDLE, mode);
                        for &t in &a.thrust_n[..f.motors()] {
                            assert!(t.is_finite() && t >= t_min && t <= 12.0, "{f:?} {t}");
                        }
                        for &cmd in a.actuators.active_motors() {
                            assert!(cmd.is_finite() && (IDLE - 1e-6..=1.0).contains(&cmd));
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
    let a = allocate_multirotor(
        &m,
        &p(),
        f32::NAN,
        Vec3::new(f32::INFINITY, 0.0, f32::NAN),
        IDLE,
        Airmode::default(),
    );
    assert!(a.actuators.motors.iter().all(|m| m.is_finite()));
    let t_min = p().cmd_to_thrust(IDLE);
    assert!(a.thrust_n[..4].iter().all(|t| (t - t_min).abs() < 1e-6));
}

fn quad(mode: Airmode, collective: f32, tq: Vec3) -> Allocation {
    allocate_multirotor(&mixer(&p()), &p(), collective, tq, IDLE, mode)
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
    assert!(off.actuators.saturation.roll && off.actuators.saturation.thrust_lower);
    assert!((off.unallocated.torque_nm.x - 0.5).abs() < 1e-5);
    // Airmode raises the thrust instead and gives the full roll.
    let on = quad(Airmode::RollPitch, 0.0, roll);
    assert!((on.achieved.torque_nm.x - 0.5).abs() < 1e-4);
    assert!(on.actuators.saturation.thrust_lower && !on.actuators.saturation.roll);
}

#[test]
fn without_airmode_thrust_is_only_lowered() {
    // Near full thrust a roll fits by lowering the collective.
    let a = quad(Airmode::Off, 46.0, Vec3::new(1.0, 0.0, 0.0));
    assert!((a.achieved.torque_nm.x - 1.0).abs() < 1e-4);
    assert!(a.actuators.saturation.thrust_upper && !a.actuators.saturation.roll);
    assert!(-a.achieved.force_n.z < 46.0);
    // At low thrust part of the roll is taken, the thrust not raised.
    let a = quad(Airmode::Off, 4.0, Vec3::new(1.0, 0.0, 0.0));
    assert!(a.achieved.torque_nm.x > 0.1 && a.achieved.torque_nm.x < 1.0);
    assert!(
        (a.achieved.force_n.z + 4.0).abs() < 1e-4,
        "{:?}",
        a.achieved
    );
    assert!(a.actuators.saturation.roll);
}

#[test]
fn roll_pitch_airmode_never_raises_thrust_for_yaw() {
    let a = quad(Airmode::RollPitch, 0.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(a.actuators.saturation.yaw);
    assert!(a.achieved.torque_nm.z.abs() < 1e-5, "{:?}", a.achieved);
    let t_min = p().cmd_to_thrust(IDLE);
    assert!((-a.achieved.force_n.z - 4.0 * t_min).abs() < 1e-4);
}

#[test]
fn full_airmode_raises_thrust_for_yaw() {
    let a = quad(Airmode::RollPitchYaw, 0.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(!a.actuators.saturation.yaw);
    assert!((a.achieved.torque_nm.z - 0.3).abs() < 1e-4);
    assert!(a.actuators.saturation.thrust_lower);
    // Near full thrust it lowers the thrust for yaw; the default only
    // shrinks the yaw.
    let full = quad(Airmode::RollPitchYaw, 47.0, Vec3::new(0.0, 0.0, 0.3));
    assert!((full.achieved.torque_nm.z - 0.3).abs() < 1e-4);
    assert!(full.actuators.saturation.thrust_upper);
    let rp = quad(Airmode::RollPitch, 47.0, Vec3::new(0.0, 0.0, 0.3));
    assert!(rp.actuators.saturation.yaw && rp.achieved.torque_nm.z < 0.3);
}

#[test]
fn roll_pitch_comes_before_yaw_in_every_mode() {
    for mode in [Airmode::Off, Airmode::RollPitch, Airmode::RollPitchYaw] {
        let a = quad(mode, 44.0, Vec3::new(1.5, 0.0, 1.0));
        let s = a.actuators.saturation;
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
        let s = a.actuators.saturation;
        assert!(s.roll && s.pitch, "{mode:?}");
        let m = a.achieved.torque_nm;
        assert!((m.x / m.y - 2.0).abs() < 1e-3, "{mode:?}: {m:?}");
        assert!(a.thrust_n.iter().all(|t| *t >= 0.0 && *t <= 12.0));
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
        let a = allocate_multirotor_within(&m, &p, collective, tq, IDLE, 0.5, Airmode::RollPitch);
        for &c in a.actuators.active_motors() {
            assert!((IDLE - 1e-6..=0.5 + 1e-5).contains(&c), "{level}: {c}");
        }
        assert!(
            (a.achieved.torque_nm.x - 0.2).abs() < 1e-3,
            "{level}: {:?}",
            a.achieved
        );
    }
    // A ceiling of 1 is the plain allocation.
    let tq = Vec3::new(0.3, -0.2, 0.05);
    let x = allocate_multirotor(&m, &p, 20.0, tq, IDLE, Airmode::default());
    let y = allocate_multirotor_within(&m, &p, 20.0, tq, IDLE, 1.0, Airmode::default());
    assert_eq!(x, y);
    // A ceiling that is not a number is idle, never full thrust.
    let z = allocate_multirotor_within(&m, &p, 20.0, tq, IDLE, f32::NAN, Airmode::default());
    for &c in z.actuators.active_motors() {
        assert!(c <= IDLE + 1e-5, "{c}");
    }
}
