// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const M: Vec3 = Vec3::new(0.25, 0.03, 0.41);

/// The events one feed saw: how many, and the last.
#[derive(Debug)]
struct Seen {
    n: u32,
    last: Event,
}

impl Seen {
    fn is_empty(&self) -> bool {
        self.n == 0
    }
}

/// `n` readings 10 ms apart from `k0`, each `m(k)`, with a gyro of `w`
/// rad/s between them; the events seen.
fn feed(c: &mut FrozenCheck, k0: u64, n: u64, w: Vec3, m: impl Fn(u64) -> Vec3) -> Seen {
    let mut seen = Seen {
        n: 0,
        last: Event::None,
    };
    for k in k0..k0 + n {
        for _ in 0..10 {
            c.on_gyro(w, 0.001);
        }
        let e = c.on_sample(
            Timestamp::from_micros(k * 10_000),
            m(k),
            Quat::IDENTITY,
            Vec3::ZERO,
        );
        if e != Event::None {
            seen.n += 1;
            seen.last = e;
        }
    }
    seen
}

#[test]
fn a_repeated_reading_at_rest_is_not_frozen() {
    // A noiseless simulated compass on a still vehicle repeats itself.
    let mut c = FrozenCheck::EMPTY;
    assert!(feed(&mut c, 0, 1000, Vec3::ZERO, |_| M).is_empty());
    assert!(!c.frozen());
}

#[test]
fn a_repeated_reading_while_turning_is_frozen() {
    let mut c = FrozenCheck::EMPTY;
    // 0.2 rad/s: 5 degrees in under half a second.
    let seen = feed(&mut c, 0, 100, Vec3::new(0.0, 0.0, 0.2), |_| M);
    assert_eq!(seen.n, 1);
    let Event::Froze { turned, .. } = seen.last else {
        panic!("{seen:?}");
    };
    assert!(turned.norm() >= TURN_RAD && turned.z > 0.0);
    assert!(c.frozen());
}

#[test]
fn a_changing_reading_while_turning_is_not_frozen() {
    let mut c = FrozenCheck::EMPTY;
    #[allow(clippy::cast_precision_loss, reason = "test index")]
    let seen = feed(&mut c, 0, 500, Vec3::new(0.0, 0.0, 0.5), |k| {
        M + Vec3::new(1e-4 * k as f32, 0.0, 0.0)
    });
    assert!(seen.is_empty());
}

#[test]
fn a_short_repeat_in_a_fast_turn_is_not_frozen() {
    // 3 rad/s, one reading delivered twice: 30 ms is under `MIN_US`.
    let mut c = FrozenCheck::EMPTY;
    let seen = feed(&mut c, 0, 3, Vec3::new(0.0, 0.0, 3.0), |_| M);
    assert!(seen.is_empty());
}

#[test]
fn a_frozen_compass_thaws_only_after_changing_readings_in_a_row() {
    let mut c = FrozenCheck::EMPTY;
    let w = Vec3::new(0.0, 0.0, 0.2);
    let _ = feed(&mut c, 0, 100, w, |_| M);
    assert!(c.frozen());
    // One new value, then stuck again: still frozen (PX4's SIH "stuck"
    // still changes now and then).
    #[allow(clippy::cast_precision_loss, reason = "test index")]
    let seen = feed(&mut c, 100, 30, w, |k| {
        if k < 105 {
            M * (1.0 + k as f32 * 1e-3)
        } else {
            M * 2.0
        }
    });
    assert!(seen.is_empty() && c.frozen());
    #[allow(clippy::cast_precision_loss, reason = "test index")]
    let seen = feed(&mut c, 130, u64::from(THAW_SAMPLES), w, |k| {
        M * (1.0 + k as f32 * 1e-3)
    });
    assert!(seen.n == 1 && seen.last == Event::Thawed, "{seen:?}");
    assert!(!c.frozen());
}

#[test]
fn the_heading_after_the_turn_is_the_gyros() {
    let yaw = yaw_after(Quat::IDENTITY, Vec3::new(0.0, 0.0, 0.5));
    assert!((yaw - 0.5).abs() < 1e-5);
}
