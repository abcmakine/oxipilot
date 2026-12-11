// SPDX-License-Identifier: BSD-3-Clause
//! PositionHold's stick shaping: the stick asks for an acceleration,
//! the velocity set point is its integral (PX4's acceleration-based
//! Position mode).

/// Time constant of the brake boost's low-pass, s (PX4's stick
/// acceleration mapping).
const BRAKE_BOOST_TAU_S: f32 = 0.8;

/// The limits of [`StickAccelerationXy::update`], each a parameter.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StickLimits {
    /// Speed at full stick, m/s (`POS_VEL_MAX`, PX4 `MPC_VEL_MANUAL`).
    pub vel_max_mps: f32,
    /// Acceleration, m/s² (`POS_ACC_HOR`, PX4 `MPC_ACC_HOR`).
    pub accel_mps2: f32,
    /// Jerk, m/s³ (`POS_JERK_MAX`, PX4 `MPC_JERK_MAX`).
    pub jerk_mps3: f32,
    /// The acceleration the tilt limit allows, `g tan(tilt)`, m/s².
    pub accel_tilt_mps2: f32,
}

/// PositionHold's stick shaping, as PX4's acceleration-based Position
/// mode (`MPC_POS_MODE` 4) behaves: the stick asks for an acceleration
/// (`2 accel` at full stick), a drag proportional to the velocity set
/// point makes full stick settle at `vel_max` and brakes when the stick
/// is released (harder then: the drag is boosted up to `max(2, √vel_max)`
/// through a 0.8 s low-pass, and below 1 m/s grows as a square root so
/// the set point reaches zero), the acceleration changes at most at
/// `jerk` and stays inside the tilt limit, and the velocity set point is
/// its integral. When the velocity set point is zero the caller holds the
/// position where the vehicle is (no pull back to where the stick was let
/// go). Our own code from PX4's behaviour (clean-room log 2026-11-25).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StickAccelerationXy {
    vel: [f32; 2],
    acc: [f32; 2],
    slew: [f32; 2],
    boost: f32,
}

impl Default for StickAccelerationXy {
    fn default() -> Self {
        Self::new()
    }
}

impl StickAccelerationXy {
    /// At rest.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            vel: [0.0; 2],
            acc: [0.0; 2],
            slew: [0.0; 2],
            boost: 1.0,
        }
    }

    /// Starts from a velocity set point (the one the loop was flying) with
    /// no acceleration.
    pub fn reset(&mut self, vel_ne: [f32; 2]) {
        let ok = vel_ne[0].is_finite() && vel_ne[1].is_finite();
        *self = Self {
            vel: if ok { vel_ne } else { [0.0; 2] },
            ..Self::new()
        };
    }

    /// Applies a limit found outside (the fence's) to the velocity set
    /// point: the set point becomes `vel_ne`, and the acceleration loses its
    /// component along the cut (it pushed into the limit), as PX4's
    /// collision prevention constrains the stick's acceleration. A limit
    /// that cut nothing changes nothing.
    pub fn limit_velocity(&mut self, vel_ne: [f32; 2]) {
        if !(vel_ne[0].is_finite() && vel_ne[1].is_finite()) {
            return;
        }
        let cut = [self.vel[0] - vel_ne[0], self.vel[1] - vel_ne[1]];
        let n = norm2(cut);
        if n > 0.0 {
            let u = [cut[0] / n, cut[1] / n];
            for a in [&mut self.acc, &mut self.slew] {
                let c = a[0] * u[0] + a[1] * u[1];
                if c > 0.0 {
                    a[0] -= c * u[0];
                    a[1] -= c * u[1];
                }
            }
        }
        self.vel = vel_ne;
    }

    /// The velocity set point `[north, east]`, m/s.
    #[must_use]
    pub const fn velocity(&self) -> [f32; 2] {
        self.vel
    }

    /// The acceleration set point `[north, east]`, m/s² (the velocity
    /// loop's feedforward).
    #[must_use]
    pub const fn acceleration(&self) -> [f32; 2] {
        self.acc
    }

    /// Whether the velocity set point is not zero (the position is not held).
    #[must_use]
    pub fn moving(&self) -> bool {
        self.vel[0] != 0.0 || self.vel[1] != 0.0
    }

    /// One step: `stick_ne` is the stick in the world frame (north, east;
    /// length at most 1, zero when centred). Limits that are not positive
    /// numbers stop the vehicle (set points zero).
    pub fn update(&mut self, stick_ne: [f32; 2], lim: &StickLimits, dt_s: f32) {
        let usable = lim.vel_max_mps > 0.0
            && lim.accel_mps2 > 0.0
            && lim.jerk_mps3 > 0.0
            && lim.accel_tilt_mps2 > 0.0
            && dt_s > 0.0
            && dt_s.is_finite()
            && lim.vel_max_mps.is_finite()
            && stick_ne[0].is_finite()
            && stick_ne[1].is_finite();
        if !usable {
            *self = Self::new();
            return;
        }
        let mut stick = stick_ne;
        let n = norm2(stick);
        if n > 1.0 {
            stick = [stick[0] / n, stick[1] / n];
        }
        let centred = stick[0] == 0.0 && stick[1] == 0.0;
        let scale = 2.0 * lim.accel_mps2;
        let mut acc = [stick[0] * scale, stick[1] * scale];
        // Drag: settles full stick at vel_max; boosted to brake on release.
        let target = if centred {
            libm::sqrtf(lim.vel_max_mps).max(2.0)
        } else {
            1.0
        };
        self.boost += (target - self.boost) * dt_s / (dt_s + BRAKE_BOOST_TAU_S);
        let speed = norm2(self.vel);
        let sqrt_speed = if speed < 1.0 {
            libm::sqrtf(speed)
        } else {
            speed
        };
        let brake = (self.boost - 1.0).clamp(0.0, 1.0);
        let k = scale / lim.vel_max_mps * self.boost;
        let mut drag = [0.0f32; 2];
        for (i, d) in drag.iter_mut().enumerate() {
            let unit = if speed > 0.0 {
                self.vel[i] / speed
            } else {
                0.0
            };
            *d = k * (brake * unit * sqrt_speed + (1.0 - brake) * self.vel[i]);
        }
        // The drag never reverses the set point (no chatter around zero).
        let sign_flip = (0..2).any(|i| sign(self.acc[i]) != sign(acc[i]));
        let d = norm2(drag) * dt_s;
        if (centred || sign_flip) && speed < d {
            drag = [0.0; 2];
            self.vel = [0.0; 2];
        }
        acc = [acc[0] - drag[0], acc[1] - drag[1]];
        // Jerk: the change of the acceleration, shared out along its direction.
        let step = [acc[0] - self.slew[0], acc[1] - self.slew[1]];
        let sn = norm2(step);
        for (i, sl) in self.slew.iter_mut().enumerate() {
            let share = if sn > 0.0 { (step[i] / sn).abs() } else { 0.0 };
            let rate = share * lim.jerk_mps3 * dt_s;
            *sl += (acc[i] - *sl).clamp(-rate, rate);
            acc[i] = *sl;
        }
        // Tilt.
        let an = norm2(acc);
        if an > lim.accel_tilt_mps2 {
            let r = lim.accel_tilt_mps2 / an;
            acc = [acc[0] * r, acc[1] * r];
        }
        self.vel = [self.vel[0] + acc[0] * dt_s, self.vel[1] + acc[1] * dt_s];
        self.acc = acc;
        if !(self.vel[0].is_finite() && self.vel[1].is_finite()) {
            *self = Self::new();
        }
    }
}

fn norm2(v: [f32; 2]) -> f32 {
    libm::sqrtf(v[0] * v[0] + v[1] * v[1])
}

fn sign(v: f32) -> i8 {
    if v > 0.0 {
        1
    } else if v < 0.0 {
        -1
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PX4's defaults, 45 degrees of tilt.
    const LIM: StickLimits = StickLimits {
        vel_max_mps: 10.0,
        accel_mps2: 3.0,
        jerk_mps3: 8.0,
        accel_tilt_mps2: 9.806_65,
    };

    #[test]
    fn full_stick_settles_at_the_maximum_speed() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..20_000 {
            s.update([1.0, 0.0], &LIM, 1e-3);
        }
        assert!((s.velocity()[0] - 10.0).abs() < 0.05, "{:?}", s.velocity());
        assert!(s.velocity()[1].abs() < 1e-6);
    }

    #[test]
    fn released_it_brakes_to_exactly_zero_within_jerk_and_tilt() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..20_000 {
            s.update([1.0, 0.0], &LIM, 1e-3);
        }
        let mut prev = s.acceleration();
        let mut stopped_ms = None;
        for k in 0..10_000 {
            s.update([0.0, 0.0], &LIM, 1e-3);
            let a = s.acceleration();
            // Jerk at most 8 m/s^3, acceleration inside the tilt limit.
            assert!((a[0] - prev[0]).abs() <= 8.0e-3 + 1e-5, "jerk at {k}");
            assert!(norm2(a) <= LIM.accel_tilt_mps2 + 1e-4);
            assert!(s.velocity()[0] >= 0.0, "never reverses");
            prev = a;
            if !s.moving() && stopped_ms.is_none() {
                stopped_ms = Some(k);
            }
        }
        let t = stopped_ms.expect("never stopped");
        assert!(t < 4000, "stopped after {t} ms");
    }

    #[test]
    fn a_limit_takes_the_push_into_it_out_of_the_acceleration() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..1000 {
            s.update([1.0, 1.0], &LIM, 1e-3);
        }
        assert!(s.acceleration()[0] > 1.0);
        // North capped at 1 m/s: no northward push left, east kept.
        let east = s.acceleration()[1];
        s.limit_velocity([1.0, s.velocity()[1]]);
        assert_eq!(s.velocity()[0], 1.0);
        assert!(s.acceleration()[0].abs() < 1e-6, "{:?}", s.acceleration());
        assert!((s.acceleration()[1] - east).abs() < 1e-6);
    }

    #[test]
    fn nonsense_limits_or_sticks_stop_and_do_not_panic() {
        let mut s = StickAccelerationXy::new();
        s.reset([3.0, 0.0]);
        s.update([f32::NAN, 0.0], &LIM, 1e-3);
        assert!(!s.moving());
        s.reset([3.0, 0.0]);
        let bad = StickLimits {
            vel_max_mps: 0.0,
            ..LIM
        };
        s.update([1.0, 0.0], &bad, 1e-3);
        assert!(!s.moving());
        s.reset([f32::INFINITY, 0.0]);
        assert!(!s.moving());
    }
}
