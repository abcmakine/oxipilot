// SPDX-License-Identifier: BSD-3-Clause
//! The motor command's limits: the idle floor (`MOT_IDLE`) and the bench
//! profile's squeeze below `BENCH_MOTOR_MAX`.

use crate::*;

/// The lowest motor command while armed (`MOT_IDLE`), kept inside its
/// range; a value that is not a number is the default.
pub(crate) fn motor_idle(p: &Params) -> f32 {
    let v = p.allocation.mot_idle;
    if v.is_finite() {
        v.clamp(0.02, 0.2)
    } else {
        IDLE_CMD
    }
}

/// The bench profile's motor limit: the command between idle and full is
/// squeezed into idle .. `BENCH_MOTOR_MAX`, not cut there. Cutting made
/// every motor sit at the limit at mid throttle, so the differences the
/// controller asks for (roll, pitch, yaw) could not be seen on the bench;
/// scaling keeps them, and the highest output is the same.
/// The exact inverse of [`bench_scale`] for a command at or below the cap:
/// the command the squeeze turns into `m` (a thrust hop allocates within
/// the cap and hands this to the squeeze). Not a number is 0.
#[cfg(test)]
pub(crate) fn bench_unscale(m: f32) -> f32 {
    if !m.is_finite() {
        return 0.0;
    }
    if m <= IDLE_CMD {
        return m.max(0.0);
    }
    let k = (BENCH_MOTOR_MAX - IDLE_CMD) / (1.0 - IDLE_CMD);
    (IDLE_CMD + (m.min(BENCH_MOTOR_MAX) - IDLE_CMD) / k).min(1.0)
}

/// A non-finite command (NaN, infinity) is 0, not the limit.
pub(crate) fn bench_scale(m: f32) -> f32 {
    if !m.is_finite() {
        return 0.0;
    }
    if m <= IDLE_CMD {
        return m.min(BENCH_MOTOR_MAX);
    }
    let k = (BENCH_MOTOR_MAX - IDLE_CMD) / (1.0 - IDLE_CMD);
    (IDLE_CMD + (m.min(1.0) - IDLE_CMD) * k).min(BENCH_MOTOR_MAX)
}
