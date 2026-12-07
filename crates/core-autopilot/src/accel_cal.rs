// SPDX-License-Identifier: BSD-3-Clause
//! Six-side accelerometer calibration (`Command::CalibrateAccel`), as
//! PX4, ArduPilot and INAV do it: the vehicle is held still on each of
//! its six sides, in any order; each side gives the reading of one axis
//! with gravity along it, +g or -g. From the two readings of an axis:
//! offset = (plus + minus) / 2, scale = 2 g / (plus - minus). The result
//! goes to `ACC_OFF_*` and `ACC_SCALE_*`; the estimator applies
//! `(raw - offset) * scale`.
//!
//! No time source and no allocation: the caller feeds every plausible IMU
//! sample with its timestamp.

pub mod params;

use core_types::{Duration, Timestamp, Vec3};

/// Standard gravity, m/s^2.
pub const G: f32 = 9.806_65;
/// How long the vehicle must rest on a side before it is measured.
const SIDE_T: Duration = Duration::from_millis(1000);
/// The calibration gives up when no new side came for this long.
pub const TIMEOUT: Duration = Duration::from_millis(60_000);
/// Fewest samples of a side.
const MIN_SAMPLES: u32 = 25;
/// Largest spread (max - min) of one accelerometer axis over a side's
/// window, m/s^2: a hand holding the frame against a table passes, a
/// frame being turned does not.
const SPREAD_MPS2: f32 = 0.6;
/// Largest gyro rate during a side's window, rad/s.
const STILL_RPS: f32 = 0.1;
/// A side counts when its axis reads at least this much, m/s^2 ...
const AXIS_MIN_MPS2: f32 = 7.5;
/// ... and the other two axes at most this much (about 20 degrees off).
const CROSS_MAX_MPS2: f32 = 3.5;
/// Largest offset a sane accelerometer has, m/s^2.
pub const OFFSET_MAX_MPS2: f32 = 3.0;
/// Scale range a sane accelerometer has.
pub const SCALE_MIN: f32 = 0.8;
/// See [`SCALE_MIN`].
pub const SCALE_MAX: f32 = 1.2;

/// The six sides, by the axis and sign of the specific force the
/// accelerometer reads there (body frame FRD: resting level it reads
/// `(0, 0, -g)`).
pub const LEVEL: u8 = 0;
/// On its back: z reads +g.
pub const UPSIDE_DOWN: u8 = 1;
/// Nose up: x reads +g.
pub const NOSE_UP: u8 = 2;
/// Nose down: x reads -g.
pub const NOSE_DOWN: u8 = 3;
/// Left side down: y reads +g.
pub const LEFT_DOWN: u8 = 4;
/// Right side down: y reads -g.
pub const RIGHT_DOWN: u8 = 5;
/// All six sides measured.
pub const ALL_SIDES: u8 = 0b11_1111;

/// What a sample did to the calibration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Progress {
    /// Nothing new.
    None,
    /// A side was measured.
    Side {
        /// Which (`LEVEL` ..= `RIGHT_DOWN`).
        side: u8,
        /// Bit per side measured so far.
        done: u8,
    },
    /// All six sides are in: the result, or `None` when it is not a
    /// plausible accelerometer.
    Finished(Option<Result6>),
    /// No new side within [`TIMEOUT`].
    TimedOut,
}

/// Offsets (m/s^2) and scales per body axis.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Result6 {
    /// Offset to subtract from the raw reading.
    pub offset: Vec3,
    /// Scale to multiply by after the offset.
    pub scale: Vec3,
}

/// A calibration in progress.
#[derive(Clone, Copy, Debug)]
pub struct AccelCal {
    /// Start, or when the last side was measured (for the timeout).
    last_progress: Timestamp,
    /// Start of the current still window.
    window_start: Option<Timestamp>,
    sum: Vec3,
    lo: Vec3,
    hi: Vec3,
    n: u32,
    /// The measured axis reading per side.
    reading: [f32; 6],
    done: u8,
}

impl AccelCal {
    /// The step's clock was re-anchored to `t` (`clock.rs`): the time-out
    /// and the side window after it are pulled back to it.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        self.last_progress = self.last_progress.min(t);
        crate::clock::not_after(&mut self.window_start, t);
    }

    /// A calibration starting at `t`.
    #[must_use]
    pub const fn new(t: Timestamp) -> Self {
        Self {
            last_progress: t,
            window_start: None,
            sum: Vec3::ZERO,
            lo: Vec3::ZERO,
            hi: Vec3::ZERO,
            n: 0,
            reading: [0.0; 6],
            done: 0,
        }
    }

    fn restart_window(&mut self) {
        self.window_start = None;
        self.n = 0;
    }

    /// Feeds one raw sample (before any calibration is applied).
    pub fn add(&mut self, t: Timestamp, accel_mps2: Vec3, gyro_rps: Vec3) -> Progress {
        if t.duration_since(self.last_progress) >= TIMEOUT {
            return Progress::TimedOut;
        }
        if gyro_rps.norm_squared() > STILL_RPS * STILL_RPS || !accel_mps2.is_finite() {
            self.restart_window();
            return Progress::None;
        }
        let a = accel_mps2;
        if self.window_start.is_none() {
            self.window_start = Some(t);
            self.sum = Vec3::ZERO;
            self.lo = a;
            self.hi = a;
            self.n = 0;
        }
        self.sum += a;
        self.lo = Vec3::new(self.lo.x.min(a.x), self.lo.y.min(a.y), self.lo.z.min(a.z));
        self.hi = Vec3::new(self.hi.x.max(a.x), self.hi.y.max(a.y), self.hi.z.max(a.z));
        self.n = self.n.saturating_add(1);
        let d = self.hi - self.lo;
        if d.x > SPREAD_MPS2 || d.y > SPREAD_MPS2 || d.z > SPREAD_MPS2 {
            self.restart_window();
            return Progress::None;
        }
        let Some(start) = self.window_start else {
            return Progress::None;
        };
        if t.duration_since(start) < SIDE_T || self.n < MIN_SAMPLES {
            return Progress::None;
        }
        #[allow(clippy::cast_precision_loss, reason = "about a thousand samples")]
        let mean = self.sum * (1.0 / self.n as f32);
        self.restart_window();
        let Some((side, value)) = side_of(mean) else {
            return Progress::None;
        };
        let bit = 1u8 << side;
        if self.done & bit != 0 {
            return Progress::None;
        }
        if let Some(r) = self.reading.get_mut(usize::from(side)) {
            *r = value;
        }
        self.done |= bit;
        self.last_progress = t;
        if self.done == ALL_SIDES {
            Progress::Finished(self.result())
        } else {
            Progress::Side {
                side,
                done: self.done,
            }
        }
    }

    fn result(&self) -> Option<Result6> {
        let r = &self.reading;
        let axis = |plus: u8, minus: u8| -> Option<(f32, f32)> {
            let p = *r.get(usize::from(plus))?;
            let m = *r.get(usize::from(minus))?;
            let span = p - m;
            if span < G {
                return None;
            }
            let offset = 0.5 * (p + m);
            let scale = 2.0 * G / span;
            (offset.abs() <= OFFSET_MAX_MPS2 && (SCALE_MIN..=SCALE_MAX).contains(&scale))
                .then_some((offset, scale))
        };
        let (ox, sx) = axis(NOSE_UP, NOSE_DOWN)?;
        let (oy, sy) = axis(LEFT_DOWN, RIGHT_DOWN)?;
        let (oz, sz) = axis(UPSIDE_DOWN, LEVEL)?;
        Some(Result6 {
            offset: Vec3::new(ox, oy, oz),
            scale: Vec3::new(sx, sy, sz),
        })
    }
}

/// The side a resting reading belongs to and that axis' value; `None`
/// when the vehicle is not close to one of the six.
fn side_of(mean: Vec3) -> Option<(u8, f32)> {
    let (ax, ay, az) = (mean.x.abs(), mean.y.abs(), mean.z.abs());
    let pick = |v: f32, cross1: f32, cross2: f32, plus: u8, minus: u8| {
        (v.abs() >= AXIS_MIN_MPS2 && cross1 <= CROSS_MAX_MPS2 && cross2 <= CROSS_MAX_MPS2)
            .then_some((if v > 0.0 { plus } else { minus }, v))
    };
    pick(mean.z, ax, ay, UPSIDE_DOWN, LEVEL)
        .or_else(|| pick(mean.x, ay, az, NOSE_UP, NOSE_DOWN))
        .or_else(|| pick(mean.y, ax, az, LEFT_DOWN, RIGHT_DOWN))
}
