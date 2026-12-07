// SPDX-License-Identifier: BSD-3-Clause
//! Rotate-the-vehicle compass calibration (`Command::CalibrateMag`).
//!
//! The vehicle is turned through every attitude (PX4's and ArduPilot's
//! "rotate it around all axes"). A magnetometer on the vehicle then sees
//! the Earth's field from every direction: its readings lie on a sphere
//! of the field's strength, moved by the vehicle's own magnetisation
//! (hard iron) and stretched along the chip's axes by unequal axis gains
//! and nearby soft iron. The calibration fits an axis-aligned ellipsoid
//! to the readings:
//!
//! ```text
//! calibrated = (raw - offset) * scale        (per body axis)
//! ```
//!
//! and writes `MAG_OFF_*` and `MAG_SCALE_*`. The diagonal scale is
//! justified by the coverage the calibration demands: with readings in all
//! eight octants the three radii are as well determined as the centre, and
//! a chip with axes a few percent apart then gives one heading instead of
//! a heading error that changes with the attitude. Off-diagonal soft iron
//! (ArduPilot's `COMPASS_ODI`) is not fitted: on a small quad it is the
//! smallest term and the least well determined.
//!
//! Coverage: the readings are sorted into octants around the centre of
//! their running minimum and maximum; a reading is kept when it is at
//! least [`MIN_STEP_G`] (or a tenth of the radius) from the last one kept
//! and its octant holds fewer than [`PER_OCTANT_MAX`]. The fit runs when
//! every octant holds [`PER_OCTANT_MIN`]. It is refused when the fit is
//! not an ellipsoid, the field is not the Earth's (outside
//! [`FIELD_MIN_G`]..[`FIELD_MAX_G`]), an offset or a scale is beyond what
//! a working compass has, or the readings do not lie on the fitted
//! surface (rms beyond [`FIT_MAX`] of the radius: a magnet moved during
//! the run, the motors' current changed, the compass is loose).
//!
//! No time source and no allocation: the caller feeds every raw sample
//! (body frame, before calibration) with its timestamp.

pub mod params;

use core_math::Vec3Ext as _;
use core_types::{Duration, MagCalOutcome, Timestamp, Vec3};

/// The calibration gives up after this long.
pub const TIMEOUT: Duration = Duration::from_millis(120_000);
/// Readings an octant must hold before the fit.
pub const PER_OCTANT_MIN: u8 = 4;
/// Readings an octant holds at most.
pub const PER_OCTANT_MAX: u8 = 8;
/// Readings kept at most.
const CAP: usize = 8 * PER_OCTANT_MAX as usize;
/// Smallest distance between two kept readings, Gauss.
pub const MIN_STEP_G: f32 = 0.02;
/// Field strength range of the Earth (about 0.25..0.65 G) with a margin,
/// Gauss.
pub const FIELD_MIN_G: f32 = 0.15;
/// See [`FIELD_MIN_G`].
pub const FIELD_MAX_G: f32 = 0.85;
/// Largest hard-iron offset a working installation has, Gauss.
pub const OFFSET_MAX_G: f32 = 1.5;
/// Scale range a working compass has.
pub const SCALE_MIN: f32 = 0.8;
/// See [`SCALE_MIN`].
pub const SCALE_MAX: f32 = 1.25;
/// Largest rms distance of the readings from the fitted surface, as a
/// share of its radius.
pub const FIT_MAX: f32 = 0.06;
/// Raw readings outside this strength are not a field (bus noise, a
/// magnet on the chip), Gauss.
const RAW_MAX_G: f32 = 4.0;

/// What a sample did to the calibration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Progress {
    /// Nothing new.
    None,
    /// An octant got its readings.
    Octant {
        /// Bit per octant complete.
        done: u8,
    },
    /// Every octant is complete: the result or why it was refused.
    Finished(Result<MagFit, MagCalOutcome>),
    /// Not done within [`TIMEOUT`].
    TimedOut,
}

/// Offsets (Gauss) and scales per body axis, and the field strength.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagFit {
    /// Offset to subtract from the raw reading.
    pub offset: Vec3,
    /// Scale to multiply by after the offset.
    pub scale: Vec3,
    /// Field strength after calibration, Gauss.
    pub field_g: f32,
    /// Rms distance of the readings from the fitted surface, share of
    /// the field.
    pub fit: f32,
}

/// A calibration in progress.
#[derive(Clone, Copy, Debug)]
pub struct MagCal {
    start: Timestamp,
    lo: Vec3,
    hi: Vec3,
    any: bool,
    kept: [Vec3; CAP],
    n: usize,
    count: [u8; 8],
    last: Option<Vec3>,
    done: u8,
}

fn octant(v: Vec3) -> usize {
    usize::from(v.x > 0.0) | usize::from(v.y > 0.0) << 1 | usize::from(v.z > 0.0) << 2
}

fn vmin(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

fn vmax(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}

impl MagCal {
    /// The step's clock was re-anchored to `t` (`clock.rs`): a start after
    /// it is pulled back to it, so the time-out runs from there.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        self.start = self.start.min(t);
    }

    /// A calibration starting at `t`.
    #[must_use]
    pub const fn new(t: Timestamp) -> Self {
        Self {
            start: t,
            lo: Vec3::ZERO,
            hi: Vec3::ZERO,
            any: false,
            kept: [Vec3::ZERO; CAP],
            n: 0,
            count: [0; 8],
            last: None,
            done: 0,
        }
    }

    /// Bit per octant complete.
    #[cfg(test)]
    #[must_use]
    pub const fn done(&self) -> u8 {
        self.done
    }

    /// Feeds one raw sample (body frame, before any calibration).
    pub fn add(&mut self, t: Timestamp, raw_gauss: Vec3) -> Progress {
        if t.duration_since(self.start) >= TIMEOUT {
            return Progress::TimedOut;
        }
        let m = raw_gauss;
        if !m.is_finite() || m.norm_squared() > RAW_MAX_G * RAW_MAX_G || m.norm_squared() <= 0.0 {
            return Progress::None;
        }
        if self.any {
            self.lo = vmin(self.lo, m);
            self.hi = vmax(self.hi, m);
        } else {
            (self.lo, self.hi, self.any) = (m, m, true);
        }
        let half = (self.hi - self.lo) * 0.5;
        let radius = (half.x + half.y + half.z) / 3.0;
        let step = MIN_STEP_G.max(0.1 * radius);
        if self
            .last
            .is_some_and(|l| (m - l).norm_squared() < step * step)
        {
            return Progress::None;
        }
        let o = octant(m - (self.lo + half));
        if self.count[o] >= PER_OCTANT_MAX || self.n >= CAP {
            return Progress::None;
        }
        self.kept[self.n] = m;
        self.n += 1;
        self.count[o] += 1;
        self.last = Some(m);
        if self.count[o] == PER_OCTANT_MIN {
            self.done |= 1 << o;
            if self.done == 0xFF {
                return Progress::Finished(self.result());
            }
            return Progress::Octant { done: self.done };
        }
        Progress::None
    }

    fn result(&self) -> Result<MagFit, MagCalOutcome> {
        let pts = &self.kept[..self.n];
        #[allow(clippy::cast_precision_loss, reason = "64 readings at most")]
        let k = 1.0 / self.n.max(1) as f32;
        let mean = pts.iter().fold(Vec3::ZERO, |a, &p| a + p) * k;
        // Least squares for a u^2 + b v^2 + c w^2 + d u + e v + f w = 1,
        // centred on the mean for conditioning; normal equations.
        let mut ata = [[0.0f32; 6]; 6];
        let mut atb = [0.0f32; 6];
        for &p in pts {
            let u = p - mean;
            let row = [u.x * u.x, u.y * u.y, u.z * u.z, u.x, u.y, u.z];
            for i in 0..6 {
                for j in 0..6 {
                    ata[i][j] += row[i] * row[j];
                }
                atb[i] += row[i];
            }
        }
        let s = solve6(ata, atb).ok_or(MagCalOutcome::BadFit)?;
        let (a, b, c) = (s[0], s[1], s[2]);
        if !(a > 0.0 && b > 0.0 && c > 0.0) {
            return Err(MagCalOutcome::BadFit);
        }
        let centre = Vec3::new(-s[3] / (2.0 * a), -s[4] / (2.0 * b), -s[5] / (2.0 * c));
        let g = 1.0 + a * centre.x * centre.x + b * centre.y * centre.y + c * centre.z * centre.z;
        if g.is_nan() || g <= 0.0 {
            return Err(MagCalOutcome::BadFit);
        }
        let r = Vec3::new(libm::sqrtf(g / a), libm::sqrtf(g / b), libm::sqrtf(g / c));
        let field = libm::cbrtf(r.x * r.y * r.z);
        let offset = mean + centre;
        let scale = Vec3::new(field / r.x, field / r.y, field / r.z);
        // Readings on the fitted surface?
        let mut sq = 0.0;
        for &p in pts {
            let d = p - offset;
            let cal = Vec3::new(d.x * scale.x, d.y * scale.y, d.z * scale.z);
            let e = cal.norm() / field - 1.0;
            sq += e * e;
        }
        let fit = libm::sqrtf(sq * k);
        let ok_scale = |s: f32| (SCALE_MIN..=SCALE_MAX).contains(&s);
        if !(fit.is_finite() && fit <= FIT_MAX) {
            return Err(MagCalOutcome::BadFit);
        }
        if !(FIELD_MIN_G..=FIELD_MAX_G).contains(&field)
            || offset.max_abs() > OFFSET_MAX_G
            || !(ok_scale(scale.x) && ok_scale(scale.y) && ok_scale(scale.z))
        {
            return Err(MagCalOutcome::OutOfRange);
        }
        Ok(MagFit {
            offset,
            scale,
            field_g: field,
            fit,
        })
    }
}

/// Solves the 6x6 system by Gaussian elimination with partial pivoting;
/// `None` when it is singular.
fn solve6(mut m: [[f32; 6]; 6], mut v: [f32; 6]) -> Option<[f32; 6]> {
    for col in 0..6 {
        let mut piv = col;
        for r in col + 1..6 {
            if m[r][col].abs() > m[piv][col].abs() {
                piv = r;
            }
        }
        let p = m[piv][col];
        if p.is_nan() || p.abs() <= 1e-12 {
            return None;
        }
        m.swap(col, piv);
        v.swap(col, piv);
        let pivot_row = m[col];
        for r in col + 1..6 {
            let f = m[r][col] / pivot_row[col];
            for (x, p) in m[r].iter_mut().zip(pivot_row).skip(col) {
                *x -= f * p;
            }
            v[r] -= f * v[col];
        }
    }
    let mut x = [0.0f32; 6];
    for r in (0..6).rev() {
        let mut acc = v[r];
        for c in r + 1..6 {
            acc -= m[r][c] * x[c];
        }
        x[r] = acc / m[r][r];
    }
    x.iter().all(|e| e.is_finite()).then_some(x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core_math::QuatExt as _;

    const EARTH: Vec3 = Vec3::new(0.21, 0.02, 0.43);

    /// Deterministic generator.
    struct Lcg(u32);
    impl Lcg {
        fn f(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            #[allow(clippy::cast_precision_loss, reason = "test generator")]
            let u = (self.0 >> 8) as f32 / (1u32 << 24) as f32;
            2.0 * u - 1.0
        }
    }

    /// The body-frame field when the vehicle is at yaw `psi`, pitch
    /// `theta`, roll `phi` (radians).
    fn body_field(field: Vec3, phi: f32, theta: f32, psi: f32) -> Vec3 {
        let q = core_types::Quat::from_euler(phi, theta, psi);
        q.rotate_inv(field)
    }

    /// Readings of a chip with `offset` and per-axis `gain` while the
    /// vehicle is tumbled through every attitude, 50 Hz.
    fn run(cal: &mut MagCal, offset: Vec3, gain: Vec3, noise: f32, n: u32) -> Progress {
        let mut rng = Lcg(7);
        let mut last = Progress::None;
        for k in 0..n {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let s = k as f32 * 0.02;
            // Three incommensurate rates: covers the sphere in about 40 s.
            let (phi, theta, psi) = (s * 1.3, 0.7 * libm::sinf(s * 0.37) * 2.0, s * 0.9);
            let b = body_field(EARTH, phi, theta, psi);
            let raw = Vec3::new(b.x * gain.x, b.y * gain.y, b.z * gain.z)
                + offset
                + Vec3::new(rng.f(), rng.f(), rng.f()) * noise;
            let t = Timestamp::from_micros(u64::from(k) * 20_000);
            let p = cal.add(t, raw);
            if !matches!(p, Progress::None) {
                last = p;
            }
            if matches!(p, Progress::Finished(_) | Progress::TimedOut) {
                return p;
            }
        }
        last
    }

    #[test]
    fn a_tumbled_vehicle_gives_back_its_offset_and_axis_gains() {
        let offset = Vec3::new(0.12, -0.08, 0.31);
        let gain = Vec3::new(1.05, 0.96, 1.0);
        let mut cal = MagCal::new(Timestamp::ZERO);
        let Progress::Finished(Ok(fit)) = run(&mut cal, offset, gain, 0.002, 6000) else {
            panic!("did not finish");
        };
        assert!((fit.offset - offset).max_abs() < 0.01, "{:?}", fit.offset);
        // The scales undo the gains up to one common factor.
        let k = fit.scale.x * gain.x;
        assert!((fit.scale.y * gain.y - k).abs() < 0.01 && (fit.scale.z * gain.z - k).abs() < 0.01);
        assert!(
            (fit.field_g * k - EARTH.norm()).abs() < 0.03,
            "{}",
            fit.field_g
        );
        assert!(fit.fit < 0.02, "{}", fit.fit);
    }

    #[test]
    fn a_vehicle_only_turned_flat_never_finishes_and_times_out() {
        // Yaw only: the readings stay on one circle, half the octants
        // never fill.
        let mut cal = MagCal::new(Timestamp::ZERO);
        let mut done = 0;
        for k in 0..7000u32 {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let psi = k as f32 * 0.01;
            let raw = body_field(EARTH, 0.0, 0.0, psi) + Vec3::new(0.1, 0.0, 0.0);
            let p = cal.add(Timestamp::from_micros(u64::from(k) * 20_000), raw);
            assert!(!matches!(p, Progress::Finished(_)));
            if matches!(p, Progress::TimedOut) {
                done = k;
                break;
            }
        }
        assert_eq!(done, 6000, "120 s at 50 Hz");
        assert_ne!(cal.done(), 0xFF);
    }

    #[test]
    fn a_magnet_moved_during_the_run_is_refused() {
        // The offset drifts by 0.2 G while the vehicle turns (a tool on
        // the bench, a battery lead moved): the readings are no ellipsoid.
        let mut cal = MagCal::new(Timestamp::ZERO);
        let mut rng = Lcg(3);
        let mut out = Progress::None;
        for k in 0..6000u32 {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let s = k as f32 * 0.02;
            let b = body_field(EARTH, s * 1.3, 1.4 * libm::sinf(s * 0.37), s * 0.9);
            let drift = Vec3::new(0.2 * libm::sinf(s * 0.5), 0.0, 0.15 * libm::cosf(s * 0.3));
            let raw = b + drift + Vec3::new(rng.f(), rng.f(), rng.f()) * 0.002;
            out = cal.add(Timestamp::from_micros(u64::from(k) * 20_000), raw);
            if matches!(out, Progress::Finished(_) | Progress::TimedOut) {
                break;
            }
        }
        assert_eq!(out, Progress::Finished(Err(MagCalOutcome::BadFit)));
    }

    #[test]
    fn a_field_far_from_the_earths_is_refused() {
        // A chip read with the wrong scale (ten times too strong).
        let mut cal = MagCal::new(Timestamp::ZERO);
        let p = run(&mut cal, Vec3::ZERO, Vec3::new(3.0, 3.0, 3.0), 0.002, 6000);
        assert_eq!(p, Progress::Finished(Err(MagCalOutcome::OutOfRange)));
    }

    #[test]
    fn non_finite_and_absurd_readings_are_ignored() {
        let mut cal = MagCal::new(Timestamp::ZERO);
        for v in [
            Vec3::new(f32::NAN, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::new(50.0, 0.0, 0.0),
        ] {
            assert_eq!(cal.add(Timestamp::ZERO, v), Progress::None);
        }
        assert_eq!(cal.n, 0);
    }

    #[test]
    fn a_singular_system_has_no_solution() {
        assert_eq!(solve6([[0.0; 6]; 6], [1.0; 6]), None);
    }
}
