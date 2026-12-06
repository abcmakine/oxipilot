// SPDX-License-Identifier: BSD-3-Clause
//! The plane's AltHold (ADR-0052 section 4 item 4 and section 5, stage
//! FW8): an energy controller without an airspeed sensor.
//!
//! - **Height to climb rate**: the climb rate asked for is the height error
//!   over `FW_T_ALT_TC`, within `FW_T_SINK_MAX` .. `FW_T_CLMB_MAX`. The
//!   pitch stick out of its dead zone asks for a climb (back) or a sink
//!   (forward) up to those limits and moves the height target at that
//!   rate, so the plane holds the height where the stick is let go.
//! - **Pitch**: the flight path of the climb rate at `FW_AIRSPD_TRIM`, an
//!   integrator that finds the pitch of level flight (the angle of attack,
//!   unknown without an airspeed sensor, `FW_T_I_GAIN_PIT`) and a term on
//!   the climb-rate error (`FW_T_PTCH_DAMP`).
//! - **Throttle**: the stick sets it around `FW_THR_TRIM` (centre is the
//!   trim, full is `FW_THR_MAX`, idle `FW_THR_MIN`), and the energy a
//!   climb costs is added, `FW_T_THR_CLMB` per m/s asked for (taken off in
//!   a descent): with the speed unknown, the controller assumes it stays at
//!   trim and pays the climb's potential energy with the motor.
//! - **No stall protection by speed** (section 5 item 2): the pitch
//!   follows the throttle. Below `FW_THR_TRIM` the stick's throttle caps
//!   the climb asked for, to none at `FW_THR_MIN`, and the highest pitch
//!   falls linearly to `FW_FS_PITCH` (the glide's) at `FW_THR_MIN`: with
//!   little power the plane sinks instead of slowing down to the stall.
//!
//! This is the shape of PX4's TECS without an airspeed sensor (pitch on
//! the height, throttle on the total energy rate at a fixed speed), not its
//! code.

use super::params::{FwAltParams, FwAttParams, FwFailsafeParams};

/// The pitch stick's dead zone, on `[-1, 1]` (the multirotor's AltHold's).
const STICK_DEADBAND: f32 = 0.1;

/// Lowest airspeed the flight-path angle is divided by, m/s.
const MIN_SPEED_MPS: f32 = 1.0;

/// AltHold's state, kept between steps.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct AltHold {
    /// The pitch of level flight the integrator found, rad; `None` before
    /// the first step in AltHold.
    trim_pitch_rad: Option<f32>,
}

/// What AltHold asks for in one step.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Setpoint {
    /// Pitch, rad, nose up positive.
    pub pitch_rad: f32,
    /// Throttle, `[0, 1]`.
    pub throttle: f32,
}

/// The parameters AltHold reads.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gains<'a> {
    /// AltHold's own.
    pub alt: &'a FwAltParams,
    /// Stabilize's: the pitch limits, the trim airspeed and throttle.
    pub att: &'a FwAttParams,
    /// The failsafe's: the glide's pitch.
    pub fs: &'a FwFailsafeParams,
}

/// The measured flight and the pilot's sticks in one step.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Measured {
    /// Height, m, up positive.
    pub alt_m: f32,
    /// Climb rate, m/s, up positive.
    pub climb_mps: f32,
    /// Pitch, rad, nose up positive.
    pub pitch_rad: f32,
    /// The pitch stick, `[-1, 1]`, forward (nose down) positive.
    pub stick_pitch: f32,
    /// The throttle stick, `[-1, 1]`, centre is `FW_THR_TRIM`.
    pub stick_throttle: f32,
}

fn finite_or(v: f32, or: f32) -> f32 {
    if v.is_finite() { v } else { or }
}

/// The stick `s` out of its dead zone, scaled back to `[-1, 1]`.
fn past_deadband(s: f32) -> f32 {
    let s = finite_or(s, 0.0).clamp(-1.0, 1.0);
    if s.abs() <= STICK_DEADBAND {
        0.0
    } else {
        (s - STICK_DEADBAND.copysign(s)) / (1.0 - STICK_DEADBAND)
    }
}

/// The throttle of the stick `s`: centre (within the dead zone) the trim,
/// full the highest, idle the lowest.
fn stick_throttle(s: f32, g: &Gains<'_>) -> f32 {
    let (lo, hi) = (g.alt.thr_min, g.alt.thr_max.max(g.alt.thr_min));
    let trim = g.att.thr_trim.clamp(lo, hi);
    let k = past_deadband(s);
    if k >= 0.0 {
        trim + k * (hi - trim)
    } else {
        trim + k * (trim - lo)
    }
}

/// How much power `throttle` is, `[0, 1]`: 0 at `FW_THR_MIN`, 1 at
/// `FW_THR_TRIM` and above.
fn power(throttle: f32, g: &Gains<'_>) -> f32 {
    let span = g.att.thr_trim - g.alt.thr_min;
    if span > 1e-3 {
        ((throttle - g.alt.thr_min) / span).clamp(0.0, 1.0)
    } else {
        1.0
    }
}

/// The highest pitch at `throttle`, rad: `FW_P_LIM_MAX` at `FW_THR_TRIM`
/// and above, falling to the glide's `FW_FS_PITCH` at `FW_THR_MIN`.
fn pitch_cap_rad(throttle: f32, g: &Gains<'_>) -> f32 {
    let (glide, max) = (g.fs.fs_pitch_deg, g.att.p_lim_max_deg);
    (glide + power(throttle, g) * (max - glide)).to_radians()
}

impl AltHold {
    /// Not in AltHold.
    pub(crate) const fn new() -> Self {
        Self {
            trim_pitch_rad: None,
        }
    }

    /// Forgets the pitch found (the plane left AltHold).
    pub(crate) fn reset(&mut self) {
        self.trim_pitch_rad = None;
    }

    /// One step of `dt` s: moves the height target `alt_sp_m` with the
    /// pitch stick and gives the pitch and the throttle. The first step
    /// starts the integrator at the pitch flown, less the flight path of
    /// the climb rate, so entering AltHold does not jerk the nose.
    pub(crate) fn update(
        &mut self,
        g: &Gains<'_>,
        m: &Measured,
        alt_sp_m: &mut f32,
        dt: f32,
    ) -> Setpoint {
        let a = g.alt;
        let v = g.att.airspd_trim_mps.max(MIN_SPEED_MPS);
        let (p_min, p_max) = (
            g.att.p_lim_min_deg.to_radians(),
            g.att.p_lim_max_deg.to_radians(),
        );
        let alt = finite_or(m.alt_m, *alt_sp_m);
        let climb = finite_or(m.climb_mps, 0.0);
        if !alt_sp_m.is_finite() {
            *alt_sp_m = alt;
        }
        // The pilot's power: below the trim, the climb asked for shrinks
        // with it, to none at the idle (section 5 item 2).
        let base = stick_throttle(m.stick_throttle, g);
        let clmb_max = a.clmb_max_mps * power(base, g);
        // The stick: a climb or sink rate, and the target moves with it,
        // never further from the height than the hold's own reach.
        let k = -past_deadband(m.stick_pitch);
        let stick_rate = if k >= 0.0 {
            k * clmb_max
        } else {
            k * a.sink_max_mps
        };
        let dt = finite_or(dt, 0.0).max(0.0);
        let reach = a.clmb_max_mps.max(a.sink_max_mps) * a.alt_tc_s;
        *alt_sp_m = (*alt_sp_m + stick_rate * dt).clamp(alt - reach, alt + reach);
        let climb_sp =
            (stick_rate + (*alt_sp_m - alt) / a.alt_tc_s).clamp(-a.sink_max_mps, clmb_max);

        let throttle = (base + a.thr_clmb * climb_sp).clamp(a.thr_min, a.thr_max.max(a.thr_min));
        let cap = pitch_cap_rad(throttle, g).clamp(p_min, p_max);

        let gamma_sp = (climb_sp / v).clamp(-1.0, 1.0);
        let err = (climb_sp - climb) / v;
        let trim = *self
            .trim_pitch_rad
            .get_or_insert_with(|| (finite_or(m.pitch_rad, 0.0) - climb / v).clamp(p_min, p_max));
        let pitch = gamma_sp + trim + a.ptch_damp * err;
        // The integrator stops where the pitch is held at a limit and the
        // error pushes further into it.
        let stuck = (pitch >= cap && err > 0.0) || (pitch <= p_min && err < 0.0);
        if !stuck {
            self.trim_pitch_rad = Some((trim + a.i_gain_pit * err * dt).clamp(p_min, p_max));
        }
        Setpoint {
            pitch_rad: pitch.clamp(p_min, cap),
            throttle,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct P {
        alt: FwAltParams,
        att: FwAttParams,
        fs: FwFailsafeParams,
    }

    fn p() -> P {
        P {
            alt: FwAltParams::default(),
            att: FwAttParams::default(),
            fs: FwFailsafeParams::default(),
        }
    }

    fn g(p: &P) -> Gains<'_> {
        Gains {
            alt: &p.alt,
            att: &p.att,
            fs: &p.fs,
        }
    }

    fn level(alt_m: f32) -> Measured {
        Measured {
            alt_m,
            climb_mps: 0.0,
            pitch_rad: 0.0,
            stick_pitch: 0.0,
            stick_throttle: 0.0,
        }
    }

    #[test]
    fn below_the_target_it_pitches_up_and_adds_throttle() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 50.0;
        let s = h.update(&g(&p), &level(45.0), &mut sp, 0.001);
        assert!(s.pitch_rad > 0.05, "{s:?}");
        assert!(s.throttle > p.att.thr_trim, "{s:?}");
        let mut h = AltHold::new();
        let s = h.update(&g(&p), &level(55.0), &mut sp, 0.001);
        assert!(s.pitch_rad < -0.05, "{s:?}");
        assert!(s.throttle < p.att.thr_trim, "{s:?}");
    }

    #[test]
    fn at_the_target_with_the_sticks_centred_it_flies_level_at_trim() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 50.0;
        let s = h.update(&g(&p), &level(50.0), &mut sp, 0.001);
        assert!(s.pitch_rad.abs() < 1e-6, "{s:?}");
        assert!((s.throttle - p.att.thr_trim).abs() < 1e-6, "{s:?}");
        assert!((sp - 50.0).abs() < 1e-6);
    }

    #[test]
    fn the_back_stick_raises_the_target_and_releasing_holds_it() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 50.0;
        let back = Measured {
            stick_pitch: -1.0,
            ..level(50.0)
        };
        for _ in 0..1000 {
            let s = h.update(&g(&p), &back, &mut sp, 0.001);
            assert!(s.pitch_rad > 0.0);
        }
        // One second at full back stick: the climb limit.
        assert!((sp - 52.0).abs() < 0.01, "{sp}");
        let held = sp;
        let _ = h.update(&g(&p), &level(50.0), &mut sp, 0.001);
        assert!((sp - held).abs() < 1e-6);
    }

    #[test]
    fn a_climb_with_little_throttle_is_capped_at_the_glide_pitch() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 80.0;
        // Throttle stick at idle: FW_THR_MIN plus the climb's energy is
        // still near the minimum, and the pitch cannot exceed the cap.
        let m = Measured {
            stick_throttle: -1.0,
            ..level(50.0)
        };
        let s = h.update(&g(&p), &m, &mut sp, 0.001);
        assert!(s.throttle < p.att.thr_trim, "{s:?}");
        assert!(s.pitch_rad <= pitch_cap_rad(s.throttle, &g(&p)) + 1e-6);
        assert!(
            s.pitch_rad < p.att.p_lim_max_deg.to_radians() - 0.1,
            "{s:?}"
        );
        // At the minimum throttle the cap is the glide's pitch.
        assert!(
            (pitch_cap_rad(p.alt.thr_min, &g(&p)) - p.fs.fs_pitch_deg.to_radians()).abs() < 1e-6
        );
    }

    #[test]
    fn the_integrator_finds_the_pitch_a_steady_sink_needs() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 50.0;
        // A plane sinking at 1 m/s at the target: the pitch rises with time.
        let m = Measured {
            climb_mps: -1.0,
            ..level(50.0)
        };
        let first = h.update(&g(&p), &m, &mut sp, 0.001).pitch_rad;
        let mut last = first;
        for _ in 0..2000 {
            last = h.update(&g(&p), &m, &mut sp, 0.001).pitch_rad;
        }
        assert!(last > first + 0.03, "{first} {last}");
    }

    #[test]
    fn a_non_finite_measurement_does_not_panic_and_holds_the_target() {
        let p = p();
        let mut h = AltHold::new();
        let mut sp = 50.0;
        let m = Measured {
            alt_m: f32::NAN,
            climb_mps: f32::INFINITY,
            pitch_rad: f32::NAN,
            stick_pitch: f32::NAN,
            stick_throttle: f32::NAN,
        };
        let s = h.update(&g(&p), &m, &mut sp, f32::NAN);
        assert!(s.pitch_rad.is_finite() && s.throttle.is_finite(), "{s:?}");
        assert!((sp - 50.0).abs() < 1e-6);
    }

    #[test]
    fn the_throttle_stick_sets_the_throttle_around_the_trim() {
        let p = p();
        let g = g(&p);
        assert!((stick_throttle(0.0, &g) - p.att.thr_trim).abs() < 1e-6);
        assert!((stick_throttle(1.0, &g) - p.alt.thr_max).abs() < 1e-6);
        assert!((stick_throttle(-1.0, &g) - p.alt.thr_min).abs() < 1e-6);
    }
}
