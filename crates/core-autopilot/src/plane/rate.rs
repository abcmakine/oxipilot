// SPDX-License-Identifier: BSD-3-Clause
//! The plane's body-rate loop (ADR-0052 section 4 item 2, stage FW5): per
//! axis a PI on the rate error with a feed-forward of the rate asked for,
//! in the shape of PX4's fixed-wing rate controller. The output is the
//! surface demand of the axis, 1 the airframe's full authority.
//!
//! The gains are tuned at `FW_AIRSPD_TRIM` and not scaled (no airspeed
//! sensor, ADR-0052 section 5 item 1).

use core_types::Vec3;

use super::params::FwRateParams;

/// One axis's gains.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Gains {
    /// Proportional, per rad/s.
    pub p: f32,
    /// Integral, per rad.
    pub i: f32,
    /// Feed-forward, per rad/s.
    pub ff: f32,
    /// Integrator limit, in output units.
    pub imax: f32,
}

impl Gains {
    /// Roll, pitch and yaw gains from the parameters.
    pub(crate) const fn axes(p: &FwRateParams) -> [Self; 3] {
        [
            Self {
                p: p.rr_p,
                i: p.rr_i,
                ff: p.rr_ff,
                imax: p.rr_imax,
            },
            Self {
                p: p.pr_p,
                i: p.pr_i,
                ff: p.pr_ff,
                imax: p.pr_imax,
            },
            Self {
                p: p.yr_p,
                i: p.yr_i,
                ff: p.yr_ff,
                imax: p.yr_imax,
            },
        ]
    }
}

/// The three integrators.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct RateLoop {
    integ: [f32; 3],
}

/// A finite value, else 0.
fn finite(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

impl RateLoop {
    /// Integrators at zero.
    pub(crate) const fn new() -> Self {
        Self { integ: [0.0; 3] }
    }

    /// Forgets the integrators (the loop did not run, or the plane is
    /// disarmed).
    pub(crate) fn reset(&mut self) {
        self.integ = [0.0; 3];
    }

    /// The surface demands, roll, pitch, yaw in `[-1, 1]`, for the body
    /// rates `sp` asked for and `gyro` measured, rad/s, over `dt_s`.
    /// `active[k]` false: axis `k` gives 0 and its integrator is cleared
    /// (a flying wing has no yaw surface). The integrator does not grow
    /// while the output is saturated in the direction of the error, and
    /// stays within its limit. A non-finite input gives no demand.
    pub(crate) fn update(
        &mut self,
        g: &[Gains; 3],
        sp: Vec3,
        gyro: Vec3,
        dt_s: f32,
        active: [bool; 3],
    ) -> [f32; 3] {
        let sp = sp.to_array();
        let w = gyro.to_array();
        let mut out = [0.0f32; 3];
        for k in 0..3 {
            if !active[k] {
                self.integ[k] = 0.0;
                continue;
            }
            let err = finite(sp[k] - w[k]);
            let gk = g[k];
            let base = finite(gk.ff * sp[k]) + gk.p * err;
            let u = base + self.integ[k];
            let saturated = (u >= 1.0 && err > 0.0) || (u <= -1.0 && err < 0.0);
            if !saturated && dt_s.is_finite() && dt_s > 0.0 {
                let lim = gk.imax.max(0.0);
                self.integ[k] = finite(self.integ[k] + gk.i * err * dt_s).clamp(-lim, lim);
            }
            out[k] = finite(base + self.integ[k]).clamp(-1.0, 1.0);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Group as _;

    const ON: [bool; 3] = [true, true, true];

    #[test]
    fn the_feed_forward_alone_answers_a_rate_on_target() {
        let g = Gains::axes(&FwRateParams::DEFAULT);
        let mut r = RateLoop::new();
        let sp = Vec3::new(1.0, 0.0, 0.0);
        let u = r.update(&g, sp, sp, 0.002, ON);
        assert!((u[0] - g[0].ff).abs() < 1e-6, "{u:?}");
        assert_eq!(r.integ, [0.0; 3]);
    }

    #[test]
    fn a_held_error_integrates_up_to_its_limit_only() {
        let g = Gains::axes(&FwRateParams::DEFAULT);
        let mut r = RateLoop::new();
        // The pitch rate falls short by 0.1 rad/s for a long time.
        for _ in 0..100_000 {
            let _ = r.update(&g, Vec3::new(0.0, 0.1, 0.0), Vec3::ZERO, 0.002, ON);
        }
        assert!((r.integ[1] - g[1].imax).abs() < 1e-6, "{:?}", r.integ);
        r.reset();
        assert_eq!(r.integ, [0.0; 3]);
    }

    #[test]
    fn a_saturated_output_does_not_wind_up() {
        let g = Gains::axes(&FwRateParams::DEFAULT);
        let mut r = RateLoop::new();
        let u = r.update(&g, Vec3::new(10.0, 0.0, 0.0), Vec3::ZERO, 0.002, ON);
        assert_eq!(u[0], 1.0);
        assert_eq!(r.integ[0], 0.0);
    }

    #[test]
    fn an_inactive_axis_or_a_nan_gives_no_demand() {
        let g = Gains::axes(&FwRateParams::DEFAULT);
        let mut r = RateLoop::new();
        let u = r.update(
            &g,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::ZERO,
            0.002,
            [true, true, false],
        );
        assert_eq!(u[2], 0.0);
        let u = r.update(&g, Vec3::new(f32::NAN, 0.0, 0.0), Vec3::ZERO, 0.002, ON);
        assert_eq!(u[0], 0.0);
    }
}
