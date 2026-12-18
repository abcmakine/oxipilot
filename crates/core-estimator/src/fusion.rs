// SPDX-License-Identifier: BSD-3-Clause
//! The aiding measurements and their models: compass, barometer, the
//! pseudo-measurements at rest, GNSS position and velocity, the rotor
//! drag; each one's Jacobian rows (the crate's documentation derives
//! them). The scalar update they all go through is the filter's own
//! (`fuse_scalar` in `scalar.rs`).

use crate::*;

impl Estimator {
    /// Magnetometer fusion. A heading reset or a compass found
    /// inconsistent is reported in `rep`.
    pub(crate) fn fuse_mag(&mut self, t: Timestamp, m_body: Vec3, rep: &mut Report) {
        let w = self.nav.q.rotate(m_body);
        let horiz = libm::sqrtf(w.x * w.x + w.y * w.y);
        // Near the magnetic poles (weak horizontal component) the heading is undefined.
        if horiz < 0.1 * w.norm() || horiz <= 0.0 {
            return;
        }
        self.heading_obs.on_velocity(t, self.nav.v);
        let r = wrap_pi(libm::atan2f(w.y, w.x) - self.decl.rad());
        let mut h = [0.0; N];
        h[IR + 2] = 1.0;
        let mut dx = [0.0; N];
        let sd = self.cfg.mag_heading_noise_rad;
        if !self.yaw_aligned {
            // The first heading after a start without one: the yaw is set
            // to it and aligned (PX4's EKF2 resets its yaw to the compass
            // when the compass starts, then sets `yaw_align`).
            self.yaw_aligned = true;
            self.yaw_held = false;
            rep.heading_reset = true;
            rep.heading_delta_rad = self.reset_yaw(t, r, sd);
            return;
        }
        // A distrusted compass is not fused (PX4's `mag_fault`): its
        // samples only go to the window until a turn it follows clears it.
        if !self.mag_distrusted && self.fuse_scalar(&h, r, sd * sd, &mut dx) {
            self.apply(&dx);
            self.t_mag = Some(t);
            self.mag_win.clear();
            self.mag_kept_reported = false;
            return;
        }
        // Continuous rejection: the heading may have drifted and the gate
        // never corrects it, or the compass is wrong (an uncalibrated
        // offset, a disturbance). The refused samples are gathered; after
        // `mag_reset_after_us` the window judges the compass. Only a
        // consistent one, with the vehicle slow, resets the heading (to
        // the window's mean, not one sample); an inconsistent one is
        // reported and the gyro keeps the heading.
        let incl = libm::atan2f(w.z, horiz);
        self.mag_win
            .push(t, r, m_body.norm(), incl, self.nav.q.to_euler().z);
        if self.mag_win.age_us(t) < self.cfg.mag_reset_after_us {
            return;
        }
        match self.mag_win.verdict() {
            mag_check::Verdict::Unknown => {}
            mag_check::Verdict::Inconsistent => {
                rep.mag_inconsistent = !self.mag_distrusted && !self.mag_kept_reported;
                self.mag_distrusted = true;
                self.mag_win.clear();
            }
            mag_check::Verdict::Consistent { tested } => {
                if tested {
                    self.mag_distrusted = false;
                }
                if self.mag_distrusted {
                    // Steady at rest proves nothing about an offset: the
                    // compass has to follow a turn first.
                    self.mag_win.clear();
                    return;
                }
                // With GNSS aiding and moving, the velocity keeps the
                // heading (PX4 stops the compass there instead of
                // resetting to it). Otherwise only slow: no snap in a turn.
                // At rest means on the ground: a steady hover can pass the
                // IMU's still test (PX4 takes its `vehicle_at_rest` from
                // the land detector).
                //
                // In a GNSS-aided hover (DL483) the velocity carries no
                // heading information: a wrong heading is not refused and
                // can grow (a gyro bias learned from a frozen compass). A
                // compass that agrees with the world model there may reset
                // the heading too.
                if self.horizontal_aided(t)
                    && !(self.ground_hint && self.at_rest(t))
                    && !self.hover_reset_allowed()
                {
                    // Not evidence against the compass (a heading that is
                    // really wrong makes the GNSS velocity refused once the
                    // vehicle accelerates, the aiding drops and the reset
                    // is allowed again), but announced once: the compass
                    // disagrees.
                    rep.mag_inconsistent = !self.mag_kept_reported;
                    self.mag_kept_reported = true;
                    return;
                }
                let slow = self.at_rest(t) || self.last_rate_rps.norm() < MAG_RESET_RATE_MAX_RPS;
                if !slow {
                    return;
                }
                let mean = self.mag_win.mean_innovation();
                rep.heading_reset = true;
                rep.heading_delta_rad = self.reset_yaw(t, mean, sd);
            }
        }
    }

    /// Whether a consistent compass refused in GNSS-aided flight may reset
    /// the heading: the GNSS velocity carried no heading information over
    /// the whole refusal window ([`crate::heading_obs`]), and the window's
    /// field agrees with the world model at the position
    /// ([`mag_check::MagWindow::matches_model`]; without a model value it
    /// may not). An offset compass that still passes the model check is off
    /// by a few tens of degrees at most; the check is what stands between
    /// it and the heading.
    ///
    /// And the compass had not been fused for
    /// [`EstimatorConfig::sensor_timeout_us`] before its refusal began (it
    /// was frozen, or absent): a refusal that starts right after a fused
    /// sample is the compass's own jump (a disturbance), since the heading
    /// cannot move by the gate between two compass samples.
    fn hover_reset_allowed(&self) -> bool {
        let Some(s) = self.mag_win.since() else {
            return false;
        };
        let unfused_before = self.t_mag.is_none_or(|m| {
            s >= m && s.duration_since(m).as_micros() >= self.cfg.sensor_timeout_us
        });
        unfused_before
            && self.heading_obs.unobserved_since(s)
            && self.mag_win.matches_model(&self.decl.field())
    }

    /// Turns the attitude about the world z so that the compass heading's
    /// innovation `r` becomes zero, with a yaw uncertainty of `sd` and no
    /// correlations. Returns the change of the yaw.
    pub(crate) fn reset_yaw(&mut self, t: Timestamp, r: f32, sd: f32) -> f32 {
        // The rotation about the world z by -r: the yaw changes by -r.
        self.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, -r))
            .compose(self.nav.q)
            .normalize();
        for j in 0..N {
            let _ = self.cov.set(IR + 2, j, 0.0);
            let _ = self.cov.set(j, IR + 2, 0.0);
        }
        let _ = self.cov.set(IR + 2, IR + 2, sd * sd);
        self.t_mag = Some(t);
        self.mag_win.clear();
        self.mag_kept_reported = false;
        wrap_pi(-r)
    }

    /// The barometer, less its offset ([`crate::height_aid`]).
    pub(crate) fn fuse_baro(&mut self, t: Timestamp, alt_m: f32) {
        let Some(base) = self.baro_ref_m else {
            // There was no barometer at initialization: the reference is set at the first sample
            // in such a way that the estimate does not change.
            self.baro_ref_m = Some(alt_m + self.nav.p.z);
            return;
        };
        let h = alt_m - base;
        self.height.baro_h_m = Some(h);
        self.height.t_baro = Some(t);
        let sd = self.cfg.baro_noise_m;
        let gnss_ref = self.recent(self.height.t_gnss_hgt, t);
        let z = -(h - self.height.offset_m);
        let mut r = self.nav.p.z - z;
        // Ground effect (HL1, PX4 EKF2 and ArduPilot EKF3): rotor wash
        // raises the pressure, the barometer reads low, the innovation is
        // negative. A negative one is believed only beyond the dead zone.
        let dz = self.cfg.gnd_effect_dead_zone_m;
        if dz > 0.0 && self.in_ground_effect(t) && r < -sd {
            // PX4's dead zone (an innovation inside it fuses as zero,
            // beyond it shifted by its width), but, as ArduPilot does, one
            // barometer sigma below zero still fuses as measured: PX4's
            // zero edge passes only the positive half of the noise, which
            // pushed the simulated nano's height estimate up 0.66 m in 5 s
            // of take-off and kept it on the floor. ArduPilot holds the
            // innovation at its edge instead of zero; a sustained offset
            // (the wash) then drives the estimate down at that rate, which
            // in SITL kept a Land on the floor from ending.
            r = if r <= -dz { r + dz } else { 0.0 };
        }
        let mut dx = [0.0; N];
        if self.fuse_scalar(&pos_row(&self.nav, 2), r, sd * sd, &mut dx) {
            self.apply(&dx);
            self.t_vert = Some(t);
            self.height.baro_reject_since = None;
            return;
        }
        // Refused while the GNSS height fuses: after a second the
        // barometer is re-anchored to the GNSS height (the filter's, which
        // may still be on its way there, plus the GNSS heights' mean
        // innovation), not refused for good.
        let first = *self.height.baro_reject_since.get_or_insert(t);
        if gnss_ref
            && t >= first
            && t.duration_since(first).as_micros() >= self.cfg.sensor_timeout_us
        {
            self.height.anchor(-self.nav.p.z + self.height.gnss_innov_m);
        }
    }

    /// Pseudo-measurements when there is no aiding measurement (the same idea as PX4's "fixed position fusion" and
    /// ArduPilot's "fixed position mode"; from the documentation).
    ///
    /// If GNSS position/velocity does not arrive, velocity and position are not observed; then there is also
    /// no "the vehicle is not accelerating without bound" information the accelerometer needs
    /// to tell the direction of gravity, and the tilt uncertainty does not shrink (arming
    /// without GNSS was impossible). Two pseudo-measurements supply this information:
    ///
    /// - **On the ground and still:** zero velocity (3 axes, σ = `zupt_vel_noise_mps`).
    /// - **Other cases:** horizontal fixed position at the last position
    ///   (σ = `no_aid_pos_noise_m`). If the gate rejects it, the reference is moved to the current
    ///   position; the filter does not fight real motion.
    ///
    /// Pseudo-measurements do **not** clear the horizontal position/velocity flags: the flags
    /// depend only on real GNSS measurements; PositionHold does not fly with a made-up
    /// position.
    /// Whether the pseudo-measurements are due at `t` (no side effects).
    pub(crate) fn pseudo_due(&self, t: Timestamp) -> bool {
        let aided = self.recent(self.t_gnss_pos, t) || self.recent(self.t_gnss_vel, t);
        !aided
            && self.t_pseudo.is_none_or(|l| {
                t < l || t.duration_since(l).as_micros() >= self.cfg.pseudo_period_us
            })
    }

    /// The first source with something to fuse, starting at the one whose
    /// turn it is: every waiting source is served within `SRC_COUNT` steps.
    pub(crate) fn next_source(&self, t: Timestamp) -> Option<u8> {
        let p = &self.pending;
        (0..SRC_COUNT)
            .map(|i| (self.turn.wrapping_add(i)) % SRC_COUNT)
            .find(|&s| match s {
                SRC_GNSS_POS => p.gnss_pos.is_some(),
                SRC_GNSS_VEL => p.gnss_vel.is_some(),
                SRC_BARO => p.baro_m.is_some(),
                SRC_MAG => p.mag.is_some(),
                SRC_PSEUDO => self.pseudo_due(t),
                SRC_PSEUDO_POS => p.pseudo_pos,
                _ => false,
            })
    }

    /// The due pseudo-measurement (the caller checked [`Self::pseudo_due`]):
    /// zero velocity on the ground; in the air the drag fusion now and the
    /// fixed position in a step of its own.
    pub(crate) fn fuse_pseudo(&mut self, t: Timestamp) {
        self.t_pseudo = Some(t);
        let acc_n = core::mem::take(&mut self.acc_n);
        let acc_sum = core::mem::take(&mut self.acc_xy_sum);
        let still = self.ground_hint && self.at_rest(t);
        let prior = self.nav;
        let mut dx = [0.0; N];
        if still {
            self.fuse_at_rest();
            self.no_aid_ref = Some(self.nav.p);
            self.pending.pseudo_pos = false;
            return;
        }
        self.pending.pseudo_pos = true;
        // In the air: drag fusion (if a vehicle is defined). On a multicopter the thrust
        // is along body z; the horizontal specific force is drag only:
        // f_xy = -k·(Rᵀv)_xy + b_a,xy. Velocity is observed, and tilt with it.
        if self.cfg.drag_coeff_per_s > 0.0 && acc_n > 0 && !self.ground_hint {
            #[allow(clippy::cast_precision_loss, reason = "sample count is small")]
            let inv = 1.0 / acc_n as f32;
            let z = [acc_sum[0] * inv, acc_sum[1] * inv];
            let k = self.cfg.drag_coeff_per_s;
            let pred = drag_prediction(&prior, k);
            let rows = drag_rows(&prior, k);
            let sd = self.cfg.drag_noise_mps2;
            for i in 0..2 {
                let _ = self.fuse_scalar(&rows[i], pred[i] - z[i], sd * sd, &mut dx);
            }
            self.apply(&dx);
        }
    }

    /// Horizontal fixed position at the reference; a rejected one moves the
    /// reference to where the vehicle is.
    pub(crate) fn fuse_pseudo_pos(&mut self) {
        self.pending.pseudo_pos = false;
        self.fuse_fixed_position();
    }

    /// GNSS position. `Some(new minus old position)` if a reset was done as
    /// a result of the position being rejected for a long time (the reset
    /// takes the fix's velocity too, so that fix's velocity is not fused
    /// afterwards).
    pub(crate) fn fuse_gnss_pos(&mut self, t: Timestamp, g: &GnssFix) -> Option<Vec3> {
        let origin = match self.origin {
            Some(o) => o,
            None if g.fix_type.has_vertical() => {
                let o = self.make_origin(g);
                self.origin = Some(o);
                o
            }
            None => return None,
        };
        let y = origin.to_ned(g.lat_1e7, g.lon_1e7, g.alt_mm);
        let pos_sd_h = finite_or(g.h_acc_m, 0.0).max(self.cfg.gnss_pos_noise_min_m);
        let pos_sd_v = finite_or(g.v_acc_m, 0.0).max(self.cfg.gnss_pos_noise_min_m);
        let vel_sd = finite_or(g.s_acc_mps, 0.0).max(self.cfg.gnss_vel_noise_min_mps);

        // All rows are linearized at the state at prediction time.
        let prior = self.nav;
        let mut dx = [0.0; N];
        // The position is evaluated as a whole: if one of the components fails the gate, the measurement
        // counts as "rejected" (the components that pass are still
        // applied). Otherwise a GNSS drifting only to the north would never be noticed, since the east and
        // vertical components pass.
        let mut ok = [false; 3];
        let dims = if g.fix_type.has_vertical() { 3 } else { 2 };
        let rp = prior.p - y;
        for (i, oki) in ok.iter_mut().enumerate().take(dims) {
            let sd = if i == 2 { pos_sd_v } else { pos_sd_h };
            *oki = self.fuse_scalar(&pos_row(&prior, i), rp.to_array()[i], sd * sd, &mut dx);
        }
        self.apply(&dx);
        if dims == 3 && ok[2] {
            self.t_vert = Some(t);
            self.height.t_gnss_hgt = Some(t);
            self.height.on_gnss_height(rp.z);
            self.height.gnss_hgt_reject_since = None;
        }
        if ok[0] && ok[1] {
            self.t_gnss_pos = Some(t);
            self.gnss_reject_since = None;
            if dims == 3 && !ok[2] {
                return self.gnss_height_refused(t, y.z, g, pos_sd_v, vel_sd);
            }
            return None;
        }
        // The reset time counts from the last position fused, not from the
        // first refusal (PX4's `time_last_fuse`): a receiver back from an
        // outage longer than it and refused is taken at once.
        let first = *self.gnss_reject_since.get_or_insert(t);
        let since = self.t_gnss_pos.map_or(first, |l| l.min(first));
        if t < since
            || t.duration_since(since).as_micros() < self.cfg.gnss_reset_after_us
            || !g.vel_ned_mps.is_finite()
        {
            return None;
        }
        let before = self.nav.p;
        // The filter keeps contradicting GNSS: position and velocity are reset to GNSS,
        // the related covariance rows/columns are cleared and rebuilt
        // with the measurement uncertainty. A 2D fix has no height: the
        // down position and velocity, and their rows, are kept.
        if dims == 3 {
            self.nav.p = y;
            self.nav.v = g.vel_ned_mps;
        } else {
            self.nav.p = Vec3::new(y.x, y.y, self.nav.p.z);
            self.nav.v = Vec3::new(g.vel_ned_mps.x, g.vel_ned_mps.y, self.nav.v.z);
        }
        for i in (0..dims).flat_map(|a| [IV + a, IP + a]) {
            for j in 0..N {
                let _ = self.cov.set(i, j, 0.0);
                let _ = self.cov.set(j, i, 0.0);
            }
        }
        for i in 0..dims {
            let sd = if i == 2 { pos_sd_v } else { pos_sd_h };
            let _ = self.cov.set(IP + i, IP + i, sd * sd);
            let _ = self.cov.set(IV + i, IV + i, vel_sd * vel_sd);
        }
        self.gnss_reject_since = None;
        // The reset is the measurement taken in full (PX4 marks its aiding
        // source fused at a reset): the dead reckoning ends here.
        self.t_gnss_pos = Some(t);
        self.t_gnss_vel = Some(t);
        self.gnss_vel_reject_since = None;
        if dims == 3 {
            self.t_vert = Some(t);
        }
        Some(self.nav.p - before)
    }

    /// A 3D fix whose horizontal position fused and whose height was
    /// refused. After `gnss_reset_after_us` of refused heights (from the
    /// last fused one), or at once when the barometer is refused too and
    /// agrees with the fix on [`crate::height_aid::AGREE_FIXES`] fixes in a
    /// row, the height and the vertical velocity are reset to the fix and
    /// the barometer is anchored to it ([`crate::height_aid`]);
    /// `Some(new minus old position)` then, only its down part non-zero.
    fn gnss_height_refused(
        &mut self,
        t: Timestamp,
        y_d: f32,
        g: &GnssFix,
        pos_sd_v: f32,
        vel_sd: f32,
    ) -> Option<Vec3> {
        let first = *self.height.gnss_hgt_reject_since.get_or_insert(t);
        let since = self.height.t_gnss_hgt.map_or(first, |l| l.min(first));
        let sd_b = self.cfg.baro_noise_m;
        let baro_refused =
            self.height.baro_reject_since.is_some() && self.recent(self.height.t_baro, t);
        let agree = self.height.on_refused_gnss_height(
            -y_d,
            -self.nav.p.z,
            baro_refused,
            crate::height_aid::AGREE_SIGMA * libm::sqrtf(sd_b * sd_b + pos_sd_v * pos_sd_v),
        );
        let timed_out =
            t >= since && t.duration_since(since).as_micros() >= self.cfg.gnss_reset_after_us;
        if !(timed_out || agree) || !g.vel_ned_mps.z.is_finite() || !y_d.is_finite() {
            return None;
        }
        let before = self.nav.p.z;
        self.nav.p.z = y_d;
        self.nav.v.z = g.vel_ned_mps.z;
        for i in [IP + 2, IV + 2] {
            for j in 0..N {
                let _ = self.cov.set(i, j, 0.0);
                let _ = self.cov.set(j, i, 0.0);
            }
        }
        let _ = self.cov.set(IP + 2, IP + 2, pos_sd_v * pos_sd_v);
        let _ = self.cov.set(IV + 2, IV + 2, vel_sd * vel_sd);
        self.height.gnss_innov_m = 0.0;
        self.height.anchor(-self.nav.p.z);
        self.height.t_gnss_hgt = Some(t);
        self.height.gnss_hgt_reject_since = None;
        self.height.agree_n = 0;
        self.t_vert = Some(t);
        Some(Vec3::new(0.0, 0.0, self.nav.p.z - before))
    }

    /// GNSS velocity of a fix whose position was fused a step earlier.
    pub(crate) fn fuse_gnss_vel(&mut self, t: Timestamp, g: &GnssFix) {
        let vel_sd = finite_or(g.s_acc_mps, 0.0).max(self.cfg.gnss_vel_noise_min_mps);
        let dims = if g.fix_type.has_vertical() { 3 } else { 2 };
        let prior = self.nav;
        let mut dx = [0.0; N];
        let rv = prior.v - g.vel_ned_mps;
        let mut ok = [false; 3];
        for (i, oki) in ok.iter_mut().enumerate().take(dims) {
            *oki = self.fuse_scalar(
                &vel_row(&prior, i),
                rv.to_array()[i],
                vel_sd * vel_sd,
                &mut dx,
            );
        }
        self.apply(&dx);
        // Horizontal aiding is the horizontal velocity, as a whole (ADR-0037,
        // PX4's `_time_last_hor_vel_fuse`): a vertical component that passes
        // while north or east is refused does not keep the dead reckoning
        // aided (a wrong heading is refused that way).
        if ok[0] && ok[1] {
            self.t_gnss_vel = Some(t);
            self.gnss_vel_reject_since = None;
        } else {
            let _ = self.gnss_vel_reject_since.get_or_insert(t);
        }
    }

    /// At the first GNSS solution the origin is chosen so that the current estimated position does not change
    /// (`y = p̂`).
    #[allow(clippy::cast_possible_truncation, reason = "rounded, bounded values")]
    pub(crate) fn make_origin(&self, g: &GnssFix) -> Origin {
        let probe = Origin::new(g.lat_1e7, g.lon_1e7, g.alt_mm);
        let p = self.nav.p;
        let dlat = libm::roundf(p.x / probe.m_per_lat) as i64;
        let dlon = if probe.m_per_lon > 0.0 {
            libm::roundf(p.y / probe.m_per_lon) as i64
        } else {
            0
        };
        let dalt = libm::roundf(p.z * 1000.0) as i64;
        Origin::new(
            sat_i32(i64::from(g.lat_1e7) - dlat),
            sat_i32(i64::from(g.lon_1e7) - dlon),
            sat_i32(i64::from(g.alt_mm) + dalt),
        )
    }
}

fn finite_or(x: f32, d: f32) -> f32 {
    if x.is_finite() { x } else { d }
}

fn sat_i32(v: i64) -> i32 {
    i32::try_from(v).unwrap_or(if v < 0 { i32::MIN } else { i32::MAX })
}

/// Horizontal specific force (body) predicted by the drag model, m/s².
pub(crate) fn drag_prediction(nav: &Nav, k: f32) -> [f32; 2] {
    let vb = nav.q.rotate_inv(nav.v);
    [-k * vb.x + nav.ba.x, -k * vb.y + nav.ba.y]
}

/// Analytic Jacobian of [`drag_prediction`] (`x = exp(ξ)·x̂`).
///
/// With the right-invariant error, `R = Exp(φ)R̂` and `v ≈ Exp(φ)v̂ + ν`, so
/// the body velocity `Rᵀv ≈ R̂ᵀv̂ + R̂ᵀν` does not depend on the attitude
/// error at first order: `∂h_i/∂ν = -k·(R̂ e_i)ᵀ`, `∂h_i/∂δb_a,i = 1`, every
/// other entry zero. Replaces 15 perturbed evaluations; equal to the
/// numeric rows in a test.
pub(crate) fn drag_rows(nav: &Nav, k: f32) -> [[f32; N]; 2] {
    let mut rows = [[0.0; N]; 2];
    for (i, (row, e)) in rows
        .iter_mut()
        .zip([Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)])
        .enumerate()
    {
        let c = nav.q.rotate(e);
        row[IV] = -k * c.x;
        row[IV + 1] = -k * c.y;
        row[IV + 2] = -k * c.z;
        row[IBA + i] = 1.0;
    }
    rows
}

/// Numerical Jacobian of the measurement function with respect to the error state (forward difference).
///
/// The rows follow the same rule as the analytic rows (`∂h/∂ξ`, `x = exp(ξ)·x̂`):
/// since `Nav::correct(dx)` corrects the state with `exp(-dx)`, the perturbation
/// is applied with `correct(-ε·e_j)`. It removes the sign-error risk of hand
/// derivation; equality with `vel_row` is tested.
#[cfg(test)]
pub(crate) fn numeric_rows<const M: usize>(
    nav: &Nav,
    h: impl Fn(&Nav) -> [f32; M],
) -> [[f32; N]; M] {
    const EPS: f32 = 1e-3;
    let h0 = h(nav);
    let mut rows = [[0.0; N]; M];
    for j in 0..N {
        let mut d = [0.0; N];
        d[j] = -EPS;
        let mut x = *nav;
        x.correct(&d);
        let h1 = h(&x);
        for (row, (a, b)) in rows.iter_mut().zip(h1.iter().zip(h0.iter())) {
            row[j] = (a - b) / EPS;
        }
    }
    rows
}

/// Row `i` of the GNSS position Jacobian: `[-p̂^  0  I  0  0]`.
pub(crate) fn pos_row(nav: &Nav, i: usize) -> [f32; N] {
    world_row(Mat3::skew(nav.p), IP, i)
}

/// Row `i` of the GNSS velocity Jacobian: `[-v̂^  I  0  0  0]`.
pub(crate) fn vel_row(nav: &Nav, i: usize) -> [f32; N] {
    world_row(Mat3::skew(nav.v), IV, i)
}

pub(crate) fn world_row(x: Mat3, block: usize, i: usize) -> [f32; N] {
    let mut h = [0.0; N];
    if let Some(row) = x.m.get(i) {
        for (hj, &v) in h.iter_mut().skip(IR).zip(row.iter()) {
            *hj = -v;
        }
        if let Some(e) = h.get_mut(block + i) {
            *e = 1.0;
        }
    }
    h
}
