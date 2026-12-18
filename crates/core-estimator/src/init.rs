// SPDX-License-Identifier: BSD-3-Clause
//! Initialisation: the IMU averaged over a still window gives the first
//! attitude and biases.

use crate::*;

impl Estimator {
    // ----------------------------------------------------------- initialization

    pub(crate) fn accumulate_init(&mut self, s: &ImuSample) {
        let g = self.cfg.gravity_mps2;
        let still =
            !s.accel_clipped && s.gyro_rps.norm() < 0.3 && (s.accel_mps2.norm() - g).abs() < 1.5;
        if !still {
            self.init = InitAccum::EMPTY;
            return;
        }
        let a = &mut self.init;
        if a.start.is_none() {
            a.start = Some(s.t);
        }
        a.acc_sum += s.accel_mps2;
        a.gyro_sum += s.gyro_rps;
        a.n = a.n.saturating_add(1);
    }

    pub(crate) fn try_finish_init(&mut self) {
        let a = self.init;
        let (Some(start), Some(last)) = (a.start, self.last_imu_t) else {
            return;
        };
        if a.n < 10 || last.duration_since(start).as_micros() < self.cfg.init_duration_us {
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "sample count is small")]
        let inv_n = 1.0 / a.n as f32;
        let f = a.acc_sum * inv_n;
        let gyro_mean = a.gyro_sum * inv_n;
        // If the average is still not stationary (slow rotation), the window restarts.
        if gyro_mean.norm() > 0.1 {
            self.init = InitAccum::EMPTY;
            return;
        }
        // While still, specific force f = Rᵀ·(0, 0, -g).
        let roll = libm::atan2f(-f.y, -f.z);
        let pitch = libm::atan2f(f.x, libm::sqrtf(f.y * f.y + f.z * f.z));
        // Without a compass the yaw starts at zero, not aligned (PX4's
        // EKF2 starts every boot near zero the same way).
        let (yaw, yaw_var, aligned) = match self.last_mag {
            Some(m) => {
                // Tilt-free field, ψ = δ - heading(R_tilt·m).
                let h = Quat::from_euler(roll, pitch, 0.0).rotate(m);
                let yaw = wrap_pi(self.decl.rad() - libm::atan2f(h.y, h.x));
                (yaw, 0.1 * 0.1, true)
            }
            None => (0.0, UNALIGNED_YAW_VAR, false),
        };
        self.yaw_aligned = aligned;
        self.yaw_held = !aligned;
        self.nav = Nav {
            q: Quat::from_euler(roll, pitch, yaw),
            v: Vec3::ZERO,
            p: Vec3::ZERO,
            bg: gyro_mean,
            ba: Vec3::ZERO,
        };
        let mut d = [0.0; N];
        d[IR] = 0.03 * 0.03;
        d[IR + 1] = 0.03 * 0.03;
        d[IR + 2] = yaw_var;
        for i in 0..3 {
            d[IV + i] = 0.3 * 0.3;
            d[IP + i] = 1.0;
            d[IBG + i] = 0.005 * 0.005;
            d[IBA + i] = 0.1 * 0.1;
        }
        self.cov = Cov::from_diagonal(&d);
        // Height origin: the initialization point is 0 m.
        self.baro_ref_m = self.last_baro_m;
        self.running = true;
        self.init = InitAccum::EMPTY;
    }
}
