// SPDX-License-Identifier: BSD-3-Clause
//! The filter's health check: when it must start again.

use crate::*;

impl Estimator {
    /// `None` when healthy, else why the filter must start again.
    pub(crate) fn health(&self) -> Option<RestartReason> {
        if !self.nav.is_finite() || !self.cov.is_finite() {
            return Some(RestartReason::NotFinite);
        }
        let d = self.cov.diagonal();
        if d.iter().any(|&x| x < 0.0) {
            return Some(RestartReason::NegativeVariance);
        }
        // Physical limits: beyond them is numerical divergence.
        // (The checks above leave no NaN here.)
        if d[IR] + d[IR + 1] >= 1.0 {
            return Some(RestartReason::Tilt);
        }
        if d[IR + 2] >= 20.0 {
            return Some(RestartReason::Heading);
        }
        if !(d[IV..IP].iter().all(|&x| x < 1e4) && self.nav.v.max_abs() < 300.0) {
            return Some(RestartReason::Velocity);
        }
        if !(d[IP..IBG].iter().all(|&x| x < 1e8) && self.nav.p.max_abs() < 1e6) {
            return Some(RestartReason::Position);
        }
        None
    }
}
