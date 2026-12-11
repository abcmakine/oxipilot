// SPDX-License-Identifier: BSD-3-Clause
//! The rotor drag coefficient the estimator fuses (`EKF_DRAG`): a
//! multirotor's drag along the body plane with the thrust along body z.

use crate::*;

/// `EKF_DRAG` within its range; anything else is off.
pub(crate) fn drag_coeff(p: &Params) -> f32 {
    let k = p.estimator.drag;
    if k.is_finite() {
        k.clamp(0.0, 1.0)
    } else {
        0.0
    }
}
