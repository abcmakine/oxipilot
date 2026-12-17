// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the vehicle dispatch.

use super::*;

fn p() -> MultirotorParams {
    MultirotorParams::quad_x_2kg()
}

#[test]
fn safe_state_fills_the_channels() {
    let a = Vehicle::Multirotor(p()).safe_state();
    assert_eq!(a.motor_count, 4);
    assert!(a.active_motors().iter().all(|m| *m == 0.0));
}
