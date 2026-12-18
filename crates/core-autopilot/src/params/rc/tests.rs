// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the radio-control checks.

use super::*;
use crate::params::tests::set_i32;

#[test]
fn two_rc_functions_on_one_channel_are_not_valid() {
    let mut p = Params::DEFAULT;
    assert!(rc_channels_valid(&p));
    set_i32(&mut p, "RC_MODE_CH", 5);
    assert!(
        !rc_channels_valid(&p),
        "arm and mode switch share channel 5"
    );
    set_i32(&mut p, "RC_MODE_CH", 0);
    assert!(rc_channels_valid(&p), "an unused switch does not count");
    set_i32(&mut p, "RC_MAP_YAW", 3);
    assert!(!rc_channels_valid(&p), "yaw and throttle share channel 3");
}

#[test]
fn a_switch_band_that_can_never_be_on_is_not_valid() {
    let mut p = Params::DEFAULT;
    set_i32(&mut p, "RC_KILL_LO", 1700);
    set_i32(&mut p, "RC_KILL_HI", 1700);
    assert!(
        rc_channels_valid(&p),
        "an unused kill switch does not count"
    );
    set_i32(&mut p, "RC_KILL_CH", 8);
    assert!(!rc_channels_valid(&p), "kill band 1700..1700 is empty");
    set_i32(&mut p, "RC_KILL_HI", 2100);
    assert!(rc_channels_valid(&p));
    set_i32(&mut p, "RC_RTL_CH", 7);
    set_i32(&mut p, "RC_RTL_LO", 1500);
    set_i32(&mut p, "RC_RTL_HI", 1300);
    assert!(!rc_channels_valid(&p), "return band LO above HI");
    set_i32(&mut p, "RC_RTL_HI", 2100);
    assert!(rc_channels_valid(&p));
    // The arm switch is on channel 5 by default, so its band counts.
    set_i32(&mut p, "RC_ARM_LO", 1800);
    set_i32(&mut p, "RC_ARM_HI", 1800);
    assert!(!rc_channels_valid(&p), "arm band 1800..1800 is empty");
    set_i32(&mut p, "RC_ARM_CH", 0);
    assert!(rc_channels_valid(&p), "an unused arm switch does not count");
}
