// SPDX-License-Identifier: BSD-3-Clause
//! The transmitter at the `step()` contract: the arm switch and its band,
//! the mode, return and kill switches and their bands, the channel map.

extern crate std;

use super::tests::{cmd, events, gcs_arm, imu, rc_gnss_step, rc_step, rc8, refused, run_still, t};
use super::*;
use core_types::{ParamId, ParamValue, RcInput, Vec3};

#[test]
fn the_arm_switch_arms_on_a_rising_edge_and_must_be_cycled_when_high_at_start() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Switch already high at the first frame: no arming, and it says why
    // (once).
    let o = rc_step(&mut a, 500, rc8(1000, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ArmSwitchHigh
        }));
    let o = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert!(events(&o).next().is_none());
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Cycled: low, then high arms.
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Low again on the ground disarms.
    let _ = rc_step(&mut a, 504, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Out of the band (1500 is low) while disarmed: nothing changes.
    let _ = rc_step(&mut a, 505, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_arm_switch_refuses_with_throttle_up_and_does_not_retry_until_cycled() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1600, 1000, 1000));
    let o = rc_step(&mut a, 501, rc8(1600, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ThrottleNotLow
        }));
    // Throttle down with the switch still high: still disarmed.
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_bumped_arm_switch_does_not_cut_the_motors_in_flight() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    // Switch low with the throttle up in the air: keeps flying.
    let _ = rc_step(&mut a, 502, rc8(1600, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Throttle to the bottom: now it disarms.
    let _ = rc_step(&mut a, 503, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

/// A still SITL autopilot with the arm switch's band set and the switch
/// read low once (at 1000 us, or at `low_us`), so the next frame in the
/// band is a rising edge.
fn arm_banded(lo: i32, hi: i32, low_us: u16) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    for (name, v) in [("RC_ARM_LO", lo), ("RC_ARM_HI", hi)] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    let _ = rc_step(&mut a, 500, rc8(1000, low_us, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    a
}

/// The arm switch's reading with channel 5 at `us` and a fresh frame.
fn arm_band_at(a: &mut Autopilot, us: u16) -> Option<bool> {
    a.rc = Some(rc8(1000, us, 1000));
    a.rc_fresh = true;
    let rc = a.params.rc;
    a.band_switch(rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us)
}

#[test]
fn the_default_arm_band_starts_at_1700_us_without_hysteresis() {
    assert_eq!(Params::DEFAULT.rc.arm_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.arm_hi_us, 2100);
    let mut a = arm_banded(1700, 2100, 1000);
    for (us, on) in [(1000, false), (1500, false), (1699, false), (1700, true)] {
        assert_eq!(arm_band_at(&mut a, us), Some(on), "{us} us");
    }
    // 1699 is low: no arming; 1700 is the band's first pulse: arms.
    let mut a = arm_banded(1700, 2100, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1699, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let _ = rc_step(&mut a, 502, rc8(1000, 1700, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // The old 1300..1700 dead zone is gone: 1500 on the ground disarms.
    let _ = rc_step(&mut a, 503, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_middle_arm_band_arms_in_the_centre_and_disarms_above_it() {
    let mut a = arm_banded(1300, 1700, 1000);
    for (us, on) in [
        (1299, false),
        (1300, true),
        (1699, true),
        (1700, false),
        (2000, false),
    ] {
        assert_eq!(arm_band_at(&mut a, us), Some(on), "{us} us");
    }
    let mut a = arm_banded(1300, 1700, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Past the band (HI is exclusive) is out of it: disarms on the ground.
    let _ = rc_step(&mut a, 502, rc8(1000, 1700, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_top_arm_band_takes_every_pulse_at_and_above_2100_us() {
    let mut a = arm_banded(1700, 2100, 1000);
    for us in [2099, 2100, 2150, 2500] {
        assert_eq!(arm_band_at(&mut a, us), Some(true), "{us} us");
    }
    let mut a = arm_banded(1700, 2100, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 2150, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A band ending below the top is exclusive there.
    let mut a = arm_banded(1700, 2075, 1000);
    assert_eq!(arm_band_at(&mut a, 2074), Some(true));
    assert_eq!(arm_band_at(&mut a, 2075), Some(false));
    assert_eq!(arm_band_at(&mut a, 2200), Some(false));
}

#[test]
fn an_inverted_arm_band_arms_with_the_switch_low() {
    // Band 900..1300: the switch's low end is "armed"; 2000 reads low.
    let mut a = arm_banded(900, 1300, 2000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn an_empty_arm_band_refuses_arming_from_the_switch_and_the_ground_station() {
    let (a, o) = gcs_arm(Config::sitl(), |a| {
        for (name, v) in [("RC_ARM_LO", 2000), ("RC_ARM_HI", 1500)] {
            a.params
                .set(&ParamId::from_name(name), ParamValue::I32(v), false)
                .unwrap();
        }
    });
    assert!(refused(&o, RejectReason::RcChannels), "{:?}", o.events);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // The switch itself is never on: no pulse arms.
    let mut a = arm_banded(1800, 1800, 1000);
    for (k, us) in [(501, 1800), (502, 1000), (503, 2100)] {
        assert_eq!(arm_band_at(&mut a, us), Some(false), "{us} us");
        let _ = rc_step(&mut a, k, rc8(1000, us, 1000));
        assert_eq!(a.mode(), FlightMode::Disarmed, "{us} us");
    }
}

#[test]
fn without_fresh_rc_the_arm_switch_neither_arms_nor_reads() {
    let mut a = arm_banded(1700, 2100, 1000);
    assert_eq!(arm_band_at(&mut a, 2000), Some(true));
    // A stale frame (older than RC_TIMEOUT_T) is no switch position.
    a.rc_fresh = false;
    let rc = a.params.rc;
    assert_eq!(a.band_switch(rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us), None);
    // The receiver's failsafe flag with the switch in the band: no arming.
    let mut a = arm_banded(1700, 2100, 1000);
    let mut r = rc8(1000, 2000, 1000);
    r.link.failsafe = true;
    let o = rc_step(&mut a, 501, r);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(!events(&o).any(|e| matches!(e, Event::ArmRejected { .. })));
}

#[test]
fn an_arm_switch_raised_during_an_rc_loss_does_not_arm_when_the_link_is_back() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    // No frame for 0.6 s: the link is lost (RC_TIMEOUT_T 0.5 s).
    let _ = run_still(&mut a, 501, 600, 0.0);
    // Back with the switch high: no arming, and it says why.
    let o = rc_step(&mut a, 1101, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ArmSwitchHigh
        }));
    // Cycled, it arms.
    let _ = rc_step(&mut a, 1102, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 1103, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_mode_switch_selects_the_mode_of_its_position_after_arming() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Middle position (AltHold by default) while disarmed: nothing yet.
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1500));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Arming applies the switch position.
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1500));
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1500));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Low position: Stabilize.
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A ground station mode stays until the switch moves.
    a.mode = FlightMode::AltHold;
    let _ = rc_step(&mut a, 504, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // A mode that cannot start (Mission without a mission) is refused
    // and the old mode stays.
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(5),
            false,
        )
        .unwrap();
    let o = rc_step(&mut a, 505, rc8(1000, 2000, 2000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(events(&o).any(|e| matches!(e, Event::CommandRejected { .. })));
}

#[test]
fn the_sticks_follow_the_channel_map() {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_MAP_THR", 1), ("RC_MAP_ROLL", 3)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    a.rc = Some(rc8(1000, 1000, 1000));
    a.rc_fresh = true;
    // TAER-like: throttle on channel 1 (1500), roll on channel 3 (1000).
    assert_eq!(a.stick(RC_THROTTLE), Some(0.0));
    assert_eq!(a.stick(RC_ROLL), Some(-1.0));
    // A frame that is not fresh (older than RC_TIMEOUT_T at the step) is
    // no stick at all.
    a.rc_fresh = false;
    assert_eq!(a.stick(RC_ROLL), None);
}

#[test]
fn in_a_height_mode_the_arm_switch_disarms_only_on_the_ground() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // In the air in AltHold, throttle stick at the bottom (a descent),
    // and the arm switch is bumped: the motors must keep running.
    a.mode = FlightMode::AltHold;
    a.landed = false;
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // On the ground the same switch disarms.
    a.landed = true;
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    let _ = rc_step(&mut a, 504, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

/// `rc8` with a Return switch on channel 7 and a kill switch on channel 8.
fn rc_sw(throttle: u16, arm: u16, mode: u16, rtl: u16, kill: u16) -> RcInput {
    let mut r = rc8(throttle, arm, mode);
    r.channels[6] = rtl;
    r.channels[7] = kill;
    r
}

fn with_switches() -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    let _ = run_still(&mut a, 0, 500, 0.0);
    a
}

#[test]
fn the_kill_switch_stops_the_motors_in_the_air_and_blocks_arming() {
    let mut a = with_switches();
    let _ = rc_step(&mut a, 500, rc_sw(1000, 1000, 1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc_sw(1000, 2000, 1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let o = rc_step(&mut a, 502, rc_sw(1600, 2000, 1000, 1000, 2000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.active_motors().iter().all(|m| *m == 0.0));
    // Arm switch cycled with the kill switch still on: refused, with the
    // reason.
    let _ = rc_step(&mut a, 503, rc_sw(1000, 1000, 1000, 1000, 2000));
    let o = rc_step(&mut a, 504, rc_sw(1000, 2000, 1000, 1000, 2000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::KillSwitch
        }));
}

/// `with_switches` with a converged position estimate (3 s), so Return
/// can start; continue from step 3000.
fn with_switches_and_position() -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    let (_, o) = run_still(&mut a, 0, 3000, 0.0);
    assert!(o.state.flags.supports_position_control());
    a
}

#[test]
fn the_return_switch_asks_for_return_and_gives_the_mode_switch_back() {
    let mut a = with_switches_and_position();
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3002, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // High: Return starts (home was recorded at arming).
    let o = rc_gnss_step(&mut a, 3003, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::AltHold,
            to: FlightMode::ReturnToLaunch
        }));
    // While Return flies the mode switch waits; back to low it applies.
    let _ = rc_gnss_step(&mut a, 3004, rc_sw(1000, 2000, 1000, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
    let _ = rc_gnss_step(&mut a, 3005, rc_sw(1000, 2000, 1000, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3006, rc_sw(1000, 2000, 1000, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn arming_with_the_return_switch_high_does_not_start_return() {
    let mut a = with_switches_and_position();
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 2000, 1000), &[]);
    let mut started = false;
    for k in 3001..3010 {
        let o = rc_gnss_step(&mut a, k, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
        started |= events(&o).any(|e| {
            matches!(
                e,
                Event::ModeChanged {
                    to: FlightMode::ReturnToLaunch,
                    ..
                }
            )
        });
    }
    assert!(!started, "Return fired on arming");
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Cycled: now it is an edge.
    let _ = rc_gnss_step(&mut a, 3010, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3011, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
}

#[test]
fn a_refused_return_does_not_take_the_mode_switch_away() {
    let mut a = with_switches();
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    // The last GNSS fix ages out: no position, so Return is refused.
    for k in 500..1600 {
        let _ = rc_step(&mut a, k, rc_sw(1000, 1000, 1000, 1000, 1000));
    }
    let _ = rc_step(&mut a, 1600, rc_sw(1000, 2000, 1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let o = rc_step(&mut a, 1601, rc_sw(1000, 2000, 1000, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::MissingSensorForMode
        }));
    // The switch stays high; the mode switch still works.
    let _ = rc_step(&mut a, 1602, rc_sw(1000, 2000, 2000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Manual);
}

#[test]
fn the_kill_switch_refuses_a_ground_station_arm_too() {
    let mut a = with_switches();
    let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
    let ts = t(500_000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            // Arm switch already high at the first frame: no edge, and no
            // disarm from it either; only the ground station asks.
            rc: Some(rc_sw(1000, 2000, 1000, 1000, 2000)),
            commands: &arm,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::KillSwitch
        }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Kill switch off: the same command arms.
    s.t = t(501_000);
    let o = a.step(
        t(501_000),
        &Inputs {
            imu: &[s],
            rc: Some(rc_sw(1000, 2000, 1000, 1000, 1000)),
            commands: &arm,
            ..Inputs::empty()
        },
    );
    assert!(!events(&o).any(|e| matches!(e, Event::ArmRejected { .. })));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// An autopilot with the return switch on channel 7 and the kill switch
/// on channel 8, their bands set, and no step run.
fn banded(kill: (i32, i32), rtl: (i32, i32)) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, v) in [
        ("RC_RTL_CH", 7),
        ("RC_KILL_CH", 8),
        ("RC_KILL_LO", kill.0),
        ("RC_KILL_HI", kill.1),
        ("RC_RTL_LO", rtl.0),
        ("RC_RTL_HI", rtl.1),
    ] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    a
}

/// The kill and return switches' readings with both channels at `us`.
fn bands_at(a: &mut Autopilot, us: u16) -> (bool, Option<bool>) {
    a.rc = Some(rc_sw(1000, 1000, 1000, us, us));
    a.rc_fresh = true;
    let rc = a.params.rc;
    (
        a.kill_switch_on(),
        a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us),
    )
}

#[test]
fn the_default_switch_bands_keep_the_old_1700_us_threshold() {
    let mut a = banded((1700, 2100), (1700, 2100));
    assert_eq!(Params::DEFAULT.rc.kill_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.kill_hi_us, 2100);
    assert_eq!(Params::DEFAULT.rc.rtl_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.rtl_hi_us, 2100);
    for (us, on) in [
        (1000, false),
        (1500, false),
        (1699, false),
        (1700, true),
        (2000, true),
    ] {
        assert_eq!(bands_at(&mut a, us), (on, Some(on)), "{us} us");
    }
}

#[test]
fn a_middle_band_reads_the_centre_of_a_three_position_switch() {
    let mut a = banded((1300, 1700), (1300, 1700));
    for (us, on) in [
        (1000, false),
        (1299, false),
        (1300, true),
        (1500, true),
        (1699, true),
    ] {
        assert_eq!(bands_at(&mut a, us), (on, Some(on)), "{us} us");
    }
    assert_eq!(
        bands_at(&mut a, 1700),
        (false, Some(false)),
        "HI is exclusive"
    );
    assert_eq!(bands_at(&mut a, 2000), (false, Some(false)));
}

#[test]
fn the_top_band_takes_every_pulse_at_and_above_2100_us() {
    let mut a = banded((1700, 2100), (1700, 2100));
    for us in [2099, 2100, 2150, 2500] {
        assert_eq!(bands_at(&mut a, us), (true, Some(true)), "{us} us");
    }
    // A band ending below the top is exclusive there.
    let mut a = banded((1700, 2075), (1700, 2075));
    assert_eq!(bands_at(&mut a, 2074), (true, Some(true)));
    assert_eq!(bands_at(&mut a, 2075), (false, Some(false)));
    assert_eq!(bands_at(&mut a, 2200), (false, Some(false)));
}

#[test]
fn an_inverted_return_band_starts_return_with_the_switch_low() {
    let mut a = with_switches_and_position();
    for (name, v) in [("RC_RTL_LO", 900), ("RC_RTL_HI", 1300)] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    // Return switch high (2000) is off with this band; arm in AltHold.
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3002, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Switch low: in the band, Return starts.
    let _ = rc_gnss_step(&mut a, 3003, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
    // Back high: the mode switch has the vehicle again.
    let _ = rc_gnss_step(&mut a, 3004, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3005, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
}

#[test]
fn an_empty_switch_band_refuses_arming() {
    for (lo, hi) in [("RC_KILL_LO", "RC_KILL_HI"), ("RC_RTL_LO", "RC_RTL_HI")] {
        let (a, o) = gcs_arm(Config::sitl(), |a| {
            for (name, v) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8), (lo, 2000), (hi, 1500)] {
                a.params
                    .set(&ParamId::from_name(name), ParamValue::I32(v), false)
                    .unwrap();
            }
        });
        assert!(
            refused(&o, RejectReason::RcChannels),
            "{lo}: {:?}",
            o.events
        );
        assert_eq!(a.mode(), FlightMode::Disarmed);
    }
}

#[test]
fn without_fresh_rc_neither_band_switch_is_on() {
    let mut a = banded((1700, 2100), (1700, 2100));
    assert_eq!(bands_at(&mut a, 2000), (true, Some(true)));
    // A stale frame (older than RC_TIMEOUT_T) is no switch position.
    a.rc_fresh = false;
    assert!(!a.kill_switch_on());
    let rc = a.params.rc;
    assert_eq!(a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us), None);
    // The receiver's own failsafe flag likewise.
    let mut r = rc_sw(1000, 1000, 1000, 2000, 2000);
    r.link.failsafe = true;
    a.rc = Some(r);
    a.rc_fresh = true;
    assert!(!a.kill_switch_on());
    assert_eq!(a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us), None);
}
