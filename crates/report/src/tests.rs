// SPDX-License-Identifier: GPL-3.0-or-later
//! Report tests: the bits a pre-flight card reads, the texts it parses.

use super::*;
use core_types::{StateFlags, Vec3};

fn text(st: &StatusText) -> &str {
    st.text.as_str().unwrap_or("")
}

#[test]
fn a_vehicle_without_sensors_still_reports_the_estimate_and_the_arm_check() {
    let s = sys_status(&Health::default());
    let always = SysStatus::SENSOR_AHRS | SysStatus::SENSOR_PREARM_CHECK;
    assert_eq!(s.onboard_control_sensors_present, always);
    assert_eq!(s.onboard_control_sensors_enabled, always);
    // Neither is healthy: no attitude, and an arm would be refused.
    assert_eq!(s.onboard_control_sensors_health, 0);
    assert_eq!(s.voltage_battery, u16::MAX);
    assert_eq!(s.load, 0);
}

#[test]
fn each_sensor_bit_is_present_only_when_the_vehicle_has_it() {
    let h = Health {
        imu: Some(true),
        baro: Some(false),
        rc: Some(true),
        battery_v: Some(3.9),
        battery_low: true,
        ahrs: true,
        prearm: true,
        load_percent: Some(42),
        ..Health::default()
    };
    let s = sys_status(&h);
    let present = SysStatus::SENSOR_GYRO
        | SysStatus::SENSOR_ACCEL
        | SysStatus::SENSOR_BARO
        | SysStatus::SENSOR_RC_RECEIVER
        | SysStatus::SENSOR_BATTERY
        | SysStatus::SENSOR_AHRS
        | SysStatus::SENSOR_PREARM_CHECK;
    assert_eq!(s.onboard_control_sensors_present, present);
    // The baro is not running and the battery is under its warning level.
    assert_eq!(
        s.onboard_control_sensors_health,
        present & !SysStatus::SENSOR_BARO & !SysStatus::SENSOR_BATTERY
    );
    assert_eq!(s.voltage_battery, 3900);
    assert_eq!(s.load, 420);
}

#[test]
fn every_reason_has_words_and_an_unknown_code_reads_as_a_question_mark() {
    for r in REASONS {
        let t = reason_text(r as u32, PlatformContext::PLAIN);
        assert_ne!(t, "?", "{r:?}");
        // "arm refused: " leaves 37 characters.
        assert!(t.len() <= 37, "{r:?}: {t}");
    }
    assert_eq!(reason_text(255, PlatformContext::PLAIN), "?");
}

#[test]
fn the_platform_says_which_fault_and_why_the_outputs_are_held() {
    let ctx = PlatformContext {
        fault: "firmware CRC mismatch: reflash",
        power_hold: true,
    };
    assert_eq!(
        reason_text(RejectReason::PlatformFault as u32, ctx),
        "firmware CRC mismatch: reflash"
    );
    assert_eq!(
        reason_text(RejectReason::OutputsHeld as u32, ctx),
        "charging or on USB power: unplug"
    );
    assert_eq!(
        reason_text(RejectReason::OutputsHeld as u32, PlatformContext::PLAIN),
        "ESC link in use, wait 5 s"
    );
}

#[test]
fn the_prearm_line_is_a_notice_in_the_refusal_words() {
    let st = prearm_text(reason_text(
        RejectReason::RcMissing as u32,
        PlatformContext::PLAIN,
    ));
    assert_eq!(text(&st), "prearm: no RC");
    assert_eq!(st.severity, severity::NOTICE);
}

#[test]
fn every_boot_line_carries_the_reset_cause() {
    let ok = boot_text(None, ResetCause::PowerOn, severity::WARNING);
    assert_eq!(text(&ok), "Oxipilot ready, reset: power-on");
    assert_eq!(ok.severity, severity::INFO);
    let wd = boot_text(None, ResetCause::Watchdog, severity::WARNING);
    assert_eq!(text(&wd), "Oxipilot ready, reset: WATCHDOG");
    assert_eq!(wd.severity, severity::CRITICAL);
    let p = boot_text(
        Some("board image has no crystal"),
        ResetCause::Pin,
        severity::WARNING,
    );
    assert_eq!(text(&p), "board image has no crystal; reset: pin");
    assert_eq!(p.severity, severity::WARNING);
}

#[test]
fn the_longest_problem_with_the_longest_cause_still_fits() {
    let problem = "x".repeat(MAX_PROBLEM_LEN);
    let st = boot_text(Some(&problem), ResetCause::Brownout, severity::WARNING);
    assert!(text(&st).ends_with("; reset: BROWNOUT"));
    assert_eq!(st.severity, severity::CRITICAL);
}

#[test]
fn reset_codes_map_back_and_an_unknown_one_is_unknown() {
    for c in [
        ResetCause::PowerOn,
        ResetCause::Pin,
        ResetCause::Software,
        ResetCause::Watchdog,
        ResetCause::Brownout,
        ResetCause::Unknown,
    ] {
        assert_eq!(reset_cause(c as u8), c);
    }
    assert_eq!(reset_cause(200), ResetCause::Unknown);
}

fn state(flags: StateFlags) -> State {
    State {
        pos_ned_m: Vec3::new(1.0, 2.0, -0.3),
        vel_ned_mps: Vec3::new(0.1, 0.2, -0.5),
        flags,
        ..State::default()
    }
}

#[test]
fn no_height_is_sent_while_the_height_estimate_is_not_valid() {
    let flags = StateFlags {
        initialized: true,
        attitude_valid: true,
        ..StateFlags::default()
    };
    assert!(local_position(&state(flags), 0.3, 10).is_none());
    let not_started = StateFlags {
        vertical_valid: true,
        ..StateFlags::default()
    };
    assert!(local_position(&state(not_started), 0.3, 10).is_none());
    let bad = state(StateFlags {
        initialized: true,
        vertical_valid: true,
        ..StateFlags::default()
    });
    assert!(local_position(&bad, f32::NAN, 10).is_none());
}

#[test]
fn a_height_without_a_horizontal_position_sends_nan_for_north_and_east() {
    let flags = StateFlags {
        initialized: true,
        vertical_valid: true,
        ..StateFlags::default()
    };
    let m = local_position(&state(flags), 0.3, 1234).expect("height is valid");
    assert_eq!(m.time_boot_ms, 1234);
    assert_eq!((m.z, m.vz), (-0.3, -0.5));
    assert!(m.x.is_nan() && m.y.is_nan() && m.vx.is_nan() && m.vy.is_nan());
}

#[test]
fn a_full_estimate_sends_the_whole_local_position() {
    let flags = StateFlags {
        initialized: true,
        vertical_valid: true,
        horizontal_position_valid: true,
        horizontal_velocity_valid: true,
        ..StateFlags::default()
    };
    let m = local_position(&state(flags), 0.3, 0).expect("valid");
    assert_eq!((m.x, m.y, m.z), (1.0, 2.0, -0.3));
    assert_eq!((m.vx, m.vy, m.vz), (0.1, 0.2, -0.5));
}

#[test]
fn the_hop_and_tilt_lines_say_what_happened_in_the_words_a_ground_station_parses() {
    let st = event_text(&Event::ThrustHopStarted {
        ceiling: 0.45,
        ramp_s: 1.5,
        hold_s: 2.0,
    })
    .unwrap();
    assert_eq!(text(&st), "thrust hop: to 45%, ramp 1.5 s, hold 2.0 s");
    assert_eq!(st.severity, severity::INFO);
    for r in HopEnd::ALL {
        let st = event_text(&Event::ThrustHopEnded { reason: r }).unwrap();
        assert!(text(&st).starts_with("thrust hop"), "{r:?}");
        let calm = matches!(r, HopEnd::Completed | HopEnd::Land);
        assert_eq!(st.severity == severity::INFO, calm, "{r:?}");
    }
    assert_eq!(
        text(
            &event_text(&Event::ThrustHopEnded {
                reason: HopEnd::LinkLost
            })
            .unwrap()
        ),
        "thrust hop: link lost, ramping down"
    );
    let st = event_text(&Event::TiltCutoff { tilt_deg: 87 }).unwrap();
    assert_eq!(text(&st), "TILT CUT-OFF: 87 deg, motors stopped");
    assert_eq!(st.severity, severity::CRITICAL);
    assert!(event_text(&Event::RcLost).is_none());
    let st = event_text(&Event::ArmedWithoutPosition).unwrap();
    assert_eq!(text(&st), "no position: horizontal fence and Return off");
    assert_eq!(st.severity, severity::WARNING);
    let st = event_text(&Event::HomeSetInAir).unwrap();
    assert_eq!(text(&st), "home set in the air, not the take-off point");
    assert_eq!(st.severity, severity::WARNING);
    assert_eq!(
        reason_text(RejectReason::NoPosition as u32, PlatformContext::PLAIN),
        "no position (ARM_POS_REQ 1)"
    );
    assert_eq!(whole(f32::NAN), 0);
    assert_eq!(whole(-3.0), 0);
}
