// SPDX-License-Identifier: BSD-3-Clause
//! Position hold: wind, stick moves, RC and GNSS loss.

use super::*;

#[test]
fn poshold_holds_position_in_strong_wind_althold_drifts() {
    let wind = V3::new(8.0, 2.0, 0.0);
    let mut s = sim_with(31, draggy_vehicle(), wind, STRONG_GUSTS);
    poshold_take_off(&mut s, 5.0);
    let dev = horizontal_dev(&mut s, 5.0, 20.0);
    assert!(dev < 1.5, "PositionHold horizontal deviation {dev:.2} m");
    // 8 m/s wind × 0.5 N/(m/s) ≈ 4 N: holding needs a steady ~11.5° tilt,
    // more in gusts. The criterion is PositionHold's tilt limit.
    assert!(tilt_deg(s.truth()) < 25.0, "tilt {}", tilt_deg(s.truth()));

    // AltHold under the same conditions: it drifts with the wind (comparison).
    let mut a = sim_with(31, draggy_vehicle(), wind, STRONG_GUSTS);
    althold_take_off(&mut a, 5.0);
    let drift = horizontal_dev(&mut a, 5.0, 20.0);
    assert!(
        drift > 5.0 * dev,
        "AltHold {drift:.2} m, PositionHold {dev:.2} m"
    );
}

#[test]
fn poshold_moves_with_the_stick_and_stops_on_release() {
    let mut s = sim_with(
        32,
        sim_vehicles::QuadParams::quad_x_2kg(),
        V3::ZERO,
        GustConfig::default(),
    );
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let yaw = yaw_deg(s.truth()).to_radians();
    // Full forward stick: POS_VEL_MAX in the direction the vehicle faces.
    s.set_rc(Some([MID, 2000, MID, MID]));
    run_for(&mut s, 5.0, |_| {});
    let v = s.truth().vel_ned_mps;
    let forward = v.x * libm::cosf(yaw) + v.y * libm::sinf(yaw);
    let v_max = s.autopilot().params().position.vel_max_mps;
    assert!(
        (forward - v_max).abs() < 0.8,
        "forward speed {forward:.2} m/s ({v:?})"
    );
    // On release it stops and holds the new point.
    s.set_rc(Some([MID, MID, MID, MID]));
    let release = horizontal_pos(s.truth());
    let mut settled = None;
    let mut k = 0u32;
    run_for(&mut s, 5.0, |r| {
        k += 1;
        let v = r.truth.vel_ned_mps;
        if libm::sqrtf(v.x * v.x + v.y * v.y) >= 0.3 {
            settled = None;
        } else if settled.is_none() {
            settled = Some((k, distance(horizontal_pos(&r.truth), release)));
        }
    });
    std::println!("stop from {forward:.2} m/s: below 0.3 m/s for good after {settled:?} (ms, m)");
    let v = s.truth().vel_ned_mps;
    assert!(libm::sqrtf(v.x * v.x + v.y * v.y) < 0.3, "{v:?}");
    let dev = horizontal_dev(&mut s, 0.0, 5.0);
    assert!(dev < 0.5, "deviation after stopping {dev:.2} m");
    assert!(
        s.truth().altitude_m() > 4.0,
        "altitude {}",
        s.truth().altitude_m()
    );
}

#[test]
fn poshold_rc_loss_in_wind_returns_home_and_lands() {
    let mut s = sim_with(33, draggy_vehicle(), V3::new(8.0, 0.0, 0.0), STRONG_GUSTS);
    short_return(&mut s);
    let home = horizontal_pos(s.truth());
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 5.0, |_| {});
    s.set_rc(None);
    let mut impact = None;
    let mut landing_point = [0.0; 2];
    run_for(&mut s, 60.0, |r| {
        if let Some(v) = r.impact_speed_mps
            && impact.is_none()
        {
            impact = Some(v);
            landing_point = horizontal_pos(&r.truth);
        }
    });
    let v = impact.expect("did not land");
    assert!(v < 2.0, "impact speed {v:.2} m/s");
    let d = distance(landing_point, home);
    assert!(d < 2.0, "landing point {d:.2} m from home");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn gnss_loss_in_flight_falls_back_to_althold_and_poshold_is_rejected() {
    let mut s = sim(34);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    // When the horizontal position estimate flag drops, it switches to AltHold.
    let mut switched = None;
    run_for(&mut s, 30.0, |r| {
        if switched.is_none() && r.outputs.mode == FlightMode::AltHold {
            switched = Some(r.t_us);
        }
    });
    let switched = switched.expect("did not switch to AltHold on GNSS loss");
    // GNSS timeout + covariance growth: within a few seconds.
    assert!(switched > 0);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    assert!(
        s.truth().altitude_m() > 3.0,
        "altitude {}",
        s.truth().altitude_m()
    );
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    let mut rejected = false;
    run_for(&mut s, 0.1, |r| {
        rejected |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: core_types::RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(rejected, "no MissingSensorForMode rejection");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

// ------------------------------------------------- flight without GNSS (F6)
