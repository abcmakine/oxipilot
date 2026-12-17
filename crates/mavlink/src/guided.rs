// SPDX-License-Identifier: BSD-3-Clause
//! The guided commands of ADR-0057 NP4, decoded once for the firmware and
//! the SITL: `DO_REPOSITION` ("go here" from the map, best as
//! `COMMAND_INT`), `DO_CHANGE_ALTITUDE` and `DO_CHANGE_SPEED` (also a
//! mission item: [`change_speed_value`]). The values are checked here;
//! whether the vehicle can take them now is the core's.

use crate::{CommandInt, CommandLong, cmd, frame, result};

/// `MAV_DO_REPOSITION_FLAGS_CHANGE_MODE`: enter the guided mode (Hold).
/// The vehicle enters Hold either way, as the ground stations set it.
pub const REPOSITION_FLAG_CHANGE_MODE: u32 = 1;

/// A decoded `DO_REPOSITION`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Reposition {
    /// Latitude, 1e-7 degree; 0 with `lon_1e7` 0: keep the horizontal
    /// point.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height, m; NaN: keep the height.
    pub alt_m: f32,
    /// `alt_m` is above mean sea level (else above home).
    pub amsl: bool,
    /// Ground speed, m/s; NaN: the vehicle's default.
    pub speed_mps: f32,
    /// Heading, rad; NaN: keep the heading.
    pub yaw_rad: f32,
}

/// A decoded `DO_CHANGE_ALTITUDE`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ChangeAltitude {
    /// Height, m.
    pub alt_m: f32,
    /// `alt_m` is above mean sea level (else above home).
    pub amsl: bool,
}

/// Whether a `MAV_FRAME` gives its height above mean sea level
/// (`Some(true)`), above home (`Some(false)`), or is not taken (`None`).
const fn amsl_frame(f: u8) -> Option<bool> {
    match f {
        frame::GLOBAL | frame::GLOBAL_INT => Some(true),
        frame::GLOBAL_RELATIVE_ALT | frame::GLOBAL_RELATIVE_ALT_INT => Some(false),
        _ => None,
    }
}

/// The common parameters: speed (param1, not positive: default), yaw
/// (param4, degrees, NaN: keep), height (`z`, NaN: keep).
fn reposition_from(
    p1: f32,
    p4: f32,
    lat_1e7: i32,
    lon_1e7: i32,
    alt_m: f32,
    amsl: bool,
) -> Result<Reposition, u8> {
    let lat_ok = (-900_000_000..=900_000_000).contains(&lat_1e7);
    let lon_ok = (-1_800_000_000..=1_800_000_000).contains(&lon_1e7);
    if !(lat_ok && lon_ok) || alt_m.is_infinite() || p4.is_infinite() || p1.is_infinite() {
        return Err(result::DENIED);
    }
    let speed_mps = if p1 > 0.0 { p1 } else { f32::NAN };
    Ok(Reposition {
        lat_1e7,
        lon_1e7,
        alt_m,
        amsl,
        speed_mps,
        yaw_rad: p4.to_radians(),
    })
}

/// `DO_REPOSITION` as `COMMAND_INT`: `x`/`y` the point (`INT32_MAX`:
/// keep the horizontal point), `z` the height in `frame` (global, or
/// relative to home). `None`: another command; `Err`: the `MAV_RESULT`.
#[must_use]
pub fn reposition_int(c: &CommandInt) -> Option<Result<Reposition, u8>> {
    if c.command != cmd::DO_REPOSITION {
        return None;
    }
    let Some(amsl) = amsl_frame(c.frame) else {
        return Some(Err(result::UNSUPPORTED));
    };
    let (lat, lon) = if c.x == i32::MAX || c.y == i32::MAX {
        (0, 0)
    } else {
        (c.x, c.y)
    };
    Some(reposition_from(c.param1, c.param4, lat, lon, c.z, amsl))
}

/// `DO_REPOSITION` as `COMMAND_LONG`: param5/6 the point in degrees (NaN:
/// keep it; an `f32` degree carries about 0.5 m), param7 the height above
/// mean sea level (PX4's reading of the long form).
#[must_use]
pub fn reposition_long(c: &CommandLong) -> Option<Result<Reposition, u8>> {
    if c.command != cmd::DO_REPOSITION {
        return None;
    }
    let (lat, lon) = if c.param5.is_nan() || c.param6.is_nan() {
        (0, 0)
    } else if c.param5.abs() <= 90.0 && c.param6.abs() <= 180.0 {
        #[allow(
            clippy::cast_possible_truncation,
            reason = "within +-1.8e9, checked above"
        )]
        let to = |d: f32| libm_round(d * 1e7) as i32;
        (to(c.param5), to(c.param6))
    } else {
        return Some(Err(result::DENIED));
    };
    Some(reposition_from(
        c.param1, c.param4, lat, lon, c.param7, true,
    ))
}

/// `DO_CHANGE_ALTITUDE` (`COMMAND_LONG`, or `COMMAND_INT` through
/// [`CommandInt::to_long`]): param1 the height, param2 its `MAV_FRAME`
/// (0 global, 3 relative to home). A height that is not a number, or
/// another frame, is refused.
#[must_use]
pub fn change_altitude(c: &CommandLong) -> Option<Result<ChangeAltitude, u8>> {
    if c.command != cmd::DO_CHANGE_ALTITUDE {
        return None;
    }
    if !c.param1.is_finite() {
        return Some(Err(result::DENIED));
    }
    // param2 is a frame number sent in a float: an exact small integer.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "checked to be an exact integer in 0..=255"
    )]
    let f = if (0.0..=255.0).contains(&c.param2) && libm_round(c.param2) == c.param2 {
        amsl_frame(c.param2 as u8)
    } else {
        None
    };
    Some(match f {
        Some(amsl) => Ok(ChangeAltitude {
            alt_m: c.param1,
            amsl,
        }),
        None => Err(result::UNSUPPORTED),
    })
}

/// `DO_CHANGE_SPEED`'s value from its `SPEED_TYPE` (param1) and speed
/// (param2): a ground speed, m/s, not positive for "no change" (-1, also
/// a speed that is not a number). The multirotor flies a ground speed: an
/// airspeed (type 0) is taken as one, as PX4's multirotor does; a climb
/// or descent speed (2, 3) or another type is `Err(UNSUPPORTED)`. The
/// throttle (param3) is not used.
///
/// # Errors
/// `UNSUPPORTED` for a speed type other than air or ground speed.
pub fn change_speed_value(speed_type: f32, speed: f32) -> Result<f32, u8> {
    // A type sent as a float: 0 airspeed, 1 ground speed.
    if speed_type == 0.0 || speed_type == 1.0 {
        Ok(if speed.is_finite() && speed > 0.0 {
            speed
        } else {
            -1.0
        })
    } else {
        Err(result::UNSUPPORTED)
    }
}

/// `DO_CHANGE_SPEED` (`COMMAND_LONG`, or `COMMAND_INT` through
/// [`CommandInt::to_long`]): [`change_speed_value`] of param1 and param2.
#[must_use]
pub fn change_speed(c: &CommandLong) -> Option<Result<f32, u8>> {
    (c.command == cmd::DO_CHANGE_SPEED).then(|| change_speed_value(c.param1, c.param2))
}

/// Rounds half away from zero without `std` (no `libm` dependency here).
fn libm_round(v: f32) -> f32 {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "callers keep |v| under 2^31"
    )]
    let r = if v >= 0.0 {
        (v + 0.5) as i64 as f32
    } else {
        (v - 0.5) as i64 as f32
    };
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    fn int(frame: u8, x: i32, y: i32, z: f32) -> CommandInt {
        CommandInt {
            param1: -1.0,
            param2: 1.0,
            param4: f32::NAN,
            x,
            y,
            z,
            command: cmd::DO_REPOSITION,
            frame,
            ..CommandInt::default()
        }
    }

    #[test]
    fn a_map_click_keeps_its_integer_point_and_frame() {
        let r = reposition_int(&int(
            frame::GLOBAL_RELATIVE_ALT_INT,
            411_234_567,
            290_123_456,
            15.0,
        ))
        .unwrap()
        .unwrap();
        assert_eq!((r.lat_1e7, r.lon_1e7), (411_234_567, 290_123_456));
        assert!(!r.amsl && r.alt_m == 15.0);
        assert!(r.speed_mps.is_nan() && r.yaw_rad.is_nan());
        let r = reposition_int(&int(frame::GLOBAL_INT, 1, 2, 120.0))
            .unwrap()
            .unwrap();
        assert!(r.amsl);
    }

    #[test]
    fn an_unused_point_keeps_the_horizontal_point() {
        let r = reposition_int(&int(frame::GLOBAL_INT, i32::MAX, i32::MAX, 30.0))
            .unwrap()
            .unwrap();
        assert_eq!((r.lat_1e7, r.lon_1e7), (0, 0));
    }

    #[test]
    fn a_point_off_the_globe_or_a_local_frame_is_refused() {
        assert_eq!(
            reposition_int(&int(frame::GLOBAL_INT, 950_000_000, 0, 10.0)),
            Some(Err(result::DENIED))
        );
        assert_eq!(
            reposition_int(&int(1, 10, 10, 10.0)),
            Some(Err(result::UNSUPPORTED))
        );
    }

    #[test]
    fn speed_and_yaw_are_taken_in_their_units() {
        let mut c = int(frame::GLOBAL_INT, 10, 10, 10.0);
        c.param1 = 4.0;
        c.param4 = 90.0;
        let r = reposition_int(&c).unwrap().unwrap();
        assert_eq!(r.speed_mps, 4.0);
        assert!((r.yaw_rad - core::f32::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn the_long_form_rounds_degrees_to_the_integer_point() {
        let c = CommandLong {
            command: cmd::DO_REPOSITION,
            param5: 41.0,
            param6: -29.5,
            param7: 150.0,
            param4: f32::NAN,
            ..CommandLong::default()
        };
        let r = reposition_long(&c).unwrap().unwrap();
        assert_eq!((r.lat_1e7, r.lon_1e7), (410_000_000, -295_000_000));
        assert!(r.amsl);
    }

    #[test]
    fn change_altitude_takes_global_and_relative_frames_only() {
        let mut c = CommandLong {
            command: cmd::DO_CHANGE_ALTITUDE,
            param1: 25.0,
            param2: 3.0,
            ..CommandLong::default()
        };
        assert_eq!(
            change_altitude(&c),
            Some(Ok(ChangeAltitude {
                alt_m: 25.0,
                amsl: false
            }))
        );
        c.param2 = 0.0;
        assert!(change_altitude(&c).unwrap().unwrap().amsl);
        c.param2 = 1.0;
        assert_eq!(change_altitude(&c), Some(Err(result::UNSUPPORTED)));
        c.param2 = 3.0;
        c.param1 = f32::NAN;
        assert_eq!(change_altitude(&c), Some(Err(result::DENIED)));
    }

    #[test]
    fn other_commands_are_not_decoded_here() {
        let c = CommandLong {
            command: cmd::NAV_LAND,
            ..CommandLong::default()
        };
        assert_eq!(change_altitude(&c), None);
        assert_eq!(reposition_long(&c), None);
    }

    #[test]
    fn a_change_of_speed_takes_a_ground_or_air_speed_and_minus_one_as_no_change() {
        let c = |t: f32, v: f32| CommandLong {
            command: cmd::DO_CHANGE_SPEED,
            param1: t,
            param2: v,
            param3: 40.0,
            ..CommandLong::default()
        };
        assert_eq!(change_speed(&c(1.0, 8.0)), Some(Ok(8.0)));
        assert_eq!(change_speed(&c(0.0, 6.5)), Some(Ok(6.5)));
        assert_eq!(change_speed(&c(1.0, -1.0)), Some(Ok(-1.0)));
        assert_eq!(change_speed(&c(1.0, f32::NAN)), Some(Ok(-1.0)));
        // A climb speed is not the multirotor's horizontal speed.
        assert_eq!(change_speed(&c(2.0, 3.0)), Some(Err(result::UNSUPPORTED)));
        let other = CommandLong {
            command: cmd::DO_CHANGE_ALTITUDE,
            ..c(1.0, 8.0)
        };
        assert_eq!(change_speed(&other), None);
    }
}
