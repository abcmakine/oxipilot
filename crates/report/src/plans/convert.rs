// SPDX-License-Identifier: BSD-3-Clause
//! A plan's items to and from `MISSION_ITEM_INT` (ADR-0057 NP1). An item
//! the vehicle cannot keep is refused with its `MAV_MISSION_RESULT`: a
//! command it does not support, a frame it does not take, a value out of
//! range.

use core_types::{FenceItem, FenceShape, MissionItem, PlanKind, RallyPoint};
use oxi_mavlink::{MissionItemInt, cmd, frame, mission_result};

/// Heights above home: the frames a mission or rally item may use.
const fn relative(f: u8) -> bool {
    matches!(
        f,
        frame::GLOBAL_RELATIVE_ALT | frame::GLOBAL_RELATIVE_ALT_INT
    )
}

/// A fence vertex or circle has no height: any global frame.
const fn global(f: u8) -> bool {
    relative(f) || matches!(f, frame::GLOBAL | frame::GLOBAL_INT)
}

/// MAVLink item -> mission item; `Err(MAV_MISSION_RESULT)` if refused.
///
/// # Errors
/// `UNSUPPORTED` for another command, `UNSUPPORTED_FRAME` for a height
/// that is not above home, `INVALID` for a value out of range.
pub fn mission_from_mav(m: &MissionItemInt) -> Result<MissionItem, u8> {
    let it = match m.command {
        cmd::NAV_WAYPOINT if relative(m.frame) => MissionItem::Waypoint {
            lat_1e7: m.x,
            lon_1e7: m.y,
            alt_m: m.z,
            hold_s: m.param1,
            accept_radius_m: m.param2,
        },
        cmd::NAV_TAKEOFF if relative(m.frame) => MissionItem::Takeoff { alt_m: m.z },
        cmd::NAV_WAYPOINT | cmd::NAV_TAKEOFF => return Err(mission_result::UNSUPPORTED_FRAME),
        cmd::NAV_LAND => MissionItem::Land,
        cmd::NAV_RETURN_TO_LAUNCH => MissionItem::ReturnToLaunch,
        // Any frame: the item is not a point.
        cmd::DO_CHANGE_SPEED => MissionItem::ChangeSpeed {
            speed_mps: oxi_mavlink::guided::change_speed_value(m.param1, m.param2)
                .map_err(|_| mission_result::UNSUPPORTED)?,
        },
        _ => return Err(mission_result::UNSUPPORTED),
    };
    if core_mission::item_valid(&it) {
        Ok(it)
    } else {
        Err(mission_result::INVALID)
    }
}

fn base(seq: u16, kind: PlanKind, command: u16, frame: u8) -> MissionItemInt {
    MissionItemInt {
        seq,
        command,
        frame,
        target_system: 255,
        autocontinue: 1,
        mission_type: kind.to_mav(),
        ..MissionItemInt::default()
    }
}

/// Mission item -> MAVLink item `seq` (download).
#[must_use]
pub fn mission_to_mav(seq: u16, item: MissionItem) -> MissionItemInt {
    let b = |c| base(seq, PlanKind::Mission, c, frame::GLOBAL_RELATIVE_ALT_INT);
    match item {
        MissionItem::Waypoint {
            lat_1e7,
            lon_1e7,
            alt_m,
            hold_s,
            accept_radius_m,
        } => MissionItemInt {
            x: lat_1e7,
            y: lon_1e7,
            z: alt_m,
            param1: hold_s,
            param2: accept_radius_m,
            ..b(cmd::NAV_WAYPOINT)
        },
        MissionItem::Takeoff { alt_m } => MissionItemInt {
            z: alt_m,
            ..b(cmd::NAV_TAKEOFF)
        },
        MissionItem::Land => b(cmd::NAV_LAND),
        MissionItem::ReturnToLaunch => b(cmd::NAV_RETURN_TO_LAUNCH),
        // A ground speed, throttle unchanged.
        MissionItem::ChangeSpeed { speed_mps } => MissionItemInt {
            param1: 1.0,
            param2: speed_mps,
            param3: -1.0,
            ..base(seq, PlanKind::Mission, cmd::DO_CHANGE_SPEED, frame::MISSION)
        },
    }
}

/// A polygon's vertex count from `param1` (a whole number up to 65535).
#[allow(clippy::cast_possible_truncation, reason = "range checked first")]
#[allow(clippy::cast_sign_loss, reason = "range checked first")]
fn vertices(p: f32) -> Option<u16> {
    let n = (p.is_finite() && (0.0..=65535.0).contains(&p)).then_some(p as u16)?;
    (f32::from(n) == p).then_some(n)
}

/// MAVLink item -> fence item; `Err(MAV_MISSION_RESULT)` if refused.
///
/// # Errors
/// As [`mission_from_mav`]; the return point takes a height above home,
/// the other items any global frame.
pub fn fence_from_mav(m: &MissionItemInt) -> Result<FenceItem, u8> {
    let shape = match m.command {
        cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION | cmd::NAV_FENCE_POLYGON_VERTEX_EXCLUSION => {
            let n = vertices(m.param1).ok_or(mission_result::INVALID)?;
            if m.command == cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION {
                FenceShape::PolygonInclusion { vertices: n }
            } else {
                FenceShape::PolygonExclusion { vertices: n }
            }
        }
        cmd::NAV_FENCE_CIRCLE_INCLUSION => FenceShape::CircleInclusion { radius_m: m.param1 },
        cmd::NAV_FENCE_CIRCLE_EXCLUSION => FenceShape::CircleExclusion { radius_m: m.param1 },
        cmd::NAV_FENCE_RETURN_POINT if relative(m.frame) => FenceShape::ReturnPoint { alt_m: m.z },
        cmd::NAV_FENCE_RETURN_POINT => return Err(mission_result::UNSUPPORTED_FRAME),
        _ => return Err(mission_result::UNSUPPORTED),
    };
    if !global(m.frame) {
        return Err(mission_result::UNSUPPORTED_FRAME);
    }
    let it = FenceItem {
        shape,
        lat_1e7: m.x,
        lon_1e7: m.y,
    };
    if core_mission::plans::fence_item_valid(&it) {
        Ok(it)
    } else {
        Err(mission_result::INVALID)
    }
}

/// Fence item -> MAVLink item `seq` (download).
#[must_use]
pub fn fence_to_mav(seq: u16, it: FenceItem) -> MissionItemInt {
    let (command, param1, z, f) = match it.shape {
        FenceShape::PolygonInclusion { vertices } => (
            cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            f32::from(vertices),
            0.0,
            frame::GLOBAL_INT,
        ),
        FenceShape::PolygonExclusion { vertices } => (
            cmd::NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
            f32::from(vertices),
            0.0,
            frame::GLOBAL_INT,
        ),
        FenceShape::CircleInclusion { radius_m } => (
            cmd::NAV_FENCE_CIRCLE_INCLUSION,
            radius_m,
            0.0,
            frame::GLOBAL_INT,
        ),
        FenceShape::CircleExclusion { radius_m } => (
            cmd::NAV_FENCE_CIRCLE_EXCLUSION,
            radius_m,
            0.0,
            frame::GLOBAL_INT,
        ),
        FenceShape::ReturnPoint { alt_m } => (
            cmd::NAV_FENCE_RETURN_POINT,
            0.0,
            alt_m,
            frame::GLOBAL_RELATIVE_ALT_INT,
        ),
    };
    MissionItemInt {
        param1,
        x: it.lat_1e7,
        y: it.lon_1e7,
        z,
        ..base(seq, PlanKind::Fence, command, f)
    }
}

/// MAVLink item -> rally point; `Err(MAV_MISSION_RESULT)` if refused.
///
/// # Errors
/// As [`mission_from_mav`].
pub fn rally_from_mav(m: &MissionItemInt) -> Result<RallyPoint, u8> {
    if m.command != cmd::NAV_RALLY_POINT {
        return Err(mission_result::UNSUPPORTED);
    }
    if !relative(m.frame) {
        return Err(mission_result::UNSUPPORTED_FRAME);
    }
    let p = RallyPoint {
        lat_1e7: m.x,
        lon_1e7: m.y,
        alt_m: m.z,
    };
    if core_mission::plans::rally_point_valid(&p) {
        Ok(p)
    } else {
        Err(mission_result::INVALID)
    }
}

/// Rally point -> MAVLink item `seq` (download).
#[must_use]
pub fn rally_to_mav(seq: u16, p: RallyPoint) -> MissionItemInt {
    MissionItemInt {
        x: p.lat_1e7,
        y: p.lon_1e7,
        z: p.alt_m,
        ..base(
            seq,
            PlanKind::Rally,
            cmd::NAV_RALLY_POINT,
            frame::GLOBAL_RELATIVE_ALT_INT,
        )
    }
}
