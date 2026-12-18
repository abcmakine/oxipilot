// SPDX-License-Identifier: BSD-3-Clause
//! Commands.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::Command;

impl Wire for Command {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Self::Arm => 0u8.put(w),
            Self::Disarm => 1u8.put(w),
            Self::SetMode(m) => {
                2u8.put(w);
                m.put(w);
            }
            Self::Takeoff { alt_m } => {
                3u8.put(w);
                alt_m.put(w);
            }
            Self::Land => 4u8.put(w),
            Self::ReturnToLaunch => 5u8.put(w),
            Self::MissionStart { from_item } => {
                6u8.put(w);
                from_item.put(w);
            }
            Self::MissionPause => 7u8.put(w),
            Self::EmergencyStop { confirm } => {
                8u8.put(w);
                confirm.put(w);
            }
            Self::CalibrateGyro => 9u8.put(w),
            Self::CalibrateAccel => 10u8.put(w),
            Self::CalibrateMag => 11u8.put(w),
            Self::ThrustHop {
                ceiling,
                ramp_s,
                hold_s,
            } => {
                12u8.put(w);
                ceiling.put(w);
                ramp_s.put(w);
                hold_s.put(w);
            }
            Self::Reposition {
                lat_1e7,
                lon_1e7,
                alt_m,
                amsl,
                speed_mps,
                yaw_rad,
            } => {
                13u8.put(w);
                lat_1e7.put(w);
                lon_1e7.put(w);
                alt_m.put(w);
                amsl.put(w);
                speed_mps.put(w);
                yaw_rad.put(w);
            }
            Self::ChangeAltitude { alt_m, amsl } => {
                14u8.put(w);
                alt_m.put(w);
                amsl.put(w);
            }
            Self::ChangeSpeed { speed_mps } => {
                15u8.put(w);
                speed_mps.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::Arm,
            1 => Self::Disarm,
            2 => Self::SetMode(Wire::get(r)?),
            3 => Self::Takeoff {
                alt_m: Wire::get(r)?,
            },
            4 => Self::Land,
            5 => Self::ReturnToLaunch,
            6 => Self::MissionStart {
                from_item: Wire::get(r)?,
            },
            7 => Self::MissionPause,
            8 => Self::EmergencyStop {
                confirm: Wire::get(r)?,
            },
            9 => Self::CalibrateGyro,
            10 => Self::CalibrateAccel,
            11 => Self::CalibrateMag,
            12 => Self::ThrustHop {
                ceiling: Wire::get(r)?,
                ramp_s: Wire::get(r)?,
                hold_s: Wire::get(r)?,
            },
            13 => Self::Reposition {
                lat_1e7: Wire::get(r)?,
                lon_1e7: Wire::get(r)?,
                alt_m: Wire::get(r)?,
                amsl: Wire::get(r)?,
                speed_mps: Wire::get(r)?,
                yaw_rad: Wire::get(r)?,
            },
            14 => Self::ChangeAltitude {
                alt_m: Wire::get(r)?,
                amsl: Wire::get(r)?,
            },
            15 => Self::ChangeSpeed {
                speed_mps: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}
