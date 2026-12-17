// SPDX-License-Identifier: BSD-3-Clause
//! Geofence verdicts and events.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{Event, EventQueue, GeofenceVerdict, MAX_EVENTS_PER_STEP, Timestamp};

impl Wire for GeofenceVerdict {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Self::Unknown => 0u8.put(w),
            Self::Inside => 1u8.put(w),
            Self::Approaching { margin_m, zone } => {
                2u8.put(w);
                margin_m.put(w);
                zone.put(w);
            }
            Self::Outside { zone } => {
                3u8.put(w);
                zone.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::Unknown,
            1 => Self::Inside,
            2 => Self::Approaching {
                margin_m: Wire::get(r)?,
                zone: Wire::get(r)?,
            },
            3 => Self::Outside {
                zone: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}

impl Wire for Event {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Self::ModeChanged { from, to } => {
                0u8.put(w);
                from.put(w);
                to.put(w);
            }
            Self::ArmRejected { reason } => {
                1u8.put(w);
                reason.put(w);
            }
            Self::CommandRejected { reason } => {
                2u8.put(w);
                reason.put(w);
            }
            Self::SensorRejected { id, kind } => {
                3u8.put(w);
                id.put(w);
                kind.put(w);
            }
            Self::SensorTimeout { id, kind } => {
                4u8.put(w);
                id.put(w);
                kind.put(w);
            }
            Self::GeofenceBreach { zone } => {
                5u8.put(w);
                zone.put(w);
            }
            Self::EstimatorDiverged { reason, count } => {
                6u8.put(w);
                (*reason as u8).put(w);
                count.put(w);
            }
            Self::ActuatorSaturated => 7u8.put(w),
            Self::LoopOverrun { overrun_us } => {
                8u8.put(w);
                overrun_us.put(w);
            }
            Self::ParamRejected { id } => {
                9u8.put(w);
                id.put(w);
            }
            Self::TimeRegression { by_us } => {
                10u8.put(w);
                by_us.put(w);
            }
            Self::RcLost => 11u8.put(w),
            Self::RcRestored => 12u8.put(w),
            Self::HeadingReset { delta_deg } => {
                13u8.put(w);
                delta_deg.put(w);
            }
            Self::RemoteIdFailed => 14u8.put(w),
            Self::GeofenceRestored => 15u8.put(w),
            Self::MissionAccepted { count } => {
                16u8.put(w);
                count.put(w);
            }
            Self::MissionRejected { reason } => {
                17u8.put(w);
                reason.put(w);
            }
            Self::MissionItemStarted { index } => {
                18u8.put(w);
                index.put(w);
            }
            Self::MissionFinished => 19u8.put(w),
            Self::GyroCalibration { ok } => {
                20u8.put(w);
                ok.put(w);
            }
            Self::AccelCalSide { side, done } => {
                21u8.put(w);
                side.put(w);
                done.put(w);
            }
            Self::AccelCalibration { ok } => {
                22u8.put(w);
                ok.put(w);
            }
            Self::HoverThrustLearned { hover: gain } => {
                23u8.put(w);
                gain.put(w);
            }
            Self::BatteryDetected { cells, voltage_v } => {
                24u8.put(w);
                cells.put(w);
                voltage_v.put(w);
            }
            Self::BatteryWarning { voltage_v } => {
                25u8.put(w);
                voltage_v.put(w);
            }
            Self::BatteryCritical { voltage_v } => {
                26u8.put(w);
                voltage_v.put(w);
            }
            Self::MagCalProgress { done } => {
                27u8.put(w);
                done.put(w);
            }
            Self::MagCalibration { outcome, field_mg } => {
                28u8.put(w);
                (*outcome as u8).put(w);
                field_mg.put(w);
            }
            Self::GroundStationLost => 29u8.put(w),
            Self::GroundStationRestored => 30u8.put(w),
            Self::ThrustHopStarted {
                ceiling,
                ramp_s,
                hold_s,
            } => {
                31u8.put(w);
                ceiling.put(w);
                ramp_s.put(w);
                hold_s.put(w);
            }
            Self::ThrustHopEnded { reason } => {
                32u8.put(w);
                (*reason as u8).put(w);
            }
            Self::TiltCutoff { tilt_deg } => {
                33u8.put(w);
                tilt_deg.put(w);
            }
            Self::ArmedWithoutPosition => 34u8.put(w),
            Self::HomeSetInAir => 35u8.put(w),
            Self::GeofenceEscalated { zone, level } => {
                36u8.put(w);
                zone.put(w);
                level.put(w);
            }
            Self::ReturnStalled { climbing } => {
                37u8.put(w);
                climbing.put(w);
            }
            Self::RunawayTakeoff { axis } => {
                38u8.put(w);
                axis.put(w);
            }
            Self::NoTakeoff => 39u8.put(w),
            Self::Impact { jerk_gps, disarmed } => {
                40u8.put(w);
                jerk_gps.put(w);
                disarmed.put(w);
            }
            Self::UpsideDown => 41u8.put(w),
            Self::CompassInconsistent => 42u8.put(w),
            Self::PositionReset { moved_m } => {
                43u8.put(w);
                moved_m.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::ModeChanged {
                from: Wire::get(r)?,
                to: Wire::get(r)?,
            },
            1 => Self::ArmRejected {
                reason: Wire::get(r)?,
            },
            2 => Self::CommandRejected {
                reason: Wire::get(r)?,
            },
            3 => Self::SensorRejected {
                id: Wire::get(r)?,
                kind: Wire::get(r)?,
            },
            4 => Self::SensorTimeout {
                id: Wire::get(r)?,
                kind: Wire::get(r)?,
            },
            5 => Self::GeofenceBreach {
                zone: Wire::get(r)?,
            },
            6 => {
                let code = u8::get(r)?;
                Self::EstimatorDiverged {
                    reason: core_types::RestartReason::from_code(code)
                        .ok_or(DecodeError::BadTag(code))?,
                    count: Wire::get(r)?,
                }
            }
            7 => Self::ActuatorSaturated,
            8 => Self::LoopOverrun {
                overrun_us: Wire::get(r)?,
            },
            9 => Self::ParamRejected { id: Wire::get(r)? },
            10 => Self::TimeRegression {
                by_us: Wire::get(r)?,
            },
            11 => Self::RcLost,
            12 => Self::RcRestored,
            13 => Self::HeadingReset {
                delta_deg: Wire::get(r)?,
            },
            14 => Self::RemoteIdFailed,
            15 => Self::GeofenceRestored,
            16 => Self::MissionAccepted {
                count: Wire::get(r)?,
            },
            17 => Self::MissionRejected {
                reason: Wire::get(r)?,
            },
            18 => Self::MissionItemStarted {
                index: Wire::get(r)?,
            },
            19 => Self::MissionFinished,
            20 => Self::GyroCalibration { ok: Wire::get(r)? },
            21 => Self::AccelCalSide {
                side: Wire::get(r)?,
                done: Wire::get(r)?,
            },
            22 => Self::AccelCalibration { ok: Wire::get(r)? },
            23 => Self::HoverThrustLearned {
                hover: Wire::get(r)?,
            },
            24 => Self::BatteryDetected {
                cells: Wire::get(r)?,
                voltage_v: Wire::get(r)?,
            },
            25 => Self::BatteryWarning {
                voltage_v: Wire::get(r)?,
            },
            26 => Self::BatteryCritical {
                voltage_v: Wire::get(r)?,
            },
            27 => Self::MagCalProgress {
                done: Wire::get(r)?,
            },
            28 => {
                let code = u8::get(r)?;
                Self::MagCalibration {
                    outcome: core_types::MagCalOutcome::from_code(code)
                        .ok_or(DecodeError::BadTag(code))?,
                    field_mg: Wire::get(r)?,
                }
            }
            29 => Self::GroundStationLost,
            30 => Self::GroundStationRestored,
            31 => Self::ThrustHopStarted {
                ceiling: Wire::get(r)?,
                ramp_s: Wire::get(r)?,
                hold_s: Wire::get(r)?,
            },
            32 => {
                let code = u8::get(r)?;
                Self::ThrustHopEnded {
                    reason: core_types::HopEnd::from_code(code).ok_or(DecodeError::BadTag(code))?,
                }
            }
            33 => Self::TiltCutoff {
                tilt_deg: Wire::get(r)?,
            },
            34 => Self::ArmedWithoutPosition,
            35 => Self::HomeSetInAir,
            36 => Self::GeofenceEscalated {
                zone: Wire::get(r)?,
                level: Wire::get(r)?,
            },
            37 => Self::ReturnStalled {
                climbing: Wire::get(r)?,
            },
            38 => Self::RunawayTakeoff {
                axis: Wire::get(r)?,
            },
            39 => Self::NoTakeoff,
            40 => Self::Impact {
                jerk_gps: Wire::get(r)?,
                disarmed: Wire::get(r)?,
            },
            41 => Self::UpsideDown,
            42 => Self::CompassInconsistent,
            43 => Self::PositionReset {
                moved_m: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}

impl Wire for EventQueue {
    fn put(&self, w: &mut Writer<'_>) {
        // The length is limited by MAX_EVENTS_PER_STEP; it fits in a u8.
        u8::try_from(self.len()).unwrap_or(u8::MAX).put(w);
        for (t, e) in self.iter() {
            t.put(w);
            e.put(w);
        }
        self.dropped().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let n = usize::from(u8::get(r)?);
        if n > MAX_EVENTS_PER_STEP {
            return Err(DecodeError::TooMany);
        }
        let mut q = Self::new();
        for _ in 0..n {
            let t = Timestamp::get(r)?;
            q.push(t, Event::get(r)?);
        }
        q.add_dropped(u16::get(r)?);
        Ok(q)
    }
}
