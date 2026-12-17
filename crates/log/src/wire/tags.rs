// SPDX-License-Identifier: BSD-3-Clause
//! Data-less enums with fixed tags, and `ParamValue`.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{
    CommandSource, ControlMode, Domain, FlightMode, GnssFixType, ParamValue, RejectReason,
    RemoteIdStatus, ResetCause, SensorKind, TrafficServiceStatus,
};
use core_vehicle::Frame;

wire_enum!(GnssFixType {
    NoFix = 0,
    Fix2d = 1,
    Fix3d = 2,
    Dgps = 3,
    RtkFloat = 4,
    RtkFixed = 5,
});
wire_enum!(CommandSource {
    Rc = 0,
    GroundStation = 1,
    Onboard = 2,
    Compliance = 3,
    Failsafe = 4,
});
wire_enum!(ControlMode {
    Passthrough = 0,
    RateControl = 1,
    AttitudeControl = 2,
    VelocityControl = 3,
    PositionControl = 4,
});
wire_enum!(FlightMode {
    Disarmed = 0,
    Manual = 1,
    Stabilize = 2,
    AltHold = 3,
    PositionHold = 4,
    Mission = 5,
    ReturnToLaunch = 6,
    Land = 7,
    SafetyOverride = 8,
    Hold = 9,
    Takeoff = 10,
});
wire_enum!(SensorKind {
    Imu = 0,
    Mag = 1,
    Baro = 2,
    Gnss = 3,
    Airspeed = 4,
    Range = 5,
    Battery = 6,
});
wire_enum!(RejectReason {
    EstimatorNotReady = 0,
    ModeUnsupportedForVehicle = 1,
    MissingSensorForMode = 2,
    ComplianceDenied = 3,
    FailsafeActive = 4,
    AlreadyInState = 5,
    UnauthorizedSource = 6,
    ConfirmationRequired = 7,
    OutOfRange = 8,
    TypeMismatch = 9,
    ClockFault = 10,
    RcMissing = 11,
    ThrottleNotLow = 12,
    NotArmed = 13,
    UnexpectedReset = 14,
    MotorOutputs = 15,
    RcChannels = 16,
    KillSwitch = 17,
    NotLevel = 18,
    PlatformFault = 19,
    NotLanded = 20,
    NotDisarmed = 21,
    OutputsHeld = 22,
    SystemOverloaded = 23,
    BatteryLow = 24,
    ArmSwitchHigh = 25,
    NoEscRpm = 26,
    NoGroundStation = 27,
    NoPosition = 28,
    NnModelMismatch = 29,
    NnBudget = 30,
    NnNoSource = 31,
    OnGround = 32,
    OutsideFence = 33,
});
wire_enum!(Frame {
    QuadX = 0,
    QuadPlus = 1,
    HexX = 2,
    HexPlus = 3,
    OctoX = 4,
    OctoPlus = 5,
});
wire_enum!(ResetCause {
    PowerOn = 0,
    Pin = 1,
    Software = 2,
    Watchdog = 3,
    Brownout = 4,
    Unknown = 5,
});
wire_enum!(Domain {
    Air = 0,
    Ground = 1,
    Surface = 2,
    Underwater = 3,
});
wire_enum!(RemoteIdStatus {
    NotRequired = 0,
    Pending = 1,
    Broadcasting = 2,
    Failed = 3,
});
wire_enum!(TrafficServiceStatus {
    NotRequired = 0,
    Disconnected = 1,
    Connected = 2,
    Degraded = 3,
});

impl Wire for ParamValue {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Self::Bool(v) => {
                0u8.put(w);
                v.put(w);
            }
            Self::I32(v) => {
                1u8.put(w);
                v.put(w);
            }
            Self::F32(v) => {
                2u8.put(w);
                v.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::Bool(Wire::get(r)?),
            1 => Self::I32(Wire::get(r)?),
            2 => Self::F32(Wire::get(r)?),
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}
