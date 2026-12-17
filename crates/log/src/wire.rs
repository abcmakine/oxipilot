// SPDX-License-Identifier: BSD-3-Clause
//! Hand-written binary encoding.
//!
//! All numbers are little-endian, and `f32` is written with its bit pattern
//! (`to_bits`): every value, `NaN` included, comes back exactly. There are no
//! variable-length integers and no compression; they will come with a separate
//! schema version once the Tier 0 bandwidth is measured.
//!
//! # Schema stability
//!
//! Enum tags (the numbers below) are part of the log schema and are **never
//! renumbered**. The `match` expressions on the encoding side contain no
//! wildcard arm: when a new variant is added to `core-types`, this file does
//! not compile and the schema must be updated deliberately.

use core_types::{
    ActuatorSet, AirspeedSample, BaroSample, BatterySample, Command, CommandSource,
    ComplianceConfig, ComplianceVerdict, ControlMode, DofSpec, Domain, Duration, EscRpmSample,
    Event, EventQueue, FenceAction, FenceItem, FenceShape, FlightMode, GeofenceConfig,
    GeofenceVerdict, GnssFix, GnssFixType, ImuSample, LinkQuality, MAX_EVENTS_PER_STEP, MagSample,
    MissionError, MissionItem, Outputs, ParamId, ParamUpdate, ParamValue, Quat, RangeSample,
    RcInput, RejectReason, RemoteIdReport, RemoteIdStatus, ResetCause, SaturationFlags, SensorId,
    SensorKind, StampedCommand, State, StateFlags, Timestamp, TrafficServiceStatus, Vec3, Wrench,
};
use core_vehicle::{Airframe, Frame, MultirotorParams, PlaneParams, Vehicle};
use oxi_params::Table as _;

/// Decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DecodeError {
    /// The data ended earlier than expected.
    Truncated,
    /// Unknown enum tag.
    BadTag(u8),
    /// A count exceeds the allowed capacity.
    TooMany,
    /// Bytes were left over after the payload was decoded: a schema mismatch.
    TrailingBytes,
    /// The header magic bytes or the schema version do not match.
    BadHeader,
    /// A logged parameter's value fails its definition in this build
    /// (a name this build does not have is counted, not an error).
    BadParam,
}

/// A writer that writes into a fixed buffer and does not panic. If the buffer
/// is too small, [`Writer::overflowed`] is set and later writes are ignored.
pub struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
    overflow: bool,
}

impl<'a> Writer<'a> {
    /// A new writer.
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            pos: 0,
            overflow: false,
        }
    }

    /// Writes raw bytes.
    pub fn bytes(&mut self, b: &[u8]) {
        if self.overflow {
            return;
        }
        match self.buf.get_mut(self.pos..self.pos + b.len()) {
            Some(dst) => {
                dst.copy_from_slice(b);
                self.pos += b.len();
            }
            None => self.overflow = true,
        }
    }

    /// Number of bytes written.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.pos
    }

    /// Whether nothing was written.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.pos == 0
    }

    /// Whether the buffer overflowed.
    #[must_use]
    pub const fn overflowed(&self) -> bool {
        self.overflow
    }
}

/// A reader that reads from a slice.
pub struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    /// A new reader.
    #[must_use]
    pub const fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    /// Reads `n` bytes.
    ///
    /// # Errors
    ///
    /// [`DecodeError::Truncated`] if there is not enough data.
    pub fn bytes(&mut self, n: usize) -> Result<&'a [u8], DecodeError> {
        let b = self
            .buf
            .get(self.pos..self.pos + n)
            .ok_or(DecodeError::Truncated)?;
        self.pos += n;
        Ok(b)
    }

    /// Whether every byte was read (a record's optional tail, schema 32).
    #[cfg(feature = "nn")]
    #[must_use]
    pub const fn at_end(&self) -> bool {
        self.pos >= self.buf.len()
    }

    /// Returns an error if unread bytes are left.
    ///
    /// # Errors
    ///
    /// [`DecodeError::TrailingBytes`] if bytes are left.
    pub const fn finish(&self) -> Result<(), DecodeError> {
        if self.pos == self.buf.len() {
            Ok(())
        } else {
            Err(DecodeError::TrailingBytes)
        }
    }
}

/// A type that can be encoded into the log schema.
pub trait Wire: Sized {
    /// Encodes.
    fn put(&self, w: &mut Writer<'_>);
    /// Decodes.
    ///
    /// # Errors
    ///
    /// Corrupt data or data that does not match the schema.
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError>;
}

macro_rules! wire_int {
    ($($t:ty),*) => {$(
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                w.bytes(&self.to_le_bytes());
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                let mut a = [0u8; size_of::<$t>()];
                a.copy_from_slice(r.bytes(size_of::<$t>())?);
                Ok(<$t>::from_le_bytes(a))
            }
        }
    )*};
}
wire_int!(u8, u16, u32, u64, i16, i32, i64);

impl Wire for f32 {
    fn put(&self, w: &mut Writer<'_>) {
        self.to_bits().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u32::get(r).map(f32::from_bits)
    }
}

impl Wire for bool {
    fn put(&self, w: &mut Writer<'_>) {
        u8::from(*self).put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(false),
            1 => Ok(true),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}

impl<T: Wire> Wire for Option<T> {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            None => 0u8.put(w),
            Some(v) => {
                1u8.put(w);
                v.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(None),
            1 => T::get(r).map(Some),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}

impl<T: Wire + Copy + Default, const N: usize> Wire for [T; N] {
    fn put(&self, w: &mut Writer<'_>) {
        for v in self {
            v.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let mut a = [T::default(); N];
        for v in &mut a {
            *v = T::get(r)?;
        }
        Ok(a)
    }
}

impl Wire for Timestamp {
    fn put(&self, w: &mut Writer<'_>) {
        self.as_micros().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u64::get(r).map(Timestamp::from_micros)
    }
}

/// ESC replies (schema 20): the time, the output count, then only the
/// reported outputs' periods (a quad writes 8 + 1 + 8 bytes, not 25).
impl Wire for EscRpmSample {
    fn put(&self, w: &mut Writer<'_>) {
        self.t.put(w);
        let n = usize::from(self.n).min(core_types::MAX_ESC_OUTPUTS);
        #[allow(clippy::cast_possible_truncation, reason = "at most MAX_ESC_OUTPUTS")]
        (n as u8).put(w);
        for p in self.period_us.iter().take(n) {
            p.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let t = Timestamp::get(r)?;
        let n = u8::get(r)?;
        if usize::from(n) > core_types::MAX_ESC_OUTPUTS {
            return Err(DecodeError::TooMany);
        }
        let mut period_us = [0u16; core_types::MAX_ESC_OUTPUTS];
        for p in period_us.iter_mut().take(usize::from(n)) {
            *p = u16::get(r)?;
        }
        Ok(Self { t, n, period_us })
    }
}

impl Wire for Duration {
    fn put(&self, w: &mut Writer<'_>) {
        self.as_micros().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        i64::get(r).map(Duration::from_micros)
    }
}

impl Wire for SensorId {
    fn put(&self, w: &mut Writer<'_>) {
        self.0.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u8::get(r).map(SensorId)
    }
}

impl Wire for ParamId {
    fn put(&self, w: &mut Writer<'_>) {
        w.bytes(self.as_bytes());
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        <[u8; 16]>::get(r).map(ParamId::from_bytes)
    }
}

/// Structs whose fields are encoded in order. The field order is the schema.
macro_rules! wire_struct {
    ($t:ident { $($f:ident),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                $( self.$f.put(w); )*
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                Ok(Self { $( $f: Wire::get(r)?, )* })
            }
        }
    };
    // Fields encoded in order; the rest (not in this record) from `$rest`.
    ($t:ident { $($f:ident),* $(,)? } .. $rest:expr) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                $( self.$f.put(w); )*
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                Ok(Self { $( $f: Wire::get(r)?, )* ..$rest })
            }
        }
    };
}

/// Enums that carry no data: one fixed `u8` tag per variant.
macro_rules! wire_enum {
    ($t:ident { $($v:ident = $n:literal),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                let tag: u8 = match self { $( $t::$v => $n, )* };
                tag.put(w);
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                match u8::get(r)? {
                    $( $n => Ok($t::$v), )*
                    t => Err(DecodeError::BadTag(t)),
                }
            }
        }
    };
}

wire_struct!(Vec3 { x, y, z });
wire_struct!(Quat { w, x, y, z });
wire_struct!(ImuSample {
    t,
    id,
    gyro_rps,
    accel_mps2,
    temp_c,
    gyro_clipped,
    accel_clipped
});
wire_struct!(MagSample { t, id, field_gauss });
wire_struct!(BaroSample {
    t,
    id,
    pressure_pa,
    temp_c
});
wire_struct!(GnssFix {
    t,
    id,
    fix_type,
    lat_1e7,
    lon_1e7,
    alt_mm,
    vel_ned_mps,
    h_acc_m,
    v_acc_m,
    s_acc_mps,
    satellites,
    utc_us
});
wire_struct!(AirspeedSample {
    t,
    id,
    diff_pressure_pa,
    temp_c
});
wire_struct!(RangeSample {
    t,
    id,
    distance_m,
    quality,
    direction_body
});
wire_struct!(BatterySample {
    t,
    id,
    voltage_v,
    current_a
});
wire_struct!(LinkQuality {
    rssi_dbm,
    lq_percent,
    failsafe,
    lost_frames
});
wire_struct!(RcInput {
    t,
    channels,
    channel_count,
    link
});
wire_struct!(StampedCommand { t, source, command });
wire_struct!(RemoteIdReport { healthy });

impl Wire for MissionItem {
    fn put(&self, w: &mut Writer<'_>) {
        match *self {
            Self::Takeoff { alt_m } => {
                0u8.put(w);
                alt_m.put(w);
            }
            Self::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                hold_s,
                accept_radius_m,
            } => {
                1u8.put(w);
                lat_1e7.put(w);
                lon_1e7.put(w);
                alt_m.put(w);
                hold_s.put(w);
                accept_radius_m.put(w);
            }
            Self::Land => 2u8.put(w),
            Self::ReturnToLaunch => 3u8.put(w),
            Self::ChangeSpeed { speed_mps } => {
                4u8.put(w);
                speed_mps.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::Takeoff {
                alt_m: Wire::get(r)?,
            },
            1 => Self::Waypoint {
                lat_1e7: Wire::get(r)?,
                lon_1e7: Wire::get(r)?,
                alt_m: Wire::get(r)?,
                hold_s: Wire::get(r)?,
                accept_radius_m: Wire::get(r)?,
            },
            2 => Self::Land,
            3 => Self::ReturnToLaunch,
            4 => Self::ChangeSpeed {
                speed_mps: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}

/// A fence plan item (ADR-0057 NP6): the shape's tag and value, then the
/// position.
impl Wire for FenceItem {
    fn put(&self, w: &mut Writer<'_>) {
        match self.shape {
            FenceShape::PolygonInclusion { vertices } => {
                0u8.put(w);
                vertices.put(w);
            }
            FenceShape::PolygonExclusion { vertices } => {
                1u8.put(w);
                vertices.put(w);
            }
            FenceShape::CircleInclusion { radius_m } => {
                2u8.put(w);
                radius_m.put(w);
            }
            FenceShape::CircleExclusion { radius_m } => {
                3u8.put(w);
                radius_m.put(w);
            }
            FenceShape::ReturnPoint { alt_m } => {
                4u8.put(w);
                alt_m.put(w);
            }
        }
        self.lat_1e7.put(w);
        self.lon_1e7.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let shape = match u8::get(r)? {
            0 => FenceShape::PolygonInclusion {
                vertices: Wire::get(r)?,
            },
            1 => FenceShape::PolygonExclusion {
                vertices: Wire::get(r)?,
            },
            2 => FenceShape::CircleInclusion {
                radius_m: Wire::get(r)?,
            },
            3 => FenceShape::CircleExclusion {
                radius_m: Wire::get(r)?,
            },
            4 => FenceShape::ReturnPoint {
                alt_m: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        };
        Ok(Self {
            shape,
            lat_1e7: Wire::get(r)?,
            lon_1e7: Wire::get(r)?,
        })
    }
}

impl Wire for MissionError {
    fn put(&self, w: &mut Writer<'_>) {
        match *self {
            Self::TooManyItems => 0u8.put(w),
            Self::InvalidItem { index } => {
                1u8.put(w);
                index.put(w);
            }
            Self::Busy => 2u8.put(w),
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::TooManyItems,
            1 => Self::InvalidItem {
                index: Wire::get(r)?,
            },
            2 => Self::Busy,
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}
wire_enum!(FenceAction {
    Warn = 0,
    Return = 1,
    Land = 2,
});
wire_struct!(GeofenceConfig {
    enabled,
    max_radius_m,
    max_alt_m,
    margin_m,
    action,
});
wire_struct!(ComplianceConfig {
    geofence,
    remote_id_required,
    traffic_required,
    bench_profile,
});
wire_struct!(ParamUpdate { t, id, value });

/// Parameters a log names that this build's table does not have
/// (ADR-0043 part 4): the decoder keeps the known values and counts these.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct UnknownParams {
    /// How many entries of the log named no parameter of this build.
    pub count: u16,
    /// The first of them, in the log's order.
    pub first: [Option<ParamId>; 4],
}

impl UnknownParams {
    fn note(&mut self, id: ParamId) {
        if let Some(slot) = self.first.iter_mut().find(|s| s.is_none()) {
            *slot = Some(id);
        }
        self.count = self.count.saturating_add(1);
    }
}

/// Decodes the parameter table of a header: names unknown to this build
/// are counted in `unknown` and skipped; a known name with a value its
/// definition refuses (type, range) fails with [`DecodeError::BadParam`].
pub(crate) fn get_params(
    r: &mut Reader<'_>,
    unknown: &mut UnknownParams,
) -> Result<core_autopilot::params::Params, DecodeError> {
    let mut p = core_autopilot::params::Params::DEFAULT;
    let n = u16::get(r)?;
    for _ in 0..n {
        let id = ParamId::get(r)?;
        let v = ParamValue::get(r)?;
        set_param(&mut p, id, v, unknown)?;
    }
    Ok(p)
}

/// Sets one logged entry: a name unknown to this build is counted in
/// `unknown`; a known name with a value its definition refuses (type,
/// range) fails with [`DecodeError::BadParam`].
pub(crate) fn set_param(
    p: &mut core_autopilot::params::Params,
    id: ParamId,
    v: ParamValue,
    unknown: &mut UnknownParams,
) -> Result<(), DecodeError> {
    match p.set(&id, v, false) {
        Ok(_) => Ok(()),
        Err(oxi_params::ParamError::Unknown) => {
            unknown.note(id);
            Ok(())
        }
        Err(_) => Err(DecodeError::BadParam),
    }
}

/// The parameter table as `(name, value)` pairs, so a log stays readable when
/// the table order changes. A name this build does not have is skipped
/// (see [`get_params`] for the count); an invalid value fails decoding.
impl Wire for core_autopilot::params::Params {
    fn put(&self, w: &mut Writer<'_>) {
        u16::try_from(self.len()).unwrap_or(u16::MAX).put(w);
        for (i, d) in Self::DEFS.iter().enumerate() {
            ParamId::from_name(d.param.name).put(w);
            self.get(i).unwrap_or(d.param.default).put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        get_params(r, &mut UnknownParams::default())
    }
}
wire_struct!(DofSpec {
    translational,
    rotational,
    holonomic,
    domain
});
wire_struct!(MultirotorParams {
    frame,
    mass_kg,
    inertia_kgm2,
    arm_m,
    max_thrust_n,
    yaw_moment_per_thrust_m,
    motor_tau_s,
    drag_ns_per_m
});
wire_struct!(Wrench { force_n, torque_nm });
wire_struct!(SaturationFlags {
    roll,
    pitch,
    yaw,
    thrust_upper,
    thrust_lower
});
wire_struct!(ActuatorSet {
    motors,
    servos,
    motor_count,
    servo_count,
    saturation
});
wire_struct!(StateFlags {
    attitude_valid,
    horizontal_velocity_valid,
    horizontal_position_valid,
    vertical_valid,
    heading_valid,
    initialized
});
wire_struct!(State {
    t,
    pos_ned_m,
    vel_ned_mps,
    att,
    gyro_rps,
    gyro_bias_rps,
    accel_bias_mps2,
    wind_ned_mps,
    origin_lat_1e7,
    origin_lon_1e7,
    origin_alt_mm,
    flags
});
wire_struct!(ComplianceVerdict {
    t,
    geofence,
    remote_id,
    traffic_service,
    max_speed_mps,
    max_alt_m
});
#[cfg(not(feature = "nn"))]
wire_struct!(Outputs {
    actuators,
    state,
    mode,
    control_mode,
    demanded_wrench,
    compliance,
    events,
    step_duration,
    rate_sp_rps,
    height_m
});
// The ports' status is the record's optional tail (`crate::nn_tail`).
#[cfg(feature = "nn")]
wire_struct!(
    Outputs {
        actuators,
        state,
        mode,
        control_mode,
        demanded_wrench,
        compliance,
        events,
        step_duration,
        rate_sp_rps,
        height_m
    }..Outputs::default()
);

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

/// A plane (ADR-0052): its airframe's `FW_AIRFRAME` code, mass and
/// inertia. Tag 1 of [`Vehicle`]; a decoder from before it rejects the
/// tag, a build without the plane class too.
impl Wire for PlaneParams {
    fn put(&self, w: &mut Writer<'_>) {
        self.airframe.code.put(w);
        self.mass_kg.put(w);
        self.inertia_kgm2.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let code = u8::get(r)?;
        let airframe = Airframe::from_code(i32::from(code)).ok_or(DecodeError::BadTag(code))?;
        Ok(Self {
            airframe,
            mass_kg: Wire::get(r)?,
            inertia_kgm2: Wire::get(r)?,
        })
    }
}

impl Wire for Vehicle {
    fn put(&self, w: &mut Writer<'_>) {
        if let Some(p) = self.multirotor() {
            0u8.put(w);
            p.put(w);
        } else if let Some(p) = self.plane() {
            1u8.put(w);
            p.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(Self::Multirotor(Wire::get(r)?)),
            1 => Vehicle::from_plane(Wire::get(r)?).ok_or(DecodeError::BadTag(1)),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}
