// SPDX-License-Identifier: BSD-3-Clause
//! External simulator bridge protocol (`oxi-simlink`).
//!
//! The single common contract for connecting Gazebo, JSBSim or another simulator to the autopilot.
//! Only a thin adapter is written on the simulator side; the autopilot
//! side (`sim-runner --external`) is the same for every simulator and uses the same
//! `Autopilot::step()` and the same input-complete log.
//!
//! # Flow (lockstep)
//!
//! ```text
//! simulator                               autopilot (UDP server)
//!   t_k sensors     ── SensorFrame(seq=k) ──▶  step(t_k)
//!                  ◀── ActuatorFrame(seq=k) ──
//!   apply the command over dt, advance to t_{k+1}
//! ```
//!
//! Time flows **only in the simulator**; the autopilot passes the incoming `t_us` to `step()`.
//! The simulator does not advance without waiting for the reply; this makes the run independent of
//! the wall clock and repeatable.
//!
//! # Frames and units
//!
//! The world is **NED** (north, east, down), the body **FRD** (forward, right, down).
//! Simulators that use ENU/FLU (Gazebo, ROS) do the conversion in the adapter. Acceleration
//! is **specific force** (gravity not subtracted): stationary on the ground it is
//! `(0, 0, -9.81)`.
//!
//! # Encoding
//!
//! Fixed length, little-endian, no alignment padding. It can be read on the C/C++ side
//! with `memcpy`; no JSON or protobuf dependency is needed. Every
//! frame starts with `MAGIC`, `VERSION` and a kind field; a version mismatch is an explicit
//! error.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Frame magic number: `b"OXSL"` little-endian.
pub const MAGIC: u32 = u32::from_le_bytes(*b"OXSL");
/// Protocol version.
pub const VERSION: u16 = 1;
/// Default autopilot UDP port.
pub const DEFAULT_PORT: u16 = 9_002;

/// Frame kinds.
pub mod kind {
    /// [`crate::SensorFrame`].
    pub const SENSOR: u16 = 1;
    /// [`crate::ActuatorFrame`].
    pub const ACTUATOR: u16 = 2;
}

/// [`SensorFrame::flags`] bits: which measurements are valid in this frame.
pub mod flag {
    /// An IMU sample is present.
    pub const IMU: u32 = 1 << 0;
    /// A barometer sample is present.
    pub const BARO: u32 = 1 << 1;
    /// A GNSS solution is present.
    pub const GNSS: u32 = 1 << 2;
    /// A magnetometer sample is present.
    pub const MAG: u32 = 1 << 3;
    /// The true state (ground truth) fields are filled.
    pub const TRUTH: u32 = 1 << 4;
}

/// Number of motor channels (same as the core's upper limit).
pub const MAX_MOTORS: usize = 12;
/// Number of servo channels.
pub const MAX_SERVOS: usize = 8;

/// Decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// The length differs from the expected one.
    BadLength,
    /// The magic number does not match (a packet of another protocol).
    BadMagic,
    /// The version differs.
    BadVersion(u16),
    /// The kind differs.
    BadKind(u16),
    /// A count exceeds the capacity or a number is not finite.
    BadValue,
}

/// From the simulator to the autopilot: the measurements of one time step.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct SensorFrame {
    /// Sequence number; the reply carries the same number.
    pub seq: u32,
    /// Simulation time, µs (monotonic).
    pub t_us: u64,
    /// Valid measurements ([`flag`]).
    pub flags: u32,
    /// Angular rate, body FRD, rad/s.
    pub gyro_rps: [f32; 3],
    /// Specific force, body FRD, m/s².
    pub accel_mps2: [f32; 3],
    /// Absolute pressure, Pa.
    pub pressure_pa: f32,
    /// Temperature, °C.
    pub temp_c: f32,
    /// Latitude, 1e-7 degrees.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_1e7: i32,
    /// Height above the ellipsoid, mm.
    pub alt_mm: i32,
    /// GNSS velocity, NED, m/s.
    pub gnss_vel_ned_mps: [f32; 3],
    /// Horizontal / vertical position and speed accuracy: `[h_m, v_m, s_mps]`.
    pub gnss_acc: [f32; 3],
    /// Number of satellites.
    pub satellites: u8,
    /// Magnetic field, body FRD, Gauss.
    pub field_gauss: [f32; 3],
    /// True position, local NED, m (log/test only).
    pub truth_pos_ned_m: [f32; 3],
    /// True velocity, NED, m/s.
    pub truth_vel_ned_mps: [f32; 3],
    /// True attitude, body to NED, `[w, x, y, z]`.
    pub truth_att: [f32; 4],
}

/// From the autopilot to the simulator: actuator commands.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ActuatorFrame {
    /// The [`SensorFrame::seq`] being answered.
    pub seq: u32,
    /// The [`SensorFrame::t_us`] being answered.
    pub t_us: u64,
    /// Arm state: while `false` the simulator must stop the motors.
    pub armed: bool,
    /// Number of valid motor channels.
    pub motor_count: u8,
    /// Number of valid servo channels.
    pub servo_count: u8,
    /// Motor commands, `[0, 1]`.
    pub motors: [f32; MAX_MOTORS],
    /// Servo commands, `[-1, 1]`.
    pub servos: [f32; MAX_SERVOS],
}

/// Encoded length of a [`SensorFrame`], bytes.
pub const SENSOR_FRAME_LEN: usize = 24 + 24 + 8 + 40 + 12 + 40;
/// Encoded length of an [`ActuatorFrame`], bytes.
pub const ACTUATOR_FRAME_LEN: usize = 24 + 4 * MAX_MOTORS + 4 * MAX_SERVOS;

struct W<'a> {
    b: &'a mut [u8],
    i: usize,
}

impl W<'_> {
    fn put(&mut self, x: &[u8]) {
        self.b[self.i..self.i + x.len()].copy_from_slice(x);
        self.i += x.len();
    }
    fn f(&mut self, v: &[f32]) {
        for x in v {
            self.put(&x.to_le_bytes());
        }
    }
}

struct R<'a> {
    b: &'a [u8],
    i: usize,
}

impl R<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let mut a = [0u8; N];
        a.copy_from_slice(&self.b[self.i..self.i + N]);
        self.i += N;
        a
    }
    fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take())
    }
    fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take())
    }
    fn f<const N: usize>(&mut self) -> [f32; N] {
        let mut a = [0.0; N];
        for x in &mut a {
            *x = f32::from_le_bytes(self.take());
        }
        a
    }
}

/// Common header: magic, version, kind, seq, t_us, 4 bytes of kind-specific field.
fn put_header(w: &mut W<'_>, kind: u16, seq: u32, t_us: u64) {
    w.put(&MAGIC.to_le_bytes());
    w.put(&VERSION.to_le_bytes());
    w.put(&kind.to_le_bytes());
    w.put(&seq.to_le_bytes());
    w.put(&t_us.to_le_bytes());
}

fn check_header(r: &mut R<'_>, want: u16) -> Result<(u32, u64), Error> {
    if r.u32() != MAGIC {
        return Err(Error::BadMagic);
    }
    let v = r.u16();
    if v != VERSION {
        return Err(Error::BadVersion(v));
    }
    let k = r.u16();
    if k != want {
        return Err(Error::BadKind(k));
    }
    Ok((r.u32(), r.u64()))
}

/// The kind of a packet (for routing before decoding). `None` for a short or
/// foreign packet.
#[must_use]
pub fn peek_kind(b: &[u8]) -> Option<u16> {
    if b.len() < 8 || b[..4] != MAGIC.to_le_bytes() {
        return None;
    }
    Some(u16::from_le_bytes([b[6], b[7]]))
}

impl SensorFrame {
    /// Encodes.
    #[must_use]
    pub fn encode(&self) -> [u8; SENSOR_FRAME_LEN] {
        let mut b = [0u8; SENSOR_FRAME_LEN];
        let mut w = W { b: &mut b, i: 0 };
        put_header(&mut w, kind::SENSOR, self.seq, self.t_us);
        w.put(&self.flags.to_le_bytes());
        w.f(&self.gyro_rps);
        w.f(&self.accel_mps2);
        w.f(&[self.pressure_pa, self.temp_c]);
        w.put(&self.lat_1e7.to_le_bytes());
        w.put(&self.lon_1e7.to_le_bytes());
        w.put(&self.alt_mm.to_le_bytes());
        w.f(&self.gnss_vel_ned_mps);
        w.f(&self.gnss_acc);
        w.put(&[self.satellites, 0, 0, 0]);
        w.f(&self.field_gauss);
        w.f(&self.truth_pos_ned_m);
        w.f(&self.truth_vel_ned_mps);
        w.f(&self.truth_att);
        debug_assert_eq!(w.i, SENSOR_FRAME_LEN);
        b
    }

    /// Decodes.
    ///
    /// # Errors
    ///
    /// If the length, magic number, version or kind does not match.
    pub fn decode(b: &[u8]) -> Result<Self, Error> {
        if b.len() != SENSOR_FRAME_LEN {
            return Err(Error::BadLength);
        }
        let mut r = R { b, i: 0 };
        let (seq, t_us) = check_header(&mut r, kind::SENSOR)?;
        let flags = r.u32();
        let gyro_rps = r.f();
        let accel_mps2 = r.f();
        let [pressure_pa, temp_c] = r.f();
        let lat_1e7 = r.i32();
        let lon_1e7 = r.i32();
        let alt_mm = r.i32();
        let gnss_vel_ned_mps = r.f();
        let gnss_acc = r.f();
        let [satellites, _, _, _] = r.take::<4>();
        Ok(Self {
            seq,
            t_us,
            flags,
            gyro_rps,
            accel_mps2,
            pressure_pa,
            temp_c,
            lat_1e7,
            lon_1e7,
            alt_mm,
            gnss_vel_ned_mps,
            gnss_acc,
            satellites,
            field_gauss: r.f(),
            truth_pos_ned_m: r.f(),
            truth_vel_ned_mps: r.f(),
            truth_att: r.f(),
        })
    }

    /// Whether measurement `f` is valid in this frame.
    #[must_use]
    pub const fn has(&self, f: u32) -> bool {
        self.flags & f != 0
    }
}

impl ActuatorFrame {
    /// Encodes.
    #[must_use]
    pub fn encode(&self) -> [u8; ACTUATOR_FRAME_LEN] {
        let mut b = [0u8; ACTUATOR_FRAME_LEN];
        let mut w = W { b: &mut b, i: 0 };
        put_header(&mut w, kind::ACTUATOR, self.seq, self.t_us);
        w.put(&[u8::from(self.armed), self.motor_count, self.servo_count, 0]);
        w.f(&self.motors);
        w.f(&self.servos);
        debug_assert_eq!(w.i, ACTUATOR_FRAME_LEN);
        b
    }

    /// Decodes. An error if the channel count exceeds the capacity or a command is not finite:
    /// the simulator must not apply an undefined command to a motor.
    ///
    /// # Errors
    ///
    /// If the length, header or a value is invalid.
    pub fn decode(b: &[u8]) -> Result<Self, Error> {
        if b.len() != ACTUATOR_FRAME_LEN {
            return Err(Error::BadLength);
        }
        let mut r = R { b, i: 0 };
        let (seq, t_us) = check_header(&mut r, kind::ACTUATOR)?;
        let armed = r.u8() != 0;
        let motor_count = r.u8();
        let servo_count = r.u8();
        let _ = r.u8();
        let motors: [f32; MAX_MOTORS] = r.f();
        let servos: [f32; MAX_SERVOS] = r.f();
        let finite = motors.iter().chain(&servos).all(|v| v.is_finite());
        if usize::from(motor_count) > MAX_MOTORS || usize::from(servo_count) > MAX_SERVOS || !finite
        {
            return Err(Error::BadValue);
        }
        Ok(Self {
            seq,
            t_us,
            armed,
            motor_count,
            servo_count,
            motors,
            servos,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_sensor() -> SensorFrame {
        SensorFrame {
            seq: 7,
            t_us: 1_234_567,
            flags: flag::IMU | flag::GNSS | flag::TRUTH,
            gyro_rps: [0.1, -0.2, 0.3],
            accel_mps2: [0.0, 0.0, -9.81],
            pressure_pa: 101_000.0,
            temp_c: 20.0,
            lat_1e7: 410_000_000,
            lon_1e7: -290_000_000,
            alt_mm: 150_000,
            gnss_vel_ned_mps: [1.0, 2.0, -0.5],
            gnss_acc: [0.5, 0.8, 0.1],
            satellites: 14,
            field_gauss: [0.2, 0.0, 0.4],
            truth_pos_ned_m: [1.0, 2.0, -3.0],
            truth_vel_ned_mps: [0.1, 0.2, 0.3],
            truth_att: [1.0, 0.0, 0.0, 0.0],
        }
    }

    #[test]
    fn sensor_frame_round_trips() {
        let f = sample_sensor();
        let b = f.encode();
        assert_eq!(b.len(), SENSOR_FRAME_LEN);
        assert_eq!(peek_kind(&b), Some(kind::SENSOR));
        assert_eq!(SensorFrame::decode(&b), Ok(f));
        assert!(f.has(flag::GNSS) && !f.has(flag::BARO));
    }

    #[test]
    fn actuator_frame_round_trips() {
        let mut f = ActuatorFrame {
            seq: 7,
            t_us: 1_234_567,
            armed: true,
            motor_count: 4,
            servo_count: 0,
            ..ActuatorFrame::default()
        };
        f.motors[..4].copy_from_slice(&[0.1, 0.2, 0.3, 0.4]);
        let b = f.encode();
        assert_eq!(peek_kind(&b), Some(kind::ACTUATOR));
        assert_eq!(ActuatorFrame::decode(&b), Ok(f));
    }

    #[test]
    fn foreign_and_corrupt_packets_are_rejected() {
        let mut b = sample_sensor().encode();
        assert_eq!(SensorFrame::decode(&b[..10]), Err(Error::BadLength));
        assert_eq!(ActuatorFrame::decode(&b), Err(Error::BadLength));
        b[4] = 9; // version
        assert_eq!(SensorFrame::decode(&b), Err(Error::BadVersion(9)));
        b[0] = 0;
        assert_eq!(SensorFrame::decode(&b), Err(Error::BadMagic));
        assert_eq!(peek_kind(&b), None);
    }

    #[test]
    fn a_non_finite_command_does_not_reach_the_motor() {
        let mut f = ActuatorFrame {
            motor_count: 4,
            ..ActuatorFrame::default()
        };
        f.motors[2] = f32::NAN;
        assert_eq!(ActuatorFrame::decode(&f.encode()), Err(Error::BadValue));
        let f = ActuatorFrame {
            motor_count: 13,
            ..ActuatorFrame::default()
        };
        assert_eq!(ActuatorFrame::decode(&f.encode()), Err(Error::BadValue));
    }
}
