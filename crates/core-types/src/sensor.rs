// SPDX-License-Identifier: GPL-3.0-or-later
//! Sensor sample types.
//!
//! The abstraction is **at the measurement level**, not at the bus level. The core
//! consumes [`ImuSample`], not `SpiBus`:
//!
//! ```text
//! Real flight:  SPI  -> ICM42688 driver -> ImuSample -> core
//! SITL:         physics engine          -> ImuSample -> core
//! HIL:          UART (from the host)    -> ImuSample -> core (on the MCU)
//! ```
//!
//! If the abstraction stays at the bus level, a fake SPI device has to be simulated for HIL;
//! this is a known trap to be avoided.

use crate::time::Timestamp;
use crate::vec::Vec3;

/// Logical identity that tells apart several sensors of the same kind.
///
/// Corresponds to the `imu0`, `imu1` order in the board definition; not to the physical bus
/// address. This way, when a sensor is moved to another bus, log and
/// parameter compatibility is not broken.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorId(pub u8);

/// Inertial measurement unit sample.
///
/// It is in the body frame and **board rotation has been applied**: the rotation
/// correction is done in the driver layer, the core always sees the body frame.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuSample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which IMU.
    pub id: SensorId,
    /// Angular rate, body frame, radians/second.
    pub gyro_rps: Vec3,
    /// Specific force (proper acceleration), body frame, m/s².
    ///
    /// Gravity is **not subtracted**: for a still vehicle the magnitude of this vector
    /// is ~9.81. Subtracting gravity is the estimator's job.
    pub accel_mps2: Vec3,
    /// Sensor temperature (°C). Carried for temperature-dependent bias correction.
    pub temp_c: f32,
}

impl ImuSample {
    /// Whether the sample is healthy: all components finite and gyro in a plausible range.
    ///
    /// The threshold of 35 rad/s (~2000 °/s) is the typical MEMS gyro full-scale limit;
    /// a value above it means saturation or a bus error and must
    /// not enter the estimator.
    #[must_use]
    pub fn is_plausible(&self) -> bool {
        self.gyro_rps.is_finite()
            && self.accel_mps2.is_finite()
            && self.gyro_rps.max_abs() < 35.0
            && self.accel_mps2.max_abs() < 400.0
    }
}

/// Magnetometer sample.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MagSample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which magnetometer.
    pub id: SensorId,
    /// Magnetic field, body frame, Gauss.
    pub field_gauss: Vec3,
}

/// Barometer sample.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BaroSample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which barometer.
    pub id: SensorId,
    /// Absolute pressure, Pascal.
    pub pressure_pa: f32,
    /// Sensor temperature, °C.
    pub temp_c: f32,
}

/// GNSS solution type.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum GnssFixType {
    /// No solution.
    #[default]
    NoFix,
    /// 2D solution (height unreliable).
    Fix2d,
    /// 3D solution.
    Fix3d,
    /// Differential-corrected 3D.
    Dgps,
    /// RTK float.
    RtkFloat,
    /// RTK fixed.
    RtkFixed,
}

impl GnssFixType {
    /// Whether the horizontal position is usable.
    #[must_use]
    pub fn has_horizontal(self) -> bool {
        !matches!(self, Self::NoFix)
    }

    /// Whether the vertical position is usable.
    #[must_use]
    pub fn has_vertical(self) -> bool {
        !matches!(self, Self::NoFix | Self::Fix2d)
    }
}

/// GNSS position solution.
///
/// Coordinates are integer-scaled. The reason is the `f64` ban: 1e-7 degree
/// resolution is ~1.1 cm and `i32` covers the whole world, whereas `f32` gives only ~1 m resolution
/// for latitude/longitude, which is insufficient for position hold.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GnssFix {
    /// The moment the sample was taken (local monotonic time, not GNSS time).
    pub t: Timestamp,
    /// Which receiver.
    pub id: SensorId,
    /// Solution type.
    pub fix_type: GnssFixType,
    /// Latitude, 1e-7 degrees.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_1e7: i32,
    /// Height above the ellipsoid, millimetres.
    pub alt_mm: i32,
    /// Velocity in the NED frame, m/s.
    pub vel_ned_mps: Vec3,
    /// Horizontal position accuracy, metres.
    pub h_acc_m: f32,
    /// Vertical position accuracy, metres.
    pub v_acc_m: f32,
    /// Velocity accuracy, m/s.
    pub s_acc_mps: f32,
    /// Number of satellites used.
    pub satellites: u8,
    /// Microseconds since the UTC epoch. Needed for Remote ID and İHATTYS;
    /// the control loop does **not use** this field (it can jump).
    pub utc_us: u64,
}

/// Airspeed sample (for fixed-wing and VTOL).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AirspeedSample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which sensor.
    pub id: SensorId,
    /// Differential pressure, Pascal.
    pub diff_pressure_pa: f32,
    /// Sensor temperature, °C.
    pub temp_c: f32,
}

/// Range sensor sample (lidar, sonar; obstacle
/// detection on ground and sea vehicles, landing height on aircraft).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RangeSample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which sensor.
    pub id: SensorId,
    /// Measured distance, metres.
    pub distance_m: f32,
    /// Signal quality 0..=255; 0 means invalid.
    pub quality: u8,
    /// Measurement direction, unit vector in the body frame (for a downward-looking sensor
    /// `(0, 0, 1)`).
    pub direction_body: Vec3,
}

/// Battery monitor sample: the pack voltage, and the current when the
/// board has a current sensor.
///
/// The platform applies the divider scale (`BAT_V_SCALE`); the core sees
/// volts at the pack. A board without a voltage sensor sends none, and no
/// sample at all is not a low battery (USB power on the bench).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BatterySample {
    /// The moment the sample was taken.
    pub t: Timestamp,
    /// Which battery monitor.
    pub id: SensorId,
    /// Pack voltage, volts.
    pub voltage_v: f32,
    /// Current drawn from the pack, amperes; `None` without a current
    /// sensor.
    pub current_a: Option<f32>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(gyro: Vec3, accel: Vec3) -> ImuSample {
        ImuSample {
            t: Timestamp::ZERO,
            id: SensorId(0),
            gyro_rps: gyro,
            accel_mps2: accel,
            temp_c: 25.0,
        }
    }

    #[test]
    fn still_imu_is_plausible() {
        let s = sample(Vec3::ZERO, Vec3::new(0.0, 0.0, -9.81));
        assert!(s.is_plausible());
    }

    #[test]
    fn saturated_gyro_is_rejected() {
        let s = sample(Vec3::new(100.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -9.81));
        assert!(!s.is_plausible());
    }

    #[test]
    fn nan_is_rejected() {
        let s = sample(Vec3::ZERO, Vec3::new(f32::NAN, 0.0, 0.0));
        assert!(!s.is_plausible());
    }

    #[test]
    fn fix_type_capabilities() {
        assert!(!GnssFixType::NoFix.has_horizontal());
        assert!(GnssFixType::Fix2d.has_horizontal());
        assert!(!GnssFixType::Fix2d.has_vertical());
        assert!(GnssFixType::Fix3d.has_vertical());
        assert!(GnssFixType::RtkFixed.has_vertical());
    }
}
