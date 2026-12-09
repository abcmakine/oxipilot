// SPDX-License-Identifier: BSD-3-Clause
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
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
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
    /// At least one gyro axis read its full scale (HL1, ADR-0010 update):
    /// the sensor clipped, so the true rotation in this sample is unknown
    /// and was faster than `gyro_rps` says. Set by the driver, the only
    /// place that knows the range it configured: a clipped axis reads the
    /// full scale and never more (a ±2000 °/s part tops out at 1999.94 °/s),
    /// so no threshold on the converted value can see it.
    pub gyro_clipped: bool,
    /// At least one accelerometer axis read its full scale (HL2,
    /// ADR-0036): the specific force in this sample is larger than
    /// `accel_mps2` says (a hard touchdown above the sensor's range, a
    /// strong vibration). Set by the driver from the raw count, as
    /// [`Self::gyro_clipped`]. The estimator distrusts the accelerometer
    /// for this sample (PX4's EKF2 does the same with its per-axis clip
    /// flag) and the land detector does not take a vertical speed it
    /// produced as a take-off.
    pub accel_clipped: bool,
}

/// Largest gyro reading that can be a measurement, rad/s (±4000 °/s, the
/// widest full scale of MEMS gyros). Above it the value is a bus or scale
/// error, not a rotation. Not a clip threshold: that is the driver's
/// [`ImuSample::gyro_clipped`].
pub const GYRO_PLAUSIBLE_RPS: f32 = 4000.0 * core::f32::consts::PI / 180.0;

impl ImuSample {
    /// Whether the sample is healthy: all components finite, the gyro
    /// within [`GYRO_PLAUSIBLE_RPS`] and the accelerometer within 400 m/s².
    /// A clipped sample is healthy (the sensor works; the estimator handles
    /// the rotation it missed).
    #[must_use]
    pub fn is_plausible(&self) -> bool {
        self.gyro_rps.is_finite()
            && self.accel_mps2.is_finite()
            && self.gyro_rps.max_abs() < GYRO_PLAUSIBLE_RPS
            && self.accel_mps2.max_abs() < 400.0
    }
}

/// Magnetometer sample.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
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
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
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
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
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

/// Most ESC outputs an [`EscRpmSample`] carries.
pub const MAX_ESC_OUTPUTS: usize = 8;

/// The largest eRPM period an ESC can report, µs (12-bit value `0xFFF`:
/// mantissa 511, exponent 7); ESCs send it for a stopped motor.
pub const ESC_PERIOD_STOPPED_US: u16 = 511 << 7;

/// Motor speed reported by the ESCs over bidirectional DShot (B11): one
/// reply per output, as the ESC measured it.
///
/// The value kept is the ESC's own measurement, the time of one electrical
/// revolution in µs (`period_us`), not a derived rpm, so a replay sees
/// exactly what the ESC said; [`Self::erpm`] converts. Not used for
/// control yet: it is logged, shown and checked before arming
/// (`MOT_BIDIR`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EscRpmSample {
    /// When the replies were taken (the frame they answered).
    pub t: Timestamp,
    /// Outputs reported, board order, at most [`MAX_ESC_OUTPUTS`].
    pub n: u8,
    /// eRPM period per output, µs per electrical revolution; 0: no valid
    /// reply from that output this time; [`ESC_PERIOD_STOPPED_US`]: stopped.
    pub period_us: [u16; MAX_ESC_OUTPUTS],
}

impl EscRpmSample {
    /// Electrical rpm of output `k`: `None` without a valid reply (or past
    /// `n`), `Some(0)` for a stopped motor.
    #[must_use]
    pub fn erpm(&self, k: usize) -> Option<u32> {
        if k >= usize::from(self.n) {
            return None;
        }
        erpm_of_period(*self.period_us.get(k)?)
    }

    /// Whether every reported output gave a valid reply.
    #[must_use]
    pub fn all_valid(&self) -> bool {
        self.n > 0
            && self
                .period_us
                .iter()
                .take(usize::from(self.n))
                .all(|&p| p != 0)
    }
}

/// Electrical rpm from an eRPM period in µs: `None` for 0 (no reply),
/// `Some(0)` for the stopped value [`ESC_PERIOD_STOPPED_US`] or above.
#[must_use]
pub const fn erpm_of_period(period_us: u16) -> Option<u32> {
    match period_us {
        0 => None,
        p if p >= ESC_PERIOD_STOPPED_US => Some(0),
        p => Some(60_000_000 / p as u32),
    }
}

/// Mechanical rpm from electrical rpm for a motor with `poles` magnet
/// poles (pole pairs = `poles / 2`); 0 for fewer than two poles.
#[must_use]
pub const fn mechanical_rpm(erpm: u32, poles: u8) -> u32 {
    let pairs = poles as u32 / 2;
    if pairs == 0 { 0 } else { erpm / pairs }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_esc_period_converts_to_rpm_and_zero_is_no_reply() {
        assert_eq!(erpm_of_period(0), None);
        assert_eq!(erpm_of_period(ESC_PERIOD_STOPPED_US), Some(0));
        // 1000 us per electrical revolution: 60 000 erpm; 14 poles: 8571.
        assert_eq!(erpm_of_period(1000), Some(60_000));
        assert_eq!(mechanical_rpm(60_000, 14), 8571);
        assert_eq!(mechanical_rpm(60_000, 1), 0);
        let s = EscRpmSample {
            t: Timestamp::ZERO,
            n: 2,
            period_us: [1000, 0, 500, 0, 0, 0, 0, 0],
        };
        assert_eq!(s.erpm(0), Some(60_000));
        assert_eq!(s.erpm(1), None);
        // Past `n`: not reported, whatever the array holds.
        assert_eq!(s.erpm(2), None);
        assert!(!s.all_valid());
    }

    fn sample(gyro: Vec3, accel: Vec3) -> ImuSample {
        ImuSample {
            t: Timestamp::ZERO,
            id: SensorId(0),
            gyro_rps: gyro,
            accel_mps2: accel,
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }
    }

    #[test]
    fn a_rate_beyond_2000_dps_is_plausible_and_a_clip_is_still_healthy() {
        // A wider-range gyro may read 3000 deg/s; the core does not assume
        // the 2000 deg/s of today's drivers.
        let fast = sample(Vec3::new(52.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -9.81));
        assert!(fast.is_plausible());
        let clipped = ImuSample {
            gyro_clipped: true,
            ..sample(Vec3::new(34.9, 0.0, 0.0), Vec3::new(0.0, 0.0, -9.81))
        };
        assert!(clipped.is_plausible());
        let accel_clipped = ImuSample {
            accel_clipped: true,
            ..sample(Vec3::ZERO, Vec3::new(0.0, 0.0, -156.9))
        };
        assert!(accel_clipped.is_plausible());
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
