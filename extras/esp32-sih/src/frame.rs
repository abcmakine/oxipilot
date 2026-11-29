// SPDX-License-Identifier: BSD-3-Clause
//! The two messages between the plant (sensor models and physics) and the
//! pilot (the core): plain types, so that they can cross cores on an
//! `oxi-bus` `Smp` topic (ADR-0031). Every step `k` the plant sends the
//! sensor readings of step `k` and the pilot answers with the motor
//! commands of step `k`.

use oxi_plain::Plain;
use sim_physics::V3;
use sim_sensors::Readings;

/// An IMU reading.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct Imu {
    /// Time, µs.
    pub t_us: u64,
    /// Angular rate, rad/s.
    pub gyro_rps: [f32; 3],
    /// Specific force, m/s².
    pub accel_mps2: [f32; 3],
    /// Temperature, °C.
    pub temp_c: f32,
}

/// A barometer reading.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct Baro {
    /// Time, µs.
    pub t_us: u64,
    /// Pressure, Pa.
    pub pressure_pa: f32,
    /// Temperature, °C.
    pub temp_c: f32,
}

/// A GNSS reading.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct Gnss {
    /// Time, µs.
    pub t_us: u64,
    /// Latitude, 1e-7 degrees.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degrees.
    pub lon_1e7: i32,
    /// Height above sea level, mm.
    pub alt_mm: i32,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: [f32; 3],
    /// Horizontal accuracy, m.
    pub h_acc_m: f32,
    /// Vertical accuracy, m.
    pub v_acc_m: f32,
    /// Speed accuracy, m/s.
    pub s_acc_mps: f32,
    /// Satellites.
    pub satellites: u8,
}

/// A magnetometer reading.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct Mag {
    /// Time, µs.
    pub t_us: u64,
    /// Field, Gauss.
    pub field_gauss: [f32; 3],
}

/// The plant's readings of step `k`.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct SensorFrame {
    /// Step index.
    pub k: u32,
    /// IMU, when it sampled.
    pub imu: Option<Imu>,
    /// Barometer, when it sampled.
    pub baro: Option<Baro>,
    /// GNSS, when it sampled.
    pub gnss: Option<Gnss>,
    /// Magnetometer, when it sampled.
    pub mag: Option<Mag>,
}

/// The pilot's motor commands of step `k`.
#[derive(Clone, Copy, Debug, PartialEq, Plain)]
pub struct MotorFrame {
    /// Step index.
    pub k: u32,
    /// Commands, 0..1, for up to eight motors.
    pub motors: [f32; 8],
    /// When the pilot sent it, µs of the target's clock (timing only).
    pub sent_us: u64,
}

const fn a(v: V3) -> [f32; 3] {
    [v.x, v.y, v.z]
}

impl SensorFrame {
    /// The frame of step `k` from the sensor models' readings.
    #[must_use]
    pub fn new(k: u32, r: &Readings) -> Self {
        Self {
            k,
            imu: r.imu.map(|s| Imu {
                t_us: s.t_us,
                gyro_rps: a(s.gyro_rps),
                accel_mps2: a(s.accel_mps2),
                temp_c: s.temp_c,
            }),
            baro: r.baro.map(|s| Baro {
                t_us: s.t_us,
                pressure_pa: s.pressure_pa,
                temp_c: s.temp_c,
            }),
            gnss: r.gnss.map(|s| Gnss {
                t_us: s.t_us,
                lat_1e7: s.lat_1e7,
                lon_1e7: s.lon_1e7,
                alt_mm: s.alt_mm,
                vel_ned_mps: a(s.vel_ned_mps),
                h_acc_m: s.h_acc_m,
                v_acc_m: s.v_acc_m,
                s_acc_mps: s.s_acc_mps,
                satellites: s.satellites,
            }),
            mag: r.mag.map(|s| Mag {
                t_us: s.t_us,
                field_gauss: a(s.field_gauss),
            }),
        }
    }
}
