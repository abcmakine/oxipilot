// SPDX-License-Identifier: BSD-3-Clause
//! Conversion from the simulation's sensor readings to the core's types.

use core_types::{
    BaroSample, GnssFix, GnssFixType, ImuSample, MagSample, SensorId, Timestamp, Vec3,
};
use sim_physics::V3;
use sim_sensors::{BaroReading, GnssReading, ImuReading, MagReading};

fn v3(v: V3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

pub(crate) fn to_imu(r: ImuReading) -> ImuSample {
    ImuSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        gyro_rps: v3(r.gyro_rps),
        accel_mps2: v3(r.accel_mps2),
        temp_c: r.temp_c,
        gyro_clipped: false,
        accel_clipped: false,
    }
}

pub(crate) fn to_baro(r: BaroReading) -> BaroSample {
    BaroSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        pressure_pa: r.pressure_pa,
        temp_c: r.temp_c,
    }
}

pub(crate) fn to_gnss(r: GnssReading) -> GnssFix {
    GnssFix {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: r.lat_1e7,
        lon_1e7: r.lon_1e7,
        alt_mm: r.alt_mm,
        vel_ned_mps: v3(r.vel_ned_mps),
        h_acc_m: r.h_acc_m,
        v_acc_m: r.v_acc_m,
        s_acc_mps: r.s_acc_mps,
        satellites: r.satellites,
        // There is no UTC in the simulation; the scenario will supply it once Remote ID tests exist.
        utc_us: 0,
    }
}

pub(crate) fn to_mag(r: MagReading) -> MagSample {
    MagSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        field_gauss: v3(r.field_gauss),
    }
}
