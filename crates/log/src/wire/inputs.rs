// SPDX-License-Identifier: BSD-3-Clause
//! The step's inputs: sensor samples, RC, commands, Remote ID.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{
    AirspeedSample, BaroSample, BatterySample, GnssFix, ImuSample, LinkQuality, MagSample, Quat,
    RangeSample, RcInput, RemoteIdReport, StampedCommand, Vec3,
};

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
