// SPDX-License-Identifier: BSD-3-Clause
//! State and telemetry: heartbeat, mode, status, attitude, position, RC and outputs.

use crate::{Message, R, W};

msg!(
    /// SYS_STATUS (#1): sensor bits, load and the battery; the extension
    /// fields are not sent. Unknown values as the specification says:
    /// `voltage_battery` `u16::MAX`, `current_battery` -1,
    /// `battery_remaining` -1.
    SysStatus, id = 1, crc = 124, len = 31, {
        /// Sensors present (`MAV_SYS_STATUS_SENSOR` bits).
        onboard_control_sensors_present: u32,
        /// Sensors enabled.
        onboard_control_sensors_enabled: u32,
        /// Sensors healthy.
        onboard_control_sensors_health: u32,
        /// Main loop load, 0..1000 (per mille).
        load: u16,
        /// Battery voltage, mV (`u16::MAX`: unknown).
        voltage_battery: u16,
        /// Battery current, 10 mA (-1: not measured).
        current_battery: i16,
        /// Communication drop rate, 0.01 %.
        drop_rate_comm: u16,
        /// Communication errors.
        errors_comm: u16,
        /// Autopilot-specific error count 1.
        errors_count1: u16,
        /// Autopilot-specific error count 2.
        errors_count2: u16,
        /// Autopilot-specific error count 3.
        errors_count3: u16,
        /// Autopilot-specific error count 4.
        errors_count4: u16,
        /// Remaining battery, % (-1: not estimated).
        battery_remaining: i8,
    }
);

impl SysStatus {
    /// `MAV_SYS_STATUS_SENSOR_3D_GYRO`.
    pub const SENSOR_GYRO: u32 = 1 << 0;
    /// `MAV_SYS_STATUS_SENSOR_3D_ACCEL`.
    pub const SENSOR_ACCEL: u32 = 1 << 1;
    /// `MAV_SYS_STATUS_SENSOR_3D_MAG`.
    pub const SENSOR_MAG: u32 = 1 << 2;
    /// `MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE` (the barometer).
    pub const SENSOR_BARO: u32 = 1 << 3;
    /// `MAV_SYS_STATUS_SENSOR_GPS`.
    pub const SENSOR_GPS: u32 = 1 << 5;
    /// `MAV_SYS_STATUS_SENSOR_RC_RECEIVER`.
    pub const SENSOR_RC_RECEIVER: u32 = 1 << 16;
    /// `MAV_SYS_STATUS_AHRS`: the attitude estimate.
    pub const SENSOR_AHRS: u32 = 1 << 21;
    /// `MAV_SYS_STATUS_LOGGING`: the on-board log.
    pub const SENSOR_LOGGING: u32 = 1 << 24;
    /// `MAV_SYS_STATUS_SENSOR_BATTERY`.
    pub const SENSOR_BATTERY: u32 = 1 << 25;
    /// `MAV_SYS_STATUS_PREARM_CHECK`: healthy when an arm request would be
    /// accepted now (always healthy while armed, as the definition says).
    pub const SENSOR_PREARM_CHECK: u32 = 1 << 28;

    /// The same report with sensor `bit` set as `state` says: `None`
    /// clears it (not on this vehicle), `Some(healthy)` makes it present
    /// and enabled, and healthy or not.
    #[must_use]
    pub const fn with_sensor(mut self, bit: u32, state: Option<bool>) -> Self {
        self.onboard_control_sensors_present &= !bit;
        self.onboard_control_sensors_enabled &= !bit;
        self.onboard_control_sensors_health &= !bit;
        if let Some(healthy) = state {
            self.onboard_control_sensors_present |= bit;
            self.onboard_control_sensors_enabled |= bit;
            if healthy {
                self.onboard_control_sensors_health |= bit;
            }
        }
        self
    }

    /// The same report with the main loop load from a percentage (`None`:
    /// not measured yet, sent as 0); clamped to 0..=1000 per mille.
    #[must_use]
    pub fn with_load_percent(mut self, percent: Option<u32>) -> Self {
        self.load = percent.map_or(0, |p| {
            u16::try_from(p.saturating_mul(10).min(1000)).unwrap_or(1000)
        });
        self
    }

    /// Battery fields from a pack voltage and current (`None`: unknown or
    /// not measured), everything else zero; the remaining charge is not
    /// estimated (-1).
    #[must_use]
    pub fn battery(voltage_v: Option<f32>, current_a: Option<f32>) -> Self {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped to the field range"
        )]
        let mv = voltage_v
            .filter(|v| v.is_finite() && *v >= 0.0)
            .map_or(u16::MAX, |v| (v * 1000.0 + 0.5).min(65_534.0) as u16);
        #[allow(
            clippy::cast_possible_truncation,
            reason = "clamped to the field range"
        )]
        let ca = current_a
            .filter(|a| a.is_finite())
            .map_or(-1, |a| (a * 100.0 + 0.5).clamp(0.0, 32_767.0) as i16);
        let present = if mv != u16::MAX {
            Self::SENSOR_BATTERY
        } else {
            0
        };
        Self {
            onboard_control_sensors_present: present,
            onboard_control_sensors_enabled: present,
            onboard_control_sensors_health: present,
            voltage_battery: mv,
            current_battery: ca,
            battery_remaining: -1,
            ..Self::default()
        }
    }
}

msg!(
    /// SERVO_OUTPUT_RAW (#36): what goes to the sixteen outputs, us
    /// (1000 = stop/idle .. 2000 = full); outputs 9..16 are the extension
    /// fields (not in `CRC_EXTRA`).
    ServoOutputRaw, id = 36, crc = 222, len = 37, {
        /// Since boot, us (wraps).
        time_usec: u32,
        /// Output 1, us.
        servo1_raw: u16,
        /// Output 2, us.
        servo2_raw: u16,
        /// Output 3, us.
        servo3_raw: u16,
        /// Output 4, us.
        servo4_raw: u16,
        /// Output 5, us.
        servo5_raw: u16,
        /// Output 6, us.
        servo6_raw: u16,
        /// Output 7, us.
        servo7_raw: u16,
        /// Output 8, us.
        servo8_raw: u16,
        /// Output bank (0: outputs 1..16).
        port: u8,
        /// Output 9, us (extension).
        servo9_raw: u16,
        /// Output 10, us (extension).
        servo10_raw: u16,
        /// Output 11, us (extension).
        servo11_raw: u16,
        /// Output 12, us (extension).
        servo12_raw: u16,
        /// Output 13, us (extension).
        servo13_raw: u16,
        /// Output 14, us (extension).
        servo14_raw: u16,
        /// Output 15, us (extension).
        servo15_raw: u16,
        /// Output 16, us (extension).
        servo16_raw: u16,
    }
);

msg!(
    /// ESC_STATUS (#291): rpm, voltage and current of four ESCs from
    /// `index` on (the arrays of the definition, written element by
    /// element: the same bytes). Oxipilot fills the rpm from bidirectional
    /// DShot (ADR-0025) and sends voltage and current as 0 (not measured).
    EscStatus, id = 291, crc = 10, len = 57, {
        /// Since boot, us.
        time_usec: u64,
        /// Motor rpm, ESC `index` (mechanical, `MOT_POLES`).
        rpm0: i32,
        /// Motor rpm, ESC `index + 1`.
        rpm1: i32,
        /// Motor rpm, ESC `index + 2`.
        rpm2: i32,
        /// Motor rpm, ESC `index + 3`.
        rpm3: i32,
        /// Voltage, ESC `index`, V.
        voltage0: f32,
        /// Voltage, ESC `index + 1`, V.
        voltage1: f32,
        /// Voltage, ESC `index + 2`, V.
        voltage2: f32,
        /// Voltage, ESC `index + 3`, V.
        voltage3: f32,
        /// Current, ESC `index`, A.
        current0: f32,
        /// Current, ESC `index + 1`, A.
        current1: f32,
        /// Current, ESC `index + 2`, A.
        current2: f32,
        /// Current, ESC `index + 3`, A.
        current3: f32,
        /// The first ESC in this message.
        index: u8,
    }
);

msg!(
    @plain
    /// GPS_RAW_INT (#24): the GNSS receiver's own solution (not the
    /// estimate), with the accuracy extensions.
    GpsRawInt, id = 24, crc = 24, len = 52, {
        /// UTC (Unix epoch) when known, else since boot, us.
        time_usec: u64,
        /// Latitude, 1e-7 degree.
        lat: i32,
        /// Longitude, 1e-7 degree.
        lon: i32,
        /// Altitude above mean sea level, mm.
        alt: i32,
        /// Horizontal dilution of precision, 0.01 (`u16::MAX`: unknown).
        eph: u16,
        /// Vertical dilution of precision, 0.01 (`u16::MAX`: unknown).
        epv: u16,
        /// Ground speed, cm/s (`u16::MAX`: unknown).
        vel: u16,
        /// Course over ground, centidegrees 0..35999 (`u16::MAX`: unknown).
        cog: u16,
        /// `GPS_FIX_TYPE`: 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK
        /// float, 6 RTK fixed.
        fix_type: u8,
        /// Satellites used (`u8::MAX`: unknown).
        satellites_visible: u8,
        /// Extension: altitude above the WGS84 ellipsoid, mm.
        alt_ellipsoid: i32,
        /// Extension: horizontal position accuracy, mm.
        h_acc: u32,
        /// Extension: vertical position accuracy, mm.
        v_acc: u32,
        /// Extension: speed accuracy, mm/s.
        vel_acc: u32,
        /// Extension: heading accuracy, degE5 (0: none).
        hdg_acc: u32,
        /// Extension: yaw from a dual antenna, cdeg (0: none).
        yaw: u16,
    }
);

msg!(
    /// RC_CHANNELS (#65): the receiver's channels as the vehicle sees them.
    RcChannels, id = 65, crc = 118, len = 42, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Channel 1, us (`u16::MAX`: unused).
        chan1_raw: u16,
        /// Channel 2, us (`u16::MAX`: unused).
        chan2_raw: u16,
        /// Channel 3, us (`u16::MAX`: unused).
        chan3_raw: u16,
        /// Channel 4, us (`u16::MAX`: unused).
        chan4_raw: u16,
        /// Channel 5, us (`u16::MAX`: unused).
        chan5_raw: u16,
        /// Channel 6, us (`u16::MAX`: unused).
        chan6_raw: u16,
        /// Channel 7, us (`u16::MAX`: unused).
        chan7_raw: u16,
        /// Channel 8, us (`u16::MAX`: unused).
        chan8_raw: u16,
        /// Channel 9, us (`u16::MAX`: unused).
        chan9_raw: u16,
        /// Channel 10, us (`u16::MAX`: unused).
        chan10_raw: u16,
        /// Channel 11, us (`u16::MAX`: unused).
        chan11_raw: u16,
        /// Channel 12, us (`u16::MAX`: unused).
        chan12_raw: u16,
        /// Channel 13, us (`u16::MAX`: unused).
        chan13_raw: u16,
        /// Channel 14, us (`u16::MAX`: unused).
        chan14_raw: u16,
        /// Channel 15, us (`u16::MAX`: unused).
        chan15_raw: u16,
        /// Channel 16, us (`u16::MAX`: unused).
        chan16_raw: u16,
        /// Channel 17, us (`u16::MAX`: unused).
        chan17_raw: u16,
        /// Channel 18, us (`u16::MAX`: unused).
        chan18_raw: u16,
        /// Channels the receiver delivers (0: no RC).
        chancount: u8,
        /// Link quality 0..=254 (255: unknown).
        rssi: u8,
    }
);

msg!(
    /// HEARTBEAT (#0): vehicle type, mode, arm state; 1 Hz.
    Heartbeat, id = 0, crc = 50, len = 9, {
        /// Autopilot-specific mode (Oxipilot: the [`custom_mode`] mapping).
        custom_mode: u32,
        /// `MAV_TYPE` (2: quadrotor, 6: GCS).
        mav_type: u8,
        /// `MAV_AUTOPILOT` (0: generic).
        autopilot: u8,
        /// `MAV_MODE_FLAG` bits.
        base_mode: u8,
        /// `MAV_STATE`.
        system_status: u8,
        /// MAVLink version (3).
        mavlink_version: u8,
    }
);

msg!(
    /// SET_MODE (#11).
    SetMode, id = 11, crc = 89, len = 6, {
        /// Autopilot-specific mode.
        custom_mode: u32,
        /// Target system.
        target_system: u8,
        /// `MAV_MODE_FLAG` bits.
        base_mode: u8,
    }
);

msg!(
    /// ATTITUDE (#30): attitude (rad) and angular rate (rad/s), NED/FRD.
    Attitude, id = 30, crc = 39, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Roll, rad.
        roll: f32,
        /// Pitch, rad.
        pitch: f32,
        /// Yaw, rad.
        yaw: f32,
        /// Roll rate, rad/s.
        rollspeed: f32,
        /// Pitch rate, rad/s.
        pitchspeed: f32,
        /// Yaw rate, rad/s.
        yawspeed: f32,
    }
);

msg!(
    /// GLOBAL_POSITION_INT (#33): the estimated global position.
    GlobalPositionInt, id = 33, crc = 104, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// Latitude, 1e-7 degree.
        lat: i32,
        /// Longitude, 1e-7 degree.
        lon: i32,
        /// Altitude above mean sea level (the ellipsoid here), mm.
        alt: i32,
        /// Altitude relative to the takeoff point, mm.
        relative_alt: i32,
        /// North velocity, cm/s.
        vx: i16,
        /// East velocity, cm/s.
        vy: i16,
        /// Down velocity, cm/s.
        vz: i16,
        /// Heading, centidegrees (0..35999; 65535 if unknown).
        hdg: u16,
    }
);

msg!(
    /// LOCAL_POSITION_NED (#32): the estimated position and velocity in
    /// the local NED frame, relative to the estimator's origin. A value
    /// the estimate does not have is NaN (the board without GNSS knows
    /// its height, not where it is horizontally).
    LocalPositionNed, id = 32, crc = 185, len = 28, {
        /// Since boot, ms.
        time_boot_ms: u32,
        /// North, m.
        x: f32,
        /// East, m.
        y: f32,
        /// Down, m (minus the height above the origin).
        z: f32,
        /// North velocity, m/s.
        vx: f32,
        /// East velocity, m/s.
        vy: f32,
        /// Down velocity, m/s.
        vz: f32,
    }
);
