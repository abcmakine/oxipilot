// SPDX-License-Identifier: BSD-3-Clause
//! Commands: manual control, COMMAND_LONG/INT and their acknowledgement.

use crate::{Message, R, SetMode, W, cmd};

msg!(
    /// MANUAL_CONTROL (#69): the ground station joystick (extensions omitted).
    ManualControl, id = 69, crc = 243, len = 11, {
        /// Pitch (forward +), -1000..1000.
        x: i16,
        /// Roll (right +), -1000..1000.
        y: i16,
        /// Throttle, 0..1000.
        z: i16,
        /// Yaw (clockwise +), -1000..1000.
        r: i16,
        /// Buttons.
        buttons: u16,
        /// Target system.
        target: u8,
    }
);

impl ManualControl {
    /// The joystick as four RC channels (AETR, µs, 1000..2000): roll from
    /// `y`, pitch from `x` (forward = stick up), throttle from `z`
    /// (0..1000), yaw from `r` (clockwise). Out-of-range axes are clamped.
    /// An axis at `i16::MAX` is MAVLink's "this axis is invalid": it reads
    /// as the stick let go (centred; the throttle at the bottom), never as
    /// full deflection.
    #[must_use]
    pub fn sticks(&self) -> [u16; 4] {
        let ch = |v: i32| u16::try_from(v.clamp(1000, 2000)).unwrap_or(1500);
        let axis = |v: i16| if v == i16::MAX { 0 } else { i32::from(v) };
        [
            ch(1500 + axis(self.y) / 2),
            ch(1500 + axis(self.x) / 2),
            ch(1000 + axis(self.z)),
            ch(1500 + axis(self.r) / 2),
        ]
    }
}

msg!(
    /// COMMAND_LONG (#76).
    CommandLong, id = 76, crc = 152, len = 33, {
        /// Parameter 1.
        param1: f32,
        /// Parameter 2.
        param2: f32,
        /// Parameter 3.
        param3: f32,
        /// Parameter 4.
        param4: f32,
        /// Parameter 5.
        param5: f32,
        /// Parameter 6.
        param6: f32,
        /// Parameter 7.
        param7: f32,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Confirmation counter.
        confirmation: u8,
    }
);

msg!(
    /// COMMAND_INT (#75): a command whose position is integer latitude
    /// and longitude (`DO_REPOSITION` from a map).
    CommandInt, id = 75, crc = 158, len = 35, {
        /// Parameter 1.
        param1: f32,
        /// Parameter 2.
        param2: f32,
        /// Parameter 3.
        param3: f32,
        /// Parameter 4.
        param4: f32,
        /// Latitude, 1e-7 degree (`INT32_MAX`: not used).
        x: i32,
        /// Longitude, 1e-7 degree (`INT32_MAX`: not used).
        y: i32,
        /// Altitude, m, in `frame` (NaN: not used).
        z: f32,
        /// `MAV_CMD`.
        command: u16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// `MAV_FRAME` of `x`, `y`, `z`.
        frame: u8,
        /// Not used (0).
        current: u8,
        /// Not used (0).
        autocontinue: u8,
    }
);

impl CommandInt {
    /// The same command as a `COMMAND_LONG` (param5/6 the latitude and
    /// longitude in degrees, param7 the altitude), for the commands that
    /// take no position: one handler for both forms, as PX4 has.
    #[must_use]
    pub fn to_long(&self) -> CommandLong {
        #[allow(
            clippy::cast_precision_loss,
            reason = "a position command is decoded from the integers, not from these"
        )]
        let deg = |v: i32| v as f32 * 1e-7;
        CommandLong {
            param1: self.param1,
            param2: self.param2,
            param3: self.param3,
            param4: self.param4,
            param5: deg(self.x),
            param6: deg(self.y),
            param7: self.z,
            command: self.command,
            target_system: self.target_system,
            target_component: self.target_component,
            confirmation: 0,
        }
    }
}

msg!(
    /// COMMAND_ACK (#77) (extensions omitted).
    CommandAck, id = 77, crc = 143, len = 3, {
        /// The `MAV_CMD` being answered.
        command: u16,
        /// `MAV_RESULT`.
        result: u8,
    }
);

impl CommandLong {
    /// `SET_MODE` as the `COMMAND_LONG` `DO_SET_MODE` it means (param1
    /// `base_mode`, param2 `custom_mode`), so a vehicle has one mode
    /// handler for both (PX4 does the same). `custom_mode` values above
    /// 2^24 lose precision in the `f32`; no mode number is that large.
    #[must_use]
    pub fn from_set_mode(m: &SetMode) -> Self {
        #[allow(
            clippy::cast_precision_loss,
            reason = "mode numbers are small; a huge one stays out of range"
        )]
        let custom = m.custom_mode as f32;
        Self {
            param1: f32::from(m.base_mode),
            param2: custom,
            command: cmd::DO_SET_MODE,
            target_system: m.target_system,
            ..Self::default()
        }
    }
}
