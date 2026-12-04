// SPDX-License-Identifier: BSD-3-Clause
//! Hardware in the loop's messages (ADR-0055 HL1), from `common.xml`: the
//! simulator's sensors in (`HIL_SENSOR`, `HIL_GPS`), the vehicle's
//! actuator commands out (`HIL_ACTUATOR_CONTROLS`).
//!
//! The types are always compiled; a [`crate::Parser`] validates their
//! frames only with the feature `hil` (the firmware turns it on in every
//! image from HL4; until then no image reads them). Whether a frame is
//! *taken* is the vehicle's decision, by the `SYS_HITL` parameter, not
//! this crate's. Wire order is the order below (fields by decreasing
//! element size, extensions last in definition order); `CRC_EXTRA` is
//! computed from it with [`crate::crc_extra`] and tested. Book:
//! `reference/mavlink.md`.

use crate::{Message, R, W};

/// Actuator channels one [`HilActuatorControls`] carries.
pub const HIL_CONTROLS: usize = 16;

/// `float controls[16]` of [`HilActuatorControls`].
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Controls16(pub [f32; HIL_CONTROLS]);

impl Controls16 {
    // Wire helpers used by `msg!` (same names as the integer methods).
    fn to_le_bytes(self) -> [u8; HIL_CONTROLS * 4] {
        let mut b = [0u8; HIL_CONTROLS * 4];
        for (d, v) in b.chunks_exact_mut(4).zip(self.0) {
            d.copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    fn from_le_bytes(b: [u8; HIL_CONTROLS * 4]) -> Self {
        let mut x = [0.0; HIL_CONTROLS];
        for (v, s) in x.iter_mut().zip(b.chunks_exact(4)) {
            *v = f32::from_le_bytes([s[0], s[1], s[2], s[3]]);
        }
        Self(x)
    }
}

msg!(
    /// HIL_ACTUATOR_CONTROLS (#93): the vehicle's motor and servo commands
    /// to the simulator, one per control step.
    HilActuatorControls, id = 93, crc = 47, len = 81, {
        /// The step's board time, µs.
        time_usec: u64,
        /// Flags (bit 0: lock-step; Oxipilot never sets it, ADR-0055 5.2).
        flags: u64,
        /// Commands, -1..1 (motors 0..1), in the mixer's output order.
        controls: Controls16,
        /// `MAV_MODE_FLAG` bits: `SAFETY_ARMED` says armed.
        mode: u8,
    }
);

/// `HIL_SENSOR.fields_updated` bits (`HIL_SENSOR_UPDATED_FLAGS`).
pub mod hil_sensor_updated {
    /// `xacc`, `yacc`, `zacc`.
    pub const ACCEL: u32 = 0b111;
    /// `xgyro`, `ygyro`, `zgyro`.
    pub const GYRO: u32 = 0b111 << 3;
    /// `xmag`, `ymag`, `zmag`.
    pub const MAG: u32 = 0b111 << 6;
    /// `abs_pressure`.
    pub const ABS_PRESSURE: u32 = 1 << 9;
    /// `diff_pressure`.
    pub const DIFF_PRESSURE: u32 = 1 << 10;
    /// `pressure_alt`.
    pub const PRESSURE_ALT: u32 = 1 << 11;
    /// `temperature`.
    pub const TEMPERATURE: u32 = 1 << 12;
    /// The simulation was reset: the receiver starts over.
    pub const RESET: u32 = 1 << 31;
}

msg!(
    /// HIL_SENSOR (#107): the simulated IMU, magnetometer and barometer,
    /// body frame (FRD); `fields_updated` says which fields are new.
    HilSensor, id = 107, crc = 108, len = 65, {
        /// The board time the sample belongs to, µs.
        time_usec: u64,
        /// Specific force X, m/s².
        xacc: f32,
        /// Specific force Y, m/s².
        yacc: f32,
        /// Specific force Z, m/s².
        zacc: f32,
        /// Body rate about X, rad/s.
        xgyro: f32,
        /// Body rate about Y, rad/s.
        ygyro: f32,
        /// Body rate about Z, rad/s.
        zgyro: f32,
        /// Magnetic field X, gauss.
        xmag: f32,
        /// Magnetic field Y, gauss.
        ymag: f32,
        /// Magnetic field Z, gauss.
        zmag: f32,
        /// Absolute pressure, hPa.
        abs_pressure: f32,
        /// Differential pressure (airspeed), hPa.
        diff_pressure: f32,
        /// Altitude from the pressure, m.
        pressure_alt: f32,
        /// Temperature, °C.
        temperature: f32,
        /// Fields updated since the last message ([`hil_sensor_updated`]).
        fields_updated: u32,
        /// Extension: sensor instance (0: the first).
        id: u8,
    }
);

msg!(
    /// HIL_GPS (#113): the simulated GNSS fix.
    HilGps, id = 113, crc = 124, len = 39, {
        /// The board time the fix belongs to, µs.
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
        /// Velocity north, cm/s.
        vn: i16,
        /// Velocity east, cm/s.
        ve: i16,
        /// Velocity down, cm/s.
        vd: i16,
        /// Course over ground, centidegrees 0..35999 (`u16::MAX`: unknown).
        cog: u16,
        /// 0-1: no fix, 2: 2D, 3: 3D.
        fix_type: u8,
        /// Satellites visible (`u8::MAX`: unknown).
        satellites_visible: u8,
        /// Extension: receiver instance (0: the first).
        id: u8,
        /// Extension: yaw from a dual antenna, cdeg (0: none, 36000: north).
        yaw: u16,
    }
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Endpoint, HEADER_LEN, MAX_FRAME_LEN, Parser, STX_V2, crc, crc_accumulate, crc_extra, encode,
    };

    const SIM: Endpoint = Endpoint {
        sysid: 1,
        compid: 1,
    };

    #[test]
    fn the_crc_extras_and_lengths_come_from_common_xml() {
        // Fields in wire order with the C types and names of common.xml;
        // extensions are not part of CRC_EXTRA but are part of LEN.
        let act = [
            ("uint64_t", "time_usec", 0),
            ("uint64_t", "flags", 0),
            ("float", "controls", 16),
            ("uint8_t", "mode", 0),
        ];
        assert_eq!(
            crc_extra("HIL_ACTUATOR_CONTROLS", &act),
            HilActuatorControls::CRC_EXTRA
        );
        assert_eq!(
            (HilActuatorControls::ID, HilActuatorControls::LEN),
            (93, 81)
        );
        let mut sen = [("float", "", 0); 15];
        let names = [
            "xacc",
            "yacc",
            "zacc",
            "xgyro",
            "ygyro",
            "zgyro",
            "xmag",
            "ymag",
            "zmag",
            "abs_pressure",
            "diff_pressure",
            "pressure_alt",
            "temperature",
        ];
        sen[0] = ("uint64_t", "time_usec", 0);
        for (s, n) in sen[1..14].iter_mut().zip(names) {
            *s = ("float", n, 0);
        }
        sen[14] = ("uint32_t", "fields_updated", 0);
        assert_eq!(crc_extra("HIL_SENSOR", &sen), HilSensor::CRC_EXTRA);
        assert_eq!((HilSensor::ID, HilSensor::LEN), (107, 64 + 1));
        let gps = [
            ("uint64_t", "time_usec", 0),
            ("int32_t", "lat", 0),
            ("int32_t", "lon", 0),
            ("int32_t", "alt", 0),
            ("uint16_t", "eph", 0),
            ("uint16_t", "epv", 0),
            ("uint16_t", "vel", 0),
            ("int16_t", "vn", 0),
            ("int16_t", "ve", 0),
            ("int16_t", "vd", 0),
            ("uint16_t", "cog", 0),
            ("uint8_t", "fix_type", 0),
            ("uint8_t", "satellites_visible", 0),
        ];
        assert_eq!(crc_extra("HIL_GPS", &gps), HilGps::CRC_EXTRA);
        assert_eq!((HilGps::ID, HilGps::LEN), (113, 36 + 3));
    }

    /// A frame laid out by hand from the specification: header, payload at
    /// the offsets common.xml gives, CRC over bytes 1.. plus CRC_EXTRA.
    fn hand_frame(id: u8, crc_x: u8, payload: &[u8]) -> ([u8; MAX_FRAME_LEN], usize) {
        let mut f = [0u8; MAX_FRAME_LEN];
        let n = payload.len();
        f[..HEADER_LEN].copy_from_slice(&[
            STX_V2,
            u8::try_from(n).unwrap_or(u8::MAX),
            0,
            0,
            7,
            1,
            1,
            id,
            0,
            0,
        ]);
        f[HEADER_LEN..HEADER_LEN + n].copy_from_slice(payload);
        let c = crc_accumulate(crc_x, crc(&f[1..HEADER_LEN + n]));
        f[HEADER_LEN + n..HEADER_LEN + n + 2].copy_from_slice(&c.to_le_bytes());
        (f, HEADER_LEN + n + 2)
    }

    #[test]
    fn actuator_controls_match_a_frame_laid_out_by_hand() {
        let mut c = [0.0f32; HIL_CONTROLS];
        c[0] = 0.5;
        c[3] = -1.0;
        let m = HilActuatorControls {
            time_usec: 0x0102_0304_0506_0708,
            flags: 0,
            controls: Controls16(c),
            mode: 128,
        };
        let mut p = [0u8; 81];
        p[0..8].copy_from_slice(&[0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01]);
        // flags 8..16 zero; controls[0] = 0.5 at 16, controls[3] = -1.0 at 28.
        p[16..20].copy_from_slice(&[0x00, 0x00, 0x00, 0x3F]);
        p[28..32].copy_from_slice(&[0x00, 0x00, 0x80, 0xBF]);
        p[80] = 128;
        let (want, n) = hand_frame(93, 47, &p);
        let mut got = [0u8; MAX_FRAME_LEN];
        assert_eq!(encode(&m, 7, SIM, &mut got), n);
        assert_eq!(&got[..n], &want[..n]);
    }

    #[test]
    fn hil_sensor_matches_a_frame_laid_out_by_hand_and_drops_trailing_zeros() {
        let m = HilSensor {
            time_usec: 1_000_000,
            zacc: -9.81,
            abs_pressure: 1013.25,
            fields_updated: hil_sensor_updated::ACCEL
                | hil_sensor_updated::ABS_PRESSURE
                | hil_sensor_updated::RESET,
            ..HilSensor::default()
        };
        let mut p = [0u8; 64];
        p[0..8].copy_from_slice(&1_000_000u64.to_le_bytes());
        p[16..20].copy_from_slice(&(-9.81f32).to_le_bytes());
        p[44..48].copy_from_slice(&1013.25f32.to_le_bytes());
        p[60..64].copy_from_slice(&0x8000_0207u32.to_le_bytes());
        // `id` 0 is a trailing zero: the frame carries 64 bytes, not 65.
        let (want, n) = hand_frame(107, 108, &p);
        let mut got = [0u8; MAX_FRAME_LEN];
        assert_eq!(encode(&m, 7, SIM, &mut got), n);
        assert_eq!(&got[..n], &want[..n]);
    }

    #[test]
    fn hil_gps_puts_its_fields_and_extensions_where_the_specification_does() {
        let m = HilGps {
            time_usec: 5,
            lat: 410_082_000,
            lon: 289_784_000,
            alt: 82_300,
            eph: 100,
            epv: 150,
            vel: 250,
            vn: -120,
            ve: 200,
            vd: 10,
            cog: 12_100,
            fix_type: 3,
            satellites_visible: 12,
            id: 1,
            yaw: 9000,
        };
        let mut p = [0u8; 39];
        p[0..8].copy_from_slice(&5u64.to_le_bytes());
        p[8..12].copy_from_slice(&410_082_000i32.to_le_bytes());
        p[12..16].copy_from_slice(&289_784_000i32.to_le_bytes());
        p[16..20].copy_from_slice(&82_300i32.to_le_bytes());
        p[20..22].copy_from_slice(&100u16.to_le_bytes());
        p[22..24].copy_from_slice(&150u16.to_le_bytes());
        p[24..26].copy_from_slice(&250u16.to_le_bytes());
        p[26..28].copy_from_slice(&(-120i16).to_le_bytes());
        p[28..30].copy_from_slice(&200i16.to_le_bytes());
        p[30..32].copy_from_slice(&10i16.to_le_bytes());
        p[32..34].copy_from_slice(&12_100u16.to_le_bytes());
        p[34] = 3;
        p[35] = 12;
        p[36] = 1;
        p[37..39].copy_from_slice(&9000u16.to_le_bytes());
        let (want, n) = hand_frame(113, 124, &p);
        let mut got = [0u8; MAX_FRAME_LEN];
        assert_eq!(encode(&m, 7, SIM, &mut got), n);
        assert_eq!(&got[..n], &want[..n]);
        // A sender without the extensions: they read as zero.
        let short = HilGps::read(&p[..36]);
        assert_eq!((short.id, short.yaw, short.lat), (0, 0, 410_082_000));
    }

    fn parse_one(bytes: &[u8]) -> Option<crate::Frame> {
        let mut parser = Parser::new();
        let mut out = None;
        for &b in bytes {
            if let Some(f) = parser.push(b) {
                out = Some(f);
            }
        }
        out
    }

    #[cfg(feature = "hil")]
    #[test]
    fn with_the_feature_the_parser_reads_all_three_back() {
        let mut b = [0u8; MAX_FRAME_LEN];
        let s = HilSensor {
            time_usec: 42,
            xgyro: 0.25,
            fields_updated: hil_sensor_updated::GYRO,
            ..HilSensor::default()
        };
        let n = encode(&s, 0, SIM, &mut b);
        assert_eq!(
            parse_one(&b[..n]).and_then(|f| f.parse::<HilSensor>()),
            Some(s)
        );
        let g = HilGps {
            time_usec: 43,
            lat: -1,
            fix_type: 3,
            yaw: 36_000,
            ..HilGps::default()
        };
        let n = encode(&g, 1, SIM, &mut b);
        assert_eq!(
            parse_one(&b[..n]).and_then(|f| f.parse::<HilGps>()),
            Some(g)
        );
        let mut c = [0.0f32; HIL_CONTROLS];
        c[15] = 1.0;
        let a = HilActuatorControls {
            time_usec: 44,
            flags: 0,
            controls: Controls16(c),
            mode: 0,
        };
        let n = encode(&a, 2, SIM, &mut b);
        assert_eq!(
            parse_one(&b[..n]).and_then(|f| f.parse::<HilActuatorControls>()),
            Some(a)
        );
    }

    #[cfg(not(feature = "hil"))]
    #[test]
    fn without_the_feature_a_hil_frame_is_an_unknown_message_and_is_dropped() {
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(&HilSensor::default(), 0, SIM, &mut b);
        assert!(parse_one(&b[..n]).is_none());
        assert_eq!(crate::known_crc_extra(HilSensor::ID), None);
    }
}
