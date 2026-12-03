// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door's companion messages (ADR-0054 section 9, stage
//! NNc), Oxipilot's own dialect: the observation vector out to a
//! companion computer, its result back.
//!
//! The ids are outside `common.xml`, `ardupilotmega.xml` and the dialects
//! it includes (uAvionix, icarous, loweheiser, cubepilot, csAirLink); a
//! ground station that does not know them skips them. Wire order is the
//! order below (fields by decreasing element size, as MAVLink orders
//! them); `CRC_EXTRA` is computed from it with [`crate::crc_extra`] and
//! tested. Book: `reference/mavlink.md`.

use crate::{Message, R, W};

/// Observation values one [`OxiNnSnapshot`] carries: as many `f32` as fit
/// in 255 bytes after its other fields.
pub const SNAPSHOT_X: usize = 59;
/// Outputs one [`OxiNnResult`] carries (`NN_OUT_MAX`).
pub const RESULT_Y: usize = 8;

/// `float x[59]` of a snapshot.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SnapshotX(pub [f32; SNAPSHOT_X]);

impl Default for SnapshotX {
    fn default() -> Self {
        Self([0.0; SNAPSHOT_X])
    }
}

impl SnapshotX {
    // Wire helpers used by `msg!` (same names as the integer methods).
    fn to_le_bytes(self) -> [u8; SNAPSHOT_X * 4] {
        let mut b = [0u8; SNAPSHOT_X * 4];
        for (d, v) in b.chunks_exact_mut(4).zip(self.0) {
            d.copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    fn from_le_bytes(b: [u8; SNAPSHOT_X * 4]) -> Self {
        let mut x = [0.0; SNAPSHOT_X];
        for (v, s) in x.iter_mut().zip(b.chunks_exact(4)) {
            *v = f32::from_le_bytes([s[0], s[1], s[2], s[3]]);
        }
        Self(x)
    }
}

/// `float y[8]` of a result.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ResultY(pub [f32; RESULT_Y]);

impl ResultY {
    fn to_le_bytes(self) -> [u8; RESULT_Y * 4] {
        let mut b = [0u8; RESULT_Y * 4];
        for (d, v) in b.chunks_exact_mut(4).zip(self.0) {
            d.copy_from_slice(&v.to_le_bytes());
        }
        b
    }
    fn from_le_bytes(b: [u8; RESULT_Y * 4]) -> Self {
        let mut y = [0.0; RESULT_Y];
        for (v, s) in y.iter_mut().zip(b.chunks_exact(4)) {
            *v = f32::from_le_bytes([s[0], s[1], s[2], s[3]]);
        }
        Self(y)
    }
}

msg!(
    /// OXI_NN_SNAPSHOT (#54600): the step's observation vector for a
    /// companion (`NnSnapshot`), at `NN_TX_HZ` while `NN_ENABLE` is 1.
    /// `x` holds the first `len` signals (at most 59) in the schema's
    /// order, raw SI units; an unknown one is NaN.
    OxiNnSnapshot, id = 54600, crc = 153, len = 255, {
        /// The step's time, µs since boot.
        t_us: u64,
        /// The step counter (wrapping): a result names it back.
        seq: u32,
        /// State and validity bits (`snapshot_flags`).
        flags: u32,
        /// The signals.
        x: SnapshotX,
        /// The signal table's version.
        schema: u16,
        /// Signals used in `x`.
        len: u8,
    }
);

msg!(
    /// OXI_NN_RESULT (#54601): a companion's result for one port
    /// (`NnResult`); the vehicle publishes it as result instance 1.
    OxiNnResult, id = 54601, crc = 235, len = 43, {
        /// The `seq` of the snapshot it was computed from.
        seq: u32,
        /// The model's hash (the port's `NN_<PORT>_HASH`, as bits).
        model_hash: u32,
        /// The outputs, SI units, in the port's order.
        y: ResultY,
        /// The port (0 monitor, 1 rate feedforward, 2 rate set-point
        /// residual, 3 acceleration residual, 4 hover thrust).
        port: u8,
        /// Outputs used in `y` (the port's own length).
        len: u8,
        /// Inputs outside the model's training range (0: none).
        ood: u8,
    }
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Endpoint, MAX_FRAME_LEN, Parser, crc_extra, encode};

    #[test]
    fn the_crc_extras_come_from_the_field_lists() {
        let snap = [
            ("uint64_t", "t_us", 0),
            ("uint32_t", "seq", 0),
            ("uint32_t", "flags", 0),
            ("float", "x", 59),
            ("uint16_t", "schema", 0),
            ("uint8_t", "len", 0),
        ];
        assert_eq!(
            crc_extra("OXI_NN_SNAPSHOT", &snap),
            OxiNnSnapshot::CRC_EXTRA
        );
        let res = [
            ("uint32_t", "seq", 0),
            ("uint32_t", "model_hash", 0),
            ("float", "y", 8),
            ("uint8_t", "port", 0),
            ("uint8_t", "len", 0),
            ("uint8_t", "ood", 0),
        ];
        assert_eq!(crc_extra("OXI_NN_RESULT", &res), OxiNnResult::CRC_EXTRA);
        assert_eq!(OxiNnSnapshot::LEN, 8 + 4 + 4 + 4 * SNAPSHOT_X + 2 + 1);
        assert_eq!(OxiNnResult::LEN, 4 + 4 + 4 * RESULT_Y + 3);
    }

    #[test]
    fn both_messages_survive_the_wire() {
        let from = Endpoint {
            sysid: 1,
            compid: 1,
        };
        let mut x = [f32::NAN; SNAPSHOT_X];
        x[0] = 1.5;
        x[36] = -2.25;
        let s = OxiNnSnapshot {
            t_us: 123_456_789,
            seq: 42,
            flags: 0x0100_0003,
            x: SnapshotX(x),
            schema: 1,
            len: 37,
        };
        let r = OxiNnResult {
            seq: 42,
            model_hash: 0xAD6C_A29B,
            y: ResultY([0.5, -0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            port: 0,
            len: 1,
            ood: 0,
        };
        let mut buf = [0u8; MAX_FRAME_LEN];
        let mut p = Parser::new();
        let n = encode(&s, 0, from, &mut buf);
        let f = buf[..n]
            .iter()
            .find_map(|&b| p.push(b))
            .unwrap_or_else(|| panic!("a snapshot frame"));
        let got: OxiNnSnapshot = f.parse().unwrap_or_else(|| panic!("parses"));
        assert_eq!(
            (got.t_us, got.seq, got.flags, got.schema, got.len),
            (123_456_789, 42, 0x0100_0003, 1, 37)
        );
        assert_eq!(got.x.0[0], 1.5);
        assert_eq!(got.x.0[36], -2.25);
        assert!(got.x.0[1].is_nan());
        let n = encode(&r, 1, from, &mut buf);
        let f = buf[..n]
            .iter()
            .find_map(|&b| p.push(b))
            .unwrap_or_else(|| panic!("a result frame"));
        assert_eq!(f.parse::<OxiNnResult>(), Some(r));
    }
}
