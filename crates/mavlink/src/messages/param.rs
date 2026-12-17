// SPDX-License-Identifier: BSD-3-Clause
//! The parameter protocol's messages.

use crate::{Message, R, W};

/// A fixed 16-byte, NUL-padded name (`char[16]`, e.g. `param_id`).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Name16(pub [u8; 16]);

impl Name16 {
    /// From an ASCII name; longer names are cut at 16 bytes.
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        let mut b = [0u8; 16];
        for (d, s) in b.iter_mut().zip(name.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The name without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(16);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    // Wire helpers used by `msg!` (same names as the integer methods).
    const fn to_le_bytes(self) -> [u8; 16] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 16]) -> Self {
        Self(b)
    }
}

msg!(
    /// PARAM_REQUEST_READ (#20): one parameter by name or index.
    ParamRequestRead, id = 20, crc = 214, len = 20, {
        /// Index, or -1 to use `param_id`.
        param_index: i16,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Name.
        param_id: Name16,
    }
);

msg!(
    /// PARAM_REQUEST_LIST (#21): all parameters.
    ParamRequestList, id = 21, crc = 159, len = 2, {
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
    }
);

msg!(
    /// PARAM_VALUE (#22): one parameter, sent on request or after a change.
    ParamValue, id = 22, crc = 220, len = 25, {
        /// Value (see [`param_type`] for integer encoding).
        param_value: f32,
        /// Number of parameters.
        param_count: u16,
        /// Index of this parameter.
        param_index: u16,
        /// Name.
        param_id: Name16,
        /// `MAV_PARAM_TYPE`.
        param_type: u8,
    }
);

msg!(
    /// PARAM_SET (#23): request to change a parameter; answered with
    /// PARAM_VALUE carrying the value now in effect.
    ParamSet, id = 23, crc = 168, len = 23, {
        /// Requested value.
        param_value: f32,
        /// Target system.
        target_system: u8,
        /// Target component.
        target_component: u8,
        /// Name.
        param_id: Name16,
        /// `MAV_PARAM_TYPE`.
        param_type: u8,
    }
);
