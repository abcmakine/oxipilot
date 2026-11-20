// SPDX-License-Identifier: GPL-3.0-or-later
//! Parameter identifier and value.
//!
//! Parameters enter the core in `Inputs` and are written to the log (ADR-0006):
//! during replay the question "which gain value was in effect in that flight" must be
//! answerable with certainty. A parameter that changes mid-flight shows up in the log at exactly
//! that moment.

use crate::time::Timestamp;

/// Parameter identifier: fixed-length ASCII name.
///
/// The MAVLink parameter protocol uses a 16-byte name; adopting the same limit
/// brings QGroundControl compatibility for free. The name is not a `String` because
/// there is no allocation in the core.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct ParamId([u8; 16]);

impl ParamId {
    /// Builds from a byte array; a name longer than 16 bytes is truncated.
    #[must_use]
    pub const fn from_bytes(bytes: [u8; 16]) -> Self {
        Self(bytes)
    }

    /// Builds from an ASCII name. If longer than 16 characters it is truncated, if shorter it is
    /// padded with zeros.
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        let mut buf = [0u8; 16];
        let src = name.as_bytes();
        let n = if src.len() > 16 { 16 } else { src.len() };
        let mut i = 0;
        while i < n {
            buf[i] = src[i];
            i += 1;
        }
        Self(buf)
    }

    /// Raw bytes.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; 16] {
        &self.0
    }

    /// The name with zero padding stripped. `None` in the case of invalid UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.0[..end]).ok()
    }
}

/// Parameter value.
///
/// Type information is carried inside the value; the parameter table knows the expected
/// type of each identifier and a mismatch produces an event (no silent conversion: an
/// accidental rounding of a gain to an integer changes flight behaviour).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ParamValue {
    /// Boole.
    Bool(bool),
    /// Signed integer.
    I32(i32),
    /// Single-precision floating point. `f64` is not used in the core.
    F32(f32),
}

/// A parameter change.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ParamUpdate {
    /// The moment the change was applied.
    pub t: Timestamp,
    /// Which parameter.
    pub id: ParamId,
    /// New value.
    pub value: ParamValue,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_from_name_and_read_back() {
        let id = ParamId::from_name("INS_GYRO_FILT");
        assert_eq!(id.as_str(), Some("INS_GYRO_FILT"));
    }

    #[test]
    fn long_name_is_truncated_without_panic() {
        let id = ParamId::from_name("THIS_NAME_IS_LONGER_THAN_16_CHARS");
        assert_eq!(id.as_str().map(str::len), Some(16));
    }

    #[test]
    fn empty_name() {
        assert_eq!(ParamId::from_name("").as_str(), Some(""));
    }

    #[test]
    fn same_name_same_id() {
        assert_eq!(
            ParamId::from_name("MOT_SPIN_MIN"),
            ParamId::from_name("MOT_SPIN_MIN")
        );
        assert_ne!(
            ParamId::from_name("MOT_SPIN_MIN"),
            ParamId::from_name("MOT_SPIN_MAX")
        );
    }
}
