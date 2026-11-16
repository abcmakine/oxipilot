// SPDX-License-Identifier: GPL-3.0-or-later
//! Remote control (RC) input.

use crate::limits::MAX_RC_CHANNELS;
use crate::time::Timestamp;

/// Link quality indicators.
///
/// CRSF gives these directly; SBUS gives only the frame-lost/failsafe bits
/// and the missing fields stay `None`. Estimation and failsafe logic must be able to see the difference between `None` and
/// "bad": absence of data is not bad data.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct LinkQuality {
    /// Received signal strength indicator, dBm.
    pub rssi_dbm: Option<i16>,
    /// Link quality percentage 0..=100.
    pub lq_percent: Option<u8>,
    /// Failsafe reported by the transmitter.
    pub failsafe: bool,
    /// Lost-frame counter.
    pub lost_frames: u16,
}

/// An RC frame.
///
/// Channel values are in raw units (typically 988..2012 µs). Calibration,
/// inversion and dead-zone application are the core's job; the driver passes the raw data
/// on as it is. This way, in log replay the effect of a calibration change
/// can be measured over past flights.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RcInput {
    /// The moment the frame was received.
    pub t: Timestamp,
    /// Raw channel values.
    pub channels: [u16; MAX_RC_CHANNELS],
    /// Number of channels actually filled.
    pub channel_count: u8,
    /// Link quality.
    pub link: LinkQuality,
}

impl Default for RcInput {
    fn default() -> Self {
        Self {
            t: Timestamp::ZERO,
            channels: [0; MAX_RC_CHANNELS],
            channel_count: 0,
            link: LinkQuality::default(),
        }
    }
}

impl RcInput {
    /// Raw value of a channel. `None` if the channel does not exist.
    ///
    /// An out-of-bounds index produces `None`, not a panic: the RC frame comes from the
    /// outside world and outside data must not bring the core down.
    #[must_use]
    pub fn raw(&self, ch: usize) -> Option<u16> {
        if ch < self.channel_count as usize && ch < MAX_RC_CHANNELS {
            Some(self.channels[ch])
        } else {
            None
        }
    }

    /// Scales a channel to the `[-1, 1]` range (assumes a centre of 1500 µs).
    ///
    /// This is the default mapping used until the calibration parameters
    /// take effect; once the parameter table is ready, per-channel min/centre/max
    /// values will be used.
    #[must_use]
    pub fn normalized(&self, ch: usize) -> Option<f32> {
        let raw = f32::from(self.raw(ch)?);
        // With fixed bounds `clamp` cannot panic (a panic would only occur when
        // min > max); a raw RC value cannot be NaN because it comes from `u16`.
        Some(((raw - 1500.0) / 500.0).clamp(-1.0, 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input_frame() -> RcInput {
        let mut rc = RcInput::default();
        rc.channels[0] = 1500;
        rc.channels[1] = 2000;
        rc.channels[2] = 1000;
        rc.channels[3] = 2500; // out of range: must be clipped
        rc.channel_count = 4;
        rc
    }

    #[test]
    fn normalization_and_clipping() {
        let rc = input_frame();
        assert_eq!(rc.normalized(0), Some(0.0));
        assert_eq!(rc.normalized(1), Some(1.0));
        assert_eq!(rc.normalized(2), Some(-1.0));
        assert_eq!(rc.normalized(3), Some(1.0));
    }

    #[test]
    fn undefined_channel_does_not_panic() {
        let rc = input_frame();
        assert_eq!(rc.raw(9), None);
        assert_eq!(rc.normalized(9), None);
        assert_eq!(rc.raw(MAX_RC_CHANNELS + 5), None);
    }
}
