// SPDX-License-Identifier: BSD-3-Clause
//! Bidirectional DShot reply capture of the K3 family (ADR-0059): absent
//! until DShot itself (stage K5). The STM32 surface with no capture: the
//! family's `Dshot` refuses bidirectional mode, so no capture is ever
//! ready and no motor has a reply slot.

/// Samples a frame (as the STM32's; the firmware checks it against the
/// decoder's at compile time).
pub const CAPTURE_SAMPLES: usize = 256;

/// One port's capture resources from the board image (the STM32's form;
/// a board file of this family names none).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapturePort {
    /// GPIO port index.
    pub port: u8,
    /// Timer instance.
    pub timer: u8,
    /// `0`: update request; `1..=4`: compare channel request.
    pub request: u8,
    /// DMA controller.
    pub dma: u8,
    /// Stream.
    pub stream: u8,
    /// Request channel.
    pub channel: u8,
    /// Timer ticks between samples.
    pub ticks: u32,
}

/// Why bidirectional DShot could not start (the STM32's has more reasons:
/// non-exhaustive, so the firmware's match is the same on both).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum CaptureError {
    /// No capture on this family (stage K5).
    NoCapture,
}

/// A finished capture: none on this family.
pub enum Ready {}

impl Ready {
    /// The samples of port slot `slot`.
    #[must_use]
    pub fn port(&self, _slot: usize) -> &[u16] {
        match *self {}
    }
}

/// Gives the capture back (as the STM32's): there is none to give.
impl Drop for Ready {
    fn drop(&mut self) {
        match *self {}
    }
}

/// Frames not captured and captures cut short: none.
#[must_use]
pub fn stats() -> (u32, u32) {
    (0, 0)
}

/// Where motor output `k`'s replies are in a capture: nowhere.
#[must_use]
pub fn motor_slot(_k: usize) -> Option<(usize, u8)> {
    None
}

/// The oldest finished capture: none.
#[must_use]
pub fn take() -> Option<Ready> {
    None
}
