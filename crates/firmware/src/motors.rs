// SPDX-License-Identifier: GPL-3.0-or-later
//! Motor outputs: the one place that decides what goes to the ESCs.
//!
//! **Safety rules** (the board is powered through the ESCs, so with a
//! battery a wrong frame can spin a motor):
//! 1. A throttle frame goes out only while the core reports armed
//!    (`Outputs::is_armed`); every other case sends `0` (motor stop).
//! 2. The core starts disarmed and cannot arm without RC; until RC is
//!    handed to the core only `0` and beeps can go out.
//! 3. ESC commands (beeps) are sent only while disarmed, and only the
//!    beep commands 1..=5, which never turn a motor.
//! 4. While armed a non-finite or negative command becomes the lowest
//!    throttle value (the motor keeps idling, it is never a full-scale
//!    frame); the bench profile's cap (30 %) is applied by the core
//!    before this.
//!
//! Motor order and spin direction must be checked with props off before
//! the first arm (open item).

use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use core_types::Outputs;
use oxi_board::image::{BoardImage, NONE};
use oxi_drivers::esc::dshot::{self, Command};
use platform_embassy::dshot::{Dshot, MAX_MOTORS};
use platform_embassy::gpio::Pin;

/// Requested beep tone 1..=5 (0: none), set by the I/O task.
pub static BEEP_TONE: AtomicU8 = AtomicU8::new(0);
/// Frames of the beep still to send.
pub static BEEP_LEFT: AtomicU16 = AtomicU16::new(0);
/// Frames sent since boot (for telemetry: is the output alive).
pub static FRAMES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// One beep request lasts this many frames (ms at 1 kHz).
pub const BEEP_FRAMES: u16 = 50;

/// DShot outputs of the board.
pub struct Motors {
    out: Dshot,
}

impl Motors {
    /// From the image's motor group (DShot only); `None` without motors.
    pub fn from_image(b: &BoardImage) -> Option<Self> {
        // Filler for the fixed array; only the first `n` entries are used.
        let filler = Pin::from_code(0)?;
        let mut pins = [filler; MAX_MOTORS];
        let mut n = 0;
        let mut rate = 0;
        for o in b.outputs.iter().flatten().filter(|o| o.group == 0) {
            let r = match o.protocol {
                2 => 150_000,
                3 => 300_000,
                4 => 600_000,
                _ => continue,
            };
            if o.pin.pin == NONE || n == MAX_MOTORS {
                continue;
            }
            if let Some(p) = Pin::from_code(o.pin.pin) {
                pins[n] = p;
                n += 1;
                rate = r;
            }
        }
        (n > 0).then(|| Self {
            out: Dshot::new(&pins[..n], rate),
        })
    }

    /// Number of motors.
    pub const fn len(&self) -> usize {
        self.out.len()
    }

    /// Sends this step's frames. Called from the control interrupt after
    /// `step`; the decision itself is `dshot::esc_frames` (host-tested).
    pub fn update(&self, o: &Outputs) {
        let armed = o.is_armed();
        let beep = if armed || BEEP_LEFT.load(Ordering::Relaxed) == 0 {
            BEEP_LEFT.store(0, Ordering::Relaxed);
            None
        } else {
            let _ = BEEP_LEFT.fetch_sub(1, Ordering::Relaxed);
            match BEEP_TONE.load(Ordering::Relaxed) {
                1 => Some(Command::Beep1),
                2 => Some(Command::Beep2),
                3 => Some(Command::Beep3),
                4 => Some(Command::Beep4),
                5 => Some(Command::Beep5),
                _ => None,
            }
        };
        let mut frames = [0u16; MAX_MOTORS];
        let n = self.out.len();
        dshot::esc_frames(armed, &o.actuators.motors, beep, &mut frames[..n]);
        self.out.send(&frames[..n]);
        let _ = FRAMES.fetch_add(1, Ordering::Relaxed);
    }
}
