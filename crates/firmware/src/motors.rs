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
//! 5. The motor test (ADR-0015) is the one exception to rule 1: one
//!    output, while disarmed, not in the first 10 s after boot, for at
//!    most 3 s per command, stopped by arming, by the throttle stick up,
//!    or by the USB link going away. The ground station repeats the
//!    command while its button is held, so a lost link ends the test
//!    within the command's own timeout.
//!
//! Which core motor each output drives is `OUTn_FUNC` (the core checks
//! that every position has one output before it arms); spin direction is
//! `MOT_REV`, sent as DShot commands every 2 s while disarmed because the
//! ESCs are often powered after the flight controller.

use core::sync::atomic::{AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::params::{self, Params};
use core_types::Outputs;
use oxi_board::image::{BoardImage, NONE};
use oxi_drivers::esc::dshot::{self, Command, Disarmed};
use platform_embassy::dshot::{Dshot, MAX_MOTORS};
use platform_embassy::gpio::Pin;

/// Requested beep tone 1..=5 (0: none), set by the I/O task.
pub static BEEP_TONE: AtomicU8 = AtomicU8::new(0);
/// Frames of the beep still to send.
pub static BEEP_LEFT: AtomicU16 = AtomicU16::new(0);
/// Frames sent since boot (for telemetry: is the output alive).
pub static FRAMES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Largest spread of edge lateness in one frame since boot, CPU cycles: a
/// few when the waveform is nominal (`Dshot::send`).
pub static EDGE_SPREAD_MAX: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// What each output was last given, per mille of full throttle (0: stop),
/// for telemetry (`SERVO_OUTPUT_RAW`): the value after the output map, the
/// bench cap and the motor test, as the ESC gets it.
pub static OUT_PERMILLE: [AtomicU16; MAX_MOTORS] = [const { AtomicU16::new(0) }; MAX_MOTORS];

/// Board-image pin code of each output (0xFF: none), for the ESC link
/// session (`escid`), which takes the pins over while DShot is stopped.
pub static PINS: [AtomicU8; MAX_MOTORS] = [const { AtomicU8::new(NONE) }; MAX_MOTORS];

/// One beep request lasts this many frames (ms at 1 kHz).
pub const BEEP_FRAMES: u16 = 50;

/// Motor test: output + 1 (0: none), set by the command handler.
pub static TEST_OUTPUT: AtomicU8 = AtomicU8::new(0);
/// Motor test throttle, per mille.
pub static TEST_PERMILLE: AtomicU16 = AtomicU16::new(0);
/// Motor test end, ms since boot.
pub static TEST_UNTIL_MS: AtomicU32 = AtomicU32::new(0);
/// A motor test command lasts at most this long.
pub const TEST_MAX_MS: u32 = 3_000;
/// No motor test before this long after boot (ESCs initialising).
pub const TEST_NOT_BEFORE_MS: u32 = 10_000;

/// Direction commands are sent in a burst of this many frames...
const DIRECTION_FRAMES: u32 = 10;
/// ...every this many frames (2 s at 1 kHz) while disarmed.
const DIRECTION_PERIOD: u32 = 2_000;

/// Stops a running motor test.
pub fn stop_test() {
    TEST_OUTPUT.store(0, Ordering::SeqCst);
}

/// Starts or renews a motor test on `output` (1-based) at `permille`
/// until `until_ms`. The 1 kHz interrupt can preempt this between any two
/// stores, so the test is invalidated first and published last: the
/// interrupt sees either no test (the safe side: stop for one frame at
/// most) or the complete new one, never a new deadline or throttle on the
/// old output.
pub fn start_test(output: u8, permille: u16, until_ms: u32) {
    TEST_OUTPUT.store(0, Ordering::SeqCst);
    TEST_PERMILLE.store(permille, Ordering::SeqCst);
    TEST_UNTIL_MS.store(until_ms, Ordering::SeqCst);
    TEST_OUTPUT.store(output, Ordering::SeqCst);
}

/// DShot outputs of the board.
pub struct Motors {
    out: Dshot,
    /// Core motor index per output (`OUTn_FUNC`).
    map: [Option<usize>; MAX_MOTORS],
    /// `MOT_REV`.
    reversed: u8,
    /// The frame the core flies (`FRAME_TYPE` at boot; a change waits for
    /// the next boot on both sides).
    frame: core_vehicle::Frame,
    /// Disarmed frames since boot (direction burst timing).
    idle_frames: u32,
}

impl Motors {
    /// From the image's motor group (DShot only) and the output roles of
    /// `table`; `None` without motors.
    pub fn from_image(b: &BoardImage, table: &Params) -> Option<Self> {
        // Filler for the fixed array; only the first `n` entries are used.
        let filler = Pin::from_code(0)?;
        let mut pins = [filler; MAX_MOTORS];
        let mut n = 0;
        let mut rate = 0;
        // Output k must stay the board file's motor k + 1 (`OUTn_FUNC`,
        // `MOT_REV` bit, motor test index), so an output that cannot be
        // driven ends the list instead of being skipped: the outputs after
        // it stay silent rather than shifting down one place.
        for o in b.outputs.iter().flatten().filter(|o| o.group == 0) {
            let r = match o.protocol {
                2 => 150_000,
                3 => 300_000,
                4 => 600_000,
                _ => break,
            };
            if o.pin.pin == NONE || n == MAX_MOTORS {
                break;
            }
            let Some(p) = Pin::from_code(o.pin.pin) else {
                break;
            };
            pins[n] = p;
            if let Some(slot) = PINS.get(n) {
                slot.store(o.pin.pin, Ordering::Relaxed);
            }
            n += 1;
            rate = r;
        }
        if n == 0 {
            return None;
        }
        let mut m = Self {
            out: Dshot::new(&pins[..n], rate),
            map: [None; MAX_MOTORS],
            reversed: 0,
            idle_frames: 0,
            frame: params::frame(table),
        };
        m.follow(table);
        Some(m)
    }

    /// Takes the output roles and directions from `table`; a new direction
    /// starts a burst of direction commands at once.
    fn follow(&mut self, table: &Params) {
        let roles = params::motor_outputs(table, self.frame);
        for (slot, role) in self.map.iter_mut().zip(roles) {
            *slot = role;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "0..=255"
        )]
        let reversed = table.i32(params::MOT_REV).clamp(0, 255) as u8;
        if reversed != self.reversed {
            self.reversed = reversed;
            self.idle_frames = 0;
        }
    }

    /// Number of motors.
    pub const fn len(&self) -> usize {
        self.out.len()
    }

    /// Sends this step's frames. Called from the control interrupt after
    /// `step`; the decision itself is `dshot::esc_frames` (host-tested).
    /// `throttle_up`: a live receiver has the throttle stick up.
    /// `table`: `OUTn_FUNC` and `MOT_REV` take effect at once while disarmed
    /// (the core only lets them change then), so the motor test shows a
    /// change before it is saved.
    pub fn update(&mut self, o: &Outputs, now_ms: u32, throttle_up: bool, table: &Params) {
        let armed = o.is_armed();
        if !armed {
            self.follow(table);
        }
        let disarmed = if armed {
            stop_test();
            BEEP_LEFT.store(0, Ordering::Relaxed);
            self.idle_frames = 0;
            Disarmed::Stop
        } else {
            self.idle_frames = self.idle_frames.wrapping_add(1);
            self.disarmed_action(now_ms, throttle_up)
        };
        let mut motors = [None; MAX_MOTORS];
        let n = self.out.len();
        for (k, m) in motors.iter_mut().enumerate().take(n) {
            *m = self.map[k].map(|i| o.actuators.motors.get(i).copied().unwrap_or(0.0));
        }
        for (k, slot) in OUT_PERMILLE.iter().enumerate() {
            let v = match (armed, disarmed) {
                (true, _) => motors.get(k).copied().flatten().unwrap_or(0.0),
                (false, Disarmed::Test { output, throttle }) if output == k => throttle,
                _ => 0.0,
            };
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "clamped 0..=1000"
            )]
            slot.store(
                (if v.is_finite() {
                    v.clamp(0.0, 1.0)
                } else {
                    0.0
                } * 1000.0) as u16,
                Ordering::Relaxed,
            );
        }
        let mut frames = [0u16; MAX_MOTORS];
        dshot::esc_frames(armed, &motors[..n], disarmed, &mut frames[..n]);
        let spread = self.out.send(&frames[..n]);
        let _ = EDGE_SPREAD_MAX.fetch_max(spread, Ordering::Relaxed);
        let _ = FRAMES.fetch_add(1, Ordering::Relaxed);
    }

    /// What a disarmed step sends: motor test, beep, direction burst, stop.
    fn disarmed_action(&self, now_ms: u32, throttle_up: bool) -> Disarmed {
        let out = usize::from(TEST_OUTPUT.load(Ordering::SeqCst));
        if out != 0 {
            let ok = now_ms < TEST_UNTIL_MS.load(Ordering::Relaxed)
                && now_ms >= TEST_NOT_BEFORE_MS
                && !throttle_up
                && out <= self.out.len();
            if ok {
                return Disarmed::Test {
                    output: out - 1,
                    throttle: f32::from(TEST_PERMILLE.load(Ordering::Relaxed)) / 1000.0,
                };
            }
            stop_test();
        }
        if BEEP_LEFT.load(Ordering::Relaxed) > 0 {
            let _ = BEEP_LEFT.fetch_sub(1, Ordering::Relaxed);
            let tone = match BEEP_TONE.load(Ordering::Relaxed) {
                1 => Command::Beep1,
                2 => Command::Beep2,
                3 => Command::Beep3,
                4 => Command::Beep4,
                _ => Command::Beep5,
            };
            return Disarmed::Beep(tone);
        }
        if self.idle_frames % DIRECTION_PERIOD < DIRECTION_FRAMES {
            return Disarmed::Direction(self.reversed);
        }
        Disarmed::Stop
    }
}

/// `SERVO_OUTPUT_RAW` of the outputs (1000 us + per mille).
pub fn output_message() -> oxi_mavlink::ServoOutputRaw {
    let us = |k: usize| 1000 + OUT_PERMILLE.get(k).map_or(0, |a| a.load(Ordering::Relaxed));
    #[allow(clippy::cast_possible_truncation, reason = "wraps by design")]
    let t = embassy_time::Instant::now().as_micros() as u32;
    oxi_mavlink::ServoOutputRaw {
        time_usec: t,
        servo1_raw: us(0),
        servo2_raw: us(1),
        servo3_raw: us(2),
        servo4_raw: us(3),
        servo5_raw: us(4),
        servo6_raw: us(5),
        servo7_raw: us(6),
        servo8_raw: us(7),
        port: 0,
    }
}
