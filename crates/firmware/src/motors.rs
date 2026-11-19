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
//!    frame); the bench profile's cap (`BENCH_MOTOR_MAX`, 50 %) is applied by the core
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
//!
//! **Bidirectional DShot** (`MOT_BIDIR` 1, ADR-0025): the same frames,
//! decided by the same `dshot::esc_frames`, with the checksum inverted
//! (`oxi_drivers::esc::bdshot::to_bidirectional`) and sent inverted; the
//! ESCs' replies are decoded in `bdshot.rs`. With `MOT_BIDIR` 0 nothing
//! of it runs.
//!
//! **Brushed outputs** (board protocol `brushed`): the same rules, with
//! duty instead of frames and no ESC behind the pin, so 0 % duty is the
//! only safe state; the decision is `oxi_drivers::esc::brushed::duties`
//! (host-tested). Beeps, direction commands and ESC link sessions do not
//! exist there. While armed the duty is scaled for the pack voltage
//! (`brushed::battery_factor`, from the core's battery monitor), so a
//! command keeps its full-pack thrust as the pack drains. Which driver
//! runs is chosen by the image's protocol alone.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::params::{self, Params};
use core_types::Outputs;
use oxi_board::MotorProtocol;
use oxi_board::image::{BoardImage, NONE, protocol_code};
use oxi_drivers::esc::brushed;
use oxi_drivers::esc::dshot::{self, Command, Disarmed};
use platform_embassy::dshot::{Dshot, MAX_MOTORS};
use platform_embassy::gpio::Pin;
use platform_embassy::pwm::{PwmPin, TimerPwm, timer_clock_hz};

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

/// The motor outputs have ESCs behind them (DShot): beeps, direction
/// commands and ESC link sessions apply. False for brushed outputs.
pub static ESC_OUTPUTS: AtomicBool = AtomicBool::new(false);

/// One beep request lasts this long, ms ([`beep_frames`] at the loop rate).
const BEEP_MS: u32 = 50;

/// One beep request in frames: [`BEEP_MS`] of control steps (one frame a
/// step), 50 at 1 kHz.
pub fn beep_frames() -> u16 {
    u16::try_from(oxi_board::load::steps_in_ms(BEEP_MS, crate::loop_hz())).unwrap_or(u16::MAX)
}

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

/// Direction commands are sent in a burst of this many frames (a repeat
/// count the ESC protocol asks for, not a time)...
const DIRECTION_FRAMES: u32 = 10;
/// ...every this long while disarmed, ms (frames at the loop rate:
/// `Motors::direction_period`).
const DIRECTION_PERIOD_MS: u32 = 2_000;

/// Stops a running motor test.
pub fn stop_test() {
    TEST_OUTPUT.store(0, Ordering::SeqCst);
}

/// Starts or renews a motor test on `output` (1-based) at `permille`
/// until `until_ms`. The control interrupt can preempt this between any two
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

/// The output driver the board image's motor protocol calls for.
#[allow(
    clippy::large_enum_variant,
    reason = "one instance in the control state; no allocator to box it"
)]
enum Out {
    /// DShot frames to ESCs.
    Dshot(Dshot),
    /// Timer PWM duty straight to brushed motors.
    Brushed(TimerPwm),
}

/// Motor outputs of the board.
pub struct Motors {
    out: Out,
    /// Core motor index per output (`OUTn_FUNC`).
    map: [Option<usize>; MAX_MOTORS],
    /// The board file's frame position per output (`OUTn_FUNC` -1).
    board: [u8; params::OUTPUTS],
    /// `MOT_REV`.
    reversed: u8,
    /// The frame the core flies (`FRAME_TYPE` at boot; a change waits for
    /// the next boot on both sides).
    frame: core_vehicle::Frame,
    /// Disarmed frames since boot (direction burst timing).
    idle_frames: u32,
    /// Frames between direction bursts: [`DIRECTION_PERIOD_MS`] at the loop
    /// rate (2000 at 1 kHz).
    direction_period: u32,
}

/// The board file's frame position of each motor output in output order
/// (`[out.motor] positions`, image record 8; 0 where it gives none).
pub fn board_positions(b: &BoardImage) -> [u8; params::OUTPUTS] {
    let mut out = params::NO_BOARD_POSITIONS;
    for (slot, o) in out
        .iter_mut()
        .zip(b.outputs.iter().flatten().filter(|o| o.group == 0))
    {
        *slot = o.position;
    }
    out
}

impl Motors {
    /// From the image's motor group (DShot or brushed, as its protocol
    /// says) and the output roles of `table`; `None` without motors.
    pub fn from_image(b: &BoardImage, table: &Params) -> Option<Self> {
        let first = b.outputs.iter().flatten().find(|o| o.group == 0)?;
        let out = if first.protocol == protocol_code(MotorProtocol::Brushed) {
            crate::bdshot::not_dshot(table);
            Out::Brushed(Self::brushed_outputs(b)?)
        } else {
            let (mut d, rate) = Self::dshot_outputs(b)?;
            // `MOT_BIDIR` 1 and the image's capture: inverted frames and
            // the ESC replies; otherwise plain DShot, unchanged.
            crate::bdshot::setup(b, table, &mut d, rate);
            ESC_OUTPUTS.store(true, Ordering::Relaxed);
            Out::Dshot(d)
        };
        let mut m = Self {
            out,
            map: [None; MAX_MOTORS],
            board: board_positions(b),
            reversed: 0,
            idle_frames: 0,
            direction_period: oxi_board::load::steps_in_ms(DIRECTION_PERIOD_MS, crate::loop_hz()),
            frame: params::frame(table),
        };
        m.follow(table);
        Some(m)
    }

    /// The DShot outputs of the image's motor group and their bit rate;
    /// `None` without any.
    fn dshot_outputs(b: &BoardImage) -> Option<(Dshot, u32)> {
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
        Some((Dshot::new(&pins[..n], rate), rate))
    }

    /// The brushed outputs of the image's motor group, at 0 % duty; `None`
    /// without any, or when the timers cannot make the board's frequency.
    fn brushed_outputs(b: &BoardImage) -> Option<TimerPwm> {
        let none = PwmPin {
            pin: NONE,
            af: NONE,
            timer: 0,
            channel: 0,
        };
        let mut pins = [none; MAX_MOTORS];
        let mut hz = [0u32; MAX_MOTORS];
        let mut n = 0;
        // As for DShot: an output that cannot be driven ends the list.
        for o in b.outputs.iter().flatten().filter(|o| o.group == 0) {
            if o.protocol != protocol_code(MotorProtocol::Brushed)
                || o.pwm_hz == 0
                || o.pin.pin == NONE
                || n == MAX_MOTORS
            {
                break;
            }
            pins[n] = PwmPin {
                pin: o.pin.pin,
                af: o.pin.af,
                timer: o.timer,
                channel: o.channel,
            };
            hz[n] = o.pwm_hz;
            n += 1;
        }
        let used = pins.get(..n)?;
        if used.is_empty() {
            return None;
        }
        // One frequency per timer (boardlint checks it); the period follows
        // from that timer's clock.
        TimerPwm::new(used, |timer| {
            let k = used.iter().position(|p| p.timer == timer)?;
            let s = brushed::timer_setup(timer_clock_hz(timer)?, *hz.get(k)?)?;
            Some((s.psc, s.period))
        })
        .ok()
    }

    /// Takes the output roles and directions from `table`; a new direction
    /// starts a burst of direction commands at once.
    fn follow(&mut self, table: &Params) {
        let roles = params::motor_outputs(table, self.frame, &self.board);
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
        match &self.out {
            Out::Dshot(d) => d.len(),
            Out::Brushed(p) => p.len(),
        }
    }

    /// Sends this step's frames. Called from the control interrupt after
    /// `step`; the decision itself is `dshot::esc_frames` (host-tested).
    /// `throttle_up`: a live receiver has the throttle stick up.
    /// `table`: `OUTn_FUNC` and `MOT_REV` take effect at once while disarmed
    /// (the core only lets them change then), so the motor test shows a
    /// change before it is saved.
    ///
    /// `battery` is the core's battery monitor: brushed outputs scale their
    /// duty by its filtered voltage while armed
    /// (`oxi_drivers::esc::brushed::battery_factor`); DShot ignores it.
    ///
    /// Out of line (ADR-0026): the motor segment of the step is one
    /// function the `hotpath` gate can name, and the control interrupt's
    /// code does not change with the output drivers.
    #[inline(never)]
    pub fn update(
        &mut self,
        o: &Outputs,
        now_ms: u32,
        throttle_up: bool,
        table: &Params,
        battery: &core_autopilot::battery::Monitor,
    ) {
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
        let n = self.len().min(MAX_MOTORS);
        // Plain index loops in this per-step path (ADR-0026): their code
        // does not depend on other users of the iterator adapters.
        let mut k = 0;
        while k < n {
            motors[k] = self.map[k].map(|i| o.actuators.motors.get(i).copied().unwrap_or(0.0));
            k += 1;
        }
        let mut k = 0;
        while k < OUT_PERMILLE.len() {
            let slot = &OUT_PERMILLE[k];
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
            k += 1;
        }
        match &mut self.out {
            Out::Dshot(d) => {
                let mut frames = [0u16; MAX_MOTORS];
                dshot::esc_frames(armed, &motors[..n], disarmed, &mut frames[..n]);
                if d.is_bidirectional() {
                    oxi_drivers::esc::bdshot::to_bidirectional(&mut frames[..n]);
                }
                let spread = d.send(&frames[..n]);
                let _ = EDGE_SPREAD_MAX.fetch_max(spread, Ordering::Relaxed);
            }
            Out::Brushed(p) => {
                let mut duty = [0.0f32; MAX_MOTORS];
                brushed::duties(armed, &motors[..n], disarmed, &mut duty[..n]);
                if armed {
                    // A command means its full-pack thrust at any charge;
                    // the motor test is left as the operator set it.
                    let f = brushed::battery_factor(battery.cells(), battery.voltage_v());
                    brushed::compensate(&mut duty[..n], f);
                }
                let mut compare = [0u32; MAX_MOTORS];
                let mut k = 0;
                while k < n {
                    compare[k] = brushed::compare(duty[k], p.period(k));
                    k += 1;
                }
                p.set(&compare[..n]);
            }
        }
        let _ = FRAMES.fetch_add(1, Ordering::Relaxed);
    }

    /// What a disarmed step sends: motor test, beep, direction burst, stop.
    fn disarmed_action(&self, now_ms: u32, throttle_up: bool) -> Disarmed {
        let out = usize::from(TEST_OUTPUT.load(Ordering::SeqCst));
        if out != 0 {
            let ok = now_ms < TEST_UNTIL_MS.load(Ordering::Relaxed)
                && now_ms >= TEST_NOT_BEFORE_MS
                && !throttle_up
                && out <= self.len();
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
        if self.idle_frames % self.direction_period < DIRECTION_FRAMES {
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
