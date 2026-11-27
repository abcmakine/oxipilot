// SPDX-License-Identifier: BSD-3-Clause
//! The output stage (ADR-0048 AO2): the one place that decides what goes
//! to the output pins. The module keeps its name (it drives motors first).
//!
//! **Safety rules** (the board is powered through the ESCs, so with a
//! battery a wrong frame can spin a motor):
//! 1. A throttle frame goes out only while the core reports armed
//!    (`Outputs::is_armed`); every other case sends `0` (motor stop), a
//!    PWM output its disarmed pulse (1000 us), a brushed one 0 % duty.
//! 2. The core starts disarmed and cannot arm without RC; until RC is
//!    handed to the core only `0` and beeps can go out.
//! 3. ESC commands (beeps) are sent only while disarmed, and only the
//!    beep commands 1..=5, which never turn a motor.
//! 4. While armed a non-finite or negative command becomes the lowest
//!    throttle value (the motor keeps idling, it is never a full-scale
//!    frame); the bench profile's cap (`BENCH_MOTOR_MAX`, 50 %) is applied by the core
//!    before this. An output without a motor gets its disarmed value.
//!
//! 5. The motor test (ADR-0015) is the one exception to rule 1: one
//!    output, while disarmed, not in the first 10 s after boot, for at
//!    most 3 s per command, stopped by arming, by the throttle stick up,
//!    or by the USB link going away. The ground station repeats the
//!    command while its button is held, so a lost link ends the test
//!    within the command's own timeout.
//!
//! **The table** (ADR-0048 3.2), resolved once at boot from the board
//! image (`oxi_drivers::esc::plan`, host-tested): per output OUTn (image
//! order: motor pins, then servo pins) the driver it is on, one DShot
//! instance (one bit rate) and one timer-PWM instance (brushed duty and
//! PWM / OneShot125 pulses, `oxi_drivers::esc::pulse`), and which core
//! motor it drives (`OUTn_FUNC`; the core checks that every position has
//! one output before it arms). Each step is one plain index loop over the
//! table, then each driver's write. Spin direction is `MOT_REV` (a bit per
//! output), sent as DShot commands every 2 s while disarmed because the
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
//! command keeps its full-pack thrust as the pack drains.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::params::{self, Params};
use core_types::Outputs;
use oxi_board::MotorProtocol;
use oxi_board::image::{BoardImage, NONE, protocol_code};
use oxi_drivers::esc::brushed;
use oxi_drivers::esc::dshot::{self, Command, Disarmed};
use oxi_drivers::esc::plan::{self, Drive, Slot};
use oxi_drivers::esc::pulse;
use platform_embassy::dshot::{Dshot, MAX_MOTORS};
use platform_embassy::gpio::Pin;
use platform_embassy::pwm::{self as pwm_out, PwmPin, TimerPwm, timer_clock_hz};

/// Outputs of the table (`OUT1` .. `OUT16`).
const OUTPUTS: usize = params::OUTPUTS;
/// Outputs on the timer-PWM instance.
const PWM_MAX: usize = pwm_out::MAX_OUTPUTS;

/// Requested beep tone 1..=5 (0: none), set by the I/O task.
pub static BEEP_TONE: AtomicU8 = AtomicU8::new(0);
/// Frames of the beep still to send.
pub static BEEP_LEFT: AtomicU16 = AtomicU16::new(0);
/// Frames sent since boot (for telemetry: is the output alive).
pub static FRAMES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Largest spread of edge lateness in one frame since boot, CPU cycles: a
/// few when the waveform is nominal (`Dshot::send`).
pub static EDGE_SPREAD_MAX: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// What each output was last given, per mille of full throttle (0: stop
/// or the disarmed pulse), for telemetry (`SERVO_OUTPUT_RAW`): the value
/// after the output map, the bench cap and the motor test.
pub static OUT_PERMILLE: [AtomicU16; OUTPUTS] = [const { AtomicU16::new(0) }; OUTPUTS];

/// Board-image pin code of each DShot output, in the DShot instance's
/// order (0xFF: none), for the ESC link session (`escid`), which takes the
/// pins over while DShot is stopped.
pub static PINS: [AtomicU8; MAX_MOTORS] = [const { AtomicU8::new(NONE) }; MAX_MOTORS];

/// Some outputs have ESCs behind them (DShot): beeps, direction commands
/// and ESC link sessions apply. False without DShot outputs.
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

/// The output stage of the board.
pub struct Motors {
    /// The DShot outputs (one bit rate).
    dshot: Option<Dshot>,
    /// The brushed, PWM and OneShot125 outputs.
    pwm: Option<TimerPwm>,
    /// Per output, its driver and place there.
    slots: [Slot; OUTPUTS],
    /// Per timer-PWM place: a brushed output (duty) rather than a pulse.
    brushed: [bool; PWM_MAX],
    /// Per DShot place: its output (for `MOT_REV`).
    dshot_out: [u8; MAX_MOTORS],
    /// Places used on each driver.
    n_dshot: usize,
    n_pwm: usize,
    /// One past the last driven output.
    len: usize,
    /// Core motor index per output (`OUTn_FUNC`).
    map: [Option<usize>; OUTPUTS],
    /// The board file's function per output (`OUTn_FUNC` -1).
    board: [u16; OUTPUTS],
    /// `MOT_REV` (a bit per output).
    reversed: u8,
    /// `MOT_REV` in the DShot instance's order.
    dshot_reversed: u8,
    /// The frame the core flies (`FRAME_TYPE` at boot; a change waits for
    /// the next boot on both sides).
    frame: core_vehicle::Frame,
    /// Disarmed frames since boot (direction burst timing).
    idle_frames: u32,
    /// Frames between direction bursts: [`DIRECTION_PERIOD_MS`] at the loop
    /// rate (2000 at 1 kHz).
    direction_period: u32,
}

/// The board file's default function of each output in output order
/// (`Config::board_functions`, ADR-0048 3.1): a motor pin's `[out.motor]
/// positions` entry (image record 8; 0 where it gives none, the frame's
/// default), a servo pin servo *k* (code 33 + k - 1).
pub fn board_functions(b: &BoardImage) -> [u16; OUTPUTS] {
    let mut out = params::NO_BOARD_FUNCTIONS;
    let mut servo = 0;
    for (slot, o) in out.iter_mut().zip(b.outputs.iter().flatten()) {
        *slot = if o.group == 0 {
            u16::from(o.position)
        } else {
            servo += 1;
            params::board_function_of_servo(servo - 1)
        };
    }
    out
}

/// How the image says output `o` is driven.
fn drive_of(o: &oxi_board::image::Output) -> Drive {
    if o.pin.pin == NONE {
        return Drive::None;
    }
    match o.protocol {
        2 => Drive::Dshot(150_000),
        3 => Drive::Dshot(300_000),
        4 => Drive::Dshot(600_000),
        p if p == protocol_code(MotorProtocol::Brushed) => {
            if o.pwm_hz == 0 {
                Drive::None
            } else {
                Drive::Brushed
            }
        }
        p if p == protocol_code(MotorProtocol::Pwm) => Drive::Pulse { oneshot: false },
        p if p == protocol_code(MotorProtocol::Oneshot125) => Drive::Pulse { oneshot: true },
        _ => Drive::None,
    }
}

impl Motors {
    /// From the image's outputs and the output functions of `table`;
    /// `None` without any output that can be driven.
    pub fn from_image(b: &BoardImage, table: &Params) -> Option<Self> {
        let outputs = || b.outputs.iter().flatten();
        let mut drives = [Drive::None; OUTPUTS];
        for (d, o) in drives.iter_mut().zip(outputs()) {
            *d = drive_of(o);
        }
        let mut p: plan::Plan<OUTPUTS> = plan::plan(&drives, MAX_MOTORS, PWM_MAX);

        // DShot: the pins in the instance's order.
        let filler = Pin::from_code(0)?;
        let mut dpins = [filler; MAX_MOTORS];
        let mut dshot_out = [0u8; MAX_MOTORS];
        // Timer PWM: pins, their kind and frequency.
        let none = PwmPin {
            pin: NONE,
            af: NONE,
            timer: 0,
            channel: 0,
        };
        let mut ppins = [none; PWM_MAX];
        let mut brushed_at = [false; PWM_MAX];
        let mut setup = [(0u8, 0u32, 0u32); PWM_MAX]; // (timer, tick, rate)
        for (k, o) in outputs().enumerate().take(OUTPUTS) {
            match p.slots[k] {
                Slot::Dshot(s) => {
                    let s = usize::from(s);
                    let Some(pin) = Pin::from_code(o.pin.pin) else {
                        p.slots[k] = Slot::None;
                        continue;
                    };
                    dpins[s] = pin;
                    dshot_out[s] = u8::try_from(k).unwrap_or(u8::MAX);
                    if let Some(slot) = PINS.get(s) {
                        slot.store(o.pin.pin, Ordering::Relaxed);
                    }
                }
                Slot::Pwm(s) => {
                    let s = usize::from(s);
                    ppins[s] = PwmPin {
                        pin: o.pin.pin,
                        af: o.pin.af,
                        timer: o.timer,
                        channel: o.channel,
                    };
                    setup[s] = match drives[k] {
                        Drive::Brushed => {
                            brushed_at[s] = true;
                            (o.timer, 0, o.pwm_hz)
                        }
                        Drive::Pulse { oneshot: true } => {
                            (o.timer, pulse::ONESHOT_TICK_HZ, pulse::ONESHOT_HZ)
                        }
                        _ => (
                            o.timer,
                            pulse::PWM_TICK_HZ,
                            if o.pwm_hz == 0 {
                                pulse::DEFAULT_PWM_HZ
                            } else {
                                o.pwm_hz
                            },
                        ),
                    };
                }
                Slot::None => {}
            }
        }

        let dshot = if p.dshot > 0 {
            let mut d = Dshot::new(&dpins[..p.dshot], p.dshot_rate);
            // `MOT_BIDIR` 1 and the image's capture: inverted frames and
            // the ESC replies; otherwise plain DShot, unchanged.
            crate::bdshot::setup(b, table, &mut d, p.dshot_rate);
            ESC_OUTPUTS.store(true, Ordering::Relaxed);
            Some(d)
        } else {
            crate::bdshot::not_dshot(table);
            None
        };
        // One frequency per timer (boardlint checks it); the period follows
        // from that timer's clock and the output's kind.
        let pwm = if p.pwm > 0 {
            let used = &ppins[..p.pwm];
            TimerPwm::new(used, |timer| {
                let k = used.iter().position(|q| q.timer == timer)?;
                let (_, tick, rate) = *setup.get(k)?;
                let clk = timer_clock_hz(timer)?;
                if tick == 0 {
                    let s = brushed::timer_setup(clk, rate)?;
                    Some((s.psc, s.period))
                } else {
                    let s = pulse::timer_setup(clk, tick, rate)?;
                    Some((s.psc, s.period))
                }
            })
            .ok()
        } else {
            None
        };
        if pwm.is_none() {
            // The timers could not make their frequencies: those outputs
            // stay as reset left them, nothing else moves.
            for s in &mut p.slots {
                if matches!(s, Slot::Pwm(_)) {
                    *s = Slot::None;
                }
            }
        }
        let len = p
            .slots
            .iter()
            .rposition(|s| *s != Slot::None)
            .map_or(0, |k| k + 1);
        if len == 0 {
            return None;
        }
        let mut m = Self {
            n_dshot: dshot.as_ref().map_or(0, Dshot::len),
            n_pwm: pwm.as_ref().map_or(0, TimerPwm::len),
            dshot,
            pwm,
            slots: p.slots,
            brushed: brushed_at,
            dshot_out,
            len,
            map: [None; OUTPUTS],
            board: board_functions(b),
            reversed: 0,
            dshot_reversed: 0,
            idle_frames: 0,
            direction_period: oxi_board::load::steps_in_ms(DIRECTION_PERIOD_MS, crate::loop_hz()),
            frame: params::frame(table),
        };
        m.follow(table);
        Some(m)
    }

    /// Takes the output functions and directions from `table`; a new
    /// direction starts a burst of direction commands at once.
    fn follow(&mut self, table: &Params) {
        self.map = params::motor_outputs(table, self.frame, &self.board);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "0..=255"
        )]
        let reversed = table.outputs.mot_rev.clamp(0, 255) as u8;
        if reversed != self.reversed {
            self.reversed = reversed;
            self.idle_frames = 0;
            let mut mask = 0u8;
            let mut s = 0;
            while s < self.n_dshot && s < 8 {
                let k = u32::from(self.dshot_out[s]);
                if k < 8 && reversed & (1 << k) != 0 {
                    mask |= 1 << s;
                }
                s += 1;
            }
            self.dshot_reversed = mask;
        }
    }

    /// One past the last driven output (the motor test's and the core's
    /// output count).
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Sends this step's outputs. Called from the control interrupt after
    /// `step`; the decisions themselves are `dshot::esc_frames`,
    /// `brushed::duties` and `pulse::pulse_us` (host-tested).
    /// `throttle_up`: a live receiver has the throttle stick up.
    /// `table`: `OUTn_FUNC` and `MOT_REV` take effect at once while disarmed
    /// (the core only lets them change then), so the motor test shows a
    /// change before it is saved.
    ///
    /// `battery` is the core's battery monitor: brushed outputs scale their
    /// duty by its filtered voltage while armed
    /// (`oxi_drivers::esc::brushed::battery_factor`); the others ignore it.
    ///
    /// Out of line (ADR-0026): the output segment of the step is one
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
        let (test_out, test_throttle) = match disarmed {
            Disarmed::Test { output, throttle } => (output, throttle),
            _ => (usize::MAX, 0.0),
        };
        // The table: each output's motor command into its driver's place.
        // Plain index loops in this per-step path (ADR-0026): their code
        // does not depend on other users of the iterator adapters.
        let mut dm = [None; MAX_MOTORS];
        let mut pm = [None; PWM_MAX];
        let mut d_test = Disarmed::Stop;
        let mut p_test = usize::MAX;
        let mut k = 0;
        while k < self.len && k < OUTPUTS {
            let v = self.map[k].map(|i| o.actuators.motors.get(i).copied().unwrap_or(0.0));
            match self.slots[k] {
                Slot::Dshot(s) => {
                    let s = usize::from(s);
                    if s < MAX_MOTORS {
                        dm[s] = v;
                    }
                    if k == test_out {
                        d_test = Disarmed::Test {
                            output: s,
                            throttle: test_throttle,
                        };
                    }
                }
                Slot::Pwm(s) => {
                    let s = usize::from(s);
                    if s < PWM_MAX {
                        pm[s] = v;
                    }
                    if k == test_out {
                        p_test = s;
                    }
                }
                Slot::None => {}
            }
            k += 1;
        }
        let mut k = 0;
        while k < OUT_PERMILLE.len() {
            let slot = &OUT_PERMILLE[k];
            let driven = k < self.len && self.slots[k] != Slot::None;
            let v = match (driven, armed) {
                (false, _) => 0.0,
                (true, true) => {
                    self.map[k].map_or(0.0, |i| o.actuators.motors.get(i).copied().unwrap_or(0.0))
                }
                (true, false) if k == test_out => test_throttle,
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
        if let Some(d) = &mut self.dshot {
            let n = self.n_dshot.min(MAX_MOTORS);
            let dd = match disarmed {
                Disarmed::Test { .. } => d_test,
                Disarmed::Direction(_) => Disarmed::Direction(self.dshot_reversed),
                other => other,
            };
            let mut frames = [0u16; MAX_MOTORS];
            dshot::esc_frames(armed, &dm[..n], dd, &mut frames[..n]);
            if d.is_bidirectional() {
                oxi_drivers::esc::bdshot::to_bidirectional(&mut frames[..n]);
            }
            let spread = d.send(&frames[..n]);
            let _ = EDGE_SPREAD_MAX.fetch_max(spread, Ordering::Relaxed);
        }
        if let Some(p) = &mut self.pwm {
            let n = self.n_pwm.min(PWM_MAX);
            let pd = if p_test < n {
                Disarmed::Test {
                    output: p_test,
                    throttle: test_throttle,
                }
            } else {
                Disarmed::Stop
            };
            let mut duty = [0.0f32; PWM_MAX];
            brushed::duties(armed, &pm[..n], pd, &mut duty[..n]);
            if armed {
                // A command means its full-pack thrust at any charge;
                // the motor test is left as the operator set it.
                let f = brushed::battery_factor(battery.cells(), battery.voltage_v());
                brushed::compensate(&mut duty[..n], f);
            }
            let mut compare = [0u32; PWM_MAX];
            let mut s = 0;
            while s < n {
                compare[s] = if self.brushed[s] {
                    brushed::compare(duty[s], p.period(s))
                } else {
                    let test = (s == p_test).then_some(test_throttle);
                    pulse::pulse_us(armed, pm[s], test)
                };
                s += 1;
            }
            p.set(&compare[..n]);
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

/// `SERVO_OUTPUT_RAW` of the first eight outputs (1000 us + per mille).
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
