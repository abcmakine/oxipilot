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
//! image and the parameters (`oxi_drivers::esc::plan`, host-tested): the
//! outputs of one timer are a group, and group *k* runs the board file's
//! protocol or the one `OUT_TIMk` asks for (AO3; a choice the timer cannot
//! make keeps the board's, named in [`groups_text`]). Per output OUTn
//! (image order: motor pins, then servo pins) the driver it is on: one
//! DShot instance per DShot bit rate (on a group whose pins have DMA in
//! the image, as ADR-0048 2.4 says, though it is GPIO-timed) and one
//! timer-PWM instance (brushed duty and PWM / OneShot125
//! pulses at each timer's own rate, `oxi_drivers::esc::pulse`), and which
//! core motor it drives (`OUTn_FUNC`; the core checks that every position
//! has one output before it arms). Each step is one plain index loop over
//! the table, then each driver's write. Spin direction is `MOT_REV` (a bit
//! per output), sent as DShot commands every 2 s while disarmed because
//! the ESCs are often powered after the flight controller.
//!
//! **Bidirectional DShot** (`MOT_BIDIR` 1, ADR-0025): the same frames,
//! decided by the same `dshot::esc_frames`, with the checksum inverted
//! (`oxi_drivers::esc::bdshot::to_bidirectional`) and sent inverted; the
//! ESCs' replies are decoded in `bdshot.rs`. With `MOT_BIDIR` 0 nothing
//! of it runs. It needs every DShot output at one rate (one instance, one
//! reply capture); with two rates the outputs stay plain DShot and the
//! bidirectional line says so.
//!
//! **Brushed outputs** (board protocol `brushed`): the same rules, with
//! duty instead of frames and no ESC behind the pin, so 0 % duty is the
//! only safe state; the decision is `oxi_drivers::esc::brushed::duties`
//! (host-tested). Beeps, direction commands and ESC link sessions do not
//! exist there. While armed the duty is scaled for the pack voltage
//! (`brushed::battery_factor`, from the core's battery monitor), so a
//! command keeps its full-pack thrust as the pack drains.

use core::cell::UnsafeCell;

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::params::{self, Params};
use core_types::Outputs;

use oxi_board::MotorProtocol;

use oxi_board::image::{BoardImage, NONE, protocol_code};
use oxi_drivers::esc::brushed;

use oxi_drivers::esc::dshot::{self, Command, Disarmed};
use oxi_drivers::esc::plan::{
    self, DSHOT_RATES, Drive, DshotRun, MAX_GROUPS, NO_GROUP, Refused, Slot,
};
use oxi_drivers::esc::pulse;

use platform_embassy::dshot::{Dshot, MAX_MOTORS};
use platform_embassy::gpio::Pin;

use platform_embassy::pwm::{self as pwm_out, PwmPin, TimerPwm, timer_clock_hz};

/// Outputs of the table (`OUT1` .. `OUT16`).
const OUTPUTS: usize = params::OUTPUTS;
/// Outputs on the timer-PWM instance.
const PWM_MAX: usize = pwm_out::MAX_OUTPUTS;

// The board file's limits (boardlint) are the drivers' own.
const _: () = assert!(oxi_board::PWM_HZ_MIN == pulse::MIN_PWM_HZ);
const _: () = assert!(oxi_board::PWM_HZ_MAX == pulse::MAX_PWM_HZ);
const _: () = assert!(oxi_board::MAX_DSHOT_OUTPUTS == MAX_MOTORS);
const _: () = assert!(oxi_board::MAX_TIMER_GROUPS == MAX_GROUPS);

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

/// The DShot drivers, one per bit rate, made in place by
/// [`Motors::start_dshot`] at boot. Out of `Motors` on purpose: three of
/// them (about 1.3 KB each) inside it were copied through the boot frames
/// and ran the stack into `.bss` (AO3 bench: USB never came up). Written
/// once before the control timer starts; from then on only the control
/// interrupt ([`Motors::update`]) touches it, as `main`'s `CTRL`.
struct DshotCell(UnsafeCell<[Option<Dshot>; DSHOT_RATES]>);
// SAFETY: a single owner at a time, as the type's documentation says: the
// boot code before the control timer is enabled, then the control
// interrupt, which cannot re-enter itself.
unsafe impl Sync for DshotCell {}
static DSHOT: DshotCell = DshotCell(UnsafeCell::new([const { None }; DSHOT_RATES]));

/// Each timer group's protocol as resolved at boot ([`group_code`]; 0: no
/// group), for [`groups_text`].
pub static GROUPS: [AtomicU32; MAX_GROUPS] = [const { AtomicU32::new(0) }; MAX_GROUPS];

/// A group's resolved protocol in one word: kind in bits 24..27 (1 DShot,
/// 2 brushed, 3 PWM, 4 OneShot125, 5 silent), its rate below (DShot
/// kbit/s, PWM and brushed Hz), why `OUT_TIMk` was refused in bits 28..30
/// (1 not a protocol, 2 brushed, 3 timer, 4 the board's own protocol
/// cannot run there either: the group is silent).
fn group_code(d: Drive, why: u32) -> u32 {
    let (kind, rate) = match d {
        Drive::None => (5, 0),
        Drive::Dshot(r) => (1, r / 1000),
        Drive::Brushed(hz) => (2, hz),
        Drive::Pwm(hz) => (3, hz),
        Drive::Oneshot => (4, 0),
    };
    (why << 28) | (kind << 24) | (rate & 0x00FF_FFFF)
}

/// The groups line: each group's protocol in group order (`D600` DShot600,
/// `P400` PWM 400 Hz, `O125` OneShot125, `B328k` brushed at 328 kHz, `-`
/// silent), `!` after one whose `OUT_TIMk` was refused (the board's
/// protocol runs). Returns whether one was refused (a warning).
pub fn groups_text(t: &mut impl core::fmt::Write) -> bool {
    let _ = t.write_str("OUT_TIM");
    let mut warn = false;
    for g in &GROUPS {
        let c = g.load(Ordering::Relaxed);
        if c == 0 {
            break;
        }
        let rate = c & 0x00FF_FFFF;
        let _ = match (c >> 24) & 0xF {
            1 => write!(t, " D{rate}"),
            2 => write!(t, " B{}k", rate / 1000),
            3 => write!(t, " P{rate}"),
            4 => t.write_str(" O125"),
            _ => t.write_str(" -"),
        };
        if c >> 28 != 0 {
            warn = true;
            let _ = t.write_str("!");
        }
    }
    if warn {
        let _ = t.write_str(" (! refused)");
    }
    warn
}

/// Whether there is a groups line ([`groups_text`]).
pub fn has_groups() -> bool {
    GROUPS[0].load(Ordering::Relaxed) != 0
}

/// One beep request lasts this long, ms ([`beep_frames`] at the loop rate).
const BEEP_MS: u32 = 50;

/// One beep request in frames: [`BEEP_MS`] of control steps (one frame a
/// step), 50 at 1 kHz.
pub fn beep_frames() -> u16 {
    u16::try_from(oxi_board::load::steps_in_ms(
        BEEP_MS,
        crate::boot::loop_hz(),
    ))
    .unwrap_or(u16::MAX)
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
    /// Each DShot instance's run of places (the drivers are [`DSHOT`]).
    runs: [DshotRun; DSHOT_RATES],
    /// The brushed, PWM and OneShot125 outputs.
    pwm: Option<TimerPwm>,
    /// Per output, its driver and place there.
    slots: [Slot; OUTPUTS],
    /// Per timer-PWM place: a brushed output (duty) rather than a pulse.
    brushed: [bool; PWM_MAX],
    /// Per timer-PWM place: the pulse's compare shift (`pulse::TimerSetup`).
    shift: [u8; PWM_MAX],
    /// Per DShot place (all instances): its output (for `MOT_REV`).
    dshot_out: [u8; MAX_MOTORS],
    /// DShot places in all instances, and timer-PWM places.
    n_dshot: usize,
    n_pwm: usize,
    /// One past the last driven output.
    len: usize,
    /// Core motor index per output (`OUTn_FUNC`).
    map: [Option<usize>; OUTPUTS],
    /// The board file's function per output (`OUTn_FUNC` -1).
    board: [u16; OUTPUTS],
    /// `MOT_REV` (a bit per output).
    reversed: u16,
    /// `MOT_REV` in DShot place order.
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
                Drive::Brushed(o.pwm_hz)
            }
        }
        p if p == protocol_code(MotorProtocol::Pwm) => Drive::Pwm(if o.pwm_hz == 0 {
            pulse::DEFAULT_PWM_HZ
        } else {
            o.pwm_hz
        }),
        p if p == protocol_code(MotorProtocol::Oneshot125) => Drive::Oneshot,
        _ => Drive::None,
    }
}

/// Prescaler, period and compare shift of a timer running `d`, from its
/// clock; `None` when the timer cannot make it. DShot is GPIO-timed: it
/// needs no timer, so `Some` with zeros.
fn setup_of(timer: u8, d: Drive) -> Option<(u16, u32, u8)> {
    let clk = || timer_clock_hz(timer);
    match d {
        Drive::None => None,
        Drive::Dshot(_) => Some((0, 0, 0)),
        Drive::Brushed(hz) => brushed::timer_setup(clk()?, hz).map(|s| (s.psc, s.period, 0)),
        Drive::Pwm(hz) => pulse::pulse_setup(clk()?, false, hz).map(|s| (s.psc, s.period, s.shift)),
        Drive::Oneshot => pulse::pulse_setup(clk()?, true, 0).map(|s| (s.psc, s.period, s.shift)),
    }
}

/// Each output's drive after its group's `OUT_TIMk` (ADR-0048 2.4), and
/// each output's timer; each group's resolved protocol is published in
/// [`GROUPS`]. A group whose board protocol its timer cannot make either
/// is silent.
fn group_drives(b: &BoardImage, table: &Params) -> ([Drive; OUTPUTS], [u8; OUTPUTS]) {
    let mut drives = [Drive::None; OUTPUTS];
    let mut timers = [0u8; OUTPUTS];
    let mut dma = [false; OUTPUTS];
    for (k, o) in b.outputs.iter().flatten().enumerate().take(OUTPUTS) {
        drives[k] = drive_of(o);
        if drives[k] != Drive::None {
            timers[k] = o.timer;
        }
        dma[k] = o.dma.controller != NONE;
    }
    let group: [u8; OUTPUTS] = plan::groups(&timers);
    let values = table.outputs.out_tim();
    let mut g = 0;
    while g < MAX_GROUPS {
        let gu = u8::try_from(g).unwrap_or(NO_GROUP);
        let Some(first) = group.iter().position(|&x| x == gu) else {
            break;
        };
        let timer = timers[first];
        // DShot only where every pin of the group has a DMA stream in the
        // image (ADR-0048 2.4, as `actuators.json` offers it), though this
        // DShot is GPIO-timed: a DMA-driven one can replace it unchanged.
        let all_dma = group.iter().zip(&dma).all(|(x, d)| *x != gu || *d);
        let (mut d, refused) = plan::resolve(drives[first], values[g], |d| {
            (all_dma || !matches!(d, Drive::Dshot(_))) && setup_of(timer, d).is_some()
        });
        let mut why = match refused {
            None => 0,
            Some(Refused::NotAProtocol) => 1,
            Some(Refused::Brushed) => 2,
            Some(Refused::Timer) => 3,
        };
        if setup_of(timer, d).is_none() {
            d = Drive::None;
            why = 4;
        }
        GROUPS[g].store(group_code(d, why), Ordering::Relaxed);
        for (k, x) in group.iter().enumerate() {
            if *x == gu {
                drives[k] = d;
            }
        }
        g += 1;
    }
    (drives, timers)
}

impl Motors {
    /// From the image's outputs and the output functions of `table`;
    /// `None` without any output that can be driven. The DShot drivers
    /// are made by [`Self::start_dshot`], in place in [`DSHOT`].
    #[inline(never)]
    pub fn from_image(b: &BoardImage, table: &Params) -> Option<Self> {
        let outputs = || b.outputs.iter().flatten();
        let (drives, timers) = group_drives(b, table);
        let mut p: plan::Plan<OUTPUTS> = plan::plan(&drives, MAX_MOTORS, PWM_MAX);

        // DShot: the pins in place order (instance by instance).
        Pin::from_code(0)?;
        let mut dshot_out = [0u8; MAX_MOTORS];
        // Timer PWM: pins, their kind, the timer setup and compare shift.
        let none = PwmPin {
            pin: NONE,
            af: NONE,
            timer: 0,
            channel: 0,
        };
        let mut ppins = [none; PWM_MAX];
        let mut brushed_at = [false; PWM_MAX];
        let mut shift = [0u8; PWM_MAX];
        let mut setup = [None; PWM_MAX];
        for (k, o) in outputs().enumerate().take(OUTPUTS) {
            match p.slots[k] {
                Slot::Dshot(s) => {
                    let s = usize::from(s);
                    if Pin::from_code(o.pin.pin).is_none() {
                        p.slots[k] = Slot::None;
                        continue;
                    }
                    if s < MAX_MOTORS {
                        dshot_out[s] = u8::try_from(k).unwrap_or(u8::MAX);
                    }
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
                    brushed_at[s] = matches!(drives[k], Drive::Brushed(_));
                    setup[s] = setup_of(timers[k], drives[k]);
                    shift[s] = setup[s].map_or(0, |x| x.2);
                }
                Slot::None => {}
            }
        }

        // One rate per timer (boardlint checks the board file, the group
        // resolution the parameters); the period follows from that timer's
        // clock and the output's kind.
        let pwm = if p.pwm > 0 {
            let used = &ppins[..p.pwm];
            TimerPwm::new(used, |timer| {
                let k = used.iter().position(|q| q.timer == timer)?;
                let (psc, period, _) = (*setup.get(k)?)?;
                Some((psc, period))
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
            n_dshot: p.dshot_total.min(MAX_MOTORS),
            n_pwm: pwm.as_ref().map_or(0, TimerPwm::len),
            runs: p.dshot,
            pwm,
            slots: p.slots,
            brushed: brushed_at,
            shift,
            dshot_out,
            len,
            map: [None; OUTPUTS],
            board: board_functions(b),
            reversed: 0,
            dshot_reversed: 0,
            idle_frames: 0,
            direction_period: oxi_board::load::steps_in_ms(
                DIRECTION_PERIOD_MS,
                crate::boot::loop_hz(),
            ),
            frame: params::frame(table),
        };
        m.follow(table);
        Some(m)
    }

    /// Makes the DShot drivers, one per rate, in place in [`DSHOT`] (pins
    /// driven low). Called once, before the control timer starts.
    /// Bidirectional DShot (one reply capture) runs only when every DShot
    /// output has one rate.
    #[inline(never)]
    pub fn start_dshot(&self, b: &BoardImage, table: &Params) {
        // SAFETY: boot, before the control timer is enabled: nothing else
        // touches DSHOT yet (DshotCell).
        let drivers = unsafe { &mut *DSHOT.0.get() };
        let instances = self.runs.iter().filter(|r| r.rate != 0).count();
        let mut i = 0;
        while i < DSHOT_RATES {
            let run = self.runs[i];
            if run.rate != 0 {
                let Some(filler) = Pin::from_code(0) else {
                    return;
                };
                let mut pins = [filler; MAX_MOTORS];
                let mut n = 0;
                while n < run.len && run.start + n < MAX_MOTORS {
                    let code = PINS[run.start + n].load(Ordering::Relaxed);
                    pins[n] = Pin::from_code(code).unwrap_or(filler);
                    n += 1;
                }
                drivers[i] = Some(Dshot::new(&pins[..n], run.rate));
                if instances == 1
                    && let Some(d) = drivers[i].as_mut()
                {
                    // `MOT_BIDIR` 1 and the image's capture: inverted
                    // frames and the ESC replies; otherwise plain DShot.
                    crate::bdshot::setup(b, table, d, run.rate);
                }
            }
            i += 1;
        }
        match instances {
            0 => crate::bdshot::not_dshot(table),
            1 => {}
            _ => crate::bdshot::two_rates(table),
        }
        ESC_OUTPUTS.store(instances > 0, Ordering::Relaxed);
    }

    /// Takes the output functions and directions from `table`; a new
    /// direction starts a burst of direction commands at once.
    fn follow(&mut self, table: &Params) {
        self.map = params::motor_outputs(table, self.frame, &self.board);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "0..=65535"
        )]
        let reversed = table.outputs.mot_rev.clamp(0, 0xFFFF) as u16;
        if reversed != self.reversed {
            self.reversed = reversed;
            self.idle_frames = 0;
            let mut mask = 0u8;
            let mut s = 0;
            while s < self.n_dshot && s < 8 {
                let k = u32::from(self.dshot_out[s]);
                if k < 16 && reversed & (1 << k) != 0 {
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
        if self.n_dshot > 0 {
            // One decision over every DShot place, then each instance
            // sends its run of the frames.
            let n = self.n_dshot.min(MAX_MOTORS);
            let dd = match disarmed {
                Disarmed::Test { .. } => d_test,
                other => other,
            };
            let mut frames = [0u16; MAX_MOTORS];
            dshot::esc_frames(armed, &dm[..n], dd, &mut frames[..n]);
            // SAFETY: the control interrupt, the only user after boot
            // (DshotCell); it cannot re-enter itself.
            let drivers = unsafe { &mut *DSHOT.0.get() };
            let mut i = 0;
            while i < DSHOT_RATES {
                let r = self.runs[i];
                if let (Some(d), Some(f)) =
                    (&mut drivers[i], frames.get_mut(r.start..r.start + r.len))
                {
                    if d.is_bidirectional() {
                        oxi_drivers::esc::bdshot::to_bidirectional(f);
                    }
                    let spread = d.send(f);
                    let _ = EDGE_SPREAD_MAX.fetch_max(spread, Ordering::Relaxed);
                }
                i += 1;
            }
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
                    pulse::pulse_us(armed, pm[s], test) >> self.shift[s]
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
            return Disarmed::Direction(self.dshot_reversed);
        }
        Disarmed::Stop
    }
}

/// `SERVO_OUTPUT_RAW` of the sixteen outputs (1000 us + per mille).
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
        servo9_raw: us(8),
        servo10_raw: us(9),
        servo11_raw: us(10),
        servo12_raw: us(11),
        servo13_raw: us(12),
        servo14_raw: us(13),
        servo15_raw: us(14),
        servo16_raw: us(15),
    }
}
