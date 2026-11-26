// SPDX-License-Identifier: BSD-3-Clause
//! ESC identification over the motor signal wires (ADR-0018, roadmap
//! E14): read-only.
//!
//! On `COMMAND_LONG` 31011 the session task (I/O executor) asks the
//! control interrupt for the motor pins, releases every one of them to
//! input with pull-up (every ESC sees its signal stop with the line high
//! and enters its bootloader), waits [`ENTRY_MS`], then runs the
//! `oxi_esc` client on each output in turn over
//! `platform_embassy::onewire`. Each ESC gets RUN at the end and its pin
//! is driven low at once; after the last one the control interrupt sends
//! DShot stop frames again.
//!
//! **Handover.** The task sets [`REQUEST`]; the control interrupt passes
//! [`held`] to the core as `Inputs::motor_outputs_held` (arming refused,
//! whoever asks) and, after a step that ended disarmed, grants the pins
//! ([`after_step`]): from then on it skips `Dshot::send`, so its masked
//! section never meets a UART bit. Arming stays refused until
//! [`HOLD_AFTER_MS`] after the pins are back.
//!
//! **Interlocks** ([`try_start`]): disarmed, no motor test or beep, more
//! than 10 s after boot, no parameter save pending, not already running.
//! The session ends early, sending RUN and giving the pins back, when the
//! USB link goes quiet ([`LINK_QUIET_MS`]) or after [`HARD_LIMIT_MS`].
//! Nothing is erased or written: `oxi_esc` cannot encode such a request.

use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Instant, Timer};
use oxi_esc::ident::{self, Line, Outcome};
use oxi_esc::{Client, Step};
use platform_embassy::dshot::MAX_MOTORS;
use platform_embassy::gpio::Pin;
use platform_embassy::onewire;

use crate::motors;

/// `MAV_CMD_USER_2`: identify the ESCs, param1 0 (all outputs). Oxipilot
/// use, not a standard MAVLink meaning.
pub const CMD_ESC_IDENTIFY: u16 = 31_011;
/// Line high before the first ESC is asked: Bluejay enters its bootloader
/// ~150 ms after it loses the signal, BLHeli_S ~15 ms, AM32 resets after
/// 2 s without one; tools wait 1.2..2 s.
pub const ENTRY_MS: u64 = 2_500;
/// The whole session ends by then (pins back), whatever happens.
pub const HARD_LIMIT_MS: u64 = 6_000;
/// Arming stays refused this long after the pins are back.
pub const HOLD_AFTER_MS: u32 = 5_000;
/// USB link considered gone after this long without a telemetry write.
pub const LINK_QUIET_MS: u32 = 500;
/// No session before this long after boot (ESCs initialising), as the
/// motor test.
pub const NOT_BEFORE_MS: u32 = motors::TEST_NOT_BEFORE_MS;
/// One ESC's client is cut after this long (it ends far sooner).
const ESC_LIMIT_US: u64 = 1_500_000;

/// The session asks for the motor pins (set by the task, cleared by the
/// control interrupt when it answers).
static REQUEST: AtomicBool = AtomicBool::new(false);
/// The control interrupt granted the pins: it sends no DShot.
static OWNED: AtomicBool = AtomicBool::new(false);
/// The control interrupt refused the request (the step ended armed).
static DENIED: AtomicBool = AtomicBool::new(false);
/// A session was accepted and has not ended.
static RUNNING: AtomicBool = AtomicBool::new(false);
/// Arming refused until then, ms since boot.
static HOLD_UNTIL_MS: AtomicU32 = AtomicU32::new(0);
/// Last successful telemetry write, ms since boot (`mavlink_link`).
pub static LINK_SEEN_MS: AtomicU32 = AtomicU32::new(0);
/// A parameter save was accepted and its reset is near.
pub static SAVE_PENDING: AtomicBool = AtomicBool::new(false);
/// Worst control step while a session held the pins, us.
static STEP_MAX_US: AtomicU32 = AtomicU32::new(0);
/// Last session: duration ms, ESCs answered, ESCs asked.
static LAST_MS: AtomicU32 = AtomicU32::new(0);
static ANSWERED: AtomicU8 = AtomicU8::new(0);
static ASKED: AtomicU8 = AtomicU8::new(0);
static SESSIONS: AtomicU32 = AtomicU32::new(0);

static START: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Notices waiting for the telemetry loop, and the last results.
struct Store {
    lines: [[u8; 50]; MAX_MOTORS],
    n: usize,
    /// Next rotation entry (0: the summary, k: result k).
    rotate: usize,
    notices: [([u8; 50], bool); NOTICES],
    head: usize,
    tail: usize,
}

const NOTICES: usize = 12;

static STORE: Mutex<CriticalSectionRawMutex, RefCell<Store>> = Mutex::new(RefCell::new(Store {
    lines: [[0; 50]; MAX_MOTORS],
    n: 0,
    rotate: 0,
    notices: [([0; 50], false); NOTICES],
    head: 0,
    tail: 0,
}));

/// Queues a STATUSTEXT (`warn`: WARNING severity, else INFO); the oldest
/// is dropped when full.
fn notice(text: &[u8; 50], warn: bool) {
    STORE.lock(|s| {
        let mut s = s.borrow_mut();
        if s.head.wrapping_sub(s.tail) >= NOTICES {
            s.tail = s.tail.wrapping_add(1);
        }
        let h = s.head;
        if let Some(slot) = s.notices.get_mut(h % NOTICES) {
            *slot = (*text, warn);
        }
        s.head = h.wrapping_add(1);
    });
}

fn notice_str(text: &str, warn: bool) {
    let mut l = Line::new();
    let _ = l.write_str(text);
    notice(&l.padded(), warn);
}

/// The oldest notice not sent yet: text and whether it is a warning.
pub fn take_notice() -> Option<([u8; 50], bool)> {
    STORE.lock(|s| {
        let mut s = s.borrow_mut();
        if s.head == s.tail {
            return None;
        }
        let t = s.tail;
        let v = s.notices.get(t % NOTICES).copied();
        s.tail = t.wrapping_add(1);
        v
    })
}

/// The control interrupt, before the step: the core must refuse arming
/// (`Inputs::motor_outputs_held`).
pub fn held(now_ms: u32) -> bool {
    REQUEST.load(Ordering::Acquire)
        || OWNED.load(Ordering::Acquire)
        || now_ms < HOLD_UNTIL_MS.load(Ordering::Relaxed)
}

/// The control interrupt, after the step: answers a pending request
/// (granted only when the step ended disarmed); returns whether the
/// session owns the motor pins (no DShot this step).
pub fn after_step(armed: bool) -> bool {
    if REQUEST.load(Ordering::Acquire) {
        if armed {
            DENIED.store(true, Ordering::Release);
        } else {
            OWNED.store(true, Ordering::Release);
        }
        REQUEST.store(false, Ordering::Release);
    }
    OWNED.load(Ordering::Acquire)
}

/// The control interrupt: this step's duration, kept while a session runs.
pub fn note_step(us: u32) {
    if OWNED.load(Ordering::Relaxed) {
        let _ = STEP_MAX_US.fetch_max(us, Ordering::Relaxed);
    }
}

/// A session is pending or running: motor test, beep, save, reboots and a
/// second session are refused.
pub fn busy() -> bool {
    RUNNING.load(Ordering::Acquire)
        || REQUEST.load(Ordering::Acquire)
        || OWNED.load(Ordering::Acquire)
}

/// Starts a session if every interlock allows it; otherwise the reason
/// (also sent as STATUSTEXT).
pub fn try_start(armed: bool, now_ms: u32, outputs: u8) -> Result<(), &'static str> {
    let why = if busy() {
        Some("already running")
    } else if armed {
        Some("armed")
    } else if now_ms < NOT_BEFORE_MS {
        Some("too soon after boot")
    } else if motors::TEST_OUTPUT.load(Ordering::SeqCst) != 0
        || motors::BEEP_LEFT.load(Ordering::Relaxed) > 0
    {
        Some("motor test or beep running")
    } else if SAVE_PENDING.load(Ordering::Relaxed) {
        Some("parameter save pending")
    } else if outputs == 0 {
        Some("no motor outputs")
    } else if !motors::ESC_OUTPUTS.load(Ordering::Relaxed) {
        Some("outputs drive no ESC")
    } else {
        None
    };
    if let Some(w) = why {
        let mut l = Line::new();
        let _ = write!(l, "ESC identify refused: {w}");
        notice(&l.padded(), true);
        return Err(w);
    }
    RUNNING.store(true, Ordering::Release);
    START.signal(());
    Ok(())
}

fn now_ms() -> u32 {
    u32::try_from(Instant::now().as_millis()).unwrap_or(u32::MAX)
}

/// Runs a session each time [`try_start`] accepts one.
#[embassy_executor::task]
pub async fn task() -> ! {
    loop {
        START.wait().await;
        session().await;
        RUNNING.store(false, Ordering::Release);
    }
}

async fn session() {
    let t0 = Instant::now();
    let mut pins: [Option<Pin>; MAX_MOTORS] = [None; MAX_MOTORS];
    let mut count = 0;
    for (p, code) in pins.iter_mut().zip(&motors::PINS) {
        *p = Pin::from_code(code.load(Ordering::Relaxed));
        if p.is_some() {
            count += 1;
        }
    }
    DENIED.store(false, Ordering::Release);
    REQUEST.store(true, Ordering::Release);
    // The control interrupt answers within a step or two.
    for _ in 0..100 {
        if OWNED.load(Ordering::Acquire) || DENIED.load(Ordering::Acquire) {
            break;
        }
        Timer::after_millis(1).await;
    }
    REQUEST.store(false, Ordering::Release);
    if !OWNED.load(Ordering::Acquire) {
        // Refused by the control interrupt (armed), or never answered.
        let why = if DENIED.load(Ordering::Acquire) {
            "ESC identify refused: armed"
        } else {
            "ESC identify: control loop did not answer"
        };
        notice_str(why, true);
        return;
    }
    STEP_MAX_US.store(0, Ordering::Relaxed);
    let _ = SESSIONS.fetch_add(1, Ordering::Relaxed);
    STORE.lock(|s| {
        let mut s = s.borrow_mut();
        s.n = 0;
        s.rotate = 0;
    });
    notice_str("ESC identify: started, arming blocked", false);
    for p in pins.iter().flatten() {
        p.input_pull_up();
    }
    let abort = || {
        t0.elapsed().as_millis() > HARD_LIMIT_MS
            || now_ms().wrapping_sub(LINK_SEEN_MS.load(Ordering::Relaxed)) > LINK_QUIET_MS
    };
    let mut aborted = false;
    while t0.elapsed().as_millis() < ENTRY_MS {
        if abort() {
            aborted = true;
            break;
        }
        Timer::after_millis(10).await;
    }
    let mut answered = 0u8;
    let mut asked = 0u8;
    for (k, pin) in pins.iter().enumerate() {
        let Some(pin) = *pin else { continue };
        let outcome = if aborted {
            Outcome::Aborted
        } else {
            asked += 1;
            let o = identify(pin, &abort).await;
            if matches!(o, Outcome::Aborted) {
                aborted = true;
            }
            o
        };
        // Low at once: the ESC starts its firmware and waits for DShot.
        pin.output(false);
        if matches!(outcome, Outcome::Found(_)) {
            answered += 1;
        }
        let index = u8::try_from(k + 1).unwrap_or(0);
        let l = ident::line(index, &outcome);
        STORE.lock(|s| {
            let mut s = s.borrow_mut();
            let n = s.n;
            if let Some(slot) = s.lines.get_mut(n) {
                *slot = l.padded();
                s.n = n + 1;
            }
        });
        notice(&l.padded(), !matches!(outcome, Outcome::Found(_)));
    }
    for p in pins.iter().flatten() {
        p.output(false);
    }
    // Arming stays refused for a while; then the pins go back to DShot.
    HOLD_UNTIL_MS.store(now_ms().saturating_add(HOLD_AFTER_MS), Ordering::Relaxed);
    OWNED.store(false, Ordering::Release);
    let ms = u32::try_from(t0.elapsed().as_millis()).unwrap_or(u32::MAX);
    LAST_MS.store(ms, Ordering::Relaxed);
    ANSWERED.store(answered, Ordering::Relaxed);
    ASKED.store(asked, Ordering::Relaxed);
    let mut l = Line::new();
    let _ = write!(
        l,
        "ESC identify {}: {answered}/{count} answered, {ms} ms",
        if aborted { "ended early" } else { "done" }
    );
    notice(&l.padded(), aborted);
}

/// One ESC on `pin`: the client over the one-wire link, polled every
/// 0.5 ms; RUN has left the wire when this returns.
async fn identify(pin: Pin, abort: &impl Fn() -> bool) -> Outcome {
    onewire::start(pin);
    let mut c = Client::new();
    let t0 = Instant::now();
    let mut cut = false;
    let outcome = loop {
        let now = Instant::now().as_micros();
        while let Some(b) = onewire::read() {
            c.receive(b, now);
        }
        if !cut && (abort() || t0.elapsed().as_micros() > ESC_LIMIT_US) {
            cut = true;
            c.abort();
        }
        match c.poll(now) {
            Step::Send(f) => {
                let _ = onewire::write(f.as_bytes());
            }
            Step::Wait => Timer::after_micros(500).await,
            Step::Done(o) => break o,
        }
        if t0.elapsed().as_micros() > ESC_LIMIT_US + 100_000 {
            // The client always ends after an abort; this is a backstop.
            break Outcome::Aborted;
        }
    };
    // RUN (4 bytes, ~2 ms) leaves the wire before the pin is driven low.
    for _ in 0..20 {
        if !onewire::sending() {
            break;
        }
        Timer::after_millis(1).await;
    }
    onewire::stop();
    outcome
}

/// The status rotation's ESC slot: the summary, then each result line in
/// turn.
pub fn rotation_text() -> [u8; 50] {
    let (n, k, line) = STORE.lock(|s| {
        let mut s = s.borrow_mut();
        let n = s.n;
        let k = s.rotate % (n + 1);
        s.rotate = k + 1;
        let line = if k == 0 {
            None
        } else {
            s.lines.get(k - 1).copied()
        };
        (n, k, line)
    });
    if let (true, Some(l)) = (k > 0, line) {
        return l;
    }
    let _ = n;
    let mut l = Line::new();
    let tick = onewire::TICK_MAX_CYCLES.load(Ordering::Relaxed);
    if SESSIONS.load(Ordering::Relaxed) == 0 {
        let _ = write!(l, "esc id: not run (cmd 31011) tick {tick}cy");
    } else {
        let _ = write!(
            l,
            "esc id {}ms ans {}/{} step {}us tick {tick}cy fe {}",
            LAST_MS.load(Ordering::Relaxed),
            ANSWERED.load(Ordering::Relaxed),
            ASKED.load(Ordering::Relaxed),
            STEP_MAX_US.load(Ordering::Relaxed),
            onewire::FRAMING_ERRORS.load(Ordering::Relaxed),
        );
    }
    l.padded()
}
