// SPDX-License-Identifier: GPL-3.0-or-later
//! The on-board flight log (ADR-0013).
//!
//! - **Control loop** ([`Feed`]): every step goes into a `BLOCK` (10 steps
//!   per block keeps the CRC cost per step small); every 50th step its
//!   `OUTPUTS` follows. Frames are copied into [`RING`] and the loop never
//!   waits: a full ring counts a drop.
//! - **Writer** ([`run`]): the lowest-priority context (thread mode; every
//!   other task runs on a higher-priority executor), because waiting for
//!   the flash (a 64 KB erase takes ~150 ms) must hold up nothing but the
//!   log. It appends the frames to the flight on the board image's `flash`
//!   device through `oxi_log::store`.
//! - **Download** (`oxi_log::download`): the writer also serves the
//!   MAVLink log requests the link task queues ([`download_request`]),
//!   from the same flash device in the same context, so the SPI bus never
//!   has two users from here. Only while disarmed; while a session runs
//!   the writer appends nothing (the current flight is frozen, the frames
//!   meanwhile are counted as dropped and noted when it resumes). Arming,
//!   LOG_REQUEST_END, a lost link or [`DL_IDLE`] without a request end the
//!   session.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use core_types::{
    BaroSample, ImuSample, Inputs, Outputs, ParamUpdate, RcInput, SensorId, Timestamp,
};
use oxi_board::image::BoardImage;
use oxi_drivers::{BusHandle, Flash as _, FlashDevice, FlashStorage};
use oxi_log::download::{Reply, Request, Server};
use oxi_log::pace::{Pace, Pacer};
use oxi_log::store::FlightWriter;
use oxi_log::{BlockWriter, NoteReason, kind};
use platform_embassy::gpio::Pin;
use platform_embassy::spi::{SpiBus, SpiDev};

use crate::NoI2c;

/// Logged steps per block (a block size, not a time: 10 ms at 1 kHz,
/// 20 ms at 500 Hz).
const BLOCK_STEPS: u32 = 10;
/// The step divisors below are written for a 1 kHz loop, in steps (= ms);
/// [`Every::at`] turns them into the same time at the board's loop rate.
///
/// Replay mode: `OUTPUTS` every this many steps (20 Hz), from the control
/// interrupt, paired with the step that ends a block.
const OUTPUT_EVERY: u32 = 50;
/// Normal mode: IMU samples from every this many steps (250 Hz).
const IMU_EVERY: u32 = 4;
/// Normal mode: the writer logs the latest outputs this often, ms (25 Hz).
const NORMAL_OUTPUT_MS: u64 = 40;
/// Normal mode: an RC frame at most this often, steps (10 Hz; PX4 logs
/// `input_rc` at 2 Hz by default).
const RC_EVERY: u32 = 100;
/// Normal mode, disarmed (`Pace::Thin`): IMU every this many steps (10 Hz).
const THIN_IMU_EVERY: u32 = 100;
/// Normal mode, disarmed: baro and RC at most this often, steps (1 Hz).
const THIN_SLOW_EVERY: u32 = 1000;

/// The step divisors at the loop rate the log runs at.
#[derive(Clone, Copy)]
struct Every {
    output: u32,
    imu: u32,
    rc: u32,
    thin_imu: u32,
    thin_slow: u32,
    /// Fewest steps between an RC frame logged on a change and the last
    /// logged one (`oxi_log::pace::RC_CHANGE_GAP_MS`).
    rc_change: u32,
}

impl Every {
    /// The 1 kHz divisors kept the same in time at `loop_hz` (identical at
    /// 1 kHz). The replay outputs stay on a block's last step: a multiple
    /// of [`BLOCK_STEPS`], rounded down, at least one block.
    fn at(loop_hz: u16) -> Self {
        let n = |ms| oxi_board::load::steps_in_ms(ms, loop_hz);
        let output = (n(OUTPUT_EVERY) / BLOCK_STEPS).max(1) * BLOCK_STEPS;
        Self {
            output,
            imu: n(IMU_EVERY),
            rc: n(RC_EVERY),
            thin_imu: n(THIN_IMU_EVERY),
            thin_slow: n(THIN_SLOW_EVERY),
            rc_change: n(oxi_log::pace::RC_CHANGE_GAP_MS),
        }
    }
}
/// Normal mode, disarmed: the writer logs the outputs this often, ms (1 Hz).
const THIN_OUTPUT_MS: u64 = 1000;
/// Normal mode: parameter changes one step can carry.
const MAX_PARAMS: usize = 4;

/// One normal-mode step's inputs, copied out of the control interrupt so
/// the encoding (varints, block CRC: measured up to ~330 us) runs in the
/// encoder task instead. Only what the firmware feeds the core exists.
#[derive(Clone, Copy)]
pub struct RawStep {
    t: Timestamp,
    imu: Option<ImuSample>,
    baro: Option<BaroSample>,
    /// Battery sample (10 Hz from the ADC task).
    battery: Option<core_types::BatterySample>,
    rc: Option<RcInput>,
    params: [Option<ParamUpdate>; MAX_PARAMS],
    /// The step's first command (they come one at a time from the ground).
    command: Option<core_types::StampedCommand>,
    /// `Inputs::motor_outputs_held` (ESC link session, ADR-0018).
    held: bool,
    /// `Inputs::system_overloaded` (1 s average step load).
    overloaded: bool,
    /// ESC replies (bidirectional DShot), at the IMU's pace.
    esc_rpm: Option<core_types::EscRpmSample>,
    /// `Inputs::gcs_heartbeat`: an event, every one logged.
    gcs_heartbeat: bool,
}

/// A queue of values between two contexts: one producer, one consumer, no
/// waiting; a full queue refuses the value. Raw steps (control interrupt
/// to encoder task: a refused step counts with the ring's drops) and the
/// log download's requests and replies (link task and writer).
pub struct Queue<T: Copy, const N: usize> {
    buf: UnsafeCell<[Option<T>; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

// SAFETY: as `FrameRing`: one writer (`push`), one reader (`pop`), each
// queue used from exactly one context on each side; a slot is written
// before `head` is published (Release) and read after it is observed
// (Acquire).
unsafe impl<T: Copy + Send, const N: usize> Sync for Queue<T, N> {}

impl<T: Copy, const N: usize> Queue<T, N> {
    const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([None; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    /// Nothing queued.
    fn is_empty(&self) -> bool {
        self.tail.load(Ordering::Relaxed) == self.head.load(Ordering::Acquire)
    }

    /// No room for another value.
    fn full(&self) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        h.wrapping_sub(self.tail.load(Ordering::Acquire)) >= N
    }

    fn push(&self, s: T) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        if h.wrapping_sub(t) >= N {
            return false;
        }
        // SAFETY: slot `h % N` is not visible to the reader until `head`
        // moves past it.
        unsafe { (*self.buf.get())[h % N] = Some(s) };
        self.head.store(h.wrapping_add(1), Ordering::Release);
        true
    }

    fn pop(&self) -> Option<T> {
        let t = self.tail.load(Ordering::Relaxed);
        if t == self.head.load(Ordering::Acquire) {
            return None;
        }
        // SAFETY: the writer finished slot `t % N` before publishing head.
        let s = unsafe { (*self.buf.get())[t % N] };
        self.tail.store(t.wrapping_add(1), Ordering::Release);
        s
    }
}

/// ~70 ms of normal-mode steps (~400 a second).
static STEPS: Queue<RawStep, 32> = Queue::new();
static STEPS_DROPPED: AtomicU32 = AtomicU32::new(0);

/// Download requests, link task to writer.
static DL_REQ: Queue<Request, 8> = Queue::new();
/// Download replies, writer to link task (~0.8 KB, in `.data`: an empty
/// slot is not all zero bytes). Refilled every millisecond: 8 replies a
/// millisecond is more than the USB link takes.
static DL_OUT: Queue<Reply, 8> = Queue::new();
/// A download session is running (the log is paused).
static DL_ACTIVE: AtomicBool = AtomicBool::new(false);
/// A session with no request and nothing sent for this long ends (a
/// ground station that listed and went away must not keep the log
/// paused).
const DL_IDLE: embassy_time::Duration = embassy_time::Duration::from_secs(60);
/// Units the catalog holds: a 16 MB chip in 64 KB units.
const CATALOG_UNITS: usize = 256;

/// Link task: queues a download request; false when the queue is full
/// (the ground asks again).
pub fn download_request(r: Request) -> bool {
    DL_REQ.push(r)
}

/// Link task: the next download reply to send.
pub fn download_reply() -> Option<Reply> {
    DL_OUT.pop()
}

/// Link task: a download reply is waiting.
pub fn download_pending() -> bool {
    !DL_OUT.is_empty()
}

/// A download session is running.
pub fn download_active() -> bool {
    DL_ACTIVE.load(Ordering::Relaxed)
}

/// Without a log (no flash, flash error): every list request is answered
/// with "no logs", the rest dropped.
fn answer_no_logs() {
    while let Some(r) = DL_REQ.pop() {
        if matches!(r, Request::List { .. }) {
            let _ = DL_OUT.push(Reply::Entry {
                id: 0,
                num_logs: 0,
                last_log_num: 0,
                size: 0,
            });
        }
    }
}

/// What the log holds (`LOG_MODE`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// No log.
    Off,
    /// IMU at 250 Hz, every other input (baro, GNSS, RC, parameters,
    /// commands) as it comes, outputs at 25 Hz encoded by the writer: as
    /// PX4's default profile, and almost nothing in the control interrupt.
    /// Not replayable (`replay` refuses it).
    Normal,
    /// Every input of every step and outputs at 20 Hz: exact replay
    /// (ADR-0006), ~44 KB/s and up to ~0.4 ms per step.
    Replay,
}

impl Mode {
    /// From `LOG_MODE`.
    pub const fn from_param(v: i32) -> Self {
        match v {
            0 => Self::Off,
            2 => Self::Replay,
            _ => Self::Normal,
        }
    }
}

static MODE: AtomicU8 = AtomicU8::new(1);

fn mode() -> Mode {
    Mode::from_param(i32::from(MODE.load(Ordering::Relaxed)))
}
/// Units (64 KB) kept for the outputs-only end of a long flight (1 MB).
const TAIL_UNITS: u32 = 16;
/// Largest frame through the ring.
// The header carries the whole parameter table: 1046 B at 46 parameters,
// more than the 1024 B this was (the log then had no header).
const MAX_FRAME: usize = oxi_log::MAX_FIRMWARE_FRAME;

/// Frames from the control loop to the writer: `u16` length, then bytes.
/// One producer (the control interrupt), one consumer (the writer).
pub struct FrameRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
    dropped: AtomicU32,
    high: AtomicUsize,
}

// SAFETY: one writer (`push`, from the control interrupt) and one reader
// (`pop`, from the log writer); bytes are written before `head` is
// published (Release) and read after it is observed (Acquire); the reader
// frees them by publishing `tail`.
unsafe impl<const N: usize> Sync for FrameRing<N> {}

impl<const N: usize> FrameRing<N> {
    /// Empty.
    pub const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
            dropped: AtomicU32::new(0),
            high: AtomicUsize::new(0),
        }
    }

    fn used(&self, h: usize, t: usize) -> usize {
        (h + N - t) % N
    }

    /// Queues a frame; false (and counted) when it does not fit.
    pub fn push(&self, frame: &[u8]) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        let need = frame.len() + 2;
        if frame.len() > MAX_FRAME || self.used(h, t) + need >= N {
            let _ = self.dropped.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let len = u16::try_from(frame.len()).unwrap_or(0).to_le_bytes();
        // SAFETY: the bytes `h .. h + need` (mod N) are free (checked
        // above) and not visible to the reader until `head` moves.
        let buf = unsafe { &mut *self.buf.get() };
        for (i, &b) in len.iter().chain(frame.iter()).enumerate() {
            buf[(h + i) % N] = b;
        }
        let nh = (h + need) % N;
        self.head.store(nh, Ordering::Release);
        let _ = self.high.fetch_max(self.used(nh, t), Ordering::Relaxed);
        true
    }

    /// Takes the next frame into `out`; its length.
    pub fn pop(&self, out: &mut [u8; MAX_FRAME]) -> Option<usize> {
        let t = self.tail.load(Ordering::Relaxed);
        let h = self.head.load(Ordering::Acquire);
        if t == h {
            return None;
        }
        // SAFETY: the producer published these bytes before moving `head`.
        let buf = unsafe { &*self.buf.get() };
        let n = usize::from(u16::from_le_bytes([buf[t], buf[(t + 1) % N]])).min(MAX_FRAME);
        for (i, o) in out[..n].iter_mut().enumerate() {
            *o = buf[(t + 2 + i) % N];
        }
        self.tail.store((t + 2 + n) % N, Ordering::Release);
        Some(n)
    }

    /// Frames dropped because the ring was full.
    pub fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }

    /// Highest fill, bytes.
    pub fn high(&self) -> usize {
        self.high.load(Ordering::Relaxed)
    }
}

/// 16 KB: ~360 ms of log at ~44 KB/s, enough for a typical block erase.
pub static RING: FrameRing<16384> = FrameRing::new();

/// Control-loop side: blocks of steps and thinned outputs.
pub struct Feed {
    block: BlockWriter<512>,
    k: u32,
    /// Outputs of a step that ended a block, encoded one step later: the
    /// block's CRC and the outputs' encoding never share a control step
    /// (measured armed: together up to ~460 us, enough to overrun 1 ms).
    /// The order in the log stays block, then its last step's outputs,
    /// because the next block is not flushed before step k + 10.
    deferred: Option<Outputs>,
    /// Normal mode: step of the last logged RC frame.
    rc_at: u32,
    /// Normal mode: the last logged RC frame (the change rule's base).
    rc_last: Option<RcInput>,
    /// Normal mode: step of the last logged baro sample (thin pace only).
    baro_at: u32,
    /// Normal mode: step of the last logged battery sample (thin pace only).
    battery_at: u32,
    /// Normal mode: full, thin or stopped from the arm state.
    pacer: Pacer,
    /// Normal mode: the last logged `motor_outputs_held` (logged on change).
    held: bool,
    /// Normal mode: the last logged `system_overloaded` (logged on change).
    overloaded: bool,
    /// The step divisors at the loop rate.
    every: Every,
}

impl Feed {
    /// Starts the log with its header (call before the control loop runs).
    /// The header carries the parameter table, `LOG_MODE` included, so a
    /// reader knows whether the log is replayable.
    pub fn new(header: &oxi_log::LogHeader, m: Mode, loop_hz: u16) -> Self {
        #[allow(clippy::cast_possible_truncation, reason = "0..=2")]
        MODE.store(
            match m {
                Mode::Off => 0,
                Mode::Normal => 1,
                Mode::Replay => 2,
            },
            Ordering::Relaxed,
        );
        let mut b = [0u8; MAX_FRAME];
        if m != Mode::Off
            && let Ok(n) = oxi_log::write_header(header, &mut b)
        {
            let _ = RING.push(&b[..n]);
        }
        Self {
            block: BlockWriter::new(),
            k: 0,
            deferred: None,
            rc_at: 0,
            rc_last: None,
            baro_at: 0,
            battery_at: 0,
            pacer: Pacer::new(),
            held: false,
            overloaded: false,
            every: Every::at(loop_hz),
        }
    }

    fn flush(&mut self) {
        let f = self.block.finish();
        if !f.is_empty() {
            let _ = RING.push(f);
        }
    }

    /// One control step: its inputs, and its outputs when due.
    pub fn step(&mut self, t: Timestamp, inputs: &Inputs<'_>, o: &Outputs) {
        match mode() {
            Mode::Off => return,
            Mode::Normal => {
                self.step_normal(t, inputs, o.is_armed());
                return;
            }
            Mode::Replay => {}
        }
        if let Some(prev) = self.deferred.take() {
            let mut b = [0u8; oxi_log::MAX_OUTPUTS_FRAME];
            if let Ok(n) = oxi_log::write_outputs(&prev, &mut b) {
                let _ = RING.push(&b[..n]);
            }
        }
        if self.block.push(t, inputs).is_err() {
            self.flush();
            let _ = self.block.push(t, inputs);
        }
        self.k = self.k.wrapping_add(1);
        if self.k.is_multiple_of(BLOCK_STEPS) {
            self.flush();
        }
        if self.k.is_multiple_of(self.every.output) {
            self.deferred = Some(*o);
        }
    }

    /// Normal mode: the IMU from every `IMU_EVERY`th step, the RC frame
    /// at most every `RC_EVERY`th and, at the full pace, one that moved
    /// (at most every 20 ms), the other inputs whenever they come;
    /// copied into the step queue, encoded by [`encoder`].
    ///
    /// The periodic ones follow the arm state (`oxi_log::pace`): full while
    /// armed and just after, thin while disarmed, none once the vehicle
    /// has sat disarmed for minutes, so an idle board does not wrap the
    /// flash over its armed flights.
    fn step_normal(&mut self, t: Timestamp, inputs: &Inputs<'_>, armed: bool) {
        self.k = self.k.wrapping_add(1);
        let pace = self.pacer.pace(t.as_micros(), armed);
        PACE.store(pace as u8, Ordering::Relaxed);
        // Steps between IMU samples, RC frames and baro samples; 0: none.
        let (imu_every, rc_every, baro_every) = match pace {
            Pace::Full => (self.every.imu, self.every.rc, 1),
            Pace::Thin => (
                self.every.thin_imu,
                self.every.thin_slow,
                self.every.thin_slow,
            ),
            Pace::Stopped => (0, 0, 0),
        };
        let imu_due = imu_every != 0 && self.k.is_multiple_of(imu_every);
        let imu = if imu_due {
            inputs.imu.first().copied()
        } else {
            None
        };
        // ESC replies (B11) on the IMU's steps: the speed at the gyro's
        // rate, not every step's.
        let esc_rpm = if imu_due {
            inputs.esc_rpm.first().copied()
        } else {
            None
        };
        // RC: the paced frame, and at the full pace also a frame that
        // moved (`oxi_log::pace::rc_moved`), so a stick step's command
        // time is in the log (schema 19). One rule, shared with `logdec`.
        let since_rc = self.k.wrapping_sub(self.rc_at);
        let change = oxi_log::pace::RcChange {
            threshold_us: oxi_log::pace::RC_CHANGE_US,
            min_steps: self.every.rc_change,
        };
        let rc = match inputs.rc {
            Some(r)
                if oxi_log::pace::log_rc(
                    pace,
                    rc_every,
                    Some(since_rc),
                    Some(change),
                    self.rc_last.as_ref(),
                    &r,
                ) =>
            {
                self.rc_at = self.k;
                self.rc_last = Some(r);
                Some(r)
            }
            _ => None,
        };
        let baro = match inputs.baro.first() {
            Some(b) if baro_every != 0 && self.k.wrapping_sub(self.baro_at) >= baro_every => {
                self.baro_at = self.k;
                Some(*b)
            }
            _ => None,
        };
        // The battery as the baro: every sample at the full pace (10 Hz).
        let battery = match inputs.battery.first() {
            Some(b) if baro_every != 0 && self.k.wrapping_sub(self.battery_at) >= baro_every => {
                self.battery_at = self.k;
                Some(*b)
            }
            _ => None,
        };
        let mut params = [None; MAX_PARAMS];
        for (slot, p) in params.iter_mut().zip(inputs.params) {
            *slot = Some(*p);
        }
        let command = inputs.commands.first().copied();
        let held = inputs.motor_outputs_held;
        let overloaded = inputs.system_overloaded;
        let gcs_heartbeat = inputs.gcs_heartbeat;
        if imu.is_none()
            && !gcs_heartbeat
            && rc.is_none()
            && baro.is_none()
            && battery.is_none()
            && esc_rpm.is_none()
            && params[0].is_none()
            && command.is_none()
            && held == self.held
            && overloaded == self.overloaded
        {
            return;
        }
        self.held = held;
        self.overloaded = overloaded;
        if !STEPS.push(RawStep {
            t,
            imu,
            baro,
            battery,
            rc,
            params,
            command,
            held,
            overloaded,
            esc_rpm,
            gcs_heartbeat,
        }) {
            let _ = STEPS_DROPPED.fetch_add(1, Ordering::Relaxed);
        }
    }
}

const NONE: u8 = 0;
const NO_FLASH: u8 = 1;
const RUNNING: u8 = 2;
const FAILED: u8 = 3;
const SHARED_BUS: u8 = 4;
static STATE: AtomicU8 = AtomicU8::new(NONE);
/// The control loop's latest `Pace`, for the writer's output rate.
static PACE: AtomicU8 = AtomicU8::new(Pace::Full as u8);
static FLIGHT: AtomicU32 = AtomicU32::new(0);
static WRITTEN_KB: AtomicU32 = AtomicU32::new(0);
static INPUTS_OFF: AtomicU32 = AtomicU32::new(0);
/// Longest log feed in a control step, us (measured on the board).
pub static FEED_MAX_US: AtomicU32 = AtomicU32::new(0);
/// The board image names a log flash (set by the writer at start).
static IN_IMAGE: AtomicBool = AtomicBool::new(false);

/// The log for `SYS_STATUS` (B7a): `None` with `LOG_MODE` 0 or no log
/// flash in the board image; healthy while the writer runs (a download
/// pause included), not while starting, after a flash error, or when the
/// flash shares the IMU bus.
pub fn health() -> Option<bool> {
    if mode() == Mode::Off || !IN_IMAGE.load(Ordering::Relaxed) {
        return None;
    }
    Some(STATE.load(Ordering::Relaxed) == RUNNING)
}

type FlashDev = FlashDevice<SpiDev, NoI2c>;

/// Whether the log flash sits on the IMU's bus. The IMU is read in the
/// control interrupt, which would preempt a flash transfer on the same bus
/// mid-frame (and re-initialise the bus), so logging is then left off;
/// boardlint rejects such a board too.
fn flash_on_imu_bus(b: &BoardImage) -> bool {
    let bus_of = |family: &str| {
        b.sensors()
            .find(|s| s.family.as_str() == family)
            .map(|s| s.bus)
    };
    matches!((bus_of("flash"), bus_of("imu")), (Some(f), Some(i)) if f == i)
}

fn open_flash(b: &BoardImage) -> Option<FlashDev> {
    let s = b.sensors().find(|s| s.family.as_str() == "flash")?;
    let spi = SpiBus::init(b.bus_of(s)?).ok()?;
    let cs = Pin::from_code(s.cs)?;
    let mut dev = FlashDev::create(
        s.driver.as_str(),
        BusHandle::Spi(spi.device(cs)),
        SensorId(0),
    )
    .ok()?;
    dev.init().ok()?;
    Some(dev)
}

/// Normal mode: encodes the raw steps into blocks, below the control
/// interrupt (on the I/O executor) and above the writer.
#[embassy_executor::task]
pub async fn encoder() -> ! {
    let mut block: BlockWriter<512> = BlockWriter::new();
    let mut n: u32 = 0;
    loop {
        while let Some(s) = STEPS.pop() {
            let mut ps = [ParamUpdate {
                t: s.t,
                id: core_types::ParamId::from_bytes([0; 16]),
                value: core_types::ParamValue::Bool(false),
            }; MAX_PARAMS];
            let mut k = 0;
            for p in s.params.iter().flatten() {
                ps[k] = *p;
                k += 1;
            }
            let inputs = Inputs {
                imu: s.imu.as_slice(),
                baro: s.baro.as_slice(),
                battery: s.battery.as_slice(),
                rc: s.rc,
                params: &ps[..k],
                commands: s.command.as_slice(),
                motor_outputs_held: s.held,
                system_overloaded: s.overloaded,
                esc_rpm: s.esc_rpm.as_slice(),
                gcs_heartbeat: s.gcs_heartbeat,
                ..Inputs::empty()
            };
            if block.push(s.t, &inputs).is_err() {
                let f = block.finish();
                if !f.is_empty() {
                    let _ = RING.push(f);
                }
                let _ = block.push(s.t, &inputs);
            }
            n = n.wrapping_add(1);
            if n.is_multiple_of(BLOCK_STEPS) {
                let f = block.finish();
                if !f.is_empty() {
                    let _ = RING.push(f);
                }
            }
        }
        embassy_time::Timer::after_millis(2).await;
    }
}

/// The writer: runs forever in the lowest-priority context.
pub async fn run(image: Option<BoardImage>) -> ! {
    let shared = image.as_ref().is_some_and(flash_on_imu_bus);
    IN_IMAGE.store(
        image
            .as_ref()
            .is_some_and(|b| b.sensors().any(|s| s.family.as_str() == "flash")),
        Ordering::Relaxed,
    );
    let dev = if mode() == Mode::Off || shared {
        None
    } else {
        image.as_ref().and_then(open_flash)
    };
    let Some(dev) = dev else {
        STATE.store(
            if shared { SHARED_BUS } else { NO_FLASH },
            Ordering::Relaxed,
        );
        loop {
            // Nothing to write to: keep the ring empty.
            let mut f = [0u8; MAX_FRAME];
            while RING.pop(&mut f).is_some() {}
            answer_no_logs();
            embassy_time::Timer::after_millis(100).await;
        }
    };
    let Ok(Some(mut w)) = FlightWriter::open(FlashStorage::new(dev), TAIL_UNITS) else {
        STATE.store(FAILED, Ordering::Relaxed);
        loop {
            answer_no_logs();
            embassy_time::Timer::after_millis(100).await;
        }
    };
    FLIGHT.store(w.flight(), Ordering::Relaxed);
    STATE.store(RUNNING, Ordering::Relaxed);
    let mut written: u64 = 0;
    let mut noted_drops = 0;
    let mut f = [0u8; MAX_FRAME];
    let mut next_out = embassy_time::Instant::now();
    let mut last_pace = Pace::Full as u8;
    let mut event_rx = crate::EVENT_OUTPUTS.subscribe();
    let mut srv: Server<CATALOG_UNITS> = Server::new();
    let mut last_req = embassy_time::Instant::now();
    loop {
        // Log download: requests only while disarmed (the link refuses
        // them while armed too; arming in between is caught here). The
        // end of a session is always taken.
        let armed = crate::is_armed();
        while let Some(r) = DL_REQ.pop() {
            if (r == Request::End || !armed) && srv.request(r, w.storage_mut()).is_ok() {
                last_req = embassy_time::Instant::now();
            }
        }
        if srv.active() && (armed || last_req.elapsed() > DL_IDLE) {
            srv.end();
        }
        if srv.active() {
            DL_ACTIVE.store(true, Ordering::Relaxed);
            // Nothing is appended: frames wait in the ring, then count as
            // dropped (noted after the session).
            while !DL_OUT.full() {
                match srv.next_reply(w.storage_mut()) {
                    Ok(Some(r)) => {
                        let _ = DL_OUT.push(r);
                        // Sending counts as activity: one request can
                        // stream a whole flight for minutes.
                        last_req = embassy_time::Instant::now();
                    }
                    // A read error drops the data being sent; the ground
                    // asks again.
                    Ok(None) | Err(_) => break,
                }
            }
            embassy_time::Timer::after_millis(1).await;
            continue;
        }
        if DL_ACTIVE.swap(false, Ordering::Relaxed) {
            // No burst of outputs for the paused time.
            next_out = embassy_time::Instant::now();
        }
        // Normal mode: the outputs are encoded here, at 25 Hz, not in the
        // control interrupt.
        let pace = PACE.load(Ordering::Relaxed);
        if pace != last_pace || pace == Pace::Stopped as u8 {
            // A change of pace (an arm) does not wait out the thin second;
            // idle for minutes: no outputs at all.
            last_pace = pace;
            next_out = embassy_time::Instant::now();
        }
        if mode() == Mode::Normal
            && pace != Pace::Stopped as u8
            && embassy_time::Instant::now() >= next_out
        {
            let every = if pace == Pace::Thin as u8 {
                THIN_OUTPUT_MS
            } else {
                NORMAL_OUTPUT_MS
            };
            next_out += embassy_time::Duration::from_millis(every);
            if let Some(o) = crate::OUTPUTS.latest() {
                let mut b = [0u8; oxi_log::MAX_OUTPUTS_FRAME];
                if let Ok(n) = oxi_log::write_outputs(&o, &mut b) {
                    if w.append(&b[..n], false).is_err() {
                        STATE.store(FAILED, Ordering::Relaxed);
                    }
                    written += n as u64;
                }
            }
        }
        // Normal mode: the outputs of every step that raised an event, at
        // any pace, so no event is missing from the log. (Replay mode
        // rebuilds them from the inputs.)
        while let Some(o) = event_rx.try_recv() {
            if mode() != Mode::Normal {
                continue;
            }
            let mut b = [0u8; oxi_log::MAX_OUTPUTS_FRAME];
            if let Ok(n) = oxi_log::write_outputs(&o, &mut b) {
                if w.append(&b[..n], false).is_err() {
                    STATE.store(FAILED, Ordering::Relaxed);
                }
                written += n as u64;
            }
        }
        while let Some(n) = RING.pop(&mut f) {
            // Frame kind is byte 2; inputs are what replay needs.
            let input = !matches!(f.get(2), Some(&kind::OUTPUTS) | Some(&kind::NOTE));
            if w.append(&f[..n], input).is_err() {
                STATE.store(FAILED, Ordering::Relaxed);
            }
            written += n as u64;
        }
        let drops = RING.dropped();
        if drops != noted_drops {
            let mut b = [0u8; 32];
            if let Ok(n) = oxi_log::write_note(NoteReason::Dropped, drops - noted_drops, &mut b) {
                let _ = w.append(&b[..n], false);
            }
            noted_drops = drops;
        }
        WRITTEN_KB.store(
            u32::try_from(written / 1024).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
        INPUTS_OFF.store(w.inputs_dropped(), Ordering::Relaxed);
        embassy_time::Timer::after_millis(5).await;
    }
}

/// `log flight N KB K drop D high H off I`.
pub fn text(t: &mut impl core::fmt::Write) {
    let _ = match STATE.load(Ordering::Relaxed) {
        RUNNING if download_active() => write!(
            t,
            "log f{} PAUSED: download, drop {}",
            FLIGHT.load(Ordering::Relaxed),
            RING.dropped() + STEPS_DROPPED.load(Ordering::Relaxed)
        ),
        RUNNING => write!(
            t,
            "log f{} {}KB drop {} hi {} off {} feed {}us",
            FLIGHT.load(Ordering::Relaxed),
            WRITTEN_KB.load(Ordering::Relaxed),
            RING.dropped() + STEPS_DROPPED.load(Ordering::Relaxed),
            RING.high(),
            INPUTS_OFF.load(Ordering::Relaxed),
            FEED_MAX_US.load(Ordering::Relaxed)
        ),
        NO_FLASH => write!(t, "log: no flash in the board image or it did not answer"),
        FAILED => write!(t, "log: FLASH ERROR, logging stopped"),
        SHARED_BUS => write!(t, "log: OFF, flash shares the IMU bus"),
        _ => write!(t, "log: starting"),
    };
}
