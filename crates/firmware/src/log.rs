// SPDX-License-Identifier: BSD-3-Clause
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
//! - **Destinations** (ADR-0028): the board image says where the board can
//!   log, `LOG_DEST` picks one at boot ([`choose`]). Besides the flash, the
//!   **USB stream**: the writer puts the same frames, the header first,
//!   into [`STREAM`], and the USB link task sends them as LOGGING_DATA
//!   ([`StreamTx`]) between its telemetry; a host that does not keep up
//!   makes the writer drop whole frames (counted and noted), nothing else
//!   waits.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use core_types::{
    BaroSample, ImuSample, Inputs, Outputs, ParamUpdate, RcInput, SensorId, Timestamp,
};
use oxi_board::image::{BoardImage, MAX_LOG_DESTS};
use oxi_board::logdest;
use oxi_drivers::{BusHandle, Flash as _, FlashDevice, FlashStorage};
use oxi_log::download::{Reply, Request, Server};
use oxi_log::pace::{Pace, Pacer};
use oxi_log::store::FlightWriter;
use oxi_log::{BlockWriter, LogHeader, NoteReason, kind};
use oxi_mavlink::LoggingData;
use oxi_mavlink::logging::{self, FrameSource, Packer};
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
    /// `Inputs::nn_result`: a network's result, every one logged
    /// (ADR-0054: replay feeds it back).
    #[cfg(feature = "nn")]
    nn_result: Option<core_types::nn::NnResult>,
}

/// A step a `BLOCK` cannot carry (a network's result: the block's mask has
/// no bit for it, ADR-0054) in a `STEP` frame of its own, after the block
/// so far, so the log keeps the steps' order.
#[cfg(feature = "nn")]
fn step_frame(t: Timestamp, inputs: &Inputs<'_>) {
    let mut b = [0u8; 512];
    if let Ok(n) = oxi_log::write_step(t, inputs, &mut b) {
        let _ = RING.push(&b[..n]);
    }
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
/// Largest frame through the ring. Since log schema 33 the header's
/// parameter table is in `PARAMS` frames of at most 23 entries, so this no
/// longer grows with the table (it was 4096 B since the plane's FW5
/// parameters): an `OUTPUTS` record is the largest.
const MAX_FRAME: usize = oxi_log::MAX_FIRMWARE_FRAME;

/// The log's header, kept for the USB stream, which sends it again at
/// every start (written once at boot, before the stream runs; not set
/// when the log is off).
static HEADER: embassy_sync::once_lock::OnceLock<LogHeader> =
    embassy_sync::once_lock::OnceLock::new();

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
/// CPU-only (frames are copied in and out, never handed to a DMA) and
/// all-zero at start: in the MCU table's `cpu_statics` region when it has
/// one (the F405's CCM RAM, DL401; `build.rs`), in `.bss` otherwise.
// SAFETY: a `.bss`-kind section: the value is all zero (`new`), which the
// start-up zeroes (`handover.rs`) or cortex-m-rt does (`.bss`).
#[unsafe(link_section = ".bss.oxi_cpu.ring")]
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
    /// Normal mode: the full (armed) pace while disarmed too (the bench
    /// timing test of the USB stream, ADR-0028).
    full_pace: bool,
}

impl Feed {
    /// Starts the log with its header (call before the control loop runs).
    /// The header carries the parameter table, `LOG_MODE` included, so a
    /// reader knows whether the log is replayable. `full_pace`: normal
    /// mode logs at the armed pace whatever the arm state.
    pub fn new(header: &LogHeader, m: Mode, loop_hz: u16, full_pace: bool) -> Self {
        #[allow(clippy::cast_possible_truncation, reason = "0..=2")]
        MODE.store(
            match m {
                Mode::Off => 0,
                Mode::Normal => 1,
                Mode::Replay => 2,
            },
            Ordering::Relaxed,
        );
        if m != Mode::Off {
            // The header frame, then its parameter table's frames; the
            // ring (16 KB) is empty before the loop runs.
            let mut b = [0u8; MAX_FRAME];
            let _ = oxi_log::write_header_frames(header, &mut b, |f| {
                let _ = RING.push(f);
            });
            let _ = HEADER.init(*header);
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
            full_pace,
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
            #[cfg(feature = "nn")]
            if inputs.nn_result.is_some() {
                step_frame(t, inputs);
            } else {
                let _ = self.block.push(t, inputs);
            }
            #[cfg(not(feature = "nn"))]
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
        let pace = self.pacer.pace(t.as_micros(), armed || self.full_pace);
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
        #[cfg(feature = "nn")]
        let no_nn = inputs.nn_result.is_none();
        #[cfg(not(feature = "nn"))]
        let no_nn = true;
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
            && no_nn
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
            #[cfg(feature = "nn")]
            nn_result: inputs.nn_result,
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
/// `LOG_MODE` 0.
const OFF: u8 = 5;
/// The board offers no destination this firmware writes.
const NO_DEST: u8 = 6;
static STATE: AtomicU8 = AtomicU8::new(NONE);
/// The control loop's latest `Pace`, for the writer's output rate.
static PACE: AtomicU8 = AtomicU8::new(Pace::Full as u8);
static FLIGHT: AtomicU32 = AtomicU32::new(0);
static WRITTEN_KB: AtomicU32 = AtomicU32::new(0);
static INPUTS_OFF: AtomicU32 = AtomicU32::new(0);
/// Longest log feed in a control step, us (measured on the board).
pub static FEED_MAX_US: AtomicU32 = AtomicU32::new(0);

/// This boot's destination (`oxi_board::logdest` number, 0: none).
static DEST: AtomicU8 = AtomicU8::new(0);
/// `LOG_DEST` asked for a destination that is not there: its value
/// (`i32::MIN`: nothing refused).
static REFUSED: AtomicI32 = AtomicI32::new(i32::MIN);
/// `LOG_MODE` was above the destination's limit: the mode asked for (0:
/// not lowered).
static LOWERED_FROM: AtomicU8 = AtomicU8::new(0);
/// The destinations this firmware writes (ADR-0028).
const SUPPORTED: [u8; 2] = [logdest::FLASH, logdest::USB];

/// Picks this boot's destination and mode from `LOG_DEST` and `LOG_MODE`
/// among the destinations of the board image (ADR-0028), and keeps the
/// choice for the status lines. Called once at boot, before [`Feed::new`].
pub fn choose(image: Option<&BoardImage>, log_dest: i32, log_mode: i32) -> logdest::Choice {
    let dests = image.map_or([None; MAX_LOG_DESTS], BoardImage::log_destinations);
    let c = logdest::choose(&dests, log_dest, log_mode, &SUPPORTED);
    DEST.store(c.dest.map_or(0, |d| d.kind), Ordering::Relaxed);
    REFUSED.store(c.refused.unwrap_or(i32::MIN), Ordering::Relaxed);
    LOWERED_FROM.store(c.lowered_from.unwrap_or(0), Ordering::Relaxed);
    c
}

/// The choice is the USB stream with the log on.
pub fn stream_selected_by(c: &logdest::Choice) -> bool {
    c.mode != 0 && c.dest.is_some_and(|d| d.kind == logdest::USB)
}

/// The USB stream is this boot's log destination and the log is on.
pub fn stream_selected() -> bool {
    DEST.load(Ordering::Relaxed) == logdest::USB && mode() != Mode::Off
}

/// The warnings of this boot's choice, as a STATUSTEXT line each (`k`: 0
/// a refused destination, 1 a lowered mode); false when there is none.
pub fn choice_warning(k: u8, t: &mut impl core::fmt::Write) -> bool {
    let dest = DEST.load(Ordering::Relaxed);
    let name = if dest == 0 {
        "no log"
    } else {
        logdest::name(dest)
    };
    match k {
        0 => {
            let v = REFUSED.load(Ordering::Relaxed);
            if v == i32::MIN {
                return false;
            }
            let _ = write!(t, "log: LOG_DEST {v} not on this board, using {name}");
        }
        _ => {
            let m = LOWERED_FROM.load(Ordering::Relaxed);
            if m == 0 {
                return false;
            }
            let _ = write!(
                t,
                "log: LOG_MODE {m} above the {name} limit, using {}",
                MODE.load(Ordering::Relaxed)
            );
        }
    }
    true
}

/// The log for `SYS_STATUS` (B7a): `None` with `LOG_MODE` 0 or no
/// destination; healthy while the writer runs (a download pause and a
/// stream without a host included), not while starting, after a flash
/// error, or when the flash shares the IMU bus.
pub fn health() -> Option<bool> {
    if mode() == Mode::Off || DEST.load(Ordering::Relaxed) == 0 {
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
                #[cfg(feature = "nn")]
                nn_result: s.nn_result,
                ..Inputs::empty()
            };
            if block.push(s.t, &inputs).is_err() {
                let f = block.finish();
                if !f.is_empty() {
                    let _ = RING.push(f);
                }
                #[cfg(feature = "nn")]
                if inputs.nn_result.is_some() {
                    step_frame(s.t, &inputs);
                } else {
                    let _ = block.push(s.t, &inputs);
                }
                #[cfg(not(feature = "nn"))]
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

/// What the writer does every round whatever the destination: the
/// normal-mode outputs at their pace, the outputs of the steps that raised
/// an event, the ring's frames, and a note when the ring dropped frames.
/// Each frame goes to `append(frame, is_input)`.
struct Pump {
    written: u64,
    noted_drops: u32,
    next_out: embassy_time::Instant,
    last_pace: u8,
    event_rx: crate::topic::EventOutputsRx<'static>,
}

impl Pump {
    fn new() -> Self {
        Self {
            written: 0,
            noted_drops: 0,
            next_out: embassy_time::Instant::now(),
            last_pace: Pace::Full as u8,
            event_rx: crate::EVENT_OUTPUTS.subscribe(),
        }
    }

    /// After a pause (a download): no burst of outputs for the paused time.
    fn resumed(&mut self) {
        self.next_out = embassy_time::Instant::now();
    }

    fn round(&mut self, append: &mut impl FnMut(&[u8], bool), f: &mut [u8; MAX_FRAME]) {
        // Normal mode: the outputs are encoded here, at 25 Hz, not in the
        // control interrupt.
        let pace = PACE.load(Ordering::Relaxed);
        if pace != self.last_pace || pace == Pace::Stopped as u8 {
            // A change of pace (an arm) does not wait out the thin second;
            // idle for minutes: no outputs at all.
            self.last_pace = pace;
            self.next_out = embassy_time::Instant::now();
        }
        let mut b = [0u8; oxi_log::MAX_OUTPUTS_FRAME];
        if mode() == Mode::Normal
            && pace != Pace::Stopped as u8
            && embassy_time::Instant::now() >= self.next_out
        {
            let every = if pace == Pace::Thin as u8 {
                THIN_OUTPUT_MS
            } else {
                NORMAL_OUTPUT_MS
            };
            self.next_out += embassy_time::Duration::from_millis(every);
            if let Some(o) = crate::OUTPUTS.latest()
                && let Ok(n) = oxi_log::write_outputs(&o, &mut b)
            {
                append(&b[..n], false);
                self.written += n as u64;
            }
        }
        // Normal mode: the outputs of every step that raised an event, at
        // any pace, so no event is missing from the log. (Replay mode
        // rebuilds them from the inputs.)
        while let Some(o) = self.event_rx.try_recv() {
            if mode() != Mode::Normal {
                continue;
            }
            if let Ok(n) = oxi_log::write_outputs(&o, &mut b) {
                append(&b[..n], false);
                self.written += n as u64;
            }
        }
        while let Some(n) = RING.pop(f) {
            // Frame kind is byte 2; inputs are what replay needs.
            let input = !matches!(f.get(2), Some(&kind::OUTPUTS) | Some(&kind::NOTE));
            append(&f[..n], input);
            self.written += n as u64;
        }
        let drops = RING.dropped();
        if drops != self.noted_drops {
            let mut nb = [0u8; 32];
            if let Ok(n) =
                oxi_log::write_note(NoteReason::Dropped, drops - self.noted_drops, &mut nb)
            {
                append(&nb[..n], false);
            }
            self.noted_drops = drops;
        }
        WRITTEN_KB.store(
            u32::try_from(self.written / 1024).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
    }
}

/// The writer: runs forever in the lowest-priority context, writing to
/// this boot's destination ([`choose`]).
pub async fn run(image: Option<BoardImage>) -> ! {
    if mode() == Mode::Off {
        run_none(OFF).await
    }
    match DEST.load(Ordering::Relaxed) {
        logdest::FLASH => run_flash(image).await,
        logdest::USB => run_stream().await,
        _ => run_none(NO_DEST).await,
    }
}

/// Nothing to write to: keep the ring empty, answer list requests.
async fn run_none(state: u8) -> ! {
    STATE.store(state, Ordering::Relaxed);
    let mut f = [0u8; MAX_FRAME];
    loop {
        while RING.pop(&mut f).is_some() {}
        answer_no_logs();
        embassy_time::Timer::after_millis(100).await;
    }
}

/// The SPI log flash (ADR-0013), with the download server.
async fn run_flash(image: Option<BoardImage>) -> ! {
    let shared = image.as_ref().is_some_and(flash_on_imu_bus);
    if shared {
        run_none(SHARED_BUS).await
    }
    let Some(dev) = image.as_ref().and_then(open_flash) else {
        run_none(NO_FLASH).await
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
    let mut f = [0u8; MAX_FRAME];
    let mut pump = Pump::new();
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
            pump.resumed();
        }
        pump.round(
            &mut |b, input| {
                if w.append(b, input).is_err() {
                    STATE.store(FAILED, Ordering::Relaxed);
                }
            },
            &mut f,
        );
        INPUTS_OFF.store(w.inputs_dropped(), Ordering::Relaxed);
        embassy_time::Timer::after_millis(5).await;
    }
}

/// Frames for the USB stream (ADR-0028): `u16` length, then the frame.
/// One producer (the writer, thread mode) and one consumer (the USB link
/// task), which may take a frame piece by piece; a frame goes in whole or
/// not at all, so back-pressure drops whole frames.
pub struct StreamRing<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

// SAFETY: as `FrameRing`: the producer writes bytes before publishing
// `head` (Release), the consumer reads them after observing it (Acquire)
// and frees them by publishing `tail`. `clear` is the consumer's: it moves
// `tail` up to a published `head`, a frame boundary.
unsafe impl<const N: usize> Sync for StreamRing<N> {}

impl<const N: usize> StreamRing<N> {
    const fn new() -> Self {
        Self {
            buf: UnsafeCell::new([0; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    /// Bytes queued (length prefixes included).
    fn used(&self) -> usize {
        let h = self.head.load(Ordering::Acquire);
        let t = self.tail.load(Ordering::Relaxed);
        (h + N - t) % N
    }

    /// Producer: queues a whole frame; false when it does not fit.
    fn push(&self, frame: &[u8]) -> bool {
        let h = self.head.load(Ordering::Relaxed);
        let t = self.tail.load(Ordering::Acquire);
        let need = frame.len() + 2;
        if frame.is_empty() || frame.len() > MAX_FRAME || (h + N - t) % N + need >= N {
            return false;
        }
        let len = u16::try_from(frame.len()).unwrap_or(0).to_le_bytes();
        // SAFETY: the bytes `h .. h + need` (mod N) are free (checked
        // above) and not visible to the consumer until `head` moves.
        let buf = unsafe { &mut *self.buf.get() };
        // Plain index loops, not the iterator chain of `FrameRing::push`:
        // the same generic instance here once made the compiler move it
        // out of line in the control interrupt too (the hotpath gate,
        // ADR-0026, caught it).
        buf[h % N] = len[0];
        buf[(h + 1) % N] = len[1];
        let mut i = 0;
        while i < frame.len() {
            buf[(h + 2 + i) % N] = frame[i];
            i += 1;
        }
        self.head.store((h + need) % N, Ordering::Release);
        true
    }

    /// Consumer: byte `i` after the tail (`i < used()`).
    fn peek(&self, i: usize) -> u8 {
        let t = self.tail.load(Ordering::Relaxed);
        // SAFETY: published by the producer (the caller checked `used`).
        let buf = unsafe { &*self.buf.get() };
        buf[(t + i) % N]
    }

    /// Consumer: the length of the frame at the tail, if one is queued.
    fn front_len(&self) -> Option<usize> {
        (self.used() >= 2).then(|| usize::from(u16::from_le_bytes([self.peek(0), self.peek(1)])))
    }

    /// Consumer: drops `n` bytes.
    fn skip(&self, n: usize) {
        let t = self.tail.load(Ordering::Relaxed);
        self.tail
            .store((t + n.min(self.used())) % N, Ordering::Release);
    }

    /// Consumer: takes `out.len()` bytes (all published: a frame is
    /// queued whole).
    fn read(&self, out: &mut [u8]) {
        let mut i = 0;
        while i < out.len() {
            out[i] = self.peek(i);
            i += 1;
        }
        self.skip(out.len());
    }

    /// Consumer: drops everything queued.
    fn clear(&self) {
        self.tail
            .store(self.head.load(Ordering::Acquire), Ordering::Release);
    }
}

/// ~180 ms of a 1 kHz replay log (~44 KB/s), many seconds of normal mode.
/// CPU-only and all-zero at start, as [`RING`]: in the `cpu_statics` region.
// SAFETY: a `.bss`-kind section: the value is all zero (`new`), which the
// start-up zeroes (`handover.rs`) or cortex-m-rt does (`.bss`).
#[unsafe(link_section = ".bss.oxi_cpu.stream")]
static STREAM: StreamRing<8192> = StreamRing::new();
/// A host reads the stream (the USB link task sets it).
static STREAM_ON: AtomicBool = AtomicBool::new(false);
/// MAV_CMD_LOGGING_STOP holds the stream until a start or a reconnect.
static STREAM_STOPPED: AtomicBool = AtomicBool::new(false);
/// Raised by the link at every (re)start: the writer queues the header
/// again before any other frame of that start.
static STREAM_GEN: AtomicU32 = AtomicU32::new(0);
/// Frames dropped because the host did not take the stream fast enough.
static STREAM_DROPPED: AtomicU32 = AtomicU32::new(0);
/// Log bytes sent in the last full second.
static STREAM_BPS: AtomicU32 = AtomicU32::new(0);
/// Longest write of one LOGGING_DATA into the USB class, us.
pub static STREAM_WRITE_MAX_US: AtomicU32 = AtomicU32::new(0);
/// A partly filled LOGGING_DATA waits at most this long for more bytes.
const STREAM_FLUSH: embassy_time::Duration = embassy_time::Duration::from_millis(20);

/// The USB stream (ADR-0028): every frame the flash writer would write, in
/// order, the header first at every start, into [`STREAM`]; the USB link
/// task sends them as LOGGING_DATA ([`StreamTx`]). Frames that find the
/// ring full are dropped whole, counted, and noted in the stream.
async fn run_stream() -> ! {
    STATE.store(RUNNING, Ordering::Relaxed);
    // The start the header was queued for (`STREAM_GEN`).
    let mut sent_gen = STREAM_GEN.load(Ordering::Relaxed).wrapping_sub(1);
    // The header's frames queued so far for the start `queued_gen`.
    let mut queued = 0usize;
    let mut queued_gen = sent_gen;
    let mut noted = 0u32;
    let mut f = [0u8; MAX_FRAME];
    let mut pump = Pump::new();
    loop {
        let g = STREAM_GEN.load(Ordering::Acquire);
        if STREAM_ON.load(Ordering::Relaxed)
            && sent_gen != g
            && let Some(h) = HEADER.try_get()
        {
            if queued_gen != g {
                queued = 0;
                queued_gen = g;
            }
            if queue_header(h, &mut queued, &mut f) {
                sent_gen = g;
                // Drops of an earlier start are not this start's.
                noted = STREAM_DROPPED.load(Ordering::Relaxed);
            }
        }
        pump.round(
            &mut |b, _| {
                // The stream's header comes from `HEADER` at every start;
                // the ring's copy is the flash writer's.
                if matches!(b.get(2), Some(&(kind::HEADER | kind::PARAMS))) {
                    return;
                }
                // Without a host, or before this start's header, nothing
                // is queued (and nothing counts as dropped).
                if STREAM_ON.load(Ordering::Relaxed)
                    && sent_gen == STREAM_GEN.load(Ordering::Acquire)
                    && !STREAM.push(b)
                {
                    let _ = STREAM_DROPPED.fetch_add(1, Ordering::Relaxed);
                }
            },
            &mut f,
        );
        let d = STREAM_DROPPED.load(Ordering::Relaxed);
        if d != noted && sent_gen == STREAM_GEN.load(Ordering::Acquire) {
            let mut nb = [0u8; 32];
            if let Ok(n) = oxi_log::write_note(NoteReason::Dropped, d - noted, &mut nb)
                && STREAM.push(&nb[..n])
            {
                noted = d;
            }
        }
        embassy_time::Timer::after_millis(5).await;
    }
}

/// Queues the header into [`STREAM`], from frame `queued` on: the header
/// frame, then its `PARAMS` frames (log schema 33). True once all are; a
/// frame that finds the ring full is tried again at the next round.
fn queue_header(h: &LogHeader, queued: &mut usize, f: &mut [u8; MAX_FRAME]) -> bool {
    while *queued <= h.param_frames() {
        let n = match *queued {
            0 => oxi_log::write_header(h, f),
            k => oxi_log::write_params(&h.params, k - 1, f),
        };
        // Every frame fits (a test of `oxi-log`); one that did not would
        // hold the stream, as a header too large for its frame did.
        let Ok(n) = n else { return false };
        if !STREAM.push(&f[..n]) {
            return false;
        }
        *queued += 1;
    }
    true
}

/// The stream's frames as the LOGGING_DATA packer reads them. After a
/// (re)start everything before the header is skipped.
struct Source<'a> {
    awaiting_header: &'a mut bool,
}

impl FrameSource for Source<'_> {
    fn next_len(&mut self) -> Option<usize> {
        loop {
            let n = STREAM.front_len()?;
            // Byte 2 of a frame is its kind.
            if n < 3 || (*self.awaiting_header && STREAM.peek(2 + 2) != kind::HEADER) {
                STREAM.skip(2 + n);
                continue;
            }
            *self.awaiting_header = false;
            STREAM.skip(2);
            return Some(n);
        }
    }

    fn take(&mut self, out: &mut [u8]) {
        STREAM.read(out);
    }
}

/// The USB link task's side of the stream (ADR-0028).
pub struct StreamTx {
    packer: Packer,
    awaiting_header: bool,
    last: embassy_time::Instant,
    window: embassy_time::Instant,
    window_bytes: u32,
}

impl StreamTx {
    /// Not started.
    pub fn new() -> Self {
        let now = embassy_time::Instant::now();
        Self {
            packer: Packer::new(),
            awaiting_header: true,
            last: now,
            window: now,
            window_bytes: 0,
        }
    }

    /// A host reads (a new link session, or MAV_CMD_LOGGING_START): the
    /// stream starts over at the header.
    pub fn restart(&mut self) {
        STREAM.clear();
        self.packer.restart();
        self.awaiting_header = true;
        STREAM_STOPPED.store(false, Ordering::Relaxed);
        STREAM_ON.store(true, Ordering::Relaxed);
        let _ = STREAM_GEN.fetch_add(1, Ordering::Release);
    }

    /// No host (`stopped` false) or MAV_CMD_LOGGING_STOP (`stopped`): the
    /// writer queues nothing meanwhile.
    pub fn pause(&mut self, stopped: bool) {
        STREAM_ON.store(false, Ordering::Relaxed);
        STREAM_STOPPED.store(stopped, Ordering::Relaxed);
        STREAM.clear();
        self.packer.restart();
    }

    /// The stream runs.
    pub fn on(&self) -> bool {
        STREAM_ON.load(Ordering::Relaxed)
    }

    /// The next LOGGING_DATA to send now: a full one, the rest of a frame,
    /// or what has waited [`STREAM_FLUSH`]; `None` when nothing is due.
    pub fn next(&mut self) -> Option<LoggingData> {
        self.rate();
        let used = STREAM.used();
        if used == 0 {
            return None;
        }
        let full = used >= logging::DATA_LEN + 2;
        if !full && !self.packer.mid_record() && self.last.elapsed() < STREAM_FLUSH {
            return None;
        }
        let mut src = Source {
            awaiting_header: &mut self.awaiting_header,
        };
        let m = self.packer.next(&mut src, (0, 0))?;
        self.last = embassy_time::Instant::now();
        Some(m)
    }

    /// One LOGGING_DATA went out: its data bytes, and how long the write
    /// into the USB class took.
    pub fn sent(&mut self, m: &LoggingData, write_us: u32) {
        let _ = STREAM_WRITE_MAX_US.fetch_max(write_us, Ordering::Relaxed);
        self.window_bytes = self.window_bytes.saturating_add(u32::from(m.length));
    }

    /// Bytes a second, over whole seconds.
    fn rate(&mut self) {
        let us = self.window.elapsed().as_micros();
        if us >= 1_000_000 {
            let bps = u64::from(self.window_bytes) * 1_000_000 / us;
            STREAM_BPS.store(u32::try_from(bps).unwrap_or(u32::MAX), Ordering::Relaxed);
            self.window = embassy_time::Instant::now();
            self.window_bytes = 0;
        }
    }
}

/// A stream start or stop asked by a ground-station command, for the USB
/// link loop (0 none, 1 start, 2 stop).
static STREAM_CMD: AtomicU8 = AtomicU8::new(0);

/// MAV_CMD_LOGGING_START (`start`) or MAV_CMD_LOGGING_STOP, for the link
/// loop to apply.
pub fn stream_command(start: bool) {
    STREAM_CMD.store(if start { 1 } else { 2 }, Ordering::Relaxed);
}

/// The command [`stream_command`] left: `Some(true)` start, `Some(false)`
/// stop.
pub fn take_stream_command() -> Option<bool> {
    match STREAM_CMD.swap(0, Ordering::Relaxed) {
        1 => Some(true),
        2 => Some(false),
        _ => None,
    }
}

/// Every other visit of the log line shows a standing choice warning
/// instead of the numbers.
static WARN_TURN: AtomicBool = AtomicBool::new(false);

/// The log status line: `log flash fN K KB drop D hi H feed F us` or `log
/// usb B B/s drop C+S wr W us feed F us` (C: frames the control side lost,
/// S: frames the host did not take in time, W: the longest write of one
/// LOGGING_DATA into USB); with a choice warning standing, every other
/// line is that warning.
pub fn text(t: &mut impl core::fmt::Write) {
    let warn = (REFUSED.load(Ordering::Relaxed) != i32::MIN
        || LOWERED_FROM.load(Ordering::Relaxed) != 0)
        && !WARN_TURN.fetch_xor(true, Ordering::Relaxed);
    if warn && (choice_warning(0, t) || choice_warning(1, t)) {
        return;
    }
    let ctrl = RING.dropped() + STEPS_DROPPED.load(Ordering::Relaxed);
    let feed = FEED_MAX_US.load(Ordering::Relaxed);
    let usb = DEST.load(Ordering::Relaxed) == logdest::USB;
    let _ = match STATE.load(Ordering::Relaxed) {
        RUNNING if usb && STREAM_STOPPED.load(Ordering::Relaxed) => write!(
            t,
            "log usb: stopped (LOGGING_STOP), drop {ctrl}+{}",
            STREAM_DROPPED.load(Ordering::Relaxed)
        ),
        RUNNING if usb && !STREAM_ON.load(Ordering::Relaxed) => write!(
            t,
            "log usb: no host reading, drop {ctrl}+{}",
            STREAM_DROPPED.load(Ordering::Relaxed)
        ),
        RUNNING if usb => write!(
            t,
            "log usb {}B/s drop {ctrl}+{} wr {}us feed {feed}us",
            STREAM_BPS.load(Ordering::Relaxed),
            STREAM_DROPPED.load(Ordering::Relaxed),
            STREAM_WRITE_MAX_US.load(Ordering::Relaxed)
        ),
        RUNNING if download_active() => write!(
            t,
            "log flash f{} PAUSED: download, drop {ctrl}",
            FLIGHT.load(Ordering::Relaxed)
        ),
        RUNNING => {
            let _ = write!(
                t,
                "log flash f{} {}KB drop {ctrl} hi {} feed {feed}us",
                FLIGHT.load(Ordering::Relaxed),
                WRITTEN_KB.load(Ordering::Relaxed),
                RING.high()
            );
            match INPUTS_OFF.load(Ordering::Relaxed) {
                0 => Ok(()),
                off => write!(t, " off {off}"),
            }
        }
        NO_FLASH => write!(t, "log: the flash in the board image did not answer"),
        FAILED => write!(t, "log: FLASH ERROR, logging stopped"),
        SHARED_BUS => write!(t, "log: OFF, flash shares the IMU bus"),
        OFF => write!(t, "log: off (LOG_MODE 0)"),
        NO_DEST => write!(t, "log: none, the board offers no destination"),
        _ => write!(t, "log: starting"),
    };
}
