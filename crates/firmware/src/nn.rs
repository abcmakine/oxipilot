// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door on the board (ADR-0054 stages NNb and NNc),
//! only in an NN-capable image (feature `nn`, from the board's `[nn]`
//! budget).
//!
//! - **The topics** (`tasks.toml`): `SNAPSHOT`, published after the step
//!   while `NN_ENABLE` is 1; `RESULT` (instance 0, the on-board runner)
//!   and `RESULT_1` (instance 1, a companion over MAVLink).
//! - **The control interrupt's side** ([`Feed`]): before the step, the
//!   newest result not handed over yet of an instance its port takes
//!   (`NN_<PORT>_SRC`) goes into `Inputs::nn_result`; after it, the
//!   snapshot is published and the watched port's status is kept for the
//!   status line. With `NN_ENABLE` 0 each side is one branch.
//! - **The runner** ([`runner`]): the reference runner (`core_nn`, model
//!   `example_mlp`) on its own interrupt executor below the I/O one; it
//!   yields between layers, keeps under `NN_DUTY_MAX` and pauses while the
//!   loop is overloaded.
//! - **The companion** ([`LinkTx`], [`companion_frame`]): the link sends
//!   `OXI_NN_SNAPSHOT` at `NN_TX_HZ` and publishes each `OXI_NN_RESULT`
//!   as instance 1.
//! - **The status lines** ([`text`]): what the ports took and refused,
//!   the runner's time and duty, the link's counts.
//! - **The boot check** ([`platform`], [`OffTold`], stage NNe): what this
//!   image can feed the ports with goes to the core once; a port its
//!   source cannot feed is handed no result and the link says once why
//!   (`NN off: <port> <why>`).

use core::fmt::Write as _;

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use core_autopilot::Autopilot;
use core_autopilot::params::Params;
use core_types::Outputs;

use core_types::nn::{NN_OUT_MAX, NN_PORTS, NnPort, NnPortState, NnResult};
use oxi_mavlink::nn::{ResultY, SNAPSHOT_X, SnapshotX};
use oxi_mavlink::{Frame, OxiNnResult, OxiNnSnapshot};

use crate::telemetry::TextBuf;

/// The observation vector of the last step (`NN_ENABLE` 1).
pub static SNAPSHOT: crate::topic::NnSnapshot = crate::topic::NnSnapshot::new();
/// Result instance 0: the on-board runner.
pub static RESULT: crate::topic::NnResult = crate::topic::NnResult::new();
/// Result instance 1: a companion over MAVLink.
pub static RESULT_1: crate::topic::NnResult1 = crate::topic::NnResult1::new();

/// The door ran in the last step (`NN_ENABLE` 1).
static ON: AtomicBool = AtomicBool::new(false);
/// The watched port (the first whose mode is not off; `NN_PORTS`: none),
/// its state (`NnPortState` as a number), age (steps) and the bits of its
/// first term component (the monitor's score).
static WATCH: AtomicU8 = AtomicU8::new(NN_PORTS as u8);
static WATCH_STATE: AtomicU8 = AtomicU8::new(0);
static WATCH_AGE: AtomicU32 = AtomicU32::new(u32::MAX);
static WATCH_TERM: AtomicU32 = AtomicU32::new(0);
/// Every port's tally summed: ok, foreign hash, stale, non-finite,
/// wrong length, out of distribution.
static TALLY: [AtomicU32; 6] = [const { AtomicU32::new(0) }; 6];
/// Results of an instance the port they name does not take, or for a port
/// that fails its boot check.
static UNROUTED: AtomicU32 = AtomicU32::new(0);
/// The runner: its last inference's compute time (µs, without the
/// yields), its share of the last second (0.01 %), inferences, turns
/// skipped (duty or overload), its state ([`RunState`]).
static RUN_US: AtomicU32 = AtomicU32::new(0);
static RUN_DUTY: AtomicU32 = AtomicU32::new(0);
static RUNS: AtomicU32 = AtomicU32::new(0);
static RUN_SKIPS: AtomicU32 = AtomicU32::new(0);
static RUN_STATE: AtomicU8 = AtomicU8::new(RunState::Idle as u8);
/// The companion link: snapshots sent, results received.
static TX: AtomicU32 = AtomicU32::new(0);
static RX: AtomicU32 = AtomicU32::new(0);

/// What the runner is doing.
#[derive(Clone, Copy)]
#[repr(u8)]
enum RunState {
    /// `NN_ENABLE` 0 or `NN_RUN_HZ` 0.
    Idle = 0,
    /// Running.
    Running = 1,
    /// Paused: the control loop is overloaded.
    Overload = 2,
    /// Skipping a turn: over `NN_DUTY_MAX`.
    Duty = 3,
    /// A snapshot input could not be read (a non-finite signal is taken as
    /// 0 and counted as out of distribution; this is an inference that
    /// failed).
    Failed = 4,
}

/// The control interrupt's NN state (in `Ctrl`).
pub struct Feed {
    /// `RESULT.published()` and `RESULT_1.published()` already handed over.
    seen: [u64; 2],
    /// Steps since the status was last stored.
    since: u8,
}

/// What this image can feed the ports with: the reference runner's model
/// and the board's `[nn]` budget (from `build.rs`).
pub fn platform() -> core_autopilot::nn::NnPlatform {
    use core_nn::models::example_mlp as m;
    core_autopilot::nn::NnPlatform {
        runner: Some(core_autopilot::nn::NnRunner {
            hash: m::HASH,
            macs: m::MACS,
            #[allow(clippy::cast_possible_truncation, reason = "six inputs")]
            inputs: m::INPUTS as u8,
        }),
        step_macs_per_ms: env!("OXI_NN_MACS_PER_MS").parse().unwrap_or(0),
    }
}

/// Whether port `port` passes its boot check now (a port that does not is
/// handed no result).
fn fed(p: &Params, port: u8) -> bool {
    NnPort::from_u8(port).is_some_and(|q| {
        core_autopilot::nn::boot::check(q, p, &platform(), f32::from(crate::boot::loop_hz()))
            .is_none()
    })
}

/// The `NN off:` lines already sent, per port (the link's, not shared).
pub struct OffTold {
    told: [u8; NN_PORTS],
}

impl OffTold {
    /// Nothing told.
    pub const fn new() -> Self {
        Self {
            told: [0; NN_PORTS],
        }
    }

    /// The next `NN off: <port> <why>` line: once for each port in use
    /// (`NN_<PORT>_MODE` not 0) that fails its boot check, again when the
    /// reason changes, and again after `NN_ENABLE` went to 0 and back.
    pub fn next(&mut self, t: &mut TextBuf) -> bool {
        use core_autopilot::nn::{NnOff, boot, port_mode, port_name};
        let Some(p) = crate::params::TABLE.latest() else {
            return false;
        };
        if p.nn.enable != 1 {
            self.told = [0; NN_PORTS];
            return false;
        }
        let platform = platform();
        let hz = f32::from(crate::boot::loop_hz());
        for port in NnPort::ALL {
            let off = if port_mode(&p, port) == 0 {
                None
            } else {
                boot::check(port, &p, &platform, hz)
            };
            let code = match off {
                None => 0,
                Some(NnOff::NoSource) => 1,
                Some(NnOff::Latency) => 2,
                Some(NnOff::Budget) => 3,
                Some(NnOff::Model { .. }) => 4,
                Some(NnOff::Input { .. }) => 5,
            };
            let told = &mut self.told[port as usize];
            if code == *told {
                continue;
            }
            *told = code;
            if let Some(off) = off {
                let _ = write!(t, "NN off: {} ", port_name(port));
                let _ = off.write(t);
                return true;
            }
        }
        false
    }
}

/// The result instance port `port` takes (`NN_<PORT>_SRC`).
fn source(p: &Params, port: u8) -> Option<usize> {
    let s = &p.nn_platform;
    let v = match NnPort::from_u8(port)? {
        NnPort::Monitor => s.mon_src,
        NnPort::RateFeedforward => s.rate_ff_src,
        NnPort::RateSetpointResidual => s.rate_sp_src,
        NnPort::AccelerationResidual => s.acc_src,
        NnPort::HoverThrust => s.hover_src,
    };
    usize::try_from(v).ok()
}

impl Feed {
    /// Nothing handed over yet.
    pub const fn new() -> Self {
        Self {
            seen: [0; 2],
            since: 0,
        }
    }

    /// This step's result for the core (`Inputs::nn_result`): `None` with
    /// `NN_ENABLE` 0, after one branch.
    #[inline]
    pub fn take(&mut self, p: &Params) -> Option<NnResult> {
        if p.nn.enable != 1 {
            return None;
        }
        self.take_on(p)
    }

    /// The newest result of each instance once; one a step (a second
    /// instance's waits for the next step). A result whose port takes the
    /// other instance is dropped and counted.
    #[inline(never)]
    fn take_on(&mut self, p: &Params) -> Option<NnResult> {
        for (i, topic) in [&RESULT, &RESULT_1].into_iter().enumerate() {
            let n = topic.published();
            if n == self.seen[i] {
                continue;
            }
            self.seen[i] = n;
            let Some(r) = topic.latest() else {
                continue;
            };
            if source(p, r.port) == Some(i) && fed(p, r.port) {
                return Some(r);
            }
            let _ = UNROUTED.fetch_add(1, Ordering::Relaxed);
        }
        None
    }

    /// After the step: the snapshot and the status (`NN_ENABLE` 1); one
    /// branch otherwise.
    #[inline]
    pub fn after(&mut self, ap: &Autopilot, o: &Outputs) {
        if ap.nn_on() {
            self.after_on(ap, o);
        } else if ON.load(Ordering::Relaxed) {
            ON.store(false, Ordering::Relaxed);
        }
    }

    #[inline(never)]
    fn after_on(&mut self, ap: &Autopilot, o: &Outputs) {
        if let Some(s) = ap.nn_snapshot() {
            SNAPSHOT.publish(s);
        }
        ON.store(true, Ordering::Relaxed);
        // The status a few times a second is enough for a 1 Hz line.
        self.since = self.since.wrapping_add(1);
        if self.since < 50 {
            return;
        }
        self.since = 0;
        let mut watch = NN_PORTS;
        let mut k = 0;
        while k < NN_PORTS {
            if o.nn[k].state != NnPortState::Off {
                watch = k;
                break;
            }
            k += 1;
        }
        #[allow(clippy::cast_possible_truncation, reason = "five ports")]
        WATCH.store(watch as u8, Ordering::Relaxed);
        if let Some(s) = o.nn.get(watch) {
            WATCH_STATE.store(s.state as u8, Ordering::Relaxed);
            WATCH_AGE.store(u32::from(s.age), Ordering::Relaxed);
            WATCH_TERM.store(s.term[0].to_bits(), Ordering::Relaxed);
        }
        let mut t = core_autopilot::nn::Tally::default();
        for p in NnPort::ALL {
            t = t.plus(ap.nn_tally(p));
        }
        let v = [t.ok, t.foreign, t.stale, t.nonfinite, t.shape, t.ood];
        let mut i = 0;
        while i < TALLY.len() {
            TALLY[i].store(v[i], Ordering::Relaxed);
            i += 1;
        }
    }
}

/// The on-board runner (ADR-0054 section 8): the reference runner with
/// model `example_mlp` on the NN executor. It reads the newest snapshot at
/// `NN_RUN_HZ`, picks its six inputs by `NN_RUN_IN0`..`5`, runs one layer
/// at a time with a yield between, and publishes result instance 0 for
/// port `NN_RUN_PORT`. It pauses while the loop is overloaded and skips a
/// turn above `NN_DUTY_MAX` of the last second.
#[embassy_executor::task]
pub async fn runner() -> ! {
    use core_nn::models::example_mlp as m;
    let mut last_seq: Option<u32> = None;
    let mut window_start = embassy_time::Instant::now();
    let mut window_busy_us: u64 = 0;
    loop {
        let Some(p) = crate::params::TABLE.latest() else {
            embassy_time::Timer::after_millis(100).await;
            continue;
        };
        let run = &p.nn_platform;
        if p.nn.enable != 1 || run.run_hz <= 0 {
            RUN_STATE.store(RunState::Idle as u8, Ordering::Relaxed);
            embassy_time::Timer::after_millis(100).await;
            continue;
        }
        let period_us = 1_000_000 / u64::try_from(run.run_hz).unwrap_or(1).max(1);
        embassy_time::Timer::after_micros(period_us).await;
        // The duty over the last second.
        let now = embassy_time::Instant::now();
        let elapsed_us = now.duration_since(window_start).as_micros();
        if elapsed_us >= 1_000_000 {
            let duty = window_busy_us.saturating_mul(10_000) / elapsed_us.max(1);
            RUN_DUTY.store(u32::try_from(duty).unwrap_or(u32::MAX), Ordering::Relaxed);
            window_start = now;
            window_busy_us = 0;
        }
        let load = crate::shared::LOAD_PERCENT.load(Ordering::Relaxed);
        if load != u32::MAX && load >= oxi_board::load::OVERLOAD_PERCENT {
            RUN_STATE.store(RunState::Overload as u8, Ordering::Relaxed);
            let _ = RUN_SKIPS.fetch_add(1, Ordering::Relaxed);
            continue;
        }
        let max = u64::try_from(run.duty_max.clamp(1, 90)).unwrap_or(50);
        if window_busy_us.saturating_mul(100) > max.saturating_mul(elapsed_us.max(1)) {
            RUN_STATE.store(RunState::Duty as u8, Ordering::Relaxed);
            let _ = RUN_SKIPS.fetch_add(1, Ordering::Relaxed);
            continue;
        }
        let Some(s) = SNAPSHOT.latest() else {
            continue;
        };
        if last_seq == Some(s.seq) {
            continue;
        }
        last_seq = Some(s.seq);
        // The inputs; a non-finite (unknown) signal is taken as 0 and
        // counted out of distribution.
        let idx = [
            run.run_in0,
            run.run_in1,
            run.run_in2,
            run.run_in3,
            run.run_in4,
            run.run_in5,
        ];
        let mut x = [0.0_f32; m::INPUTS];
        let mut unknown: u8 = 0;
        for (v, i) in x.iter_mut().zip(idx) {
            let got = usize::try_from(i)
                .ok()
                .filter(|&i| i < usize::from(s.len))
                .and_then(|i| s.x.get(i).copied())
                .filter(|v| v.is_finite());
            match got {
                Some(g) => *v = g,
                None => unknown = unknown.saturating_add(1),
            }
        }
        let cycles = platform_embassy::cycles::count;
        let mut busy: u32 = 0;
        let t0 = cycles();
        let pass = core_nn::pass::Pass::start(&m::MODEL, &x);
        busy = busy.wrapping_add(cycles().wrapping_sub(t0));
        let Some(mut pass) = pass else {
            RUN_STATE.store(RunState::Failed as u8, Ordering::Relaxed);
            continue;
        };
        let out = loop {
            let t0 = cycles();
            let step = pass.layer(&m::MODEL);
            let done = match step {
                Some(true) => Some(pass.finish(&m::MODEL)),
                Some(false) => None,
                None => Some(None),
            };
            busy = busy.wrapping_add(cycles().wrapping_sub(t0));
            if let Some(r) = done {
                break r;
            }
            // Between layers: whatever else waits on this executor's
            // priority or above runs first.
            embassy_futures::yield_now().await;
        };
        let us = busy / crate::boot::CYCLES_PER_US;
        RUN_US.store(us, Ordering::Relaxed);
        window_busy_us = window_busy_us.saturating_add(u64::from(us));
        let Some(out) = out else {
            RUN_STATE.store(RunState::Failed as u8, Ordering::Relaxed);
            continue;
        };
        RUN_STATE.store(RunState::Running as u8, Ordering::Relaxed);
        let _ = RUNS.fetch_add(1, Ordering::Relaxed);
        let port = u8::try_from(run.run_port).unwrap_or(0);
        let want = NnPort::from_u8(port).map_or(0, core_autopilot::nn::port_len);
        // A port wider than the model gets the model's outputs (and refuses
        // them for their length: visible in the counts).
        let len = usize::from(want).min(m::OUTPUTS).min(NN_OUT_MAX);
        let mut y = [0.0; NN_OUT_MAX];
        y[..len].copy_from_slice(&out.y[..len]);
        RESULT.publish(NnResult {
            port,
            #[allow(clippy::cast_possible_truncation, reason = "at most NN_OUT_MAX")]
            len: len as u8,
            seq: s.seq,
            model_hash: m::HASH,
            ood: out.ood.saturating_add(unknown),
            y,
        });
    }
}

/// The link's snapshot sender (`OXI_NN_SNAPSHOT` at `NN_TX_HZ`).
pub struct LinkTx {
    next: embassy_time::Instant,
    last_seq: Option<u32>,
    period_ms: u64,
}

impl LinkTx {
    /// Nothing sent yet.
    pub fn new() -> Self {
        Self {
            next: embassy_time::Instant::now(),
            last_seq: None,
            period_ms: 0,
        }
    }

    /// The snapshot to send now, if one is due and new.
    pub fn due(&mut self) -> Option<OxiNnSnapshot> {
        let p = crate::params::TABLE.latest()?;
        let hz = p.nn_platform.tx_hz;
        if p.nn.enable != 1 || hz <= 0 {
            self.period_ms = 0;
            return None;
        }
        self.period_ms = (1000 / u64::try_from(hz).unwrap_or(1).max(1)).max(1);
        let now = embassy_time::Instant::now();
        if now < self.next {
            return None;
        }
        let period = embassy_time::Duration::from_millis(self.period_ms);
        self.next = if now > self.next + period {
            now + period
        } else {
            self.next + period
        };
        let s = SNAPSHOT.latest()?;
        if self.last_seq == Some(s.seq) {
            return None;
        }
        self.last_seq = Some(s.seq);
        let n = usize::from(s.len).min(SNAPSHOT_X);
        let mut x = [f32::NAN; SNAPSHOT_X];
        x[..n].copy_from_slice(&s.x[..n]);
        let _ = TX.fetch_add(1, Ordering::Relaxed);
        Some(OxiNnSnapshot {
            t_us: s.t_us,
            seq: s.seq,
            flags: s.flags,
            x: SnapshotX(x),
            schema: s.schema,
            #[allow(clippy::cast_possible_truncation, reason = "at most 59")]
            len: n as u8,
        })
    }

    /// Snapshots are being sent (`NN_ENABLE` 1 and `NN_TX_HZ` above 0).
    pub const fn active(&self) -> bool {
        self.period_ms != 0
    }

    /// The link's receive wait, ms: no longer than the snapshot period.
    pub fn poll_ms(&self, poll_ms: u64) -> u64 {
        if self.period_ms == 0 {
            poll_ms
        } else {
            poll_ms.min(self.period_ms)
        }
    }
}

/// A companion's `OXI_NN_RESULT`: published as result instance 1. `true`
/// when the frame was one.
pub fn companion_frame(f: &Frame) -> bool {
    let Some(r) = f.parse::<OxiNnResult>() else {
        return false;
    };
    let _ = RX.fetch_add(1, Ordering::Relaxed);
    let ResultY(y) = r.y;
    RESULT_1.publish(NnResult {
        port: r.port,
        len: r.len,
        seq: r.seq,
        model_hash: r.model_hash,
        ood: r.ood,
        y,
    });
    true
}

/// Status lines while `NN_ENABLE` is 1 (none at 0).
pub const LINES: u32 = 3;

/// Whether the status lines are due (`NN_ENABLE` 1).
pub fn on() -> bool {
    ON.load(Ordering::Relaxed)
}

/// Status line `k` (0..[`LINES`]).
pub fn text(t: &mut TextBuf, k: u32) {
    let ld = |a: &AtomicU32| a.load(Ordering::Relaxed);
    match k {
        0 => {
            let w = usize::from(WATCH.load(Ordering::Relaxed));
            let name = ["mon", "rate_ff", "rate_sp", "acc", "hover"];
            let Some(port) = name.get(w) else {
                let _ = write!(t, "nn on: every port off (NN_*_MODE 0)");
                return;
            };
            let state = match WATCH_STATE.load(Ordering::Relaxed) {
                1 => "shadow",
                2 => "standby",
                3 => "engaged",
                4 => "latched",
                _ => "off",
            };
            let src = crate::params::TABLE.latest().and_then(|p| {
                #[allow(clippy::cast_possible_truncation, reason = "five ports")]
                source(&p, w as u8)
            });
            let _ = write!(t, "nn {port} {state} src{}", src.unwrap_or(9));
            match ld(&WATCH_AGE) {
                a if a >= u32::from(u16::MAX) => {
                    let _ = write!(t, " age -");
                }
                a => {
                    let _ = write!(t, " age {a}");
                }
            }
            let term = f32::from_bits(ld(&WATCH_TERM));
            let _ = write!(t, " y0 {term:.3}");
        }
        1 => {
            let _ = write!(
                t,
                "nn ok {} stale {} hash {} nan {} len {} ood {}",
                ld(&TALLY[0]),
                ld(&TALLY[2]),
                ld(&TALLY[1]),
                ld(&TALLY[3]),
                ld(&TALLY[4]),
                ld(&TALLY[5])
            );
        }
        _ => {
            let state = match RUN_STATE.load(Ordering::Relaxed) {
                1 => "run",
                2 => "overload",
                3 => "duty",
                4 => "fail",
                _ => "idle",
            };
            let d = ld(&RUN_DUTY);
            let _ = write!(
                t,
                "nn {state} {}us {}.{:02}% n {} tx {} rx {}",
                ld(&RUN_US),
                d / 100,
                d % 100,
                ld(&RUNS),
                ld(&TX),
                ld(&RX)
            );
            let skips = ld(&RUN_SKIPS) + ld(&UNROUTED);
            if skips > 0 {
                let _ = write!(t, " sk {skips}");
            }
        }
    }
}
