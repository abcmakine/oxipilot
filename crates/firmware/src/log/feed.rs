// SPDX-License-Identifier: BSD-3-Clause
//! The control loop's side of the log: blocks of steps and thinned
//! outputs ([`Feed`]), the normal mode's raw steps and their encoder task.

use super::*;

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
pub(super) const NORMAL_OUTPUT_MS: u64 = 40;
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
pub(super) const THIN_OUTPUT_MS: u64 = 1000;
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

/// ~70 ms of normal-mode steps (~400 a second). CPU-only (the control
/// interrupt pushes, `log_encoder` pops into [`RING`]; no DMA reads it):
/// in the MCU table's spare CPU-only region when it has one (the F405's
/// CCM RAM, DL-new; `build.rs`), in `.data` otherwise. Its initial value
/// is not all zero, so it is a `.data`-kind section that the start-up
/// copies from flash.
// SAFETY: a `.data`-kind section: its image is copied before any Rust
// code runs (`targets/stm32/handover.rs`) or by cortex-m-rt (`.data`).
#[unsafe(link_section = ".data.oxi_cpu.steps")]
static STEPS: Queue<RawStep, 32> = Queue::new();
pub(super) static STEPS_DROPPED: AtomicU32 = AtomicU32::new(0);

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

/// The control loop's latest `Pace`, for the writer's output rate.
pub(super) static PACE: AtomicU8 = AtomicU8::new(Pace::Full as u8);

/// Longest log feed in a control step, us (measured on the board).
pub static FEED_MAX_US: AtomicU32 = AtomicU32::new(0);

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
