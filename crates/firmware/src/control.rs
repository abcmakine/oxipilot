// SPDX-License-Identifier: BSD-3-Clause
//! The control step (ADR-0002): one call per period of the family's loop
//! timer, from its interrupt (`TIM6_DAC` on the STM32). It reads the IMU,
//! takes what the I/O tasks published since the last step, runs
//! `Autopilot::step`, logs, drives the outputs, feeds the watchdog and keeps
//! the loop's time and load figures. Nothing here belongs to an MCU
//! family: the cycle counter is the platform layer's
//! (`platform_embassy::cycles`), the timer and its overrun flag stay with
//! the interrupt that calls this.

use core::sync::atomic::Ordering;
use core_types::{ImuSample, Inputs, Timestamp};

use oxi_drivers::Imu as _;
use oxi_hal::Watchdog as _;

use crate::boot::{CYCLES_PER_US, loop_hz, power_hold};
#[cfg(any(oxi_family = "stm32h7", oxi_family = "k3"))]
use crate::sensors;
use crate::shared::{
    BARO, BARO_STEP_MAX_US, BATTERY_LOW, CTRL, EVENT_OUTPUTS, GCS_HEARTBEATS, IMU_ERRORS,
    IMU_TEMP_DC, LOAD_MAX_PERCENT, LOAD_PERCENT, LOOP_LAST_US, LOOP_MAX_US, OUTPUTS,
    PLAIN_STEP_MAX_US, PREARM, PREARM_ARMED, PREARM_MS, PREARM_OK, PREARM_REFUSED, WORST, YAW_OSC,
    YAW_OSC_MAX,
};
use crate::{battery, bdshot, escid, gnss, log, mag, notices, params, plans, rc};

/// One control step. Inlined into the timer interrupt, so the step's
/// machine code is the one it had there (ADR-0026, gate `hotpath`). The
/// control state is set up before the timer starts, so the early return
/// (no state) never runs while the loop does.
#[inline(always)]
pub(crate) fn control_tick() {
    let cycles = platform_embassy::cycles::count;
    let start = cycles();
    let had_baro;
    // Cycle counts at the section borders, and the step's load flags.
    let mut at = [start; 4];
    let mut flags: u32;
    let now_us = embassy_time::Instant::now().as_micros();
    // SAFETY: only this handler uses CTRL once the timer runs (IsrCell).
    let slot = unsafe { &mut *CTRL.0.get() };
    {
        let Some(c) = slot.as_mut() else {
            return;
        };
        let t = Timestamp::from_micros(now_us.saturating_sub(c.t0_us));
        // The other image's clock (ADR-0031 P8b): its samples carry this
        // step's time base.
        #[cfg(oxi_shm)]
        crate::target::hal_words::write_core_time(t.as_micros());
        let mut sample: Option<ImuSample> = None;
        if let Some(imu) = c.imu.as_mut() {
            match imu.read(t) {
                Ok(mut s) => {
                    #[allow(clippy::cast_possible_truncation, reason = "plausible range")]
                    IMU_TEMP_DC.store((s.temp_c * 10.0) as i32, Ordering::Relaxed);
                    #[cfg(not(oxi_family = "stm32f4"))]
                    sensors::count_sample();
                    s.gyro_rps = platform_embassy::board::mount(&c.mount, s.gyro_rps);
                    s.accel_mps2 = platform_embassy::board::mount(&c.mount, s.accel_mps2);
                    sample = Some(s);
                }
                Err(oxi_drivers::DriverError::DataNotReady) => {}
                Err(_) => {
                    let _ = IMU_ERRORS.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        at[0] = cycles();
        let imu = sample.as_slice();
        let n = BARO.published();
        let baro = if n == c.baro_seen {
            None
        } else {
            c.baro_seen = n;
            BARO.latest()
        };
        let mut ups = [core_types::ParamUpdate {
            t,
            id: core_types::ParamId::from_bytes([0; 16]),
            value: core_types::ParamValue::Bool(false),
        }; 4];
        let k = c.param_rx.drain_into(&mut ups);
        for u in &mut ups[..k] {
            u.t = t;
        }
        // As many as the core takes in one step; more wait in the topic.
        let mut cmds = [core_types::StampedCommand {
            t,
            source: core_types::CommandSource::GroundStation,
            command: core_types::Command::Disarm,
        }; core_types::MAX_COMMANDS_PER_STEP];
        let nc = c.cmd_rx.drain_into(&mut cmds);
        for x in &mut cmds[..nc] {
            x.t = t;
        }
        had_baro = baro.is_some();
        let n = battery::SAMPLE.published();
        let bat = if n == c.battery_seen {
            None
        } else {
            c.battery_seen = n;
            battery::SAMPLE.latest().map(|mut s| {
                s.t = t;
                s
            })
        };
        let n = rc::FRAME.published();
        let rc_in = if n == c.rc_seen {
            None
        } else {
            c.rc_seen = n;
            rc::FRAME.latest().map(|mut r| {
                r.t = t;
                r
            })
        };
        #[allow(
            clippy::cast_possible_truncation,
            reason = "wraps after 49 days, test ends first"
        )]
        let now_ms = (now_us / 1000) as u32;
        let n = gnss::FIX.published();
        let fix = if n == c.gnss_seen {
            None
        } else {
            c.gnss_seen = n;
            gnss::FIX.latest()
        };
        let n = mag::SAMPLE.published();
        let compass = if n == c.mag_seen {
            None
        } else {
            c.mag_seen = n;
            mag::SAMPLE.latest()
        };
        // ESC replies decoded since the last step (bidirectional DShot).
        let n = bdshot::SAMPLE.published();
        let rpm = if n == c.rpm_seen {
            None
        } else {
            c.rpm_seen = n;
            bdshot::SAMPLE.latest().map(|mut s| {
                s.t = t;
                s
            })
        };
        let n = GCS_HEARTBEATS.load(Ordering::Relaxed);
        let gcs_heartbeat = n != c.gcs_seen;
        c.gcs_seen = n;
        // A network's result (ADR-0054): one branch with NN_ENABLE 0.
        #[cfg(feature = "nn")]
        let nn_result = c.nn.take(c.ap.params());
        let fence = plans::fence_offered();
        let inputs = Inputs {
            imu,
            baro: baro.as_slice(),
            esc_rpm: rpm.as_slice(),
            battery: bat.as_slice(),
            gnss: fix.as_slice(),
            mag: compass.as_slice(),
            rc: rc_in,
            params: &ups[..k],
            commands: &cmds[..nc],
            // ADR-0018: an ESC link session has (or just had) the pins;
            // ADR-0024: the power co-processor reports charging or USB
            // (waived under the bench profile).
            motor_outputs_held: escid::held(now_ms) || power_hold(),
            // The last full 1 s window averaged at or above 80 %.
            system_overloaded: c.load.overloaded(),
            gcs_heartbeat,
            // A completed mission upload, or the mission loaded at boot
            // (ADR-0057 NP1, `plans.rs`).
            mission: plans::offered(),
            // The fence in force, when it changed (ADR-0057 NP6).
            fence: fence.as_ref().map(plans::FenceOffer::items),
            #[cfg(feature = "nn")]
            nn_result,
            ..Inputs::empty()
        };
        let before = cycles();
        let o = c.ap.step(t, &inputs);
        if inputs.mission.is_some() {
            plans::answered(&o);
        }
        plans::serve(&c.ap);
        let c0 = cycles();
        at[1] = c0.wrapping_sub(before);
        c.log.step(t, &inputs, &o);
        at[2] = cycles().wrapping_sub(c0);
        log::FEED_MAX_US.fetch_max(at[2] / CYCLES_PER_US, Ordering::Relaxed);
        flags = u32::from(had_baro)
            | u32::from(inputs.rc.is_some()) << 1
            | u32::from(nc > 0) << 2
            | u32::from(k > 0) << 3
            | u32::from(o.is_armed()) << 4
            | u32::from(!o.events.is_empty()) << 5;
        notices::scan(&o);
        if let Some(y) = c.yaw_osc.add(o.state.gyro_rps.z) {
            YAW_OSC.store(y, Ordering::Relaxed);
            YAW_OSC_MAX.fetch_max(y, Ordering::Relaxed);
        }
        let before = cycles();
        // While an ESC link session owns the motor pins no DShot frame is
        // sent at all (its masked section would cut a UART bit).
        let esc_owned = escid::after_step(o.is_armed());
        if let (false, Some(m)) = (esc_owned, c.motors.as_mut()) {
            let thr = usize::try_from(c.ap.params().rc.map_thr - 1).unwrap_or(2);
            m.update(
                &o,
                now_ms,
                rc::channel_up(thr),
                c.ap.params(),
                c.ap.battery(),
            );
        }
        at[3] = cycles().wrapping_sub(before);
        // The observation vector out, after the motors (ADR-0054).
        #[cfg(feature = "nn")]
        c.nn.after(&c.ap, &o);
        if o.events
            .iter()
            .any(|(_, e)| !matches!(e, core_types::Event::ActuatorSaturated))
        {
            EVENT_OUTPUTS.publish(o);
        }
        OUTPUTS.publish(o);
        c.since_table = c.since_table.saturating_add(1);
        if k > 0 || c.since_table >= c.table_every {
            flags |= 1 << 6;
            params::TABLE.publish(*c.ap.params());
            c.since_table = 0;
        }
        // Pre-arm answer (B7a): the core's own arm check, read-only, at
        // most every 100 ms and only on a step with room: one that so far
        // took less than half the worst step seen (so this never makes a
        // worst step), or less than half the loop period. The second
        // rule is for a board whose steps all take about the same time
        // (an IMU read over I2C dominates): there the first never held
        // and the vehicle never reported its arm check (Crazyflie,
        // 2026-11-19). The telemetry task reports the answer.
        c.since_prearm = c.since_prearm.saturating_add(1);
        let so_far_us = cycles().wrapping_sub(start) / CYCLES_PER_US;
        if c.since_prearm >= c.prearm_every
            && (so_far_us.saturating_mul(2) < LOOP_MAX_US.load(Ordering::Relaxed)
                || so_far_us.saturating_mul(2) < 1_000_000 / u32::from(loop_hz().max(1)))
        {
            c.since_prearm = 0;
            let low =
                c.ap.battery()
                    .below_warning(core_autopilot::params::battery(c.ap.params()));
            BATTERY_LOW.store(low, Ordering::Relaxed);
            let v = if flags & (1 << 4) != 0 {
                PREARM_ARMED
            } else {
                c.ap.arm_refusal(t)
                    .map_or(PREARM_OK, |r| PREARM_REFUSED | r as u32)
            };
            PREARM.store(v, Ordering::Relaxed);
            PREARM_MS.store(now_ms.max(1), Ordering::Relaxed);
        }
        c.wdg.feed();
    }
    let us = cycles().wrapping_sub(start) / CYCLES_PER_US;
    escid::note_step(us);
    if let Some(c) = slot.as_mut()
        && let Some(p) = c.load.add(us)
    {
        LOAD_PERCENT.store(p, Ordering::Relaxed);
        LOAD_MAX_PERCENT.store(c.load.max_percent(), Ordering::Relaxed);
    }
    LOOP_LAST_US.store(us, Ordering::Relaxed);
    if us > LOOP_MAX_US.fetch_max(us, Ordering::Relaxed) {
        #[allow(clippy::cast_possible_truncation, reason = "seconds since boot")]
        let parts = [
            us,
            (now_us / 1_000_000) as u32,
            at[0].wrapping_sub(start) / CYCLES_PER_US,
            at[1] / CYCLES_PER_US,
            at[2] / CYCLES_PER_US,
            at[3] / CYCLES_PER_US,
            flags,
        ];
        // An index loop (ADR-0026): measured, a `zip` here became a
        // `Zip::next` call once telemetry code used the same adapters.
        let mut k = 0;
        while k < WORST.len() && k < parts.len() {
            WORST[k].store(parts[k], Ordering::Relaxed);
            k += 1;
        }
    }
    if had_baro {
        BARO_STEP_MAX_US.fetch_max(us, Ordering::Relaxed);
    } else {
        PLAIN_STEP_MAX_US.fetch_max(us, Ordering::Relaxed);
    }
}
