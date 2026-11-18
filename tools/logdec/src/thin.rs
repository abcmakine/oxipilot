// SPDX-License-Identifier: GPL-3.0-or-later
//! What a board in `LOG_MODE` 1 would have logged of a replay log.
//!
//! The same selection as the firmware's normal mode
//! (`crates/firmware/src/log.rs`, `step_normal`, and its writer): the IMU
//! of every 4th step, an RC frame when one arrives at least 100 steps
//! after the last logged one, baro whenever it comes, parameter changes,
//! the first command of a step and the held/overloaded flags; the outputs
//! every 40 ms; the arm-state pace of `oxi_log::pace` (thin and then
//! stopped while disarmed). GNSS and magnetometer are not in the normal
//! mode, so they are dropped too. The header says `LOG_MODE` 1.
//!
//! Used to check that an analysis gives the same answer on the normal-mode
//! log of a flight as on its replay log (SITL writes replay logs only).
//! A mirror of the firmware's rules, not the firmware itself: if those
//! rules change, this has to follow.

use core_types::{Inputs, Outputs, ParamId, ParamValue};
use oxi_log::pace::{Pace, Pacer};
use oxi_log::{
    BlockWriter, Frames, LogHeader, LoggedStep, decode_block, decode_outputs, kind, write_header,
    write_outputs,
};

/// Normal mode: IMU from every this many steps (the firmware's `IMU_EVERY`).
const IMU_EVERY: u64 = 4;
/// Normal mode: an RC frame at most every this many steps (`RC_EVERY`).
const RC_EVERY: u64 = 100;
/// Normal mode: outputs this often, µs (`NORMAL_OUTPUT_MS`).
const OUTPUT_US: u64 = 40_000;
/// Disarmed (thin pace): IMU every this many steps.
const THIN_IMU_EVERY: u64 = 100;
/// Disarmed (thin pace): baro and RC every this many steps.
const THIN_SLOW_EVERY: u64 = 1000;
/// Disarmed (thin pace): outputs this often, µs.
const THIN_OUTPUT_US: u64 = 1_000_000;
/// Steps per block, as the firmware's encoder.
const BLOCK_STEPS: u32 = 10;

struct Thinner {
    out: Vec<u8>,
    buf: Vec<u8>,
    block: Box<BlockWriter<512>>,
    in_block: u32,
    k: u64,
    rc_on_change: Option<RcOnChange>,
    rc_last: Option<[u16; 4]>,
    rc_at: Option<u64>,
    baro_at: Option<u64>,
    out_at: Option<u64>,
    pacer: Pacer,
    pace: Pace,
    armed: bool,
    held: bool,
    overloaded: bool,
}

impl Thinner {
    fn flush(&mut self) {
        if self.in_block > 0 {
            self.out.extend_from_slice(self.block.finish());
            self.in_block = 0;
        }
    }

    fn step(&mut self, s: &LoggedStep) {
        self.k += 1;
        self.pace = self.pacer.pace(s.t.as_micros(), self.armed);
        let (imu_every, rc_every, baro_every) = match self.pace {
            Pace::Full => (IMU_EVERY, RC_EVERY, 1),
            Pace::Thin => (THIN_IMU_EVERY, THIN_SLOW_EVERY, THIN_SLOW_EVERY),
            Pace::Stopped => (0, 0, 0),
        };
        let due = |at: Option<u64>, every: u64, k: u64| {
            every != 0 && at.is_none_or(|a| k.saturating_sub(a) >= every)
        };
        let imu = (imu_every != 0 && self.k.is_multiple_of(imu_every))
            .then(|| s.imu.first().copied())
            .flatten();
        let changed = |r: &core_types::RcInput| {
            self.rc_on_change.is_some_and(|c| {
                rc_every != 0
                    && self
                        .rc_at
                        .is_none_or(|a| self.k.saturating_sub(a) >= c.min_steps)
                    && self.rc_last.is_none_or(|l| {
                        l.iter()
                            .zip(&r.channels[..4])
                            .any(|(a, b)| a.abs_diff(*b) > c.threshold_us)
                    })
            })
        };
        let rc =
            s.rc.filter(|r| due(self.rc_at, rc_every, self.k) || changed(r));
        if let Some(r) = rc {
            self.rc_at = Some(self.k);
            let mut l = [0u16; 4];
            l.copy_from_slice(&r.channels[..4]);
            self.rc_last = Some(l);
        }
        let baro = s
            .baro
            .first()
            .copied()
            .filter(|_| due(self.baro_at, baro_every, self.k));
        if baro.is_some() {
            self.baro_at = Some(self.k);
        }
        let params = &s.params[..s.params.len().min(4)];
        let commands = &s.commands[..s.commands.len().min(1)];
        let (held, overloaded) = (s.motor_outputs_held, s.system_overloaded);
        if imu.is_none()
            && rc.is_none()
            && baro.is_none()
            && params.is_empty()
            && commands.is_empty()
            && held == self.held
            && overloaded == self.overloaded
        {
            return;
        }
        self.held = held;
        self.overloaded = overloaded;
        let imu_a = imu.map(|i| [i]);
        let baro_a = baro.map(|b| [b]);
        let inputs = Inputs {
            imu: imu_a.as_ref().map_or(&[], |a| a.as_slice()),
            baro: baro_a.as_ref().map_or(&[], |a| a.as_slice()),
            rc,
            params,
            commands,
            motor_outputs_held: held,
            system_overloaded: overloaded,
            ..Inputs::empty()
        };
        if self.block.push(s.t, &inputs).is_err() {
            self.flush();
            let _ = self.block.push(s.t, &inputs);
        }
        self.in_block += 1;
        if self.in_block >= BLOCK_STEPS {
            self.flush();
        }
    }

    fn outputs(&mut self, o: &Outputs) {
        self.armed = o.is_armed();
        let every = match self.pace {
            Pace::Full => OUTPUT_US,
            Pace::Thin => THIN_OUTPUT_US,
            Pace::Stopped => return,
        };
        let t = o.state.t.as_micros();
        if self.out_at.is_some_and(|a| t.saturating_sub(a) < every) {
            return;
        }
        self.out_at = Some(t);
        self.flush();
        if let Ok(n) = write_outputs(o, &mut self.buf) {
            self.out.extend_from_slice(&self.buf[..n]);
        }
    }
}

/// The normal-mode log of the replay log `bytes`. Frames that are not a
/// header, step, block or outputs (notes, kinds of a newer schema) are
/// copied as they are; damaged bytes are left out.
#[must_use]
pub fn thin_to_normal(bytes: &[u8]) -> Vec<u8> {
    thin_to_normal_with(bytes, None)
}

/// A proposed change to the normal mode's RC rule, to measure it before
/// the firmware changes: besides the 100-step rule, an RC frame is logged
/// as soon as one of the first four channels (the sticks in the default
/// map) moved by more than `threshold_us` from the last logged frame, but
/// not within `min_steps` of it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct RcOnChange {
    /// Smallest stick change that is logged at once, us.
    pub threshold_us: u16,
    /// Fewest steps between two logged frames.
    pub min_steps: u64,
}

/// [`thin_to_normal`] with the RC rule `rc` (`None`: the firmware's).
#[must_use]
pub fn thin_to_normal_with(bytes: &[u8], rc: Option<RcOnChange>) -> Vec<u8> {
    let mut t = Thinner {
        out: Vec::with_capacity(bytes.len() / 4),
        buf: vec![0u8; oxi_log::RECOMMENDED_BUF],
        block: Box::default(),
        in_block: 0,
        k: 0,
        rc_on_change: rc,
        rc_last: None,
        rc_at: None,
        baro_at: None,
        out_at: None,
        pacer: Pacer::new(),
        pace: Pace::Full,
        armed: false,
        held: false,
        overloaded: false,
    };
    let base = bytes.as_ptr() as usize;
    for f in Frames::new(bytes) {
        match f.kind {
            kind::HEADER => {
                t.flush();
                if let Ok(mut h) = LogHeader::decode(f.payload) {
                    let _ =
                        h.params
                            .set(&ParamId::from_name("LOG_MODE"), ParamValue::I32(1), false);
                    if let Ok(n) = write_header(&h, &mut t.buf) {
                        t.out.extend_from_slice(&t.buf[..n]);
                    }
                }
            }
            kind::STEP => {
                if let Ok(s) = LoggedStep::decode(f.payload) {
                    t.step(&s);
                }
            }
            kind::BLOCK => {
                if let Ok(steps) = decode_block(f.payload) {
                    for s in &steps {
                        t.step(s);
                    }
                }
            }
            kind::OUTPUTS => {
                if let Ok(o) = decode_outputs(f.payload) {
                    t.outputs(&o);
                }
            }
            _ => {
                t.flush();
                let start = (f.payload.as_ptr() as usize - base).saturating_sub(5);
                let end = start + f.payload.len() + oxi_log::FRAME_OVERHEAD;
                if let Some(raw) = bytes.get(start..end) {
                    t.out.extend_from_slice(raw);
                }
            }
        }
    }
    t.flush();
    t.out
}
