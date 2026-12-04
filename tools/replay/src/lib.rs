// SPDX-License-Identifier: BSD-3-Clause
//! Re-runs an input-complete log in the core (ADR-0006).
//!
//! The `Autopilot` is built from the header with the same configuration, each step record is
//! given to `step()` and the produced `Outputs` is compared with the `Outputs` record
//! in the log. If there is a difference, either the core has changed (a regression) or
//! the behaviour is not deterministic; both are cases that must be reported.
//!
//! # Comparison
//!
//! Per ADR-0006 the comparison is **tolerance-banded**: `f32` fields are compared with an absolute
//! tolerance, everything else (mode, events, flags, integers) exactly.
//! `NaN` on both sides counts as equal, and so does the same infinity.
//! [`compare`] takes `Outputs` apart field by field, so a field added to
//! it does not compile until it is compared or named as left out.
//!
//! # A log that is not every step
//!
//! A `NOTE` record (frames dropped before storage, inputs off) or a second
//! header says the records after it are not the unbroken steps of one
//! boot. The re-run stops there ([`Report::stopped`]) and the log is not
//! clean: stepping on would compare a flight that was not flown.
//!
//! `step_duration` is not compared: the platform fills it, not the core, and
//! a measurement is non-deterministic by nature.

use core_autopilot::{Autopilot, Config};
use core_types::{ActuatorSet, Outputs, State, Timestamp, Vec3, Wrench};
use oxi_log::{DecodeError, Frames, LogHeader, LoggedStep, NoteReason, UnknownParams, kind};

/// The largest number of mismatches written in detail to the report (the total is counted separately).
pub const MAX_REPORTED: usize = 20;

/// Default absolute tolerance.
pub const DEFAULT_TOL: f32 = 1e-5;

/// The replay could not be started.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ReplayError {
    /// The first valid record is not a header.
    NoHeader,
    /// The log was written with another schema version: refused, whatever
    /// its records look like.
    OtherSchema {
        /// The log's schema version.
        log: u16,
    },
    /// The header is of this schema and could not be decoded.
    BadHeader(DecodeError),
    /// The log was written with `LOG_MODE` 1 (normal): inputs are thinned,
    /// the core cannot be run again from it. Set `LOG_MODE` 2 for replay.
    NotReplayable,
}

/// A mismatch.
#[derive(Clone, PartialEq, Debug)]
pub struct Mismatch {
    /// Which step (0-based).
    pub step: u64,
    /// Time of the step.
    pub t: Timestamp,
    /// The field that differs.
    pub field: &'static str,
    /// Log / re-run values.
    pub detail: String,
}

/// Replay result.
#[derive(Clone, PartialEq, Debug)]
pub struct Report {
    /// The log's header.
    pub header: LogHeader,
    /// Parameters the log names that this build does not have (ADR-0043):
    /// the re-run uses this build's defaults for what they replaced, so it
    /// is not bit-exact when there are any.
    pub unknown_params: UnknownParams,
    /// Number of steps re-run.
    pub steps: u64,
    /// Number of `Outputs` records compared.
    pub compared: u64,
    /// Total number of mismatches.
    pub mismatch_count: u64,
    /// Details of the first [`MAX_REPORTED`] mismatches.
    pub mismatches: Vec<Mismatch>,
    /// Bytes that belong to no valid frame and are not erased flash:
    /// corrupt or partial records.
    pub damaged_bytes: usize,
    /// Erased bytes (`0xFF`) between frames: the unwritten end of each
    /// storage unit of a log read back from flash. Not damage.
    pub erased_bytes: usize,
    /// Records with a valid CRC whose payload could not be decoded.
    pub decode_errors: u64,
    /// `Outputs` records with no step record before them.
    pub orphan_outputs: u64,
    /// Record kinds this version does not recognise (forward compatibility; skipped).
    pub unknown_frames: u64,
    /// Where and why the re-run stopped before the end of the log
    /// (`None`: it ran to the end).
    pub stopped: Option<Stop>,
    /// Valid frames after the stop, not interpreted.
    pub frames_not_replayed: u64,
}

/// The re-run stopped before the end of the log.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Stop {
    /// Steps re-run before the stop.
    pub step: u64,
    /// Why.
    pub why: StopReason,
}

/// Why a re-run stopped: from here the log is not every step of one boot.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StopReason {
    /// A `NOTE`: frames were lost before storage. The note is written
    /// after the loss, so the steps just before it may already be short of
    /// some: mismatches near the stop are not evidence against the core.
    FramesDropped {
        /// Frames the logger counted as lost.
        count: u32,
    },
    /// A `NOTE`: the flight ran out of room for inputs; only outputs
    /// follow (ADR-0013).
    InputsOff,
    /// A `NOTE` with a reason this version does not know.
    UnknownNote {
        /// The reason code.
        reason: u8,
    },
    /// A second header: another boot in the same file.
    SecondHeader,
}

impl Report {
    /// Whether the log is intact and whole and the re-run is identical
    /// (within tolerance). A log with no output compared proves nothing
    /// and is not clean; neither does one the re-run had to stop in.
    #[must_use]
    pub const fn is_clean(&self) -> bool {
        self.compared > 0
            && self.stopped.is_none()
            && self.mismatch_count == 0
            && self.damaged_bytes == 0
            && self.decode_errors == 0
            && self.orphan_outputs == 0
            && self.unknown_params.count == 0
    }

    /// Whether the log itself is damaged: bytes that are neither a frame
    /// nor erased flash, a record that does not decode, an output with no
    /// step. Erased unit ends are not damage.
    #[must_use]
    pub const fn log_damaged(&self) -> bool {
        self.damaged_bytes > 0 || self.decode_errors > 0 || self.orphan_outputs > 0
    }
}

/// Re-runs the log.
///
/// # Errors
///
/// If the log does not start with a valid header.
pub fn replay(log: &[u8], tol: f32) -> Result<Report, ReplayError> {
    let mut frames = Frames::new(log);
    let first = Frames::new(log).next().ok_or(ReplayError::NoHeader)?;
    if first.kind != kind::HEADER {
        return Err(ReplayError::NoHeader);
    }
    if let Some(log) = LogHeader::schema_of(first.payload)
        && !oxi_log::reads_schema(log)
    {
        return Err(ReplayError::OtherSchema { log });
    }
    // The header frame and, since schema 33, the `PARAMS` frames of its
    // table; `frames` then stands at the first step.
    let (header, unknown_params) =
        oxi_log::read_header(&mut frames).map_err(ReplayError::BadHeader)?;
    // A log that does not name LOG_MODE reads as this build's default (1).
    if header.params.system.log_mode != 2 {
        return Err(ReplayError::NotReplayable);
    }
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: header.loop_rate_hz,
        rng_seed: header.rng_seed,
        vehicle: header.vehicle,
        compliance: header.compliance,
        params: header.params,
        reset_cause: header.reset_cause,
        board_outputs: header.board_outputs,
        board_functions: header.board_functions,
        platform_fault: header.platform_fault,
    });
    // Mission storage as large as an upload can be (a count is a u16), so
    // every mission the vehicle took is taken again (ADR-0057 NP1: the
    // vehicle's own capacity refused larger ones before the core saw
    // them).
    ap.lend_mission_storage(Box::leak(
        vec![core_types::MissionItem::Land; usize::from(u16::MAX)].into_boxed_slice(),
    ));

    let mut rep = Report {
        header,
        unknown_params,
        steps: 0,
        compared: 0,
        mismatch_count: 0,
        mismatches: Vec::new(),
        damaged_bytes: 0,
        erased_bytes: 0,
        decode_errors: 0,
        orphan_outputs: 0,
        unknown_frames: 0,
        stopped: None,
        frames_not_replayed: 0,
    };
    // The last re-run step: (index, time, output). An `Outputs` record
    // only matches the step immediately before it.
    let mut last: Option<(u64, Timestamp, Outputs)> = None;

    for f in frames.by_ref() {
        if rep.stopped.is_some() {
            // Still read to the end, so the byte counts cover the file.
            rep.frames_not_replayed += 1;
            continue;
        }
        match f.kind {
            kind::STEP => match LoggedStep::decode(f.payload) {
                Ok(s) => {
                    let out = ap.step(s.t, &s.inputs());
                    last = Some((rep.steps, s.t, out));
                    rep.steps += 1;
                }
                Err(_) => {
                    // A skipped step can shift everything after it; it is counted
                    // and the matching is reset.
                    rep.decode_errors += 1;
                    last = None;
                }
            },
            kind::BLOCK => match oxi_log::decode_block(f.payload) {
                Ok(steps) => {
                    for s in &steps {
                        let out = ap.step(s.t, &s.inputs());
                        last = Some((rep.steps, s.t, out));
                        rep.steps += 1;
                    }
                }
                Err(_) => {
                    rep.decode_errors += 1;
                    last = None;
                }
            },
            kind::OUTPUTS => match (decode_outputs(f.payload), last.take()) {
                (Err(_), _) => rep.decode_errors += 1,
                (Ok(_), None) => rep.orphan_outputs += 1,
                (Ok(logged), Some((step, t, actual))) => {
                    rep.compared += 1;
                    for (field, detail) in compare(&logged, &actual, tol) {
                        rep.mismatch_count += 1;
                        if rep.mismatches.len() < MAX_REPORTED {
                            rep.mismatches.push(Mismatch {
                                step,
                                t,
                                field,
                                detail,
                            });
                        }
                    }
                }
            },
            // The logger says the log is not every step from here (or, for
            // dropped frames, from somewhere before here). Stepping on
            // would run a flight that was not flown.
            kind::NOTE => match oxi_log::decode_note(f.payload) {
                Ok((reason, count)) => {
                    let why = if reason == NoteReason::Dropped as u8 {
                        StopReason::FramesDropped { count }
                    } else if reason == NoteReason::InputsOff as u8 {
                        StopReason::InputsOff
                    } else {
                        StopReason::UnknownNote { reason }
                    };
                    rep.stopped = Some(Stop {
                        step: rep.steps,
                        why,
                    });
                }
                Err(_) => {
                    rep.decode_errors += 1;
                    last = None;
                }
            },
            // Another boot in the same file: its steps belong to another
            // core, built from another header.
            kind::HEADER => {
                rep.stopped = Some(Stop {
                    step: rep.steps,
                    why: StopReason::SecondHeader,
                });
            }
            // A record kind this version does not know: counted, skipped.
            _ => rep.unknown_frames += 1,
        }
    }
    rep.damaged_bytes = frames.damaged();
    rep.erased_bytes = frames.erased();
    Ok(rep)
}

fn decode_outputs(p: &[u8]) -> Result<Outputs, DecodeError> {
    oxi_log::decode_outputs(p)
}

fn close(a: f32, b: f32, tol: f32) -> bool {
    // `inf - inf` is NaN: the same infinity is equal by value.
    #[allow(
        clippy::float_cmp,
        reason = "equal infinities; finite values go by the tolerance"
    )]
    let same = a == b;
    same || (a.is_nan() && b.is_nan()) || (a - b).abs() <= tol
}

fn vclose(a: Vec3, b: Vec3, tol: f32) -> bool {
    close(a.x, b.x, tol) && close(a.y, b.y, tol) && close(a.z, b.z, tol)
}

/// The differences between `logged` (from the log) and `actual` (the re-run).
#[must_use]
pub fn compare(logged: &Outputs, actual: &Outputs, tol: f32) -> Vec<(&'static str, String)> {
    // Every field by name, no `..`: a field added to one of these types
    // stops the build here until it is compared below, or named here as
    // left out with its reason.
    let Outputs {
        actuators:
            ActuatorSet {
                motors: _,
                servos: _,
                motor_count: _,
                servo_count: _,
                saturation: _,
            },
        state:
            State {
                t: _,
                pos_ned_m: _,
                vel_ned_mps: _,
                att: _,
                gyro_rps: _,
                gyro_bias_rps: _,
                accel_bias_mps2: _,
                wind_ned_mps: _,
                origin_lat_1e7: _,
                origin_lon_1e7: _,
                origin_alt_mm: _,
                flags: _,
            },
        mode: _,
        control_mode: _,
        demanded_wrench: Wrench {
            force_n: _,
            torque_nm: _,
        },
        compliance: _,
        events: _,
        // Left out: the platform's measurement, not the core's output.
        step_duration: _,
        rate_sp_rps: _,
        height_m: _,
        // The neural-network ports' status (ADR-0054; replay is built with
        // the door, `oxi-log`'s `nn`).
        nn: _,
    } = logged;

    let mut d = Vec::new();
    let (l, a) = (logged, actual);

    macro_rules! exact {
        ($name:literal, $($f:tt)+) => {
            if l.$($f)+ != a.$($f)+ {
                d.push(($name, format!("{:?} / {:?}", l.$($f)+, a.$($f)+)));
            }
        };
    }
    macro_rules! vec3 {
        ($name:literal, $($f:tt)+) => {
            if !vclose(l.$($f)+, a.$($f)+, tol) {
                d.push(($name, format!("{:?} / {:?}", l.$($f)+, a.$($f)+)));
            }
        };
    }

    exact!("mode", mode);
    exact!("control_mode", control_mode);
    exact!("events", events);
    exact!("compliance", compliance);
    exact!("nn", nn);
    exact!("actuators.motor_count", actuators.motor_count);
    exact!("actuators.servo_count", actuators.servo_count);
    exact!("actuators.saturation", actuators.saturation);
    let motors_ok = l
        .actuators
        .motors
        .iter()
        .zip(&a.actuators.motors)
        .all(|(x, y)| close(*x, *y, tol));
    if !motors_ok {
        d.push((
            "actuators.motors",
            format!("{:?} / {:?}", l.actuators.motors, a.actuators.motors),
        ));
    }
    let servos_ok = l
        .actuators
        .servos
        .iter()
        .zip(&a.actuators.servos)
        .all(|(x, y)| close(*x, *y, tol));
    if !servos_ok {
        d.push((
            "actuators.servos",
            format!("{:?} / {:?}", l.actuators.servos, a.actuators.servos),
        ));
    }

    exact!("state.t", state.t);
    exact!("state.flags", state.flags);
    exact!("state.origin_lat_1e7", state.origin_lat_1e7);
    exact!("state.origin_lon_1e7", state.origin_lon_1e7);
    exact!("state.origin_alt_mm", state.origin_alt_mm);
    vec3!("state.pos_ned_m", state.pos_ned_m);
    vec3!("state.vel_ned_mps", state.vel_ned_mps);
    vec3!("state.gyro_rps", state.gyro_rps);
    vec3!("state.gyro_bias_rps", state.gyro_bias_rps);
    vec3!("state.accel_bias_mps2", state.accel_bias_mps2);
    vec3!("state.wind_ned_mps", state.wind_ned_mps);
    let (qa, qb) = (l.state.att, a.state.att);
    if !(close(qa.w, qb.w, tol)
        && close(qa.x, qb.x, tol)
        && close(qa.y, qb.y, tol)
        && close(qa.z, qb.z, tol))
    {
        d.push(("state.att", format!("{qa:?} / {qb:?}")));
    }
    vec3!("demanded_wrench.force_n", demanded_wrench.force_n);
    vec3!("demanded_wrench.torque_nm", demanded_wrench.torque_nm);
    vec3!("rate_sp_rps", rate_sp_rps);
    if !close(l.height_m, a.height_m, tol) {
        d.push(("height_m", format!("{} / {}", l.height_m, a.height_m)));
    }
    d
}

#[cfg(test)]
mod tests;
