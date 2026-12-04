// SPDX-License-Identifier: BSD-3-Clause
//! Replay tests: an SITL log end to end, tampered logs and corrupt logs.

use super::*;
use core_autopilot::params::Table as _;
use core_types::{Command, CommandSource, FlightMode, Inputs, StampedCommand};
use core_vehicle::{MultirotorParams, Vehicle};
use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

/// A shared buffer that can be handed to `Sim::set_log` and read afterwards.
#[derive(Clone, Default)]
struct Shared(Rc<RefCell<Vec<u8>>>);

impl Write for Shared {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn sitl_log(duration_s: f32, seed: u64) -> Vec<u8> {
    sitl_log_at_altitude(duration_s, seed, 10.0)
}

fn sitl_log_at_altitude(duration_s: f32, seed: u64, alt_m: f32) -> Vec<u8> {
    let buf = Shared::default();
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s,
        initial_alt_m: alt_m,
        seed,
        ..sim_runner::SimConfig::default()
    });
    sim.set_log(Box::new(buf.clone())).unwrap();
    let _ = sim.run();
    sim.finish_log().unwrap();
    buf.0.take()
}

/// A log header as the firmware writes it with `LOG_MODE` 2 (replay).
fn header() -> LogHeader {
    let mut params = core_autopilot::params::Params::DEFAULT;
    params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            core_types::ParamValue::I32(2),
            false,
        )
        .unwrap();
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 7,
        vehicle: Vehicle::Multirotor(MultirotorParams::quad_x_2kg()),
        compliance: core_types::ComplianceConfig::sitl(),
        params,
        reset_cause: core_types::ResetCause::PowerOn,
        board_outputs: 0,
        board_functions: [0; 16],
        platform_fault: false,
    }
}

/// Builds a log by hand: a header + a (step, true output) record for each step.
/// `tamper` is for changing a step's output in the log.
fn hand_built_log(
    steps: &[(u64, &[StampedCommand])],
    tamper: impl Fn(usize, &mut Outputs),
) -> Vec<u8> {
    let mut log = Vec::new();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let h = header();
    oxi_log::write_header_frames(&h, &mut buf, |f| log.extend_from_slice(f)).unwrap();
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: h.loop_rate_hz,
        rng_seed: h.rng_seed,
        vehicle: h.vehicle,
        compliance: h.compliance,
        params: h.params,
        reset_cause: h.reset_cause,
        board_outputs: h.board_outputs,
        board_functions: h.board_functions,
        platform_fault: h.platform_fault,
    });
    for (i, (us, cmds)) in steps.iter().enumerate() {
        let t = Timestamp::from_micros(*us);
        let inp = Inputs {
            commands: cmds,
            ..Inputs::empty()
        };
        let mut out = ap.step(t, &inp);
        tamper(i, &mut out);
        let n = oxi_log::write_step(t, &inp, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
        let n = oxi_log::write_outputs(&out, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
    }
    log
}

fn arm() -> [StampedCommand; 1] {
    [StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command: Command::Arm,
    }]
}

#[test]
fn sitl_log_replays_identically() {
    let log = sitl_log(2.0, 3);
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(r.steps, 2000);
    assert_eq!(r.compared, 2000);
    assert!(r.is_clean(), "{r:#?}");
    assert_eq!(r.header.rng_seed, 3);
}

#[test]
fn sitl_log_with_estimation_replays_identically_without_tolerance() {
    // Stationary on the ground: the estimator starts, GNSS/baro/magnetometer fusion runs.
    // Since the estimate is deterministic, the replay must be identical at the bit level.
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s: 3.0,
        seed: 21,
        ..sim_runner::SimConfig::default()
    });
    let mut ready = 0u32;
    let _ = sim.run_with(|r| ready += u32::from(r.outputs.state.flags.supports_position_control()));
    assert!(
        ready > 1000,
        "the estimate must be ready for most of the run: {ready}"
    );

    let log = sitl_log_at_altitude(3.0, 21, 0.0);
    let r = replay(&log, 0.0).unwrap();
    assert_eq!(r.compared, 3000);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn closed_loop_flight_log_replays_identically() {
    let buf = Shared::default();
    let mut sim = sim_runner::Sim::new(sim_runner::SimConfig {
        duration_s: 0.0,
        seed: 21,
        ..sim_runner::SimConfig::default()
    });
    sim.set_log(Box::new(buf.clone())).unwrap();
    sim.set_rc(Some([1500, 1500, 1000, 1500]));
    for _ in 0..5000 {
        let _ = sim.step();
    }
    sim.send_command(Command::Arm);
    for _ in 0..500 {
        let _ = sim.step();
    }
    // The throttle is the motor command (ADR-0030): the 2 kg hovers at 0.64.
    sim.set_rc(Some([1600, 1450, 1700, 1550]));
    for _ in 0..2500 {
        let _ = sim.step();
    }
    assert_eq!(sim.autopilot().mode(), FlightMode::Stabilize);
    assert!(sim.truth().altitude_m() > 1.0);
    sim.finish_log().unwrap();
    let log = buf.0.take();
    // Estimation + control + allocation: no tolerance, identical at the bit level.
    let r = replay(&log, 0.0).unwrap();
    assert_eq!(r.steps, 8000);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn replay_refuses_the_same_arm_while_the_loop_was_overloaded() {
    // Ground station arms in every step; the platform reported an
    // overloaded loop in the first half. The logged outputs carry the
    // `SystemOverloaded` refusals; the re-run must raise the same events.
    let mut log = Vec::new();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let h = header();
    oxi_log::write_header_frames(&h, &mut buf, |f| log.extend_from_slice(f)).unwrap();
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: h.loop_rate_hz,
        rng_seed: h.rng_seed,
        vehicle: h.vehicle,
        compliance: h.compliance,
        params: h.params,
        reset_cause: h.reset_cause,
        board_outputs: h.board_outputs,
        board_functions: h.board_functions,
        platform_fault: h.platform_fault,
    });
    let a = arm();
    let mut refused = 0;
    for i in 0..10u64 {
        let t = Timestamp::from_micros(i * 1000);
        let inp = Inputs {
            commands: &a,
            system_overloaded: i < 5,
            ..Inputs::empty()
        };
        let out = ap.step(t, &inp);
        if out.events.iter().any(|(_, e)| {
            e == core_types::Event::ArmRejected {
                reason: core_types::RejectReason::SystemOverloaded,
            }
        }) {
            refused += 1;
        }
        let n = oxi_log::write_step(t, &inp, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
        let n = oxi_log::write_outputs(&out, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
    }
    assert_eq!(refused, 5);
    let r = replay(&log, 0.0).unwrap();
    assert_eq!(r.compared, 10);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn tampered_output_is_caught() {
    let a = arm();
    let steps: Vec<(u64, &[StampedCommand])> = (0..10).map(|i| (i * 1000, &a[..])).collect();
    let log = hand_built_log(&steps, |i, o| {
        if i == 6 {
            o.mode = FlightMode::Stabilize;
            o.actuators.motors[0] = 0.3;
        }
    });
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(r.compared, 10);
    assert_eq!(r.mismatch_count, 2);
    let fields: Vec<_> = r.mismatches.iter().map(|m| (m.step, m.field)).collect();
    assert!(fields.contains(&(6, "mode")));
    assert!(fields.contains(&(6, "actuators.motors")));
    assert!(!r.is_clean());
}

#[test]
fn a_difference_within_tolerance_is_accepted() {
    let log = hand_built_log(&[(0, &[]), (1000, &[])], |_, o| {
        o.state.pos_ned_m.x += 1e-6;
    });
    assert!(replay(&log, DEFAULT_TOL).unwrap().is_clean());
    assert_eq!(replay(&log, 0.0).unwrap().mismatch_count, 2);
}

#[test]
fn corrupt_log_is_reported_and_the_rest_runs() {
    let mut log = sitl_log(0.5, 1);
    let middle = log.len() / 2;
    log[middle] ^= 0xFF;
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert!(r.damaged_bytes > 0);
    assert!(!r.is_clean());
    // Everything was compared except a single corrupt frame.
    assert!(r.compared >= 498, "{}", r.compared);
    assert_eq!(r.mismatch_count, 0);
}

#[test]
fn headerless_log_is_rejected() {
    let log = hand_built_log(&[(0, &[])], |_, _| {});
    let (first_part, _) = log.split_at(0);
    assert_eq!(replay(first_part, DEFAULT_TOL), Err(ReplayError::NoHeader));
    // Cut off the header frame: the first valid record becomes a step.
    let mut fr = Frames::new(&log);
    let h = fr.next().unwrap();
    let headerless = &log[h.payload.len() + oxi_log::FRAME_OVERHEAD..];
    assert_eq!(replay(headerless, DEFAULT_TOL), Err(ReplayError::NoHeader));
}

#[test]
fn a_normal_mode_log_is_refused_because_its_inputs_are_thinned() {
    let mut h = header();
    h.params
        .set(
            &core_types::ParamId::from_name("LOG_MODE"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let mut log = Vec::new();
    oxi_log::write_header_frames(&h, &mut buf, |f| log.extend_from_slice(f)).unwrap();
    assert_eq!(replay(&log, DEFAULT_TOL), Err(ReplayError::NotReplayable));
}

#[test]
fn a_log_with_nothing_to_compare_is_not_called_identical() {
    // A header alone (the flight's records lost): no step ran, nothing
    // was compared, so nothing was shown to be the same.
    let log = hand_built_log(&[], |_, _| {});
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(r.compared, 0);
    assert!(!r.is_clean());
}

/// Where each frame of `log` ends.
fn frame_ends(log: &[u8]) -> Vec<usize> {
    let base = log.as_ptr() as usize;
    Frames::new(log)
        .map(|f| f.payload.as_ptr() as usize - base + f.payload.len() + 4)
        .collect()
}

/// Four steps with their outputs, and `extra` put in after the second
/// step's output (frames: the header and its `PARAMS` frames, then step
/// and output per step).
fn log_with_frame_after_two_steps(extra: &[u8]) -> Vec<u8> {
    let log = hand_built_log(
        &[(0, &[]), (1000, &[]), (2000, &[]), (3000, &[])],
        |_, _| {},
    );
    let at = frame_ends(&log)[header().param_frames() + 4];
    let mut out = log[..at].to_vec();
    out.extend_from_slice(extra);
    out.extend_from_slice(&log[at..]);
    out
}

fn note(reason: oxi_log::NoteReason, count: u32) -> Vec<u8> {
    let mut b = [0u8; 32];
    let n = oxi_log::write_note(reason, count, &mut b).unwrap();
    b[..n].to_vec()
}

#[test]
fn a_note_of_dropped_frames_stops_the_replay_and_the_log_is_not_clean() {
    let log = log_with_frame_after_two_steps(&note(oxi_log::NoteReason::Dropped, 3));
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(
        r.stopped,
        Some(Stop {
            step: 2,
            why: StopReason::FramesDropped { count: 3 }
        })
    );
    // The steps after the note were not run on a core that missed some.
    assert_eq!((r.steps, r.compared, r.frames_not_replayed), (2, 2, 4));
    assert_eq!(r.mismatch_count, 0);
    assert!(!r.is_clean());
}

#[test]
fn inputs_off_ends_the_replay_and_the_outputs_after_it_are_not_orphans() {
    let mut log = log_with_frame_after_two_steps(&note(oxi_log::NoteReason::InputsOff, 0));
    // The tail of such a flight: outputs with no steps.
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let n = oxi_log::write_outputs(&Outputs::default(), &mut buf).unwrap();
    log.extend_from_slice(&buf[..n]);
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(
        r.stopped.map(|s| (s.step, s.why)),
        Some((2, StopReason::InputsOff))
    );
    assert_eq!(r.orphan_outputs, 0);
    assert!(!r.log_damaged());
    assert!(!r.is_clean());
}

#[test]
fn a_second_header_stops_the_replay() {
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let mut second = Vec::new();
    oxi_log::write_header_frames(&header(), &mut buf, |f| second.extend_from_slice(f)).unwrap();
    let log = log_with_frame_after_two_steps(&second);
    let r = replay(&log, DEFAULT_TOL).unwrap();
    assert_eq!(
        r.stopped.map(|s| (s.step, s.why)),
        Some((2, StopReason::SecondHeader))
    );
    assert_eq!(r.steps, 2);
    assert!(!r.is_clean());
}

#[test]
fn a_log_of_another_schema_is_refused_by_its_number() {
    let mut log = hand_built_log(&[(0, &[]), (1000, &[])], |_, _| {});
    // The header frame: sync 2, kind 1, length 2, then magic 4, schema 2.
    let end = frame_ends(&log)[0];
    let old = oxi_log::SCHEMA_VERSION + 1;
    log[9..11].copy_from_slice(&old.to_le_bytes());
    let crc = oxi_log::crc32(&log[2..end - 4]);
    log[end - 4..end].copy_from_slice(&crc.to_le_bytes());
    assert_eq!(
        replay(&log, DEFAULT_TOL),
        Err(ReplayError::OtherSchema { log: old })
    );
}

#[test]
fn the_rate_setpoint_is_compared() {
    let log = hand_built_log(&[(0, &[]), (1000, &[])], |i, o| {
        if i == 1 {
            o.rate_sp_rps.y += 0.5;
        }
    });
    let r = replay(&log, DEFAULT_TOL).unwrap();
    let fields: Vec<_> = r.mismatches.iter().map(|m| (m.step, m.field)).collect();
    assert_eq!(fields, [(1, "rate_sp_rps")]);
}

#[test]
fn the_same_infinity_on_both_sides_is_not_a_mismatch() {
    let a = Outputs {
        height_m: f32::INFINITY,
        ..Outputs::default()
    };
    assert!(compare(&a, &a, DEFAULT_TOL).is_empty());
    let b = Outputs {
        height_m: f32::NEG_INFINITY,
        ..a
    };
    assert_eq!(compare(&a, &b, DEFAULT_TOL).len(), 1);
}

/// The body of a 4 KB storage unit (16 B of unit head): a unit holds a
/// whole frame, and since log schema 33 no frame grows with the parameter
/// table (the boards' units are 64 KB).
const UNIT_BODY: usize = 4096 - 16;

/// The log as a download from flash gives it (`oxi_log::download`): the
/// frames laid into storage units of `body` bytes, none crossing a unit,
/// the unwritten end of every unit but the last still erased (`0xFF`).
fn as_flash_units(log: &[u8], body: usize) -> Vec<u8> {
    let base = log.as_ptr() as usize;
    let mut out = Vec::new();
    for f in Frames::new(log) {
        let start = f.payload.as_ptr() as usize - base - 5;
        let frame = &log[start..start + f.payload.len() + oxi_log::FRAME_OVERHEAD];
        assert!(frame.len() <= body);
        let used = out.len() % body;
        if used + frame.len() > body {
            out.resize(out.len() + body - used, 0xFF);
        }
        out.extend_from_slice(frame);
    }
    out
}

#[test]
fn a_log_read_from_several_flash_units_is_not_called_damaged() {
    let log = sitl_log(0.5, 1);
    let flash = as_flash_units(&log, UNIT_BODY);
    assert!(flash.len() > 3 * UNIT_BODY, "the image spans several units");
    let r = replay(&flash, DEFAULT_TOL).unwrap();
    assert!(r.erased_bytes > 0);
    assert_eq!(r.damaged_bytes, 0);
    assert!(!r.log_damaged());
    assert!(r.compared >= 499, "{}", r.compared);
    assert!(r.is_clean());
}

#[test]
fn damage_in_a_log_read_from_flash_is_still_damage() {
    let log = sitl_log(0.5, 1);
    let mut flash = as_flash_units(&log, UNIT_BODY);
    flash[UNIT_BODY + 2000] ^= 0x55;
    let r = replay(&flash, DEFAULT_TOL).unwrap();
    assert!(r.erased_bytes > 0);
    assert!(r.damaged_bytes > 0);
    assert!(r.log_damaged());
    assert!(!r.is_clean());
}

/// A log whose steps carry a network's result for the monitor port
/// (ADR-0054); `drop_from_log` leaves the results out of the `STEP`
/// records (not out of the run that wrote the outputs).
fn nn_log(drop_from_log: bool) -> Vec<u8> {
    let mut log = Vec::new();
    let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
    let mut h = header();
    for (name, v) in [("NN_ENABLE", 1), ("NN_MON_MODE", 2), ("NN_MON_HASH", 5)] {
        h.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(v),
                false,
            )
            .unwrap();
    }
    oxi_log::write_header_frames(&h, &mut buf, |f| log.extend_from_slice(f)).unwrap();
    let mut ap = Autopilot::new(Config {
        loop_rate_hz: h.loop_rate_hz,
        rng_seed: h.rng_seed,
        vehicle: h.vehicle,
        compliance: h.compliance,
        params: h.params,
        reset_cause: h.reset_cause,
        board_outputs: h.board_outputs,
        board_functions: h.board_functions,
        platform_fault: h.platform_fault,
    });
    for k in 0..300u32 {
        let t = Timestamp::from_micros(u64::from(k) * 1000);
        let mut y = [0.0; core_types::nn::NN_OUT_MAX];
        #[allow(clippy::cast_precision_loss)]
        let score = k as f32 * 0.01;
        y[0] = score;
        #[allow(clippy::cast_possible_truncation)]
        let seq = ap.step_count() as u32;
        let r = core_types::nn::NnResult {
            port: 0,
            len: 1,
            seq,
            model_hash: 5,
            ood: 0,
            y,
        };
        let inp = Inputs {
            nn_result: (k % 3 == 0).then_some(r),
            ..Inputs::empty()
        };
        let out = ap.step(t, &inp);
        let logged = Inputs {
            nn_result: if drop_from_log { None } else { inp.nn_result },
            ..inp
        };
        let n = oxi_log::write_step(t, &logged, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
        let n = oxi_log::write_outputs(&out, &mut buf).unwrap();
        log.extend_from_slice(&buf[..n]);
    }
    log
}

#[test]
fn a_log_with_network_results_replays_bit_exact() {
    let r = replay(&nn_log(false), 0.0).unwrap();
    assert_eq!(r.compared, 300);
    assert!(r.is_clean(), "{r:#?}");
}

#[test]
fn the_network_result_is_an_input_replay_needs() {
    let r = replay(&nn_log(true), 0.0).unwrap();
    assert!(r.mismatches.iter().any(|m| m.field == "nn"), "{r:#?}");
}

#[test]
fn a_schema_31_log_has_its_inline_header_read() {
    // A log of the build before the table left the header (schema 31,
    // its table inline): the header reads, and it says the log is a
    // normal-mode one, not replayable (not "bad header").
    let log = include_bytes!("../../../crates/log/tests/data/schema31.oxl");
    assert_eq!(replay(log, DEFAULT_TOL), Err(ReplayError::NotReplayable));
}
