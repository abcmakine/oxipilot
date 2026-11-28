// SPDX-License-Identifier: BSD-3-Clause
//! Simulated flights with a replay log and the true body motion: what the
//! analysis tests check against, and what `examples/sitl_flight.rs` writes
//! for a look at the reports. The plants and the bench set-up are those of
//! `sim/runner/src/tests_airframe.rs` (E19).

use core_autopilot::params::Table as _;
use std::cell::RefCell;
use std::io::{self, Write};
use std::rc::Rc;

use core_types::{Command, ComplianceConfig, FlightMode, ParamId, ParamValue};
use sim_physics::{Environment, V3};
use sim_runner::{Sim, SimConfig};
use sim_vehicles::QuadParams;

/// Stick centre, us.
pub const MID: u16 = 1500;

#[derive(Clone, Default)]
struct Buf(Rc<RefCell<Vec<u8>>>);

impl Write for Buf {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// The true motion, one sample per step.
#[derive(Clone, Debug, Default)]
pub struct Truth {
    /// Step time, s since the first step (the log's time origin).
    pub t_s: Vec<f64>,
    /// Body rates, rad/s.
    pub rate: Vec<[f64; 3]>,
    /// Roll and pitch, rad.
    pub angle: Vec<[f64; 2]>,
}

/// A flown log and its truth.
pub struct Flight {
    /// The replay log (`LOG_MODE` 2).
    pub log: Vec<u8>,
    /// What really happened.
    pub truth: Truth,
}

struct Rec {
    sim: Sim,
    buf: Buf,
    truth: Truth,
}

impl Rec {
    fn new(cfg: SimConfig) -> Self {
        let mut sim = Sim::new(SimConfig {
            duration_s: 0.0,
            ..cfg
        });
        let buf = Buf::default();
        sim.set_log(Box::new(buf.clone())).expect("log header");
        Self {
            sim,
            buf,
            truth: Truth::default(),
        }
    }

    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "short test flights"
    )]
    fn run(&mut self, seconds: f32) {
        for _ in 0..(seconds * 1000.0) as usize {
            let r = self.sim.step();
            let b = r.truth;
            let o = b.omega_body_rps;
            let right = b.att.rotate(V3::new(0.0, 1.0, 0.0)).z.clamp(-1.0, 1.0);
            let fwd = b.att.rotate(V3::new(1.0, 0.0, 0.0)).z.clamp(-1.0, 1.0);
            self.truth.t_s.push(r.t_us as f64 * 1e-6);
            self.truth
                .rate
                .push([f64::from(o.x), f64::from(o.y), f64::from(o.z)]);
            self.truth
                .angle
                .push([f64::from(right.asin()), f64::from(-fwd.asin())]);
        }
    }

    fn sticks(&mut self, roll: u16, pitch: u16, thr: u16, yaw: u16) {
        self.sim.set_rc(Some([roll, pitch, thr, yaw]));
    }

    fn finish(mut self) -> Flight {
        self.sim.finish_log().expect("log");
        Flight {
            log: self.buf.0.take(),
            truth: self.truth,
        }
    }

    /// Idle 5 s, arm, AltHold, climb to 3 m, hover 3 s with the sticks
    /// centred (as `tests_airframe::hover_sim`).
    fn take_off(&mut self) {
        self.sticks(MID, MID, 1000, MID);
        self.run(5.0);
        self.sim.send_command(Command::Arm);
        self.run(0.5);
        self.sim.send_command(Command::SetMode(FlightMode::AltHold));
        self.sticks(MID, MID, 1650, MID);
        let mut n = 0;
        while self.sim.truth().altitude_m() < 3.0 && n < 200 {
            self.run(0.05);
            n += 1;
        }
        self.sticks(MID, MID, MID, MID);
        self.run(3.0);
    }
}

/// A parameter table with PX4's default rate gains scaled by `k`
/// (ADR-0030): the 5-inch plant is in a roll limit cycle at the defaults
/// and calm at half of them.
fn gains_times(k: f32) -> core_autopilot::params::Params {
    let mut p = core_autopilot::params::Params::DEFAULT;
    for (name, v) in [
        ("RATE_RP_P", 0.15),
        ("RATE_RP_I", 0.2),
        ("RATE_RP_D", 0.003),
        ("RATE_Y_P", 0.2),
        ("RATE_Y_I", 0.1),
    ] {
        p.set(&ParamId::from_name(name), ParamValue::F32(v * k), false)
            .expect(name);
    }
    p
}

/// A yaw rate loop far too stiff for the props-off frame: yaw P 2.0 (ten
/// times PX4's default), with the 30 Hz gyro filter below. It cycled
/// until the yaw torque low-pass (DL-new-yawlpf); the analysis tests now
/// take their bench cycle from a written log (`bench_yaw_cycle`).
fn yaw_cycle_gains() -> core_autopilot::params::Params {
    let mut p = gains_times(1.0);
    p.set(&ParamId::from_name("RATE_Y_P"), ParamValue::F32(2.0), false)
        .expect("RATE_Y_P");
    p
}

fn five_inch() -> SimConfig {
    SimConfig {
        seed: 41,
        quad: QuadParams::quad_5inch(),
        params: Some(gains_times(0.5)),
        ..SimConfig::default()
    }
}

/// The 5-inch at half of PX4's default rate gains in AltHold: take-off,
/// then per axis a step to +0.4 stick, back to centre, to -0.4 and back,
/// each held 1.5 s; yaw first, then roll, then pitch. 0.4 is 60 deg/s of
/// yaw and 14 deg of tilt at the defaults. `delay_s` more hover before the
/// first step moves the steps against the 100-step grid of the normal
/// mode's RC frames. The gyro cutoffs are a 5-inch's 60 Hz and 30 Hz, not
/// PX4's 40 Hz and 20 Hz: with those the yaw step's overshoot is a peak
/// shorter than a normal-mode sample, and the replay/normal comparison
/// would measure the log rate instead of the analysis.
#[must_use]
pub fn steps(delay_s: f32) -> Flight {
    let mut cfg = five_inch();
    if let Some(p) = cfg.params.as_mut() {
        for (name, hz) in [("GYRO_LPF_HZ", 60.0), ("GYRO_DLPF_HZ", 30.0)] {
            p.set(&ParamId::from_name(name), ParamValue::F32(hz), false)
                .expect("gyro cutoff");
        }
    }
    let mut r = Rec::new(cfg);
    r.take_off();
    r.run(delay_s);
    for axis in [3usize, 0, 1] {
        for us in [1700, MID, 1300, MID] {
            let mut s = [MID, MID, MID, MID];
            s[axis] = us;
            r.sticks(s[0], s[1], s[2], s[3]);
            r.run(1.5);
        }
    }
    r.finish()
}

/// The 5-inch at half the default gains hovering for 8 s after the take-off,
/// sticks centred.
#[must_use]
pub fn hover() -> Flight {
    let mut r = Rec::new(five_inch());
    r.take_off();
    r.run(8.0);
    r.finish()
}

/// The props-off bench (E19): the 5-inch frame without propellers on a
/// table it can turn on, bench profile, Stabilize, throttle 1200 us,
/// sticks centred, 6 s armed. `old_firmware`: a loop that holds the yaw
/// in a limit cycle (a yaw P ten times PX4's default and the 30 Hz gyro
/// filter; the firmware of 2026-11-17 did it with the INDI loop of the time);
/// otherwise half the default gains.
#[must_use]
pub fn bench(old_firmware: bool) -> Flight {
    let mut r = Rec::new(SimConfig {
        seed: 42,
        quad: QuadParams::quad_5inch_props_off(),
        params: Some(if old_firmware {
            yaw_cycle_gains()
        } else {
            gains_times(0.5)
        }),
        gyro_lpf_hz: old_firmware.then_some(30.0),
        compliance: ComplianceConfig::bench(),
        env: Environment {
            ground_yaw_friction_nms: Some(0.03),
            ..Environment::default()
        },
        ..SimConfig::default()
    });
    r.sticks(MID, MID, 1000, MID);
    r.run(5.0);
    r.sim.send_command(Command::Arm);
    r.run(0.5);
    r.sticks(MID, MID, 1200, MID);
    r.run(6.0);
    r.sticks(MID, MID, 1000, MID);
    r.sim.send_command(Command::Disarm);
    r.run(0.5);
    r.finish()
}
