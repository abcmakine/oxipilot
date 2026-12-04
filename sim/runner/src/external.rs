// SPDX-License-Identifier: BSD-3-Clause
//! External simulator link: the autopilot side (`oxi-simlink` server).
//!
//! The simulator adapter (JSBSim, Gazebo, ...) sends a
//! [`SensorFrame`] every step; `Autopilot::step()` runs here and the reply is an
//! [`ActuatorFrame`]. Time comes from the simulator; it is lockstep.
//!
//! External simulators have no RC. A built-in **flight profile** ([`HoverProfile`])
//! produces the RC sticks and commands: wait on the ground → arm → climb to the target
//! altitude in PositionHold → hold → descend → disarm. The profile advances on the
//! core's estimate (like a real pilot); the check, on the other hand, uses the true
//! state (truth) sent by the simulator.

use std::io::{self, Write};
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration as StdDuration;

use core_autopilot::{Autopilot, Config};
use core_types::{
    BaroSample, Command, CommandSource, FlightMode, GnssFix, GnssFixType, ImuSample, Inputs,
    MagSample, Outputs, RcInput, SensorId, StampedCommand, Timestamp, Vec3,
};
use oxi_simlink::{ACTUATOR_FRAME_LEN, ActuatorFrame, SensorFrame, flag};

/// Built-in flight profile: take-off in PositionHold, position hold, landing.
#[derive(Clone, Copy, Debug)]
pub struct HoverProfile {
    /// Wait on the ground before arming (estimator convergence), s.
    pub ground_s: f32,
    /// Target altitude, m.
    pub target_alt_m: f32,
    /// Hold time at the target, s.
    pub hold_s: f32,
}

impl Default for HoverProfile {
    fn default() -> Self {
        Self {
            ground_s: 5.0,
            target_alt_m: 5.0,
            hold_s: 15.0,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    Ground,
    Arming,
    Climb,
    Hold,
    Descend,
    Done,
}

/// Run summary (based on the true state).
#[derive(Clone, Copy, Debug, Default)]
pub struct ExternalSummary {
    /// Sensor frames processed.
    pub frames: u64,
    /// Packets rejected as undecodable (foreign, or version/length mismatch).
    pub rejected: u64,
    /// Reason for the first rejection (for diagnosis while developing an adapter).
    pub first_reject: Option<(usize, oxi_simlink::Error)>,
    /// Whether the vehicle armed.
    pub armed: bool,
    /// Whether PositionHold was entered.
    pub poshold: bool,
    /// Highest true altitude, m.
    pub max_alt_m: f32,
    /// Largest deviation of the true altitude in the hold phase (excluding the first
    /// 3 s of settling), m.
    pub hold_dev_m: f32,
    /// Largest deviation of the true horizontal position in the hold phase (excluding the first 3 s), m.
    pub hold_horiz_m: f32,
    /// Largest true tilt in the hold phase, degrees.
    pub hold_tilt_deg: f32,
    /// Touchdown speed on landing (true), m/s.
    pub touchdown_mps: Option<f32>,
    /// Final mode.
    pub final_mode: FlightMode,
    /// Whether the profile completed (disarm after landing).
    pub completed: bool,
}

impl ExternalSummary {
    /// `--expect-hover` criteria. Descriptions of the criteria that failed.
    #[must_use]
    pub fn hover_failures(&self, p: &HoverProfile) -> Vec<String> {
        let mut f = Vec::new();
        if !self.armed {
            f.push("did not arm".into());
        }
        if !self.poshold {
            f.push("could not enter PositionHold".into());
        }
        if self.max_alt_m < 0.8 * p.target_alt_m {
            f.push(format!(
                "target altitude not reached ({:.2} m)",
                self.max_alt_m
            ));
        }
        if self.hold_dev_m > 0.5 {
            f.push(format!("hold deviation {:.2} m > 0.5 m", self.hold_dev_m));
        }
        if self.hold_horiz_m > 1.0 {
            f.push(format!(
                "horizontal deviation {:.2} m > 1.0 m",
                self.hold_horiz_m
            ));
        }
        if self.hold_tilt_deg > 5.0 {
            f.push(format!(
                "tilt while holding {:.1}° > 5°",
                self.hold_tilt_deg
            ));
        }
        match self.touchdown_mps {
            Some(v) if v > 2.0 => f.push(format!("hard landing {v:.2} m/s")),
            None => f.push("did not land".into()),
            _ => {}
        }
        if !self.completed || self.final_mode != FlightMode::Disarmed {
            f.push(format!(
                "profile did not complete (mode {:?})",
                self.final_mode
            ));
        }
        f
    }
}

const RC_PERIOD_US: u64 = 20_000;
const MID: u16 = 1500;

struct ProfileState {
    p: HoverProfile,
    phase: Phase,
    phase_t_us: u64,
    hold_ref: f32,
    hold_ref_ne: [f32; 2],
    next_rc_us: u64,
}

impl ProfileState {
    /// This step's RC frame and commands; the phase advances on the output.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "durations are small and positive"
    )]
    fn inputs(&mut self, t_us: u64, last: Option<&Outputs>) -> (Option<RcInput>, Vec<Command>) {
        let s = |x: f32| (x * 1e6) as u64;
        let mut cmds = Vec::new();
        let est_alt = last.map_or(0.0, |o| o.state.altitude_m());
        let mode = last.map_or(FlightMode::Disarmed, |o| o.mode);
        let since = t_us.saturating_sub(self.phase_t_us);
        let go = |ph: &mut Phase, to: Phase, at: &mut u64| {
            *ph = to;
            *at = t_us;
        };
        match self.phase {
            Phase::Ground if t_us >= s(self.p.ground_s) => {
                cmds.push(Command::Arm);
                go(&mut self.phase, Phase::Arming, &mut self.phase_t_us);
            }
            Phase::Arming if mode == FlightMode::Stabilize && since >= s(0.3) => {
                cmds.push(Command::SetMode(FlightMode::PositionHold));
                go(&mut self.phase, Phase::Climb, &mut self.phase_t_us);
            }
            Phase::Arming if since >= s(2.0) => {
                go(&mut self.phase, Phase::Done, &mut self.phase_t_us);
            }
            Phase::Climb if est_alt >= self.p.target_alt_m => {
                go(&mut self.phase, Phase::Hold, &mut self.phase_t_us);
            }
            Phase::Hold if since >= s(self.p.hold_s) => {
                go(&mut self.phase, Phase::Descend, &mut self.phase_t_us);
            }
            Phase::Descend | Phase::Climb | Phase::Hold if mode == FlightMode::Disarmed => {
                go(&mut self.phase, Phase::Done, &mut self.phase_t_us);
            }
            _ => {}
        }
        let throttle = match self.phase {
            Phase::Ground | Phase::Arming | Phase::Done | Phase::Descend => 1000,
            Phase::Climb => 1900,
            Phase::Hold => MID,
        };
        let rc = (t_us >= self.next_rc_us).then(|| {
            self.next_rc_us = t_us + RC_PERIOD_US;
            let mut r = RcInput {
                t: Timestamp::from_micros(t_us),
                channel_count: 4,
                ..RcInput::default()
            };
            r.channels[..4].copy_from_slice(&[MID, MID, throttle, MID]);
            r
        });
        (rc, cmds)
    }
}
/// Waits for the external simulator at the `bind` address and flies the profile to the end.
///
/// The run ends if the simulator sends no frame for `idle_timeout`.
///
/// # Errors
///
/// If the socket cannot be opened or the log cannot be written.
pub fn run_external(
    bind: SocketAddr,
    profile: HoverProfile,
    log: Option<Box<dyn Write>>,
    idle_timeout: StdDuration,
) -> io::Result<ExternalSummary> {
    let mut pilot = HoverPilot {
        prof: ProfileState {
            p: profile,
            phase: Phase::Ground,
            phase_t_us: 0,
            hold_ref: f32::NAN,
            hold_ref_ne: [0.0; 2],
            next_rc_us: 0,
        },
        sum: ExternalSummary::default(),
        airborne: false,
    };
    let link = serve(
        bind,
        crate::new_core(Config::sitl()),
        log,
        idle_timeout,
        &mut pilot,
    )?;
    let mut sum = pilot.sum;
    sum.frames = link.frames;
    sum.rejected = link.rejected;
    sum.first_reject = link.first_reject;
    Ok(sum)
}

/// What drives an external run: the sticks and commands of every step, and
/// what it watches of the true state after the core's step.
pub(crate) trait Pilot {
    /// This step's RC frame and commands, `last` the core's previous output.
    fn inputs(&mut self, t_us: u64, last: Option<&Outputs>) -> (Option<RcInput>, Vec<Command>);
    /// The frame the core stepped on and its output.
    fn observe(&mut self, f: &SensorFrame, out: &Outputs);
}

/// The link's own counts of a run.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct LinkCounts {
    pub frames: u64,
    pub rejected: u64,
    pub first_reject: Option<(usize, oxi_simlink::Error)>,
}

struct HoverPilot {
    prof: ProfileState,
    sum: ExternalSummary,
    airborne: bool,
}

impl Pilot for HoverPilot {
    fn inputs(&mut self, t_us: u64, last: Option<&Outputs>) -> (Option<RcInput>, Vec<Command>) {
        self.prof.inputs(t_us, last)
    }

    fn observe(&mut self, f: &SensorFrame, out: &Outputs) {
        let (prof, sum) = (&mut self.prof, &mut self.sum);
        // Summary: based on the true state.
        sum.armed |= out.mode.allows_armed();
        sum.poshold |= out.mode == FlightMode::PositionHold;
        sum.final_mode = out.mode;
        if f.has(flag::TRUTH) {
            let alt = -f.truth_pos_ned_m[2];
            sum.max_alt_m = sum.max_alt_m.max(alt);
            if alt > 0.5 {
                self.airborne = true;
            }
            // The hold measurement starts after 3 s: at the moment the stick is released the vehicle is still
            // at climb speed and overshoots the target before settling back; what
            // we want to measure is the hold error, not the overshoot.
            let settled = f.t_us.saturating_sub(prof.phase_t_us) >= 3_000_000;
            if prof.phase == Phase::Hold && settled {
                let ne = [f.truth_pos_ned_m[0], f.truth_pos_ned_m[1]];
                if prof.hold_ref.is_nan() {
                    prof.hold_ref = alt;
                    prof.hold_ref_ne = ne;
                }
                sum.hold_dev_m = sum.hold_dev_m.max((alt - prof.hold_ref).abs());
                sum.hold_tilt_deg = sum.hold_tilt_deg.max(tilt_deg(f.truth_att));
                let (dn, de) = (ne[0] - prof.hold_ref_ne[0], ne[1] - prof.hold_ref_ne[1]);
                sum.hold_horiz_m = sum.hold_horiz_m.max((dn * dn + de * de).sqrt());
            }
            if self.airborne && sum.touchdown_mps.is_none() && alt < 0.05 {
                sum.touchdown_mps = Some(f.truth_vel_ned_mps[2].max(0.0));
            }
        }
        if prof.phase == Phase::Done && !out.mode.allows_armed() {
            sum.completed = sum.touchdown_mps.is_some();
        }
    }
}

/// Serves the core `ap` to the simulator at `bind` until it falls silent for
/// `idle_timeout`, with `pilot` at the sticks; the log, when given, starts
/// with `ap`'s header.
///
/// # Errors
///
/// If the socket cannot be opened or the log cannot be written.
pub(crate) fn serve(
    bind: SocketAddr,
    mut ap: Autopilot,
    log: Option<Box<dyn Write>>,
    idle_timeout: StdDuration,
    pilot: &mut dyn Pilot,
) -> io::Result<LinkCounts> {
    let sock = UdpSocket::bind(bind)?;
    // The first frame is awaited longer: the adapter (JSBSim loading, the first-launch
    // scan of a new .exe on Windows) may start late.
    sock.set_read_timeout(Some(idle_timeout.max(StdDuration::from_secs(60))))?;
    let mut log = log;
    if let Some(w) = &mut log {
        let c = ap.config();
        let h = oxi_log::LogHeader {
            loop_rate_hz: c.loop_rate_hz,
            rng_seed: c.rng_seed,
            vehicle: c.vehicle,
            compliance: c.compliance,
            params: core_autopilot::params::for_replay_log(&c.params),
            reset_cause: c.reset_cause,
            board_outputs: c.board_outputs,
            board_functions: c.board_functions,
            platform_fault: c.platform_fault,
        };
        write_frame(w.as_mut(), |b| oxi_log::write_header(&h, b))?;
        for k in 0..h.param_frames() {
            write_frame(w.as_mut(), |b| oxi_log::write_params(&h.params, k, b))?;
        }
    }
    let mut link = LinkCounts::default();
    let mut last: Option<Outputs> = None;
    let mut last_t: Option<u64> = None;
    let mut buf = [0u8; 2048];

    loop {
        let (n, from) = match sock.recv_from(&mut buf) {
            Ok(x) => x,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                break;
            }
            // Windows: the ICMP reply to a packet sent to a closed endpoint
            // arrives on the next read as "connection reset"; UDP has
            // no connection, so we keep waiting.
            Err(e) if e.kind() == io::ErrorKind::ConnectionReset => continue,
            Err(e) => return Err(e),
        };
        let f = match SensorFrame::decode(&buf[..n]) {
            Ok(f) => f,
            Err(e) => {
                // Foreign or incompatible packet: it is counted, not swallowed silently.
                link.rejected += 1;
                link.first_reject.get_or_insert((n, e));
                continue;
            }
        };
        // If the adapter got no reply and re-sent the same frame, the core
        // does not run a second time; the last reply is repeated.
        if last_t == Some(f.t_us) {
            if let Some(o) = &last {
                sock.send_to(&actuator_frame(&f, o), from)?;
            }
            continue;
        }
        last_t = Some(f.t_us);
        if link.frames == 0 {
            sock.set_read_timeout(Some(idle_timeout))?;
        }
        link.frames += 1;

        let (rc, cmds) = pilot.inputs(f.t_us, last.as_ref());
        let t = Timestamp::from_micros(f.t_us);
        let commands: Vec<StampedCommand> = cmds
            .into_iter()
            .map(|command| StampedCommand {
                t,
                source: CommandSource::GroundStation,
                command,
            })
            .collect();
        let s = to_samples(&f, t);
        let inputs = Inputs {
            imu: s.imu.as_slice(),
            baro: s.baro.as_slice(),
            gnss: s.gnss.as_slice(),
            mag: s.mag.as_slice(),
            rc,
            commands: &commands,
            ..Inputs::empty()
        };
        let out = ap.step(t, &inputs);
        if let Some(w) = &mut log {
            write_frame(w.as_mut(), |b| oxi_log::write_step(t, &inputs, b))?;
            write_frame(w.as_mut(), |b| oxi_log::write_outputs(&out, b))?;
        }
        sock.send_to(&actuator_frame(&f, &out), from)?;
        pilot.observe(&f, &out);
        last = Some(out);
    }
    if let Some(w) = &mut log {
        w.flush()?;
    }
    Ok(link)
}

struct Samples {
    imu: Vec<ImuSample>,
    baro: Vec<BaroSample>,
    gnss: Vec<GnssFix>,
    mag: Vec<MagSample>,
}

fn v3(a: [f32; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn to_samples(f: &SensorFrame, t: Timestamp) -> Samples {
    let id = SensorId(0);
    Samples {
        imu: if f.has(flag::IMU) {
            vec![ImuSample {
                t,
                id,
                gyro_rps: v3(f.gyro_rps),
                accel_mps2: v3(f.accel_mps2),
                temp_c: f.temp_c,
                gyro_clipped: false,
                accel_clipped: false,
            }]
        } else {
            Vec::new()
        },
        baro: if f.has(flag::BARO) {
            vec![BaroSample {
                t,
                id,
                pressure_pa: f.pressure_pa,
                temp_c: f.temp_c,
            }]
        } else {
            Vec::new()
        },
        gnss: if f.has(flag::GNSS) {
            vec![GnssFix {
                t,
                id,
                fix_type: GnssFixType::Fix3d,
                lat_1e7: f.lat_1e7,
                lon_1e7: f.lon_1e7,
                alt_mm: f.alt_mm,
                vel_ned_mps: v3(f.gnss_vel_ned_mps),
                h_acc_m: f.gnss_acc[0],
                v_acc_m: f.gnss_acc[1],
                s_acc_mps: f.gnss_acc[2],
                satellites: f.satellites,
                utc_us: 0,
            }]
        } else {
            Vec::new()
        },
        mag: if f.has(flag::MAG) {
            vec![MagSample {
                t,
                id,
                field_gauss: v3(f.field_gauss),
            }]
        } else {
            Vec::new()
        },
    }
}

fn actuator_frame(f: &SensorFrame, o: &Outputs) -> [u8; ACTUATOR_FRAME_LEN] {
    let a = &o.actuators;
    let mut r = ActuatorFrame {
        seq: f.seq,
        t_us: f.t_us,
        armed: o.is_armed(),
        motor_count: a.motor_count,
        servo_count: a.servo_count,
        ..ActuatorFrame::default()
    };
    let nm = a.motors.len().min(r.motors.len());
    r.motors[..nm].copy_from_slice(&a.motors[..nm]);
    let ns = a.servos.len().min(r.servos.len());
    r.servos[..ns].copy_from_slice(&a.servos[..ns]);
    r.encode()
}

/// Angle of the body z axis from vertical, degrees (`q = [w, x, y, z]`).
fn tilt_deg(q: [f32; 4]) -> f32 {
    let [_, x, y, _] = q;
    // R[2][2] = 1 - 2(x² + y²)
    let c = (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0);
    c.acos().to_degrees()
}

fn write_frame(
    w: &mut dyn Write,
    enc: impl FnOnce(&mut [u8]) -> Result<usize, oxi_log::EncodeError>,
) -> io::Result<()> {
    let mut b = [0u8; oxi_log::RECOMMENDED_BUF];
    let n = enc(&mut b).map_err(|e| io::Error::other(format!("log encoding: {e:?}")))?;
    w.write_all(&b[..n])
}

/// Reference adapter: connects the project's own SITL physics and sensor models
/// to an autopilot server over `oxi-simlink`.
///
/// It is the implementation that external simulator adapters (JSBSim, Gazebo) take as a model, and
/// it exercises the protocol in CI without an external tool.
///
/// # Errors
///
/// On a socket error, or if the autopilot does not respond.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "durations are small and positive"
)]
pub fn reference_client(server: SocketAddr, duration_s: f32, seed: u64) -> io::Result<()> {
    use sim_physics::{BodyState, Environment};
    use sim_sensors::{GeoOrigin, SensorSuite};
    use sim_vehicles::{QuadParams, QuadX};

    let sock = UdpSocket::bind("127.0.0.1:0")?;
    sock.set_read_timeout(Some(StdDuration::from_millis(200)))?;
    let env = Environment::default();
    let mut body = BodyState::at_altitude(0.0);
    let mut quad = QuadX::new(QuadParams::quad_x_2kg());
    let mut sensors = SensorSuite::new(seed, GeoOrigin::default());
    let dt = 1e-3;
    let steps = (duration_s / dt) as u64;
    let mut buf = [0u8; 512];
    for k in 0..steps {
        let t_us = k * 1000;
        let r = sensors.sample(t_us, &body, &env);
        let mut f = SensorFrame {
            seq: k as u32,
            t_us,
            flags: flag::TRUTH,
            truth_pos_ned_m: [body.pos_ned_m.x, body.pos_ned_m.y, body.pos_ned_m.z],
            truth_vel_ned_mps: [body.vel_ned_mps.x, body.vel_ned_mps.y, body.vel_ned_mps.z],
            truth_att: [body.att.w, body.att.x, body.att.y, body.att.z],
            ..SensorFrame::default()
        };
        if let Some(i) = r.imu {
            f.flags |= flag::IMU;
            f.gyro_rps = [i.gyro_rps.x, i.gyro_rps.y, i.gyro_rps.z];
            f.accel_mps2 = [i.accel_mps2.x, i.accel_mps2.y, i.accel_mps2.z];
            f.temp_c = i.temp_c;
        }
        if let Some(b) = r.baro {
            f.flags |= flag::BARO;
            f.pressure_pa = b.pressure_pa;
        }
        if let Some(g) = r.gnss {
            f.flags |= flag::GNSS;
            f.lat_1e7 = g.lat_1e7;
            f.lon_1e7 = g.lon_1e7;
            f.alt_mm = g.alt_mm;
            f.gnss_vel_ned_mps = [g.vel_ned_mps.x, g.vel_ned_mps.y, g.vel_ned_mps.z];
            f.gnss_acc = [g.h_acc_m, g.v_acc_m, g.s_acc_mps];
            f.satellites = g.satellites;
        }
        if let Some(m) = r.mag {
            f.flags |= flag::MAG;
            f.field_gauss = [m.field_gauss.x, m.field_gauss.y, m.field_gauss.z];
        }
        // Until a reply arrives (the server may not be ready yet on the first frame)
        // the same frame is re-sent.
        let a = 'reply: {
            let deadline =
                std::time::Instant::now() + StdDuration::from_secs(if k == 0 { 15 } else { 2 });
            while std::time::Instant::now() < deadline {
                sock.send_to(&f.encode(), server)?;
                match sock.recv_from(&mut buf) {
                    Ok((n, _)) => {
                        if let Ok(a) = ActuatorFrame::decode(&buf[..n])
                            && a.seq == f.seq
                        {
                            break 'reply a;
                        }
                    }
                    // The server is not ready yet (ConnectionReset on Windows).
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock
                                | io::ErrorKind::TimedOut
                                | io::ErrorKind::ConnectionReset
                        ) =>
                    {
                        std::thread::sleep(StdDuration::from_millis(10));
                    }
                    Err(e) => return Err(e),
                }
            }
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "autopilot is not responding",
            ));
        };
        let cmd = if a.armed {
            [a.motors[0], a.motors[1], a.motors[2], a.motors[3]]
        } else {
            [0.0; 4]
        };
        let w = quad.update(&cmd, &body, &env, dt);
        sim_physics::step(&mut body, &quad.body_params(), &env, &w, dt);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    /// Exercises the protocol end to end: drives the SITL physics in this process over UDP
    /// (reference adapter). Needs no external tool.
    #[test]
    fn profile_flight_completes_with_reference_adapter() {
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let addr = sock.local_addr().unwrap();
        drop(sock);
        let prof = HoverProfile {
            ground_s: 5.0,
            target_alt_m: 3.0,
            hold_s: 5.0,
        };
        let srv = thread::spawn(move || {
            run_external(addr, prof, None, StdDuration::from_millis(500)).unwrap()
        });
        crate::external::reference_client(addr, 30.0, 1).unwrap();
        let s = srv.join().unwrap();
        let failures = s.hover_failures(&prof);
        assert!(failures.is_empty(), "{failures:?} {s:?}");
    }
}
