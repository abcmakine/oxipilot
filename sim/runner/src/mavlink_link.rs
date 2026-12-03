// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink bridge: connects the SITL to a ground station (QGroundControl, Oxipilot
//! GCS).
//!
//! Incoming: `COMMAND_LONG` (arm/disarm, take-off, landing, return home,
//! `DO_SET_MODE`), a ground station's `HEARTBEAT` (to the core: the
//! supervising link with `RC_NEED` 0),
//! `SET_MODE` (taken as the `DO_SET_MODE` it means, as the board does, and
//! answered with its `COMMAND_ACK`), `MANUAL_CONTROL` (joystick → RC
//! channels). Outgoing: HEARTBEAT 1 Hz, ATTITUDE 50 Hz, GLOBAL_POSITION_INT
//! 10 Hz, LOCAL_POSITION_NED 5 Hz (while the height is valid, as the
//! board), and a `COMMAND_ACK` for every command.
//!
//! The pre-arm report as the board sends it (B7a, `oxi_report`): SYS_STATUS
//! 1 Hz with the sensor, `AHRS` and `PREARM_CHECK` bits; `prearm: <reason>`
//! every 2 s while disarmed and an arm would be refused; the boot line
//! (`Oxipilot ready, reset: <cause>`) at the first heartbeat and every 20 s,
//! the board's rotation period.
//!
//! Parameters: `PARAM_REQUEST_LIST` sends every `PARAM_VALUE`,
//! `PARAM_REQUEST_READ` one (by index or name), `PARAM_SET` goes through the
//! core (logged, validated) and is answered after the step with the value
//! now in effect, so a refused change reads back the old value (MAVLink
//! parameter protocol).
//!
//! Missions: upload (`MISSION_COUNT` -> `MISSION_REQUEST_INT` per item ->
//! `MISSION_ITEM_INT`) is collected here and handed to the core as one
//! list; `MISSION_ACK` follows the core's accept/reject event. Download
//! (`MISSION_REQUEST_LIST`), `MISSION_CLEAR_ALL`, `MAV_CMD_MISSION_START`
//! and `MISSION_CURRENT` on every item change. Sequence 0 is the first item
//! (PX4 convention, no home item).
//!
//! If `MANUAL_CONTROL` does not arrive for 0.5 s the RC frames are cut: the core sees this as
//! an RC loss and the failsafe chain runs (in PX4 a loss of manual control
//! is also an RC loss).
//!
//! A companion network (ADR-0054 NNc), as on the board: `OXI_NN_SNAPSHOT`
//! at `NN_TX_HZ` while `NN_ENABLE` is 1, and each `OXI_NN_RESULT` whose
//! port takes the companion instance (`NN_<PORT>_SRC` 1) to the core at
//! the next step.
//!
//! The logic is independent of the socket ([`MavlinkBridge`]); [`run`] only adds UDP and
//! timing.

use core_autopilot::params::Table as _;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration as StdDuration, Instant};

use core_autopilot::params::Params;
use core_math::QuatExt;
use core_types::{
    Command, Event, FlightMode, MissionError, MissionItem, Outputs, ParamId, ParamValue as Value,
    Timestamp,
};
use oxi_mavlink::{
    Attitude, CommandAck, CommandLong, Endpoint, Frame, GlobalPositionInt, Heartbeat,
    MAX_FRAME_LEN, ManualControl, Message, MissionAck, MissionClearAll, MissionCount,
    MissionCurrent, MissionItemInt, MissionRequestInt, MissionRequestList, Name16, OxiNnResult,
    OxiNnSnapshot, ParamRequestList, ParamRequestRead, ParamSet, ParamValue, Parser, SetMode,
    StatusText, Text50, cmd, encode, frame, mission_result, mode_flag, param_type, result,
    severity, state,
};

use crate::{Sim, StepRecord};

/// The vehicle's MAVLink identity.
pub const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

const MANUAL_TIMEOUT_US: u64 = 500_000;

/// `MAV_TYPE_GCS`: a heartbeat of this type is a ground station's.
pub const MAV_TYPE_GCS: u8 = 6;

/// `MAV_CMD_NAV_TAKEOFF` as a take-off from where the vehicle stands: the
/// height above it in param7 (what ArduPilot and PX4 ground stations send
/// for a relative take-off); the position parameters are not used.
const fn takeoff(c: &CommandLong) -> Option<Command> {
    Some(Command::Takeoff { alt_m: c.param7 })
}

/// `MAV_CMD_COMPONENT_ARM_DISARM` param2 value that forces a disarm.
const FORCE_DISARM: f32 = 21196.0;

/// SITL ↔ ground station bridge.
pub struct MavlinkBridge {
    seq: u8,
    next_hb_us: u64,
    next_att_us: u64,
    next_pos_us: u64,
    next_local_us: u64,
    /// Heartbeats sent (the 1 Hz report's second).
    second: u64,
    /// The sample counts at the last report: a sensor that sampled since
    /// is healthy.
    seen: [u64; 4],
    /// RC frames have come at some point (the receiver bit is present).
    rc_seen: bool,
    last_manual_us: Option<u64>,
    /// Commands sent to the core in this step that await a reply.
    pending: Vec<u16>,
    /// Parameters changed this step; their value is sent after the step.
    param_replies: Vec<usize>,
    /// Mission upload in progress: expected count and items so far.
    upload: Option<(u16, Vec<MissionItem>)>,
    /// A mission was handed to the core; answer with its event.
    upload_pending: bool,
    /// Frames ready to be sent.
    outbox: Vec<Vec<u8>>,
    /// When the next observation vector goes to a companion.
    next_nn_us: u64,
}

impl Default for MavlinkBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl MavlinkBridge {
    /// New bridge.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            seq: 0,
            next_hb_us: 0,
            next_att_us: 0,
            next_pos_us: 0,
            next_local_us: 0,
            second: 0,
            seen: [0; 4],
            rc_seen: false,
            last_manual_us: None,
            pending: Vec::new(),
            param_replies: Vec::new(),
            upload: None,
            upload_pending: false,
            outbox: Vec::new(),
            next_nn_us: 0,
        }
    }

    fn push<M: Message>(&mut self, m: &M) {
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(m, self.seq, VEHICLE, &mut b);
        self.seq = self.seq.wrapping_add(1);
        self.outbox.push(b[..n].to_vec());
    }

    /// Takes the frames ready to be sent.
    pub fn take_outbox(&mut self) -> Vec<Vec<u8>> {
        core::mem::take(&mut self.outbox)
    }

    /// Handles a frame coming from the ground station.
    pub fn handle(&mut self, f: &Frame, sim: &mut Sim) {
        if let Some(r) = f.parse::<OxiNnResult>() {
            // The companion instance: only for a port that takes it.
            let p = sim.autopilot().params().nn_platform;
            let src = match r.port {
                0 => p.mon_src,
                1 => p.rate_ff_src,
                2 => p.rate_sp_src,
                3 => p.acc_src,
                4 => p.hover_src,
                _ => 0,
            };
            if src == 1 {
                sim.set_nn_result(core_types::nn::NnResult {
                    port: r.port,
                    len: r.len,
                    seq: r.seq,
                    model_hash: r.model_hash,
                    ood: r.ood,
                    y: r.y.0,
                });
            }
            return;
        }
        let t_us = sim.step_index_us();
        // SET_MODE is the DO_SET_MODE it means: one handler, one ACK.
        let command = f
            .parse::<CommandLong>()
            .or_else(|| f.parse::<SetMode>().map(|m| CommandLong::from_set_mode(&m)));
        if let Some(c) = command {
            let command = match c.command {
                cmd::COMPONENT_ARM_DISARM if c.param1 >= 0.5 => Some(Command::Arm),
                // param2 21196 forces the disarm (PX4, ArduPilot): a
                // confirmed emergency stop the core honours in the air;
                // without it the core refuses an in-air disarm (DENIED).
                #[allow(clippy::float_cmp, reason = "exact protocol value")]
                cmd::COMPONENT_ARM_DISARM if c.param2 == FORCE_DISARM => {
                    Some(Command::EmergencyStop { confirm: true })
                }
                cmd::COMPONENT_ARM_DISARM => Some(Command::Disarm),
                #[allow(clippy::float_cmp, reason = "exact protocol value")]
                cmd::PREFLIGHT_CALIBRATION if c.param1 == 1.0 => Some(Command::CalibrateGyro),
                #[allow(clippy::float_cmp, reason = "exact protocol value")]
                cmd::PREFLIGHT_CALIBRATION if c.param5 == 1.0 => Some(Command::CalibrateAccel),
                #[allow(clippy::float_cmp, reason = "exact protocol value")]
                cmd::PREFLIGHT_CALIBRATION if c.param2 == 1.0 => Some(Command::CalibrateMag),
                cmd::NAV_LAND => Some(Command::Land),
                // As the board: a height that is not a positive number is
                // refused here and never reaches the core.
                cmd::NAV_TAKEOFF if !(c.param7.is_finite() && c.param7 > 0.0) => {
                    self.push(&CommandAck {
                        command: c.command,
                        result: result::DENIED,
                    });
                    return;
                }
                cmd::NAV_TAKEOFF => takeoff(&c),
                // As the board: arguments that are not numbers, or a
                // ceiling not above zero, are refused here, said so.
                cmd::THRUST_HOP
                    if !(c.param1.is_finite()
                        && c.param1 > 0.0
                        && c.param2.is_finite()
                        && c.param3.is_finite()) =>
                {
                    self.push(&CommandAck {
                        command: c.command,
                        result: result::DENIED,
                    });
                    self.push(&StatusText {
                        severity: severity::WARNING,
                        text: Text50::from_text("refused: thrust hop needs param1 > 0, ramp, hold"),
                    });
                    return;
                }
                cmd::THRUST_HOP => Some(Command::ThrustHop {
                    ceiling: c.param1,
                    ramp_s: c.param2,
                    hold_s: c.param3,
                }),
                cmd::NAV_RETURN_TO_LAUNCH => Some(Command::ReturnToLaunch),
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "item index in param1"
                )]
                cmd::MISSION_START => Some(Command::MissionStart {
                    from_item: c.param1.max(0.0) as u16,
                }),
                // As the board, with its decoder: a param2 that is not an
                // exact selectable code (NaN, negative, 0, 8, a fraction)
                // is refused here; it never disarms.
                cmd::DO_SET_MODE => {
                    if let Some(m) = FlightMode::from_set_mode(c.param2) {
                        Some(Command::SetMode(m))
                    } else {
                        self.push(&CommandAck {
                            command: c.command,
                            result: result::DENIED,
                        });
                        return;
                    }
                }
                _ => None,
            };
            match command {
                Some(k) => {
                    sim.send_command(k);
                    self.pending.push(c.command);
                }
                None => self.push(&CommandAck {
                    command: c.command,
                    result: result::UNSUPPORTED,
                }),
            }
        } else if let Some(m) = f.parse::<ManualControl>() {
            sim.set_rc(Some(manual_to_rc(&m)));
            self.last_manual_us = Some(t_us);
        } else if f
            .parse::<Heartbeat>()
            .is_some_and(|h| h.mav_type == MAV_TYPE_GCS)
        {
            // The ground station's heartbeat: the supervising link with
            // RC_NEED 0 (the core decides its loss on a timeout).
            sim.gcs_heartbeat();
        } else if let Some(c) = f.parse::<MissionCount>() {
            if c.count == 0 {
                sim.upload_mission(Vec::new());
                self.upload_pending = true;
            } else {
                self.upload = Some((c.count, Vec::new()));
                self.push(&request(0));
            }
        } else if let Some(m) = f.parse::<MissionItemInt>() {
            self.on_item(&m, sim);
        } else if f.parse::<MissionClearAll>().is_some() {
            sim.upload_mission(Vec::new());
            self.upload_pending = true;
        } else if f.parse::<MissionRequestList>().is_some() {
            let n = sim.autopilot().mission().len();
            self.push(&MissionCount {
                count: u16::try_from(n).unwrap_or(u16::MAX),
                target_system: 255,
                ..MissionCount::default()
            });
        } else if let Some(r) = f.parse::<MissionRequestInt>() {
            if let Some(item) = sim.autopilot().mission().get(usize::from(r.seq)) {
                self.push(&to_mavlink(r.seq, item));
            }
        } else if f.parse::<ParamRequestList>().is_some() {
            let p = *sim.autopilot().params();
            for i in 0..p.len() {
                self.push_param(&p, i);
            }
        } else if let Some(r) = f.parse::<ParamRequestRead>() {
            let p = *sim.autopilot().params();
            let i = usize::try_from(r.param_index)
                .ok()
                .or_else(|| index_by_name(&p, r.param_id));
            if let Some(i) = i {
                self.push_param(&p, i);
            }
        } else if let Some(s) = f.parse::<ParamSet>() {
            let p = *sim.autopilot().params();
            // Unknown names get no answer (MAVLink parameter protocol).
            if let Some(i) = index_by_name(&p, s.param_id) {
                sim.set_param(
                    ParamId::from_bytes(s.param_id.0),
                    to_value(&p, i, s.param_value),
                );
                self.param_replies.push(i);
            }
        }
    }

    /// One uploaded item: store it and request the next, or hand the whole
    /// list to the core.
    fn on_item(&mut self, m: &MissionItemInt, sim: &mut Sim) {
        let Some((count, items)) = &mut self.upload else {
            return;
        };
        if usize::from(m.seq) != items.len() {
            // Out of order: ask again for the one we need.
            let next = u16::try_from(items.len()).unwrap_or(u16::MAX);
            self.push(&request(next));
            return;
        }
        match from_mavlink(m) {
            Ok(item) => items.push(item),
            Err(code) => {
                self.upload = None;
                self.push(&ack(code));
                return;
            }
        }
        if items.len() == usize::from(*count) {
            let list = core::mem::take(items);
            self.upload = None;
            sim.upload_mission(list);
            self.upload_pending = true;
        } else {
            let next = u16::try_from(items.len()).unwrap_or(u16::MAX);
            self.push(&request(next));
        }
    }

    fn push_param(&mut self, p: &Params, i: usize) {
        if let Some(m) = param_value(p, i) {
            self.push(&m);
        }
    }

    /// After a step: command replies, joystick timeout, telemetry.
    pub fn after_step(&mut self, rec: &StepRecord, sim: &mut Sim) {
        let o = &rec.outputs;
        let t = rec.t_us;
        if !self.pending.is_empty() {
            let rejected = o.events.iter().any(|(_, e)| {
                matches!(e, Event::ArmRejected { .. } | Event::CommandRejected { .. })
            });
            let r = if rejected {
                result::DENIED
            } else {
                result::ACCEPTED
            };
            for command in core::mem::take(&mut self.pending) {
                self.push(&CommandAck { command, result: r });
            }
        }
        for (_, e) in o.events.iter() {
            match e {
                Event::MissionAccepted { .. } if self.upload_pending => {
                    self.upload_pending = false;
                    self.push(&ack(mission_result::ACCEPTED));
                }
                Event::MissionRejected { reason } if self.upload_pending => {
                    self.upload_pending = false;
                    self.push(&ack(match reason {
                        MissionError::TooManyItems => mission_result::NO_SPACE,
                        MissionError::InvalidItem { .. } => mission_result::INVALID,
                        MissionError::Busy => mission_result::DENIED,
                    }));
                }
                Event::MissionItemStarted { index } => self.push(&MissionCurrent { seq: index }),
                // The refusal's reason, in the board's words.
                Event::ArmRejected { reason } | Event::CommandRejected { reason } => {
                    let words =
                        oxi_report::reason_text(reason as u32, oxi_report::PlatformContext::PLAIN);
                    let mut b = [0u8; 50];
                    let lead: &[u8] = if matches!(e, Event::ArmRejected { .. }) {
                        b"arm refused: "
                    } else {
                        b"refused: "
                    };
                    for (d, s) in b.iter_mut().zip(lead.iter().chain(words.as_bytes())) {
                        *d = *s;
                    }
                    self.push(&StatusText {
                        severity: severity::WARNING,
                        text: Text50(b),
                    });
                }
                e => {
                    if let Some(st) = oxi_report::event_text(&e) {
                        self.push(&st);
                    }
                }
            }
        }
        if !self.param_replies.is_empty() {
            let p = *sim.autopilot().params();
            for i in core::mem::take(&mut self.param_replies) {
                self.push_param(&p, i);
            }
        }
        if self
            .last_manual_us
            .is_some_and(|l| t.saturating_sub(l) > MANUAL_TIMEOUT_US)
        {
            sim.set_rc(None);
            self.last_manual_us = None;
        }
        if t >= self.next_hb_us {
            self.next_hb_us = t + 1_000_000;
            self.push(&heartbeat(o));
            self.report(o, t, sim);
            self.second += 1;
        }
        if t >= self.next_att_us {
            self.next_att_us = t + 20_000;
            self.push(&attitude(o, t));
        }
        let tx_hz = sim.autopilot().params().nn_platform.tx_hz;
        if tx_hz > 0
            && t >= self.next_nn_us
            && let Some(s) = sim.autopilot().nn_snapshot()
        {
            self.next_nn_us = t + 1_000_000 / u64::try_from(tx_hz).unwrap_or(1).max(1);
            self.push(&nn_snapshot(&s));
        }
        if t >= self.next_pos_us {
            self.next_pos_us = t + 100_000;
            self.push(&global_position(o, t));
        }
        if t >= self.next_local_us {
            self.next_local_us = t + 200_000;
            #[allow(clippy::cast_possible_truncation, reason = "wraps by definition")]
            if let Some(p) = oxi_report::local_position(&o.state, o.height_m, (t / 1000) as u32) {
                self.push(&p);
            }
        }
    }

    /// The board's 1 Hz pre-arm report (B7a), from the SITL's state:
    /// SYS_STATUS, and in turn the boot line or the `prearm:` line.
    fn report(&mut self, o: &Outputs, t_us: u64, sim: &Sim) {
        let ap = sim.autopilot();
        let counts = sim.sample_counts();
        // A simulated sensor is present once it sampled, healthy while it
        // keeps sampling (since the last report, 1 s).
        let sensor = |k: usize| (counts[k] > 0).then(|| counts[k] > self.seen[k]);
        self.rc_seen |= sim.rc_on();
        let refusal = if o.is_armed() {
            None
        } else {
            ap.arm_refusal(Timestamp::from_micros(t_us))
        };
        let b = ap.battery();
        let h = oxi_report::Health {
            imu: sensor(0),
            baro: sensor(1),
            gps: sensor(2),
            mag: sensor(3),
            rc: self.rc_seen.then(|| sim.rc_on()),
            logging: sim.logging(),
            battery_v: b.voltage_v(),
            battery_a: b.current_a(),
            battery_low: b.below_warning(core_autopilot::params::battery(ap.params())),
            ahrs: o.state.flags.supports_attitude_control(),
            prearm: refusal.is_none(),
            load_percent: None,
        };
        self.seen = counts;
        self.push(&oxi_report::sys_status(&h));
        if self.second.is_multiple_of(20) {
            self.push(&oxi_report::boot_text(
                None,
                ap.config().reset_cause,
                severity::WARNING,
            ));
        } else if self.second % 2 == 1
            && let Some(r) = refusal
        {
            let words = oxi_report::reason_text(r as u32, oxi_report::PlatformContext::PLAIN);
            self.push(&oxi_report::prearm_text(words));
        }
    }
}

fn request(seq: u16) -> MissionRequestInt {
    MissionRequestInt {
        seq,
        target_system: 255,
        ..MissionRequestInt::default()
    }
}

fn ack(result: u8) -> MissionAck {
    MissionAck {
        target_system: 255,
        result,
        ..MissionAck::default()
    }
}

fn relative_frame(f: u8) -> bool {
    matches!(
        f,
        frame::GLOBAL_RELATIVE_ALT | frame::GLOBAL_RELATIVE_ALT_INT
    )
}

/// MAVLink item -> core item; `Err(MAV_MISSION_RESULT)` if unsupported.
pub fn from_mavlink(m: &MissionItemInt) -> Result<MissionItem, u8> {
    match m.command {
        cmd::NAV_WAYPOINT if relative_frame(m.frame) => Ok(MissionItem::Waypoint {
            lat_1e7: m.x,
            lon_1e7: m.y,
            alt_m: m.z,
            hold_s: m.param1,
            accept_radius_m: m.param2,
        }),
        cmd::NAV_TAKEOFF if relative_frame(m.frame) => Ok(MissionItem::Takeoff { alt_m: m.z }),
        cmd::NAV_WAYPOINT | cmd::NAV_TAKEOFF => Err(mission_result::UNSUPPORTED_FRAME),
        cmd::NAV_LAND => Ok(MissionItem::Land),
        cmd::NAV_RETURN_TO_LAUNCH => Ok(MissionItem::ReturnToLaunch),
        _ => Err(mission_result::UNSUPPORTED),
    }
}

/// Core item -> MAVLink item `seq` (download).
#[must_use]
pub fn to_mavlink(seq: u16, item: MissionItem) -> MissionItemInt {
    let base = MissionItemInt {
        seq,
        target_system: 255,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        autocontinue: 1,
        ..MissionItemInt::default()
    };
    match item {
        MissionItem::Waypoint {
            lat_1e7,
            lon_1e7,
            alt_m,
            hold_s,
            accept_radius_m,
        } => MissionItemInt {
            command: cmd::NAV_WAYPOINT,
            x: lat_1e7,
            y: lon_1e7,
            z: alt_m,
            param1: hold_s,
            param2: accept_radius_m,
            ..base
        },
        MissionItem::Takeoff { alt_m } => MissionItemInt {
            command: cmd::NAV_TAKEOFF,
            z: alt_m,
            ..base
        },
        MissionItem::Land => MissionItemInt {
            command: cmd::NAV_LAND,
            ..base
        },
        MissionItem::ReturnToLaunch => MissionItemInt {
            command: cmd::NAV_RETURN_TO_LAUNCH,
            ..base
        },
    }
}

fn index_by_name(p: &Params, name: Name16) -> Option<usize> {
    p.index_of(&ParamId::from_bytes(name.0))
}

/// The value as the table's type; integers arrive C-cast in the float.
fn to_value(p: &Params, i: usize, v: f32) -> Value {
    #[allow(clippy::cast_possible_truncation, reason = "validated by the core")]
    match p.def(i).map(|d| d.param.default) {
        Some(Value::I32(_)) => Value::I32(v as i32),
        Some(Value::Bool(_)) => Value::Bool(v != 0.0),
        _ => Value::F32(v),
    }
}

/// `PARAM_VALUE` for index `i`.
#[must_use]
pub fn param_value(p: &Params, i: usize) -> Option<ParamValue> {
    let d = &p.def(i)?.param;
    #[allow(clippy::cast_precision_loss, reason = "small integers")]
    let (value, ty) = match p.get(i)? {
        Value::F32(f) => (f, param_type::REAL32),
        Value::I32(n) => (n as f32, param_type::INT32),
        Value::Bool(b) => (if b { 1.0 } else { 0.0 }, param_type::INT32),
    };
    Some(ParamValue {
        param_value: value,
        param_count: u16::try_from(p.len()).ok()?,
        param_index: u16::try_from(i).ok()?,
        param_id: Name16::from_name(d.name),
        param_type: ty,
    })
}

/// Joystick → RC (AETR, µs). x: forward (pitch stick up), y: right
/// (roll), z: throttle 0..1000, r: clockwise yaw.
#[must_use]
pub fn manual_to_rc(m: &ManualControl) -> [u16; 4] {
    // The same mapping as the firmware's virtual sticks (ADR-0024 D2).
    m.sticks()
}

fn heartbeat(o: &Outputs) -> Heartbeat {
    let armed = o.is_armed();
    Heartbeat {
        custom_mode: o.mode.code(),
        mav_type: 2,  // MAV_TYPE_QUADROTOR
        autopilot: 0, // MAV_AUTOPILOT_GENERIC
        base_mode: mode_flag::CUSTOM_MODE_ENABLED | if armed { mode_flag::SAFETY_ARMED } else { 0 },
        system_status: match o.mode {
            FlightMode::SafetyOverride => state::CRITICAL,
            _ if armed => state::ACTIVE,
            _ => state::STANDBY,
        },
        mavlink_version: 3,
    }
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "the ms counter wraps in u32 (per the specification)"
)]
fn attitude(o: &Outputs, t_us: u64) -> Attitude {
    let e = o.state.att.to_euler();
    let w = o.state.gyro_rps;
    Attitude {
        time_boot_ms: (t_us / 1000) as u32,
        roll: e.x,
        pitch: e.y,
        yaw: e.z,
        rollspeed: w.x,
        pitchspeed: w.y,
        yawspeed: w.z,
    }
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "values are bounded; the ms counter wraps in u32 (per the specification)"
)]
fn global_position(o: &Outputs, t_us: u64) -> GlobalPositionInt {
    let s = &o.state;
    let lat0 = f64::from(s.origin_lat_1e7) * 1e-7;
    let m_per_deg = 111_320.0;
    let dlat = f64::from(s.pos_ned_m.x) / m_per_deg;
    let dlon = f64::from(s.pos_ned_m.y) / (m_per_deg * lat0.to_radians().cos().max(1e-6));
    let cm = |v: f32| (v * 100.0).clamp(-32_767.0, 32_767.0) as i16;
    let yaw_deg = s.att.to_euler().z.to_degrees().rem_euclid(360.0);
    GlobalPositionInt {
        time_boot_ms: (t_us / 1000) as u32,
        lat: s.origin_lat_1e7.saturating_add((dlat * 1e7) as i32),
        lon: s.origin_lon_1e7.saturating_add((dlon * 1e7) as i32),
        alt: s
            .origin_alt_mm
            .saturating_sub((s.pos_ned_m.z * 1000.0) as i32),
        relative_alt: (-s.pos_ned_m.z * 1000.0) as i32,
        vx: cm(s.vel_ned_mps.x),
        vy: cm(s.vel_ned_mps.y),
        vz: cm(s.vel_ned_mps.z),
        hdg: ((yaw_deg * 100.0) as u16).min(35_999),
    }
}

/// The observation vector as `OXI_NN_SNAPSHOT` (its first 59 signals).
fn nn_snapshot(s: &core_types::nn::NnSnapshot) -> OxiNnSnapshot {
    let n = usize::from(s.len).min(oxi_mavlink::nn::SNAPSHOT_X);
    let mut x = [f32::NAN; oxi_mavlink::nn::SNAPSHOT_X];
    x[..n].copy_from_slice(&s.x[..n]);
    OxiNnSnapshot {
        t_us: s.t_us,
        seq: s.seq,
        flags: s.flags,
        x: oxi_mavlink::nn::SnapshotX(x),
        schema: s.schema,
        #[allow(clippy::cast_possible_truncation, reason = "at most 59")]
        len: n as u8,
    }
}

/// Connects the SITL to a ground station over UDP.
///
/// Telemetry is sent to the `gcs` address (the QGroundControl default `127.0.0.1:14550`)
/// and to the address the most recent message came from. If `realtime`, it runs against
/// the wall clock (live flight), otherwise as fast as possible. If `duration_s`
/// is `None`, it runs indefinitely.
///
/// # Errors
///
/// A socket error.
pub fn run(
    mut sim: Sim,
    gcs: SocketAddr,
    realtime: bool,
    duration_s: Option<f32>,
) -> io::Result<()> {
    let sock = UdpSocket::bind("0.0.0.0:0")?;
    sock.set_nonblocking(true)?;
    let mut bridge = MavlinkBridge::new();
    let mut parser = Parser::new();
    let mut peer: Option<SocketAddr> = None;
    let wall = Instant::now();
    let mut buf = [0u8; 2048];
    let mut k: u64 = 0;
    loop {
        let t_us = k * 1000;
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "the duration is positive"
        )]
        if duration_s.is_some_and(|d| t_us >= (d * 1e6) as u64) {
            return Ok(());
        }
        // Every 10 ms: handle incoming messages, sync the time to the wall clock.
        if k.is_multiple_of(10) {
            loop {
                match sock.recv_from(&mut buf) {
                    Ok((n, from)) => {
                        peer = Some(from);
                        for &b in &buf[..n] {
                            if let Some(f) = parser.push(b) {
                                bridge.handle(&f, &mut sim);
                            }
                        }
                        while let Some(f) = parser.end_of_datagram() {
                            bridge.handle(&f, &mut sim);
                        }
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::ConnectionReset
                        ) =>
                    {
                        break;
                    }
                    Err(e) => return Err(e),
                }
            }
            if realtime {
                let ahead = StdDuration::from_micros(t_us).saturating_sub(wall.elapsed());
                if !ahead.is_zero() {
                    std::thread::sleep(ahead);
                }
            }
        }
        let rec = sim.step();
        bridge.after_step(&rec, &mut sim);
        for frame in bridge.take_outbox() {
            let _ = sock.send_to(&frame, gcs);
            if let Some(p) = peer
                && p != gcs
            {
                let _ = sock.send_to(&frame, p);
            }
        }
        k += 1;
    }
}

#[cfg(test)]
mod tests;
