// SPDX-License-Identifier: GPL-3.0-or-later
//! MAVLink köprüsü: SITL'i bir yer istasyonuna (QGroundControl, Oxipilot
//! GCS) bağlar.
//!
//! Gelen: `COMMAND_LONG` (arm/disarm, iniş, eve dönüş, `DO_SET_MODE`),
//! `SET_MODE`, `MANUAL_CONTROL` (joystick → RC kanalları). Giden: HEARTBEAT
//! 1 Hz, ATTITUDE 50 Hz, GLOBAL_POSITION_INT 10 Hz, her komuta `COMMAND_ACK`.
//!
//! Parameters: `PARAM_REQUEST_LIST` sends every `PARAM_VALUE`,
//! `PARAM_REQUEST_READ` one (by index or name), `PARAM_SET` goes through the
//! core (logged, validated) and is answered after the step with the value
//! now in effect, so a refused change reads back the old value (MAVLink
//! parameter protocol).
//!
//! `MANUAL_CONTROL` 0.5 s gelmezse RC çerçeveleri kesilir: çekirdek bunu RC
//! kaybı olarak görür ve failsafe zinciri işler (PX4'te manuel kontrol kaybı
//! da RC kaybıdır).
//!
//! Mantık soketten bağımsızdır ([`MavlinkBridge`]); [`run`] yalnızca UDP ve
//! zamanlamayı ekler.

use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration as StdDuration, Instant};

use core_autopilot::params::Params;
use core_math::QuatExt;
use core_types::{Command, Event, FlightMode, Outputs, ParamId, ParamValue as Value};
use oxi_mavlink::{
    Attitude, CommandAck, CommandLong, Endpoint, Frame, GlobalPositionInt, Heartbeat,
    MAX_FRAME_LEN, ManualControl, Message, Name16, ParamRequestList, ParamRequestRead, ParamSet,
    ParamValue, Parser, SetMode, cmd, custom_mode, encode, mode_flag, param_type, result, state,
};

use crate::{Sim, StepRecord};

/// Aracın MAVLink kimliği.
pub const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

const MANUAL_TIMEOUT_US: u64 = 500_000;

/// Uçuş modu ↔ `custom_mode` (oxi-mavlink sözleşmesi).
#[must_use]
pub const fn mode_to_custom(m: FlightMode) -> u32 {
    match m {
        FlightMode::Disarmed => custom_mode::DISARMED,
        FlightMode::Manual => custom_mode::MANUAL,
        FlightMode::Stabilize => custom_mode::STABILIZE,
        FlightMode::AltHold => custom_mode::ALT_HOLD,
        FlightMode::PositionHold => custom_mode::POSITION_HOLD,
        FlightMode::Mission => custom_mode::MISSION,
        FlightMode::ReturnToLaunch => custom_mode::RETURN_TO_LAUNCH,
        FlightMode::Land => custom_mode::LAND,
        FlightMode::SafetyOverride => custom_mode::SAFETY_OVERRIDE,
    }
}

/// `custom_mode` → uçuş modu; tanımsızsa `None`.
#[must_use]
pub const fn custom_to_mode(c: u32) -> Option<FlightMode> {
    Some(match c {
        custom_mode::DISARMED => FlightMode::Disarmed,
        custom_mode::MANUAL => FlightMode::Manual,
        custom_mode::STABILIZE => FlightMode::Stabilize,
        custom_mode::ALT_HOLD => FlightMode::AltHold,
        custom_mode::POSITION_HOLD => FlightMode::PositionHold,
        custom_mode::MISSION => FlightMode::Mission,
        custom_mode::RETURN_TO_LAUNCH => FlightMode::ReturnToLaunch,
        custom_mode::LAND => FlightMode::Land,
        custom_mode::SAFETY_OVERRIDE => FlightMode::SafetyOverride,
        _ => return None,
    })
}

/// SITL ↔ yer istasyonu köprüsü.
pub struct MavlinkBridge {
    seq: u8,
    next_hb_us: u64,
    next_att_us: u64,
    next_pos_us: u64,
    last_manual_us: Option<u64>,
    /// Bu adımda çekirdeğe giden ve yanıt bekleyen komutlar.
    pending: Vec<u16>,
    /// Parameters changed this step; their value is sent after the step.
    param_replies: Vec<usize>,
    /// Gönderilmeye hazır çerçeveler.
    outbox: Vec<Vec<u8>>,
}

impl Default for MavlinkBridge {
    fn default() -> Self {
        Self::new()
    }
}

impl MavlinkBridge {
    /// Yeni köprü.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            seq: 0,
            next_hb_us: 0,
            next_att_us: 0,
            next_pos_us: 0,
            last_manual_us: None,
            pending: Vec::new(),
            param_replies: Vec::new(),
            outbox: Vec::new(),
        }
    }

    fn push<M: Message>(&mut self, m: &M) {
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(m, self.seq, VEHICLE, &mut b);
        self.seq = self.seq.wrapping_add(1);
        self.outbox.push(b[..n].to_vec());
    }

    /// Gönderilmeye hazır çerçeveleri alır.
    pub fn take_outbox(&mut self) -> Vec<Vec<u8>> {
        core::mem::take(&mut self.outbox)
    }

    /// Yer istasyonundan gelen bir çerçeveyi işler.
    pub fn handle(&mut self, f: &Frame, sim: &mut Sim) {
        let t_us = sim.step_index_us();
        if let Some(c) = f.parse::<CommandLong>() {
            let command = match c.command {
                cmd::COMPONENT_ARM_DISARM if c.param1 >= 0.5 => Some(Command::Arm),
                cmd::COMPONENT_ARM_DISARM => Some(Command::Disarm),
                cmd::NAV_LAND => Some(Command::Land),
                cmd::NAV_RETURN_TO_LAUNCH => Some(Command::ReturnToLaunch),
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "custom_mode param2'de küçük tamsayı"
                )]
                cmd::DO_SET_MODE => custom_to_mode(c.param2 as u32).map(Command::SetMode),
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
        } else if let Some(m) = f.parse::<SetMode>() {
            if let Some(mode) = custom_to_mode(m.custom_mode) {
                sim.send_command(Command::SetMode(mode));
            }
        } else if let Some(m) = f.parse::<ManualControl>() {
            sim.set_rc(Some(manual_to_rc(&m)));
            self.last_manual_us = Some(t_us);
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

    fn push_param(&mut self, p: &Params, i: usize) {
        if let Some(m) = param_value(p, i) {
            self.push(&m);
        }
    }

    /// Adım sonrası: komut yanıtları, joystick zaman aşımı, telemetri.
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
        }
        if t >= self.next_att_us {
            self.next_att_us = t + 20_000;
            self.push(&attitude(o, t));
        }
        if t >= self.next_pos_us {
            self.next_pos_us = t + 100_000;
            self.push(&global_position(o, t));
        }
    }
}

fn index_by_name(p: &Params, name: Name16) -> Option<usize> {
    p.index_of(&ParamId::from_bytes(name.0))
}

/// The value as the table's type; integers arrive C-cast in the float.
fn to_value(p: &Params, i: usize, v: f32) -> Value {
    #[allow(clippy::cast_possible_truncation, reason = "validated by the core")]
    match p.defs().get(i).map(|d| d.default) {
        Some(Value::I32(_)) => Value::I32(v as i32),
        Some(Value::Bool(_)) => Value::Bool(v != 0.0),
        _ => Value::F32(v),
    }
}

/// `PARAM_VALUE` for index `i`.
#[must_use]
pub fn param_value(p: &Params, i: usize) -> Option<ParamValue> {
    let d = p.defs().get(i)?;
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

/// Joystick → RC (AETR, µs). x: ileri (pitch çubuğu yukarı), y: sağa
/// (roll), z: gaz 0..1000, r: saat yönü yaw.
#[must_use]
pub fn manual_to_rc(m: &ManualControl) -> [u16; 4] {
    let ch = |v: i32| u16::try_from(v.clamp(1000, 2000)).unwrap_or(1500);
    [
        ch(1500 + i32::from(m.y) / 2),
        ch(1500 + i32::from(m.x) / 2),
        ch(1000 + i32::from(m.z)),
        ch(1500 + i32::from(m.r) / 2),
    ]
}

fn heartbeat(o: &Outputs) -> Heartbeat {
    let armed = o.is_armed();
    Heartbeat {
        custom_mode: mode_to_custom(o.mode),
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
    reason = "ms sayacı u32'de sarar (spesifikasyon)"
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
    reason = "değerler sınırlı; ms sayacı u32'de sarar (spesifikasyon)"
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

/// SITL'i UDP üzerinden bir yer istasyonuna bağlar.
///
/// Telemetri `gcs` adresine (QGroundControl varsayılanı `127.0.0.1:14550`)
/// ve en son mesaj gelen adrese gönderilir. `realtime` ise duvar saatine
/// göre koşar (canlı uçuş), değilse olabildiğince hızlı. `duration_s`
/// `None` ise süresiz.
///
/// # Errors
///
/// Soket hatası.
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
            reason = "süre pozitif"
        )]
        if duration_s.is_some_and(|d| t_us >= (d * 1e6) as u64) {
            return Ok(());
        }
        // 10 ms'de bir: gelenleri işle, zamanı duvar saatine eşitle.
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
