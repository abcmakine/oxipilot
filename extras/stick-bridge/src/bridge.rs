// SPDX-License-Identifier: BSD-3-Clause
//! The bridge (ADR-0038, stage SB2): it owns the vehicle link, adds the
//! stick stream, and routes every other MAVLink frame both ways to a
//! ground station on UDP.
//!
//! ```text
//! radio -> sticks (25 Hz) --+
//!                           v
//!        ground station <-> bridge <-> vehicle (serial, or UDP for the simulator)
//! ```
//!
//! It sends sticks, a heartbeat and, on the arm and stop switches, the
//! arm request and the forced disarm (`switches.rs`). No mode, no
//! parameter of its own.

use std::fmt::Write as _;
use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant};

use oxi_mavlink::{
    CommandLong, Endpoint, Heartbeat, MAX_FRAME_LEN, Name16, ParamRequestRead, ParamValue, Parser,
    RcChannels, StatusText, SysStatus, encode,
};
use serial2::SerialPort;

use crate::ble::Ble;
use crate::framer::Framer;
use crate::input::Input;
use crate::mapping::Mapping;
use crate::stream::{Gate, Sticks};
use crate::switches::{Action, Switches};

/// The stick stream's period: 25 Hz, as OxiDeck's virtual sticks.
const STICK_PERIOD: Duration = Duration::from_millis(40);
const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
const STATUS_PERIOD: Duration = Duration::from_secs(1);
const READ_TIMEOUT: Duration = Duration::from_millis(100);
/// How often `--ping` asks for a parameter to time the round trip.
const PING_PERIOD: Duration = Duration::from_secs(2);
/// Yaw within this of the centre is sent as zero over Bluetooth (of 1000).
const YAW_DEAD_BAND: i32 = 40;
/// The vehicle counts as heard while a heartbeat is younger than this.
const VEHICLE_FRESH: Duration = Duration::from_secs(3);
/// Who the bridge is on the link: a ground station system, its own component.
const SELF: Endpoint = Endpoint {
    sysid: 255,
    compid: 191,
};
const MAV_TYPE_GCS: u8 = 6;
const COMPONENT_ARM_DISARM: u16 = 400;
/// `COMPONENT_ARM_DISARM` param2 that forces the disarm, in the air too.
const FORCE_DISARM: f32 = 21196.0;
/// `MAV_SYS_STATUS_SENSOR_RC_RECEIVER`.
const SENSOR_RC_RECEIVER: u32 = 1 << 16;
const MAV_AUTOPILOT_INVALID: u8 = 8;
const BASE_MODE_ARMED: u8 = 128;

/// What `run` was asked for besides the mapping and the link.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Stop after this many seconds (`None`: until stopped).
    pub seconds: Option<u64>,
    /// Time a parameter read every 2 s.
    pub ping: bool,
    /// The highest throttle sent, percent.
    pub max_throttle_pct: i32,
    /// Let the arm switch arm over a serial port (propellers off).
    pub arm_on_cable: bool,
}

/// Where the vehicle is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkSpec {
    /// A serial port (USB): name and baud rate.
    Serial(String, u32),
    /// A UDP address to listen on; the vehicle (the simulator) sends to it.
    Udp(SocketAddr),
    /// Bluetooth LE to a Crazyflie: its address, or empty for the first
    /// one found.
    Ble(String),
}

impl LinkSpec {
    /// `serial:COM7`, `serial:/dev/ttyACM0:115200`, `udp:127.0.0.1:14560`,
    /// `ble` or `ble:EB:F4:36:82:51:80`.
    pub fn parse(text: &str) -> Result<Self, String> {
        if text == "ble" {
            return Ok(Self::Ble(String::new()));
        }
        if let Some(address) = text.strip_prefix("ble:") {
            return Ok(Self::Ble(address.to_owned()));
        }
        if let Some(rest) = text.strip_prefix("udp:") {
            return rest
                .parse()
                .map(Self::Udp)
                .map_err(|e| format!("--link {text}: {e}"));
        }
        let Some(rest) = text.strip_prefix("serial:") else {
            return Err(format!(
                "--link {text}: expected serial:PORT[:BAUD], udp:ADDR:PORT or ble[:ADDRESS]"
            ));
        };
        match rest.rsplit_once(':') {
            Some((port, baud)) if !port.is_empty() && baud.chars().all(|c| c.is_ascii_digit()) => {
                let baud = baud.parse().map_err(|e| format!("--link {text}: {e}"))?;
                Ok(Self::Serial(port.to_owned(), baud))
            }
            _ if !rest.is_empty() => Ok(Self::Serial(rest.to_owned(), 115_200)),
            _ => Err(format!("--link {text}: no port")),
        }
    }
}

enum Link {
    Serial(SerialPort),
    Udp(UdpSocket, Mutex<Option<SocketAddr>>),
    Ble(Ble),
}

impl Link {
    fn open(spec: &LinkSpec) -> Result<Self, String> {
        match spec {
            LinkSpec::Serial(port, baud) => {
                let mut p = SerialPort::open(port, *baud)
                    .map_err(|e| format!("cannot open {port}: {e}"))?;
                p.set_read_timeout(READ_TIMEOUT)
                    .map_err(|e| format!("{port}: {e}"))?;
                // A USB serial device may wait for the host to raise DTR.
                let _ = p.set_dtr(true);
                Ok(Self::Serial(p))
            }
            LinkSpec::Udp(addr) => {
                let s =
                    UdpSocket::bind(addr).map_err(|e| format!("cannot listen on {addr}: {e}"))?;
                s.set_read_timeout(Some(READ_TIMEOUT))
                    .map_err(|e| format!("{addr}: {e}"))?;
                Ok(Self::Udp(s, Mutex::new(None)))
            }
            LinkSpec::Ble(address) => {
                println!("looking for the vehicle over Bluetooth...");
                let ble = Ble::open(address)?;
                println!("Bluetooth connected: {}", ble.name);
                Ok(Self::Ble(ble))
            }
        }
    }

    /// Reads what the vehicle sent; 0 when nothing came in time.
    fn recv(&self, buf: &mut [u8]) -> io::Result<usize> {
        let got = match self {
            Self::Serial(p) => p.read(buf),
            Self::Udp(s, peer) => s.recv_from(buf).map(|(n, from)| {
                *peer.lock().unwrap_or_else(PoisonError::into_inner) = Some(from);
                n
            }),
            Self::Ble(b) => b.recv(buf),
        };
        // A UDP peer that went away shows up on Windows as a reset on the
        // next read; the socket is still there for when it comes back.
        let udp = matches!(self, Self::Udp(..));
        match got {
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                ) || (udp && e.kind() == io::ErrorKind::ConnectionReset) =>
            {
                Ok(0)
            }
            other => other,
        }
    }

    /// Sends one frame to the vehicle; over UDP only once it was heard.
    fn send(&self, frame: &[u8]) -> io::Result<()> {
        match self {
            Self::Serial(p) => p.write_all(frame),
            Self::Udp(s, peer) => {
                let to = *peer.lock().unwrap_or_else(PoisonError::into_inner);
                to.map_or(Ok(()), |to| s.send_to(frame, to).map(|_| ()))
            }
            Self::Ble(b) => {
                b.send(frame);
                Ok(())
            }
        }
    }
}

/// What was last heard from the vehicle.
#[derive(Clone, Copy, Default)]
struct Vehicle {
    sysid: u8,
    heartbeat: Option<(Instant, u32, bool)>,
    rc: Option<[u16; 4]>,
    /// Whether the vehicle reports a healthy RC input (`SYS_STATUS`): on
    /// a board without a receiver, that the stick stream is arriving.
    rc_ok: Option<bool>,
}

/// The round trip of a parameter read, for `--ping`.
#[derive(Default)]
struct Ping {
    asked: Option<Instant>,
    times_ms: Vec<u64>,
    unanswered: u64,
}

struct Shared {
    link: Link,
    /// One writer at a time: frames must not interleave on a serial port.
    write: Mutex<()>,
    gcs: UdpSocket,
    gcs_addr: SocketAddr,
    vehicle: Mutex<Vehicle>,
    from_vehicle: AtomicU64,
    from_gcs: AtomicU64,
    ping: Mutex<Ping>,
}

impl Shared {
    fn to_vehicle(&self, frame: &[u8]) -> io::Result<()> {
        let _one = self.write.lock().unwrap_or_else(PoisonError::into_inner);
        self.link.send(frame)
    }
}

/// Runs the bridge until `seconds` have passed (`None`: until stopped).
#[allow(clippy::too_many_lines)]
pub fn run(
    map_path: &Path,
    link: &LinkSpec,
    gcs_addr: SocketAddr,
    opts: &Options,
) -> Result<(), String> {
    let (seconds, ping) = (opts.seconds, opts.ping);
    let text = std::fs::read_to_string(map_path)
        .map_err(|e| format!("cannot read the mapping {}: {e}", map_path.display()))?;
    let map = Mapping::from_toml(&text).map_err(|e| format!("{}: {e}", map_path.display()))?;
    if !map.has_sticks() {
        return Err(format!(
            "{}: the four sticks are not all mapped; run `stick-bridge map`",
            map_path.display()
        ));
    }
    let mut input = Input::new()?;
    let gcs = UdpSocket::bind("127.0.0.1:0").map_err(|e| format!("no UDP socket: {e}"))?;
    gcs.set_read_timeout(Some(READ_TIMEOUT))
        .map_err(|e| format!("UDP socket: {e}"))?;
    let shared = Arc::new(Shared {
        link: Link::open(link)?,
        write: Mutex::new(()),
        gcs,
        gcs_addr,
        vehicle: Mutex::new(Vehicle::default()),
        from_vehicle: AtomicU64::new(0),
        from_gcs: AtomicU64::new(0),
        ping: Mutex::new(Ping::default()),
    });
    println!("vehicle link: {link:?}");
    println!("ground station: frames go to {gcs_addr} (UDP); connect it there");
    // No motor runs with a cable in: over a serial port the arm switch
    // only disarms, unless the bench says the propellers are off.
    let may_arm = opts.arm_on_cable || !matches!(link, LinkSpec::Serial(..));
    println!(
        "throttle limited to {} %; the arm switch {}",
        opts.max_throttle_pct,
        if may_arm {
            "ARMS THE VEHICLE"
        } else {
            "cannot arm on this link"
        }
    );

    let s = Arc::clone(&shared);
    let _ = std::thread::spawn(move || vehicle_to_gcs(&s));
    let s = Arc::clone(&shared);
    let _ = std::thread::spawn(move || gcs_to_vehicle(&s));

    let started = Instant::now();
    let mut seq = 0u8;
    let mut sent = 0u64;
    let mut next_heartbeat = started;
    let mut next_status = started;
    let mut next_ping = started + PING_PERIOD;
    // Over Bluetooth every byte counts: see `compact`.
    let narrow = matches!(link, LinkSpec::Ble(_));
    let mut switches = Switches::default();
    let mut throttle_unseen = false;
    let mut out = [0u8; MAX_FRAME_LEN];
    while seconds.is_none_or(|s| started.elapsed() < Duration::from_secs(s)) {
        let turn = Instant::now();
        let _ = input.poll();
        let sample = input.first().map(|p| p.1);
        let sticks = sample.as_ref().and_then(|s| Sticks::read(&map, s));
        let gate = Gate::of(sticks.as_ref());
        let unseen = sample
            .as_ref()
            .zip(map.throttle)
            .is_some_and(|(s, t)| s.unseen.contains(&t.axis));
        if unseen != throttle_unseen {
            throttle_unseen = unseen;
            println!(
                "{}",
                if unseen {
                    "the throttle has not reported yet: sent as 0 until the stick moves"
                } else {
                    "the throttle reports: sent as it is"
                }
            );
        }
        // The pilot's ceiling: the stick's top is cut off, not rescaled.
        // Only what is sent is limited: the start rule, the arm rule and
        // the status line see the stick itself.
        let limited = sticks.map(|s| Sticks {
            throttle: s.throttle.min(opts.max_throttle_pct * 10),
            ..s
        });
        let vehicle = *shared
            .vehicle
            .lock()
            .unwrap_or_else(PoisonError::into_inner);

        let put = |n: usize, out: &[u8; MAX_FRAME_LEN]| -> Result<(), String> {
            shared
                .to_vehicle(&out[..n])
                .map_err(|e| format!("the vehicle link failed: {e}"))
        };
        if let (Gate::Sending, Some(st)) = (gate, limited.as_ref()) {
            let target = if vehicle.sysid == 0 { 1 } else { vehicle.sysid };
            let message = if narrow {
                compact(st).message(0)
            } else {
                st.message(target)
            };
            let n = encode(&message, seq, SELF, &mut out);
            seq = seq.wrapping_add(1);
            put(n, &out)?;
            sent += 1;
        }
        let fresh = vehicle
            .heartbeat
            .filter(|h| turn.saturating_duration_since(h.0) < VEHICLE_FRESH);
        let sending = sticks.as_ref().filter(|_| gate == Gate::Sending);
        let now_ms = u64::try_from(started.elapsed().as_millis()).unwrap_or(u64::MAX);
        if let Some(action) = switches.step(now_ms, sending, fresh.map(|h| h.2), may_arm) {
            let command = CommandLong {
                param1: if action == Action::Arm { 1.0 } else { 0.0 },
                param2: if action == Action::Arm {
                    0.0
                } else {
                    FORCE_DISARM
                },
                command: COMPONENT_ARM_DISARM,
                target_system: if vehicle.sysid == 0 { 1 } else { vehicle.sysid },
                target_component: 1,
                ..CommandLong::default()
            };
            let n = encode(&command, seq, SELF, &mut out);
            seq = seq.wrapping_add(1);
            put(n, &out)?;
            println!("-> {action:?}");
        }
        if turn >= next_heartbeat {
            next_heartbeat = turn + HEARTBEAT_PERIOD;
            let hb = Heartbeat {
                custom_mode: 0,
                mav_type: MAV_TYPE_GCS,
                autopilot: MAV_AUTOPILOT_INVALID,
                base_mode: 0,
                system_status: 4,
                mavlink_version: 3,
            };
            let n = encode(&hb, seq, SELF, &mut out);
            seq = seq.wrapping_add(1);
            put(n, &out)?;
        }
        if ping && turn >= next_ping {
            next_ping = turn + PING_PERIOD;
            let mut p = shared.ping.lock().unwrap_or_else(PoisonError::into_inner);
            if p.asked.replace(turn).is_some() {
                p.unanswered += 1;
            }
            drop(p);
            let ask = ParamRequestRead {
                param_index: 0,
                target_system: if vehicle.sysid == 0 { 1 } else { vehicle.sysid },
                target_component: 1,
                param_id: Name16([0; 16]),
            };
            let n = encode(&ask, seq, SELF, &mut out);
            seq = seq.wrapping_add(1);
            put(n, &out)?;
        }
        if turn >= next_status {
            next_status = turn + STATUS_PERIOD;
            println!(
                "{}",
                status(
                    gate,
                    sticks.as_ref(),
                    &vehicle,
                    &shared,
                    sent,
                    turn,
                    switches.note()
                )
            );
        }
        std::thread::sleep(STICK_PERIOD.saturating_sub(turn.elapsed()));
    }
    Ok(())
}

/// Vehicle to ground station: whole frames, one per datagram; the
/// heartbeat and the RC channels are also read for the status line.
fn vehicle_to_gcs(shared: &Shared) {
    let mut buf = [0u8; 2048];
    let mut framer = Framer::default();
    let mut parser = Parser::new();
    loop {
        let n = match shared.link.recv(&mut buf) {
            Ok(n) => n,
            Err(e) => {
                eprintln!("stick-bridge: the vehicle link failed: {e}");
                std::process::exit(1);
            }
        };
        framer.push(&buf[..n], |frame| {
            let _ = shared.from_vehicle.fetch_add(1, Ordering::Relaxed);
            let _ = shared.gcs.send_to(frame, shared.gcs_addr);
        });
        for &b in &buf[..n] {
            let Some(f) = parser.push(b) else { continue };
            let mut v = shared
                .vehicle
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            if let Some(h) = f.parse::<Heartbeat>() {
                if h.mav_type != MAV_TYPE_GCS {
                    v.sysid = f.from.sysid;
                    let armed = h.base_mode & BASE_MODE_ARMED != 0;
                    v.heartbeat = Some((Instant::now(), h.custom_mode, armed));
                }
            } else if let Some(rc) = f.parse::<RcChannels>() {
                v.rc = Some([rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw]);
            } else if let Some(st) = f.parse::<SysStatus>() {
                v.rc_ok = Some(st.onboard_control_sensors_health & SENSOR_RC_RECEIVER != 0);
            } else if let Some(t) = f.parse::<StatusText>() {
                // What the vehicle says about itself: why it refused, why it
                // took over. Shown as it comes, not once a second.
                println!("vehicle says: {}", t.text.as_str().unwrap_or("?"));
            } else if let Some(pv) = f.parse::<ParamValue>()
                && pv.param_index == 0
            {
                drop(v);
                let mut p = shared.ping.lock().unwrap_or_else(PoisonError::into_inner);
                if let Some(asked) = p.asked.take() {
                    let ms = u64::try_from(asked.elapsed().as_millis()).unwrap_or(u64::MAX);
                    p.times_ms.push(ms);
                }
            }
        }
    }
}

/// Ground station to vehicle: each datagram as it came.
fn gcs_to_vehicle(shared: &Shared) {
    let mut buf = [0u8; 2048];
    loop {
        let Ok((n, _)) = shared.gcs.recv_from(&mut buf) else {
            continue;
        };
        if n == 0 {
            continue;
        }
        let _ = shared.from_gcs.fetch_add(1, Ordering::Relaxed);
        if let Err(e) = shared.to_vehicle(&buf[..n]) {
            eprintln!("stick-bridge: the vehicle link failed: {e}");
            std::process::exit(1);
        }
    }
}

fn mode_name(custom_mode: u32) -> &'static str {
    match custom_mode {
        0 => "Disarmed",
        1 => "Manual",
        2 => "Stabilize",
        3 => "AltHold",
        4 => "PositionHold",
        5 => "Mission",
        6 => "Return",
        7 => "Land",
        8 => "SafetyOverride",
        _ => "mode ?",
    }
}

fn status(
    gate: Gate,
    sticks: Option<&Sticks>,
    vehicle: &Vehicle,
    shared: &Shared,
    sent: u64,
    now: Instant,
    note: &str,
) -> String {
    let on = |s: Option<bool>| match s {
        Some(true) => "ON",
        Some(false) => "off",
        None => "-",
    };
    let radio = sticks.map_or_else(
        || "radio: none".to_owned(),
        |s| {
            format!(
                "radio: R{:>5} P{:>5} T{:>4} Y{:>5} arm {} stop {}",
                s.roll,
                s.pitch,
                s.throttle,
                s.yaw,
                on(s.arm),
                on(s.stop)
            )
        },
    );
    let heard = vehicle
        .heartbeat
        .filter(|h| now.saturating_duration_since(h.0) < VEHICLE_FRESH);
    let craft = match heard {
        Some((_, mode, armed)) => {
            let rc = match (vehicle.rc, vehicle.rc_ok) {
                (Some(c), _) => format!("rc {} {} {} {}", c[0], c[1], c[2], c[3]),
                (None, Some(true)) => "sticks arriving".to_owned(),
                (None, Some(false)) => "NO STICKS ARRIVING".to_owned(),
                (None, None) => "rc -".to_owned(),
            };
            format!(
                "vehicle: {}{}, {rc}",
                mode_name(mode),
                if armed { " ARMED" } else { "" }
            )
        }
        None => "vehicle: not heard".to_owned(),
    };
    let craft = if note.is_empty() {
        craft
    } else {
        format!("{craft} | {note}")
    };
    let mut line = format!(
        "{} ({sent}) | {radio} | {craft} | frames from vehicle {}, from ground station {}",
        gate.text(),
        shared.from_vehicle.load(Ordering::Relaxed),
        shared.from_gcs.load(Ordering::Relaxed),
    );
    if let Link::Ble(b) = &shared.link {
        let (up, lost) = b.stats();
        let _ = write!(
            line,
            " | air: sticks {} (replaced {}), other {} (refused {}), polls {}, lost down {lost}",
            up.sticks_sent, up.sticks_replaced, up.others_sent, up.others_refused, up.polls
        );
    }
    let p = shared.ping.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some(summary) = ping_summary(&p.times_ms) {
        let _ = write!(line, " | ping {summary}, unanswered {}", p.unanswered);
    }
    line
}

/// The sticks as they go over Bluetooth. A stick frame is 18 bytes, one
/// Bluetooth value, only while its yaw is zero (MAVLink drops trailing
/// zero bytes and yaw is the last field that is ever non-zero); with any
/// yaw it is 20 bytes and costs two values, 45 ms more. A small dead band
/// around the yaw centre keeps a resting stick's noise from doing that.
fn compact(s: &Sticks) -> Sticks {
    Sticks {
        yaw: if s.yaw.abs() < YAW_DEAD_BAND {
            0
        } else {
            s.yaw
        },
        ..*s
    }
}

/// Round trips so far: the last one, then min, median and max, ms.
fn ping_summary(times_ms: &[u64]) -> Option<String> {
    let last = *times_ms.last()?;
    let mut sorted = times_ms.to_vec();
    sorted.sort_unstable();
    Some(format!(
        "{last} ms (min {} median {} max {} of {})",
        sorted[0],
        sorted[sorted.len() / 2],
        sorted[sorted.len() - 1],
        sorted.len()
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_link_is_a_serial_port_or_a_udp_address() {
        assert_eq!(
            LinkSpec::parse("serial:COM7"),
            Ok(LinkSpec::Serial("COM7".into(), 115_200))
        );
        assert_eq!(
            LinkSpec::parse("serial:/dev/ttyACM0:57600"),
            Ok(LinkSpec::Serial("/dev/ttyACM0".into(), 57_600))
        );
        assert_eq!(
            LinkSpec::parse("udp:127.0.0.1:14560"),
            Ok(LinkSpec::Udp("127.0.0.1:14560".parse().unwrap()))
        );
    }

    #[test]
    fn a_bluetooth_link_is_an_address_or_the_first_device_found() {
        assert_eq!(LinkSpec::parse("ble"), Ok(LinkSpec::Ble(String::new())));
        assert_eq!(
            LinkSpec::parse("ble:EB:F4:36:82:51:80"),
            Ok(LinkSpec::Ble("EB:F4:36:82:51:80".into()))
        );
    }

    #[test]
    fn a_resting_yaw_is_sent_as_zero_so_the_frame_is_one_bluetooth_value() {
        let s = Sticks {
            roll: 300,
            pitch: -200,
            throttle: 450,
            yaw: 25,
            arm: None,
            stop: None,
        };
        let mut out = [0u8; MAX_FRAME_LEN];
        assert_eq!(encode(&compact(&s).message(0), 0, SELF, &mut out), 18);
        let turning = Sticks { yaw: 300, ..s };
        assert_eq!(compact(&turning).yaw, 300);
        assert_eq!(encode(&compact(&turning).message(0), 0, SELF, &mut out), 20);
    }

    #[test]
    fn the_ping_summary_is_last_min_median_max() {
        assert_eq!(ping_summary(&[]), None);
        assert_eq!(
            ping_summary(&[300, 100, 200]).as_deref(),
            Some("200 ms (min 100 median 200 max 300 of 3)")
        );
    }

    #[test]
    fn anything_else_is_refused_with_the_expected_forms() {
        assert!(LinkSpec::parse("COM7").unwrap_err().contains("serial:PORT"));
        assert!(LinkSpec::parse("serial:").is_err());
        assert!(LinkSpec::parse("udp:nowhere").is_err());
    }
}
