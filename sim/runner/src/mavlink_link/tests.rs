// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink bridge tests: a fake ground station flies the SITL.

use super::*;
use crate::SimConfig;
use oxi_mavlink::{
    MissionAck, MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt,
    MissionRequestList, custom_mode, frame, mission_result, mission_type,
};

#[path = "tests_commands.rs"]
mod commands;
#[path = "tests_companion.rs"]
mod companion;
#[path = "tests_fence_rally.rs"]
mod fence_rally;
#[path = "tests_guided.rs"]
mod guided;
#[path = "tests_mission.rs"]
mod mission;
#[path = "tests_params.rs"]
mod params;
#[path = "tests_telemetry.rs"]
mod telemetry;

const GCS: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

fn frame_of<M: Message>(m: &M) -> Frame {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(m, 0, GCS, &mut b);
    let mut p = Parser::new();
    b[..n].iter().find_map(|&x| p.push(x)).expect("frame")
}

fn decode_all(outbox: &[Vec<u8>]) -> Vec<Frame> {
    let mut p = Parser::new();
    let mut v = Vec::new();
    for d in outbox {
        for &b in d {
            if let Some(f) = p.push(b) {
                v.push(f);
            }
        }
        while let Some(f) = p.end_of_datagram() {
            v.push(f);
        }
    }
    v
}

/// Runs for `seconds` driving the joystick at 50 Hz; returns the outgoing frames.
fn run_for(sim: &mut Sim, br: &mut MavlinkBridge, seconds: f32, js: ManualControl) -> Vec<Frame> {
    let mut out = Vec::new();
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test"
    )]
    let n = (seconds * 1000.0) as u64;
    for i in 0..n {
        if i % 20 == 0 {
            br.handle(&frame_of(&js), sim);
        }
        let rec = sim.step();
        br.after_step(&rec, sim);
        out.extend(br.take_outbox());
    }
    decode_all(&out)
}

fn joystick(x: i16, y: i16, z: i16) -> ManualControl {
    ManualControl {
        x,
        y,
        z,
        r: 0,
        buttons: 0,
        target: 1,
    }
}

fn arm_command() -> CommandLong {
    CommandLong {
        param1: 1.0,
        command: cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

fn last_of<M: Message>(f: &[Frame]) -> Option<M> {
    f.iter().rev().find_map(Frame::parse::<M>)
}

fn set_mode_command(param2: f32) -> CommandLong {
    CommandLong {
        param2,
        command: cmd::DO_SET_MODE,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

fn first<M: Message>(f: &[Frame]) -> Option<M> {
    f.iter().find_map(Frame::parse::<M>)
}

/// GCS side of a mission upload: answers every MISSION_REQUEST_INT.
fn upload(sim: &mut Sim, br: &mut MavlinkBridge, items: &[MissionItemInt]) -> MissionAck {
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            ..MissionCount::default()
        }),
        sim,
    );
    for _ in 0..200 {
        let rec = sim.step();
        br.after_step(&rec, sim);
        let f = decode_all(&br.take_outbox());
        if let Some(a) = first::<MissionAck>(&f) {
            return a;
        }
        if let Some(r) = first::<MissionRequestInt>(&f) {
            br.handle(&frame_of(&items[usize::from(r.seq)]), sim);
        }
    }
    panic!("no MISSION_ACK");
}

fn item(seq: u16, command: u16, z: f32) -> MissionItemInt {
    MissionItemInt {
        seq,
        command,
        z,
        x: 410_000_000,
        y: 290_000_000,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        target_system: 1,
        autocontinue: 1,
        ..MissionItemInt::default()
    }
}

fn texts(f: &[Frame]) -> Vec<String> {
    f.iter()
        .filter_map(Frame::parse::<oxi_mavlink::StatusText>)
        .map(|t| t.text.as_str().unwrap_or("").to_string())
        .collect()
}
