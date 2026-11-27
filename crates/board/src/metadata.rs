// SPDX-License-Identifier: BSD-3-Clause
//! The ground station's metadata for one board's image (ADR-0048 AO1,
//! ADR-0043 6.2): `actuators.json` (the outputs, their timer groups, the
//! output functions and the frame presets) and the general metadata file
//! that names it, written at build from the board file.
//!
//! The vehicle answers `COMPONENT_METADATA` (MAVLink #397) with the
//! general file's URI and CRC-32; the ground station finds the file by
//! that CRC in its cache or beside the firmware it flashed (nothing is
//! served from the vehicle at this stage). The firmware's build and
//! boardlint call the same [`generate`], so the CRC compiled into the
//! image is the CRC of the files written beside it.
//!
//! The shape follows MAVLink's component metadata (general file: version
//! 1, `metadataTypes` with `type`, `uri`, `fileCrc`) and, for the actuator
//! file, the sections the ADR names (`outputs_v1`, `functions_v1`,
//! `mixer_v1`) in a form of this project's own; it lists only parameters
//! and functions this firmware has.

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::board::BoardDef;
use crate::image::{BoardImage, NONE, Output, crc32, protocol_code};
use crate::lint::Report;
use crate::mcu::McuDef;
use crate::{MotorProtocol, Pin};

/// The general metadata file's URI, as `COMPONENT_METADATA` names it.
pub const GENERAL_URI: &str = "general.json";
/// The actuator file's URI inside the general file.
pub const ACTUATORS_URI: &str = "actuators.json";
/// `COMP_METADATA_TYPE_ACTUATORS` (MAVLink).
pub const TYPE_ACTUATORS: u8 = 5;
/// Highest motor code of `OUTn_FUNC` (motor at frame position 1..this).
pub const MOTOR_CODES: u16 = 12;
/// Outputs that have an `OUTn_FUNC` parameter.
pub const FUNC_OUTPUTS: usize = crate::image::MAX_OUTPUTS;

/// The two files and their CRC-32s.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Metadata {
    /// `actuators.json`.
    pub actuators: String,
    /// The general file (`general.json`), which names the actuator file.
    pub general: String,
    /// CRC-32 of [`Metadata::actuators`].
    pub actuators_crc: u32,
    /// CRC-32 of [`Metadata::general`]: what `COMPONENT_METADATA` carries.
    pub general_crc: u32,
}

/// The metadata of a board that passed lint (`report` from
/// [`crate::lint::lint`]): its image is built and read back, so the
/// outputs are the ones the firmware will see.
///
/// # Errors
/// The image cannot be built or read.
pub fn for_board(board: &BoardDef, mcu: &McuDef, report: &Report) -> Result<Metadata, String> {
    let img = crate::image::build(board, mcu, report)?;
    let image = BoardImage::decode(&img).map_err(|e| format!("board image: {e:?}"))?;
    Ok(generate(board, &image))
}

/// The metadata of `board` with its decoded `image`.
#[must_use]
pub fn generate(board: &BoardDef, image: &BoardImage) -> Metadata {
    let actuators = actuators_json(board, image);
    let actuators_crc = crc32(actuators.as_bytes());
    let general = format!(
        "{{\n  \"version\": 1,\n  \"metadataTypes\": [\n    {{ \"type\": {TYPE_ACTUATORS}, \"uri\": \"{ACTUATORS_URI}\", \"fileCrc\": {actuators_crc} }}\n  ]\n}}\n"
    );
    let general_crc = crc32(general.as_bytes());
    Metadata {
        actuators,
        general,
        actuators_crc,
        general_crc,
    }
}

/// The board file's name for each image output, in image order (the motor
/// pins, then the servo pins): its `labels` entry, else the pin name.
fn names(board: &BoardDef) -> Vec<(String, String, &'static str)> {
    let mut out = Vec::new();
    for key in ["motor", "servo"] {
        if let Some(g) = board.out.get(key) {
            for (i, pin) in g.pins.iter().enumerate() {
                let label = g
                    .labels
                    .as_ref()
                    .and_then(|l| l.get(i))
                    .cloned()
                    .unwrap_or_else(|| pin.clone());
                out.push((label, pin.clone(), key));
            }
        }
    }
    out
}

fn protocol_name(code: u8) -> &'static str {
    [
        (MotorProtocol::Pwm, "pwm"),
        (MotorProtocol::Oneshot125, "oneshot125"),
        (MotorProtocol::Dshot150, "dshot150"),
        (MotorProtocol::Dshot300, "dshot300"),
        (MotorProtocol::Dshot600, "dshot600"),
        (MotorProtocol::Brushed, "brushed"),
    ]
    .into_iter()
    .find(|(p, _)| protocol_code(*p) == code)
    .map_or("unknown", |(_, n)| n)
}

/// A JSON string literal.
fn text(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            c if u32::from(c) < 0x20 => o.push_str(&format!("\\u{:04x}", u32::from(c))),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// One timer group: its timer and its outputs (0-based image indices).
struct TimerGroup {
    timer: u8,
    outputs: Vec<usize>,
}

/// The outputs grouped by timer, in order of each group's first output
/// (ADR-0048 2.4).
fn timer_groups(outputs: &[Output]) -> Vec<TimerGroup> {
    let mut groups: Vec<TimerGroup> = Vec::new();
    for (k, o) in outputs.iter().enumerate() {
        match groups.iter_mut().find(|g| g.timer == o.timer) {
            Some(g) => g.outputs.push(k),
            None => groups.push(TimerGroup {
                timer: o.timer,
                outputs: std::vec![k],
            }),
        }
    }
    groups
}

/// What a group's timer can run: DShot only where every output has a DMA
/// stream in the image; a brushed group only brushed.
fn capabilities(outputs: &[&Output]) -> Vec<&'static str> {
    let brushed = protocol_code(MotorProtocol::Brushed);
    if outputs.iter().any(|o| o.protocol == brushed) {
        return std::vec!["brushed"];
    }
    let mut c = Vec::new();
    if outputs.iter().all(|o| o.dma.controller != NONE) {
        c.extend(["dshot600", "dshot300", "dshot150"]);
    }
    c.extend(["oneshot125", "pwm"]);
    c
}

/// Whether the image can read bidirectional DShot replies on every pin of
/// the group (a capture for each GPIO port).
fn bidirectional(image: &BoardImage, outputs: &[&Output]) -> bool {
    outputs.iter().all(|o| {
        o.pin
            .port_num()
            .is_some_and(|(port, _)| image.capture.iter().flatten().any(|c| c.port == port))
    })
}

/// The function codes this firmware has (ADR-0048 2.2), with their labels.
fn functions() -> Vec<(i32, String)> {
    let mut f = std::vec![(-1, "Board default".to_string()), (0, "None".to_string())];
    for k in 1..=MOTOR_CODES {
        f.push((i32::from(k), format!("Motor {k}")));
    }
    f
}

fn frame_name(f: core_vehicle::Frame) -> &'static str {
    use core_vehicle::Frame as F;
    match f {
        F::QuadX => "Quad X",
        F::QuadPlus => "Quad +",
        F::HexX => "Hexa X",
        F::HexPlus => "Hexa +",
        F::OctoX => "Octo X",
        F::OctoPlus => "Octo +",
    }
}

fn actuators_json(board: &BoardDef, image: &BoardImage) -> String {
    let outputs: Vec<Output> = image.outputs.iter().flatten().copied().collect();
    let names = names(board);
    let mut s = String::new();
    s.push_str("{\n  \"version\": 1,\n");
    s.push_str(&format!(
        "  \"board\": {{ \"uid\": {}, \"name\": {} }},\n",
        text(&board.board.uid),
        text(&board.board.name)
    ));

    // outputs_v1: one group, one subgroup per timer group.
    s.push_str("  \"outputs_v1\": [\n    {\n      \"label\": \"Outputs\",\n      \"subgroups\": [");
    let groups = timer_groups(&outputs);
    for (gi, g) in groups.iter().enumerate() {
        let members: Vec<&Output> = g.outputs.iter().filter_map(|&k| outputs.get(k)).collect();
        let proto = members.first().map_or(NONE, |o| o.protocol);
        let caps: Vec<String> = capabilities(&members).iter().map(|c| text(c)).collect();
        s.push_str(if gi == 0 { "\n" } else { ",\n" });
        s.push_str("        {\n");
        s.push_str(&format!(
            "          \"label\": {},\n          \"timer\": {},\n          \"protocol\": {},\n          \"protocols\": [{}],\n          \"bidirectional\": {},\n",
            text(&format!("Group {} (TIM{})", gi + 1, g.timer)),
            g.timer,
            text(protocol_name(proto)),
            caps.join(", "),
            bidirectional(image, &members)
        ));
        s.push_str("          \"channels\": [");
        for (ci, &k) in g.outputs.iter().enumerate() {
            let (label, pin, group) = names
                .get(k)
                .cloned()
                .unwrap_or_else(|| (String::new(), String::new(), "motor"));
            let o = outputs.get(k);
            let pin = Pin::parse(&pin).map_or(pin, |p| p.to_string());
            s.push_str(if ci == 0 { "\n" } else { ",\n" });
            s.push_str(&format!(
                "            {{ \"label\": {}, \"output\": {}, \"pin\": {}, \"channel\": {}, \"group\": {} }}",
                text(&label),
                k + 1,
                text(&pin),
                o.map_or(0, |o| o.channel),
                text(group)
            ));
        }
        s.push_str("\n          ],\n");
        // The parameters of each channel, `${i}` its output number; only
        // the outputs that have them.
        let has_func = g.outputs.iter().all(|&k| k < FUNC_OUTPUTS);
        s.push_str("          \"per-channel-parameters\": [");
        if has_func {
            s.push_str(
                "\n            { \"name\": \"OUT${i}_FUNC\", \"label\": \"Function\", \"function\": \"function\" }\n          ",
            );
        }
        s.push_str("]\n        }");
    }
    s.push_str("\n      ]\n    }\n  ],\n");

    // functions_v1: code -> label.
    s.push_str("  \"functions_v1\": {");
    for (i, (code, label)) in functions().iter().enumerate() {
        s.push_str(if i == 0 { "\n" } else { ",\n" });
        s.push_str(&format!("    \"{code}\": {{ \"label\": {} }}", text(label)));
    }
    s.push_str("\n  },\n");

    // mixer_v1: the frame presets (ADR-0016) by FRAME_TYPE, rotors with
    // the board's spin applied.
    s.push_str("  \"mixer_v1\": {\n    \"parameter\": \"FRAME_TYPE\",\n    \"frames\": [");
    for (fi, f) in core_vehicle::Frame::ALL.into_iter().enumerate() {
        s.push_str(if fi == 0 { "\n" } else { ",\n" });
        s.push_str(&format!(
            "      {{ \"value\": {}, \"label\": {}, \"rotors\": [",
            f as u8,
            text(frame_name(f))
        ));
        for (ri, &(fwd, right, yaw)) in f.geometry().iter().enumerate() {
            // +1: the propeller turns counter-clockwise seen from above.
            let ccw = (yaw > 0.0) != image.spin_reversed;
            s.push_str(if ri == 0 { "\n" } else { ",\n" });
            s.push_str(&format!(
                "        {{ \"motor\": {}, \"forward\": {fwd:.4}, \"right\": {right:.4}, \"spin\": \"{}\" }}",
                ri + 1,
                if ccw { "ccw" } else { "cw" }
            ));
        }
        s.push_str("\n      ] }");
    }
    s.push_str("\n    ]\n  }\n}\n");
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    const MANIFEST: &str = include_str!("../../drivers/manifest.toml");

    fn metadata_of(uid: &str) -> Metadata {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let text = std::fs::read_to_string(root.join(format!("boards/{uid}.toml"))).unwrap();
        let b = crate::board::parse(&text).unwrap();
        let mcu = crate::mcu::load(&root.join(format!("mcu/{}.toml", b.board.mcu))).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        for_board(&b, &mcu, &r).unwrap()
    }

    fn json(s: &str) -> serde_json::Value {
        serde_json::from_str(s).unwrap_or_else(|e| panic!("{e}:\n{s}"))
    }

    /// `(label, protocols, outputs)` of each timer group.
    fn groups(v: &serde_json::Value) -> Vec<(String, Vec<String>, Vec<u64>)> {
        v["outputs_v1"][0]["subgroups"]
            .as_array()
            .unwrap()
            .iter()
            .map(|g| {
                (
                    g["label"].as_str().unwrap().to_string(),
                    g["protocols"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|p| p.as_str().unwrap().to_string())
                        .collect(),
                    g["channels"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|c| c["output"].as_u64().unwrap())
                        .collect(),
                )
            })
            .collect()
    }

    #[test]
    fn the_geprc_has_two_dshot_groups_tim1_three_and_one_more() {
        let m = metadata_of("geprc-f405-hd");
        let v = json(&m.actuators);
        let g = groups(&v);
        assert_eq!(g.len(), 2, "{g:?}");
        assert_eq!(g[0].0, "Group 1 (TIM1)");
        assert_eq!(g[0].2, [1, 2, 3]);
        // PC8 is TIM3 CH3 or TIM8 CH3; boardlint's solution is TIM3 (the
        // ADR's TIM8 was the other choice): the file says what the image has.
        assert_eq!(g[1].0, "Group 2 (TIM3)");
        assert_eq!(g[1].2, [4]);
        for (_, protos, _) in &g {
            assert!(protos.iter().any(|p| p == "dshot600"), "{protos:?}");
        }
        let sub = &v["outputs_v1"][0]["subgroups"][0];
        assert_eq!(sub["protocol"], "dshot600");
        // No labels in its board file: the pin names.
        assert_eq!(sub["channels"][0]["label"], "PA8");
    }

    #[test]
    fn the_cube_has_tim1_four_and_tim4_two_with_pwm_only_and_aux_labels() {
        let m = metadata_of("cube-orange");
        let v = json(&m.actuators);
        let g = groups(&v);
        assert_eq!(g.len(), 2, "{g:?}");
        assert_eq!(g[0].0, "Group 1 (TIM1)");
        assert_eq!(g[0].2, [1, 2, 3, 4]);
        assert_eq!(g[1].0, "Group 2 (TIM4)");
        assert_eq!(g[1].2, [5, 6]);
        for (_, protos, _) in &g {
            assert!(!protos.iter().any(|p| p.starts_with("dshot")), "{protos:?}");
            assert!(protos.iter().any(|p| p == "pwm"));
        }
        let labels: Vec<&str> = (0..4)
            .map(|i| {
                v["outputs_v1"][0]["subgroups"][0]["channels"][i]["label"]
                    .as_str()
                    .unwrap()
            })
            .collect();
        assert_eq!(labels, ["AUX1", "AUX2", "AUX3", "AUX4"]);
        assert_eq!(v["board"]["uid"], "cube-orange");
    }

    #[test]
    fn the_general_file_names_the_actuator_file_by_its_crc() {
        let m = metadata_of("geprc-f405-hd");
        let g = json(&m.general);
        assert_eq!(g["version"], 1);
        let t = &g["metadataTypes"][0];
        assert_eq!(t["type"], u64::from(TYPE_ACTUATORS));
        assert_eq!(t["uri"], ACTUATORS_URI);
        assert_eq!(t["fileCrc"], u64::from(m.actuators_crc));
        assert_eq!(m.actuators_crc, crc32(m.actuators.as_bytes()));
        assert_eq!(m.general_crc, crc32(m.general.as_bytes()));
        // Two boards, two files.
        assert_ne!(m.general_crc, metadata_of("cube-orange").general_crc);
    }

    #[test]
    fn functions_and_frames_are_the_firmwares() {
        let v = json(&metadata_of("geprc-f405-hd").actuators);
        let f = v["functions_v1"].as_object().unwrap();
        assert!(f.contains_key("-1") && f.contains_key("0"));
        assert!(f.contains_key(&MOTOR_CODES.to_string()));
        assert!(!f.contains_key(&(MOTOR_CODES + 1).to_string()));
        assert_eq!(usize::from(MOTOR_CODES), core_types::MAX_MOTORS);
        let frames = v["mixer_v1"]["frames"].as_array().unwrap();
        assert_eq!(frames.len(), core_vehicle::Frame::ALL.len());
        // Quad X motor 1 (front right) turns counter-clockwise.
        assert_eq!(frames[0]["rotors"][0]["spin"], "ccw");
        assert_eq!(frames[2]["rotors"].as_array().unwrap().len(), 6);
    }

    #[test]
    fn the_crazyflie_spins_reversed_and_is_brushed_only() {
        let v = json(&metadata_of("crazyflie-2-1").actuators);
        for g in v["outputs_v1"][0]["subgroups"].as_array().unwrap() {
            assert_eq!(g["protocols"], serde_json::json!(["brushed"]));
        }
        let reversed = std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../boards/crazyflie-2-1.toml"),
        )
        .unwrap()
        .contains("spin = \"reversed\"");
        let first = &v["mixer_v1"]["frames"][0]["rotors"][0]["spin"];
        assert_eq!(first, if reversed { "cw" } else { "ccw" });
    }

    #[test]
    fn a_text_is_escaped() {
        assert_eq!(text("a\"b\\c\n"), "\"a\\\"b\\\\c\\u000a\"");
    }
}
