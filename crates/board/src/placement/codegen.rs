// SPDX-License-Identifier: BSD-3-Clause
//! The firmware's generated topic types (`OUT_DIR/topics.rs`).

use super::plan::{Resolved, TopicLane};
use super::shm::{SHM_COUNT_WORDS, SHM_HEADER_WORDS, SHM_PROTOCOL};
use crate::mcu::McuDef;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

/// The firmware's topic types for `image`, as Rust source (the body of
/// `OUT_DIR/topics.rs`, ADR-0031 P4): per topic that has an end on a core
/// of the image (or no end at all), a `Topic` alias with the manifest's
/// message type and depth and the lane of its placement, and the matching
/// `Subscriber` alias (`<Name>Rx<'a>`). Names are the manifest names in
/// upper camel case (`gnss_fix` -> `GnssFix`). Message types are written as
/// the manifest gives them, so a path into the firmware itself starts with
/// `crate::`.
///
/// When a topic crosses images, a module `shm` follows with the shared
/// region's layout ([`shm_rs`]); it is the same in every image of the
/// placement except for `FORMATS`.
///
/// Refused: a topic that needs `Smp` or `Shm` without `plain = true`, and
/// `Shm` topics without a shared region that holds them or without their
/// `words` (all of which [`lint`] already rejects; checked again so that
/// the generator never writes a lane the lint did not allow).
pub fn topics_rs(plan: &Resolved, image: u8) -> Result<String, String> {
    topics_rs_with(plan, image, None)
}

/// [`topics_rs`], with each `Shm` topic's alias naming `holder` when given:
/// `pub(crate) type <Name> = <holder><<type>, <depth>>;` instead of the
/// bare `oxi_bus::Topic<<type>, <depth>, oxi_bus::Shm>`. An `Shm` topic is
/// a view made at init from the checked region (`Topic::attach`), so a
/// firmware that keeps its topics in `static`s names a type that holds the
/// attached view once it exists and a detached one until then (the
/// firmware's `remote::Remote`, ADR-0031 P8b). The subscriber alias is the
/// bus's own either way.
///
/// # Errors
///
/// As [`topics_rs`].
pub fn topics_rs_with(plan: &Resolved, image: u8, holder: Option<&str>) -> Result<String, String> {
    let mut s = String::new();
    for t in &plan.topics {
        if !(t.images.is_empty() || t.images.contains(&image)) {
            continue;
        }
        match t.lane {
            TopicLane::Smp | TopicLane::Shm if !t.plain => {
                return Err(format!(
                    "topic \"{}\" crosses cores ({}) but its type {} is not plain = true",
                    t.name,
                    t.cores.join(", "),
                    t.kind
                ));
            }
            _ => {}
        }
        let alias = camel(&t.name);
        let (kind, depth, lane) = (&t.kind, t.depth, t.lane.name());
        let ends = if t.cores.is_empty() {
            "no end".to_string()
        } else {
            format!("ends on {}", t.cores.join(", "))
        };
        let topic = match holder {
            Some(h) if t.lane == TopicLane::Shm => format!("{h}<{kind}, {depth}>"),
            _ => format!("::oxi_bus::Topic<{kind}, {depth}, ::oxi_bus::{lane}>"),
        };
        s.push_str(&format!(
            "\n/// Topic `{}` (tasks.toml): `{kind}`, depth {depth}, lane `{lane}` ({ends}).\n\
             pub(crate) type {alias} = {topic};\n\
             /// A subscriber of [`{alias}`].\n\
             pub(crate) type {alias}Rx<'a> = ::oxi_bus::Subscriber<'a, {kind}, {depth}, ::oxi_bus::{lane}>;\n",
            t.name
        ));
    }
    if plan.topics.iter().any(|t| t.lane == TopicLane::Shm) {
        s.push_str(&shm_rs(plan, image)?);
    }
    Ok(s)
}

/// The module `shm` of `topics.rs`: the layout (`LAYOUT`, an
/// `oxi_bus::shm::Layout`: the manifest hash folded with every
/// cross-image message type's shape fingerprint), the origin and length of
/// the bus's part of the region (after `hal_bytes`), whether this image formats the region (`FORMATS`: the control
/// core's image) and every cross-image topic's first word, plus
/// compile-time checks that the bus's protocol constants and each type's
/// word count are the ones the layout was computed with.
fn shm_rs(plan: &Resolved, image: u8) -> Result<String, String> {
    let Some(shm) = &plan.shm else {
        return Err(
            "a topic crosses images but the placement has no shared region ([shared] in the MCU file)"
                .to_string(),
        );
    };
    if let Some(t) = plan
        .topics
        .iter()
        .find(|t| t.lane == TopicLane::Shm && t.words.is_none())
    {
        return Err(format!(
            "topic \"{}\" crosses images but has no words in tasks.toml",
            t.name
        ));
    }
    if shm.words > shm.region_words() {
        return Err(format!(
            "the cross-image topics need {} words, the shared region {} has {}",
            shm.words,
            shm.region.region,
            shm.region_words()
        ));
    }
    let schemas: Vec<String> = shm
        .topics
        .iter()
        .map(|t| format!("::oxi_bus::shm::schema::<{}>()", t.kind))
        .collect();
    let mut s = format!(
        "\n/// The bus's layout of the shared region (ADR-0031 P6): `[shared]` {region} at {origin}, {length} bytes{hal};\n\
         /// header and topics use {words} words. The same in every image of this placement but `FORMATS`.\n\
         pub(crate) mod shm {{\n\
         /// The layout and its hash, checked against the region's header.\n\
         pub(crate) const LAYOUT: ::oxi_bus::shm::Layout =\n    ::oxi_bus::shm::Layout::new({hash}, &[{schemas}], {words});\n\
         /// The region's first byte.\n\
         pub(crate) const ORIGIN: usize = {origin};\n\
         /// The region's length in bytes.\n\
         pub(crate) const LENGTH: usize = {length};\n\
         /// This image formats the region at boot (the control core's image); the others attach to it.\n\
         pub(crate) const FORMATS: bool = {formats};\n\
         const _: () = assert!(\n    ::oxi_bus::shm::PROTOCOL == {SHM_PROTOCOL}\n        && ::oxi_bus::shm::HEADER_WORDS == {SHM_HEADER_WORDS}\n        && ::oxi_bus::shm::COUNT_WORDS == {SHM_COUNT_WORDS},\n    \"oxi-bus's shared region protocol is not the one oxi-board laid out\"\n);\n",
        region = shm.region.region,
        origin = hex(u64::from(shm.region.bus_origin())),
        length = hex(u64::from(shm.region.bus_length())),
        hal = if shm.region.hal_bytes == 0 {
            String::new()
        } else {
            format!(
                " (after the HAL's record: {} bytes from {})",
                hex(u64::from(shm.region.hal_bytes)),
                hex(u64::from(shm.region.origin))
            )
        },
        words = shm.words,
        hash = hex(shm.hash),
        schemas = schemas.join(", "),
        formats = image == plan.control_image,
    );
    for t in &shm.topics {
        s.push_str(&format!(
            "/// Topic `{name}`: its first word in the region ({size} words).\n\
             pub(crate) const {upper}: usize = {offset};\n\
             const _: () = assert!(\n    ::oxi_bus::shm::image_words::<{kind}>() == {w}\n        && ::oxi_bus::shm::topic_words({w}, {depth}) == {size},\n    \"tasks.toml: [topic.{name}] words = {w} is not the word image of {kind}\"\n);\n",
            name = t.name,
            upper = t.name.to_ascii_uppercase(),
            offset = t.offset,
            size = t.words(),
            kind = t.kind,
            w = t.msg_words,
            depth = t.depth,
        ));
    }
    s.push_str("}\n");
    Ok(s)
}

/// `0x3800_0000`: hexadecimal in groups of four digits (a Rust literal
/// that clippy's `unreadable_literal` accepts).
fn hex(v: u64) -> String {
    let digits = format!("{v:x}");
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 4 == 0 {
            out.push('_');
        }
        out.push(c);
    }
    format!("0x{out}")
}

/// `gnss_fix` -> `GnssFix`.
pub(super) fn camel(name: &str) -> String {
    name.split('_')
        .filter(|w| !w.is_empty())
        .map(|w| {
            let mut c = w.chars();
            c.next().map_or_else(String::new, |f| {
                f.to_ascii_uppercase().to_string() + c.as_str()
            })
        })
        .collect()
}

pub(super) fn core_ids(mcu: &McuDef) -> String {
    mcu.core
        .iter()
        .map(|c| c.id.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}
