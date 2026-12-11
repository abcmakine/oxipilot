// SPDX-License-Identifier: BSD-3-Clause
//! Which firmware and which board: the version line (STATUSTEXT) and
//! `AUTOPILOT_VERSION` (#148).
//!
//! The number is this crate's `version` in Cargo.toml, the build its git
//! commit (`build.rs`, `OUT_DIR/version.rs`). The board's name is the
//! `uid` of the board image in flash (the board file's `[board] uid`), so
//! the same firmware says the name of the board it was loaded on; there is
//! no board name in the code.

use core::fmt::Write as _;

use oxi_mavlink::{AutopilotVersion, Bytes8, Bytes18, StatusText, Text50, severity};

use crate::telemetry::TextBuf;

mod build {
    include!(concat!(env!("OUT_DIR"), "/version.rs"));
}

/// The board image's uid, or `None` without a readable image.
fn board_uid() -> Option<oxi_board::image::Name> {
    platform_embassy::board::load().ok().map(|b| b.uid)
}

/// "Oxipilot 0.1.0 (b844767a) geprc-f405-hd": the version, the build and
/// the board image's uid ("no board image" without one). At most 48
/// characters: 16 for the uid, 14 for a dirty build.
pub(crate) fn text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = write!(t, "Oxipilot {} ({}) ", build::VERSION, build::BUILD);
    match board_uid() {
        Some(uid) if !uid.as_str().is_empty() => {
            let _ = t.write_str(uid.as_str());
        }
        _ => {
            let _ = t.write_str("no board image");
        }
    }
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// `AUTOPILOT_VERSION` of this firmware on this MCU.
pub(crate) fn message() -> AutopilotVersion {
    let id = platform_embassy::uid::uid();
    let mut uid2 = [0u8; 18];
    uid2[..12].copy_from_slice(&id);
    // The 96-bit id in 64: the first 8 bytes, the last 4 folded into the
    // top half (the full id is in `uid2`).
    let mut lo = [0u8; 8];
    lo.copy_from_slice(&id[..8]);
    let mut hi = [0u8; 4];
    hi.copy_from_slice(&id[8..]);
    let uid = u64::from_le_bytes(lo) ^ (u64::from(u32::from_le_bytes(hi)) << 32);
    AutopilotVersion {
        capabilities: oxi_mavlink::capability::MAVLINK2
            | oxi_mavlink::capability::PARAM_FLOAT
            // The three plans over the mission protocol (ADR-0057 NP1).
            | oxi_mavlink::capability::MISSION_INT
            | oxi_mavlink::capability::MISSION_FENCE
            | oxi_mavlink::capability::MISSION_RALLY
            | oxi_mavlink::capability::PARAM_ENCODE_C_CAST,
        uid,
        flight_sw_version: oxi_mavlink::sw_version(
            build::MAJOR,
            build::MINOR,
            build::PATCH,
            oxi_mavlink::version_type::DEV,
        ),
        flight_custom_version: Bytes8(build::HASH),
        uid2: Bytes18(uid2),
        ..AutopilotVersion::default()
    }
}
