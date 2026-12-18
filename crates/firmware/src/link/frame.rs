// SPDX-License-Identifier: BSD-3-Clause
//! The dispatch of one received frame.

use core::sync::atomic::Ordering;

use oxi_mavlink::{CommandInt, CommandLong, Frame, Heartbeat, ManualControl, SetMode};

use super::download::handle_log;
use super::parameters::handle_params;
use crate::commands::handle_command;
#[cfg(feature = "nn")]
use crate::nn;
use crate::shared::{GCS_HEARTBEATS, MAV_TYPE_GCS, RADIO_UP_FRAMES};
use crate::target::transport::Transport;
use crate::{plans, rc, syslink};

/// One received frame, handled the same on both transports.
pub(crate) async fn handle_frame(f: &Frame, radio: bool, class: &mut Transport, seq: &mut u8) {
    if radio {
        let _ = RADIO_UP_FRAMES.fetch_add(1, Ordering::Relaxed);
    } else {
        class.note_frame();
    }
    // A companion's result (ADR-0054 NNc): result instance 1.
    #[cfg(feature = "nn")]
    if nn::companion_frame(f) {
        return;
    }
    if let Some(c) = f.parse::<CommandLong>() {
        handle_command(&c, None, class, seq).await;
    } else if let Some(m) = f.parse::<SetMode>() {
        // The same handler and rules as `DO_SET_MODE` (answered with its
        // COMMAND_ACK, as PX4 does).
        let c = CommandLong::from_set_mode(&m);
        handle_command(&c, None, class, seq).await;
    } else if let Some(i) = f.parse::<CommandInt>() {
        // The same handler, the integer point kept for the guided
        // commands (ADR-0057 NP4).
        handle_command(&i.to_long(), Some(&i), class, seq).await;
    } else if let Some(m) = f.parse::<ManualControl>() {
        let _ = rc::virtual_sticks(m.sticks(), syslink::rssi_dbm());
    } else if let Some(h) = f.parse::<Heartbeat>() {
        if h.mav_type == MAV_TYPE_GCS {
            let _ = GCS_HEARTBEATS.fetch_add(1, Ordering::Relaxed);
        }
    } else if plans::handle(f, radio, class, seq).await {
        // The mission, fence and rally plans (ADR-0057 NP1).
    } else if radio || !handle_log(f, class, seq).await {
        handle_params(f, class, seq).await;
    }
}
