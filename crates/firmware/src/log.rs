// SPDX-License-Identifier: BSD-3-Clause
//! The on-board flight log (ADR-0013).
//!
//! - **Control loop** ([`Feed`]): every step goes into a `BLOCK` (10 steps
//!   per block keeps the CRC cost per step small); every 50th step its
//!   `OUTPUTS` follows. Frames are copied into [`RING`] and the loop never
//!   waits: a full ring counts a drop.
//! - **Writer** ([`run`]): the lowest-priority context (thread mode; every
//!   other task runs on a higher-priority executor), because waiting for
//!   the flash (a 64 KB erase takes ~150 ms) must hold up nothing but the
//!   log. It appends the frames to the flight on the board image's `flash`
//!   device through `oxi_log::store`.
//! - **Download** (`oxi_log::download`): the writer also serves the
//!   MAVLink log requests the link task queues ([`download_request`]),
//!   from the same flash device in the same context, so the SPI bus never
//!   has two users from here. Only while disarmed; while a session runs
//!   the writer appends nothing (the current flight is frozen, the frames
//!   meanwhile are counted as dropped and noted when it resumes). Arming,
//!   LOG_REQUEST_END, a lost link or [`DL_IDLE`] without a request end the
//!   session.
//! - **Destinations** (ADR-0028): the board image says where the board can
//!   log, `LOG_DEST` picks one at boot ([`choose`]). Besides the flash, the
//!   **USB stream**: the writer puts the same frames, the header first,
//!   into [`STREAM`], and the USB link task sends them as LOGGING_DATA
//!   ([`StreamTx`]) between its telemetry; a host that does not keep up
//!   makes the writer drop whole frames (counted and noted), nothing else
//!   waits.
//!
//! One file per topic under `log/` (DL354): `feed` (the control loop's
//! side and the normal mode's encoder), `ring` (`Queue`, `FrameRing`),
//! `writer` (the flash writer and the rounds every destination shares),
//! `download`, `stream` (the USB stream's ring and `StreamTx`), `dest`
//! (the destination choice) and `status` (health and the status line).
//! This root keeps what they share: the mode, the frame size, the header.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use core_types::{
    BaroSample, ImuSample, Inputs, Outputs, ParamUpdate, RcInput, SensorId, Timestamp,
};
use oxi_board::image::{BoardImage, MAX_LOG_DESTS};
use oxi_board::logdest;
use oxi_drivers::{BusHandle, Flash as _, FlashDevice, FlashStorage};
use oxi_log::download::{Reply, Request, Server};
use oxi_log::pace::{Pace, Pacer};
use oxi_log::store::FlightWriter;
use oxi_log::{BlockWriter, LogHeader, NoteReason, kind};
use oxi_mavlink::LoggingData;
use oxi_mavlink::logging::{self, FrameSource, Packer};
use platform_embassy::gpio::Pin;
use platform_embassy::spi::{SpiBus, SpiDev};

use crate::shared::NoI2c;

mod dest;
mod download;
mod feed;
mod ring;
mod status;
mod stream;
mod writer;

pub use dest::*;
pub use download::*;
pub use feed::*;
pub use ring::*;
pub use status::*;
pub use stream::*;
pub use writer::*;

/// What the log holds (`LOG_MODE`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// No log.
    Off,
    /// IMU at 250 Hz, every other input (baro, GNSS, RC, parameters,
    /// commands) as it comes, outputs at 25 Hz encoded by the writer: as
    /// PX4's default profile, and almost nothing in the control interrupt.
    /// Not replayable (`replay` refuses it).
    Normal,
    /// Every input of every step and outputs at 20 Hz: exact replay
    /// (ADR-0006), ~44 KB/s and up to ~0.4 ms per step.
    Replay,
}

impl Mode {
    /// From `LOG_MODE`.
    pub const fn from_param(v: i32) -> Self {
        match v {
            0 => Self::Off,
            2 => Self::Replay,
            _ => Self::Normal,
        }
    }
}

static MODE: AtomicU8 = AtomicU8::new(1);

fn mode() -> Mode {
    Mode::from_param(i32::from(MODE.load(Ordering::Relaxed)))
}

/// Largest frame through the ring. Since log schema 33 the header's
/// parameter table is in `PARAMS` frames of at most 23 entries, so this no
/// longer grows with the table (it was 4096 B since the plane's FW5
/// parameters): an `OUTPUTS` record is the largest.
const MAX_FRAME: usize = oxi_log::MAX_FIRMWARE_FRAME;

/// The log's header, kept for the USB stream, which sends it again at
/// every start (written once at boot, before the stream runs; not set
/// when the log is off).
static HEADER: embassy_sync::once_lock::OnceLock<LogHeader> =
    embassy_sync::once_lock::OnceLock::new();
