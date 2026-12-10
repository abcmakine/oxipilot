// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware, the crate root of the TI K3 image (ADR-0059), built
//! from `crates/firmware-k3/Cargo.toml` (ADR-0059 Decision 5). It declares
//! the firmware's shared topic modules and the generated ones, and mounts
//! this image's own code, `targets/k3/`, as [`target`].
#![no_std]
#![no_main]
// todo(K4): the board's ports (RC, GNSS, VTX, syslink, OSD, battery,
// an external compass) are started in stage K4, as `targets/stm32/io.rs` starts them on the STM32;
// until then their set-up is compiled here and not called.
#![allow(dead_code, reason = "the board's ports start in stage K4")]

mod baro;
mod battery;
mod bdshot;
mod bench;
mod boot;
mod commands;
mod control;
mod escid;
mod gnss;
mod install;
mod link;
mod log;
mod mag;
mod mag_spi;
mod motors;
mod notices;
mod osd;
mod params;
mod plans;
mod ports;
mod rc;
mod sensors;
mod shared;
mod syslink;
mod telemetry;
mod version;
mod vtx;
use baro::*;
use boot::*;
use commands::*;
use install::*;
use link::*;
use shared::*;
use telemetry::*;

use core::cell::UnsafeCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::{Autopilot, Config};
use core_math::QuatExt;
use core_types::{FlightMode, ImuSample, Inputs, Outputs, ResetCause, Timestamp};
use oxi_board::image::BoardImage;
use oxi_board::load::{DEFAULT_LOOP_HZ, LoadWindow, OVERLOAD_PERCENT, steps_in_ms};
use oxi_drivers::{Baro, BaroDevice, Imu, ImuDevice};
use oxi_hal::Watchdog as _;
use oxi_log::download::{Reply, Request};
use oxi_mavlink::{
    Attitude, CommandAck, CommandInt, CommandLong, Data90, Endpoint, Frame, Heartbeat, LogData,
    LogEntry, LogRequestData, LogRequestEnd, LogRequestList, MAX_FRAME_LEN, ManualControl,
    ParamRequestList, ParamRequestRead, ParamSet, Parser, SetMode, StatusText, SysStatus, Text50,
    cmd, encode, mode_flag, result, severity, state,
};
use platform_embassy::i2c::I2cBus;
use platform_embassy::spi::SpiDev;
use static_cell::StaticCell;

/// What the firmware reads of its layout (`build.rs`): no parameter slots
/// yet, the plans' capacities, and no starter of ours.
mod layout {
    include!(concat!(env!("OUT_DIR"), "/layout.rs"));
}
/// The ground station's metadata of this image's board (ADR-0048 AO1),
/// written by `build.rs`.
mod metadata {
    include!(concat!(env!("OUT_DIR"), "/metadata.rs"));
}
/// The bus topics' types (ADR-0031 P4), written by `build.rs`.
#[allow(dead_code)] // every alias is written, not every subscriber is used
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}
/// This image's own code (`targets/k3/`).
#[path = "targets/k3/mod.rs"]
mod target;
use target::*;
