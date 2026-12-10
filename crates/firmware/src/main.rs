// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware, the crate root of the STM32 image (`crates/firmware`:
//! the F4, the H7 and the H757's M7). It declares the firmware's shared
//! topic modules and the generated ones, and mounts this image's own code,
//! `targets/stm32/`, as [`target`]: the boot sequence, the loop interrupt
//! `TIM6_DAC`, `main`, and the files no other target has. The other roots
//! are `main_m4.rs` (the H757's M4) and `main_k3.rs` (the TI K3's R5F).
#![no_std]
#![no_main]

#[cfg(oxi_traffic)]
mod adsb;
mod battery;
mod bdshot;
mod bench;
mod escid;
mod gnss;
mod led;
mod log;
mod mag;
#[cfg(oxi_family = "stm32h7")]
mod mag_spi;
mod motors;
#[cfg(feature = "nn")]
mod nn;
mod notices;
mod osd;
mod params;
#[cfg(feature = "plain-bench")]
mod plainbench;
mod plans;
mod ports;
mod rc;
#[cfg(oxi_family = "stm32h7")]
mod sensors;
mod syslink;
mod version;
mod vtx;

use core::cell::UnsafeCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::{Autopilot, Config};
use core_math::QuatExt;
#[cfg(oxi_family = "stm32f4")]
use core_types::SensorId;
use core_types::{FlightMode, ImuSample, Inputs, Outputs, ResetCause, Timestamp};
use embassy_executor::Spawner;
#[cfg(oxi_family = "stm32f4")]
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
#[cfg(oxi_family = "stm32f4")]
use embassy_stm32::time::Hertz;
use embassy_stm32::{pac, peripherals, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
#[cfg(oxi_family = "stm32f4")]
use oxi_board::image::BusKind;
use oxi_board::image::{BoardImage, NONE};
use oxi_board::load::{DEFAULT_LOOP_HZ, LoadWindow, OVERLOAD_PERCENT, steps_in_ms};
#[cfg(oxi_family = "stm32f4")]
use oxi_drivers::BusHandle;
use oxi_drivers::usb::{InWatch, OutState, OutWatch};
use oxi_drivers::{Baro, BaroDevice, Imu, ImuDevice};
use oxi_hal::Watchdog as _;
use oxi_log::download::{Reply, Request};
use oxi_mavlink::{
    Attitude, CommandAck, CommandInt, CommandLong, Data90, Endpoint, Frame, Heartbeat, LogData,
    LogEntry, LogRequestData, LogRequestEnd, LogRequestList, MAX_FRAME_LEN, ManualControl, Message,
    ParamRequestList, ParamRequestRead, ParamSet, Parser, SetMode, StatusText, SysStatus, Text50,
    cmd, encode, mode_flag, result, severity, state,
};
#[cfg(oxi_family = "stm32f4")]
use platform_embassy::gpio::Pin;
use platform_embassy::i2c::I2cBus;
#[cfg(oxi_family = "stm32f4")]
use platform_embassy::spi::SpiBus;
use platform_embassy::spi::SpiDev;
use static_cell::StaticCell;

/// Link layout written by `build.rs` (ADR-0042 OB3): slot A of the MCU
/// table's `[boot_layout]`, or the flash region moved up by the
/// `board.app_offset` of a board not on a layout.
mod layout {
    include!(concat!(env!("OUT_DIR"), "/layout.rs"));
}
/// The ground station's metadata of this image's board (ADR-0048 AO1),
/// written by `build.rs`: the general file's CRC and URI.
mod metadata {
    include!(concat!(env!("OUT_DIR"), "/metadata.rs"));
}
/// This image's own code (`targets/stm32/`).
#[path = "targets/stm32/mod.rs"]
mod target;
use target::*;
mod baro;
mod boot;
mod commands;
mod control;
mod install;
mod link;
mod shared;
mod telemetry;
use baro::*;
use boot::*;
use commands::*;
use install::*;
use link::*;
use shared::*;
use telemetry::*;
/// The bus topics' types (ADR-0031 P4), written by `build.rs` from
/// `tasks.toml` and the placement: per topic a `Topic` alias with the
/// manifest's message type, depth and the lane its ends need, and its
/// `Subscriber` alias. The statics stay with the task that owns them.
#[allow(dead_code)] // every alias is written, not every subscriber is used
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}
