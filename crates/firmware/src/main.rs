// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware for STM32F405 boards: sensors, control loop, DShot
//! outputs (see `motors.rs` for the safety rules), USB MAVLink.
//!
//! Boot (ADR-0008, plan §6.6):
//! 1. a pending "reboot to the ROM loader" request jumps to USB DFU (the
//!    bootloader request itself is OxiBoot's, ADR-0042: the request word);
//! 2. the board image is read from the layout's board image region (F405
//!    layout L1: sector 2); its crystal frequency
//!    sets the clock tree (168 MHz, 48 MHz for USB);
//! 3. the IMU named by the image is created from the driver manifest on the
//!    image's SPI pins and must answer its WHO_AM_I;
//! 4. every failure becomes a STATUSTEXT on USB; the firmware never fails
//!    silently and stays reachable for a new image.
//!
//! Control loop (ADR-0002): TIM6 interrupt at the board image's `loop_hz`
//! (1 kHz when the image names none; [`oxi_board::load::SUPPORTED_LOOP_HZ`])
//! reads the IMU and calls `Autopilot::step()` - no async. Embassy runs only
//! USB I/O.
#![no_std]
#![no_main]

#[cfg(oxi_traffic)]
mod adsb;
mod battery;
mod bdshot;
mod bench;
#[cfg(feature = "bench-rescue")]
mod bench_rescue;
#[cfg(oxi_dual_core)]
mod dual_core;
mod escid;
mod gnss;
#[cfg(oxi_dual_core)]
mod hal_words;
mod handover;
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
#[cfg(feature = "shm")]
mod remote;
#[cfg(oxi_family = "stm32h7")]
mod sensors_h7;
#[cfg(oxi_family = "stm32h7")]
mod store_h7;
mod syslink;
mod version;
mod vtx;

use core::cell::UnsafeCell;
use core::fmt::Write as _;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use core_autopilot::{Autopilot, Config};
use core_math::QuatExt;
#[cfg(oxi_family = "stm32f4")]
use core_types::SensorId;
use core_types::{FlightMode, ImuSample, Inputs, Outputs, ResetCause, Timestamp};
use embassy_executor::Spawner;
use embassy_stm32::pac::interrupt;
#[cfg(oxi_family = "stm32f4")]
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
#[cfg(oxi_family = "stm32f4")]
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, pac, peripherals, usb};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use oxi_board::fwstamp;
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
use platform_embassy::watchdog::Iwdg;
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// No I2C drivers yet in this build step (baro follows); fills `I`.
pub(crate) enum NoI2c {}
impl oxi_hal::i2c::ErrorType for NoI2c {
    type Error = core::convert::Infallible;
}
impl oxi_hal::i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _: u8,
        _: &mut [oxi_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}

type ImuDev = ImuDevice<SpiDev, I2cBus>;

/// Placeholder SPI type for drivers on I2C.
pub(crate) enum NoSpi {}
impl oxi_hal::spi::ErrorType for NoSpi {
    type Error = core::convert::Infallible;
}
impl oxi_hal::spi::SpiDevice for NoSpi {
    fn transaction(
        &mut self,
        _: &mut [oxi_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}

#[cfg(oxi_family = "stm32f4")]
type BaroDev = BaroDevice<NoSpi, I2cBus>;
/// The H7: a barometer on SPI too (ADR-0033 BC7f).
#[cfg(oxi_family = "stm32h7")]
type BaroDev = BaroDevice<sensors_h7::BaroSpi, I2cBus>;
/// What the barometer task starts from: on the F4 the bus and the board
/// file's candidate chips, probed by chip id (ADR-0047 DM2); on the H7 the
/// same for the barometer `sensors_h7` chose, on I2C or SPI.
#[cfg(oxi_family = "stm32f4")]
type BaroStart = BaroProbe;
#[cfg(oxi_family = "stm32h7")]
type BaroStart = sensors_h7::BaroProbe;
#[cfg(oxi_family = "stm32h7")]
use sensors_h7::{setup_baro, setup_imu};

/// State owned by the control interrupt.
struct Ctrl {
    ap: Autopilot,
    imu: Option<ImuDev>,
    /// Chip frame to vehicle body frame: the board file's rotation, then
    /// the user's mounting (`BRD_ROT`, `BRD_*_OFF`), as read at boot.
    mount: oxi_board::mounting::Mounting,
    t0_us: u64,
    /// Fed after every completed step: a stalled loop resets the board.
    wdg: Iwdg,
    /// `BARO.published()` already handed to the core.
    baro_seen: u64,
    /// `rc::FRAME.published()` already handed to the core.
    rc_seen: u64,
    /// `battery::SAMPLE.published()` already handed to the core.
    battery_seen: u64,
    /// `gnss::FIX.published()` already handed to the core.
    gnss_seen: u64,
    /// `mag::SAMPLE.published()` already handed to the core.
    mag_seen: u64,
    /// `bdshot::SAMPLE.published()` already handed to the core.
    rpm_seen: u64,
    /// [`GCS_HEARTBEATS`] already handed to the core.
    gcs_seen: u32,
    /// The neural-network door's results in and snapshot out (ADR-0054).
    #[cfg(feature = "nn")]
    nn: nn::Feed,
    /// ESC outputs (DShot) from the board image; see `motors.rs` for the
    /// safety rules.
    motors: Option<motors::Motors>,
    /// Flight log feed (ADR-0013).
    log: log::Feed,
    /// Parameter changes from the ground.
    param_rx: crate::topic::ParamChangesRx<'static>,
    /// Arm, disarm and mode commands from the ground.
    cmd_rx: crate::topic::CommandsRx<'static>,
    /// Steps since the table was last published.
    since_table: u16,
    /// Steps between two table publications (250 ms of steps).
    table_every: u16,
    /// Steps since the pre-arm answer was last taken ([`PREARM`]).
    since_prearm: u16,
    /// Steps between two pre-arm answers at least (100 ms of steps).
    prearm_every: u16,
    /// 1 s average step load (`oxi_board::load`); its flag refuses arming.
    load: LoadWindow,
    /// Yaw-rate oscillation over the running second (bench diagnostic).
    yaw_osc: YawOsc,
}

/// The control state. Written once by `main` before the loop timer is
/// enabled; from then on only the TIM6 handler touches it. That handler
/// cannot re-enter itself, so no critical section is needed around
/// `step()` - which would block USB and every other interrupt for the
/// whole step (seen on the first flash: USB starved).
struct IsrCell(UnsafeCell<Option<Ctrl>>);
// SAFETY: see the type's documentation - a single owner at a time.
unsafe impl Sync for IsrCell {}
static CTRL: IsrCell = IsrCell(UnsafeCell::new(None));

/// The latest pre-arm answer of the core (B7a), taken in the control
/// interrupt: [`PREARM_NONE`] before the first, [`PREARM_ARMED`],
/// [`PREARM_OK`] (an arm request would be accepted) or [`PREARM_REFUSED`]
/// with the `RejectReason` code in the low byte.
static PREARM: AtomicU32 = AtomicU32::new(PREARM_NONE);
/// When [`PREARM`] was taken, ms since boot (0: never).
static PREARM_MS: AtomicU32 = AtomicU32::new(0);
const PREARM_NONE: u32 = 0;
const PREARM_ARMED: u32 = 1;
const PREARM_OK: u32 = 2;
const PREARM_REFUSED: u32 = 0x100;
/// The battery monitor's filtered voltage is under `BAT_WARN_V` per cell
/// (taken with [`PREARM`]).
static BATTERY_LOW: AtomicBool = AtomicBool::new(false);

/// Control loop timing (DWT cycle counter), microseconds.
static LOOP_LAST_US: AtomicU32 = AtomicU32::new(0);
static LOOP_MAX_US: AtomicU32 = AtomicU32::new(0);
/// Worst step with a barometer sample, and without, µs.
static BARO_STEP_MAX_US: AtomicU32 = AtomicU32::new(0);
static PLAIN_STEP_MAX_US: AtomicU32 = AtomicU32::new(0);
/// The slowest step so far, taken apart: total us, seconds since boot,
/// then the us spent reading the IMU, in `Autopilot::step`, feeding the
/// log and sending the motor frames, and what the step carried
/// ([`worst_text`]). One writer (the control interrupt); a reader may see
/// two steps mixed, which a diagnostic line can live with.
static WORST: [AtomicU32; 7] = [const { AtomicU32::new(0) }; 7];
/// Average step load of the last full 1 s window, percent of the step
/// period (`u32::MAX` before the first window closed), and the highest
/// window since boot. Written once a second by the control interrupt.
static LOAD_PERCENT: AtomicU32 = AtomicU32::new(u32::MAX);
static LOAD_MAX_PERCENT: AtomicU32 = AtomicU32::new(0);
/// Yaw-rate oscillation of the last full second: frequency in Hz in the
/// high half, peak rate in tenths of a degree per second in the low half.
static YAW_OSC: AtomicU32 = AtomicU32::new(0);
/// The second with the highest frequency since boot, packed the same way.
static YAW_OSC_MAX: AtomicU32 = AtomicU32::new(0);

/// Counts sign changes of the yaw rate over one second, with a small
/// hysteresis, and keeps the peak. A control-loop oscillation shows up as
/// a frequency here; the 8 Hz motor telemetry aliases it away.
struct YawOsc {
    /// Steps in one second at the loop rate.
    window: u16,
    steps: u16,
    crossings: u16,
    positive: bool,
    peak_rps: f32,
}

impl YawOsc {
    /// Below this the sign is not trusted (about 1 deg/s).
    const HYSTERESIS_RPS: f32 = 0.02;

    const fn new(loop_hz: u16) -> Self {
        Self {
            window: loop_hz,
            steps: 0,
            crossings: 0,
            positive: false,
            peak_rps: 0.0,
        }
    }

    /// One step; after a second of steps gives the packed result.
    fn add(&mut self, yaw_rps: f32) -> Option<u32> {
        if yaw_rps > Self::HYSTERESIS_RPS && !self.positive {
            self.positive = true;
            self.crossings = self.crossings.saturating_add(1);
        } else if yaw_rps < -Self::HYSTERESIS_RPS && self.positive {
            self.positive = false;
            self.crossings = self.crossings.saturating_add(1);
        }
        let a = if yaw_rps < 0.0 { -yaw_rps } else { yaw_rps };
        if a > self.peak_rps {
            self.peak_rps = a;
        }
        self.steps += 1;
        if self.steps < self.window {
            return None;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped, display only"
        )]
        let peak = (self.peak_rps * 572.96).clamp(0.0, 65535.0) as u32;
        let packed = u32::from(self.crossings / 2) << 16 | peak;
        self.steps = 0;
        self.crossings = 0;
        self.peak_rps = 0.0;
        Some(packed)
    }
}
/// Periods missed because a step outlasted its period.
static OVERRUNS: AtomicU32 = AtomicU32::new(0);
/// After an overrun the next period is left empty so I/O still runs.
static SKIP_NEXT: AtomicBool = AtomicBool::new(false);
pub static OUTPUTS: crate::topic::Outputs = crate::topic::Outputs::new();
/// The outputs of the steps that raised an event, for the log: the log
/// writes `OUTPUTS` 25 times a second, and an event on any other step (an
/// arm, a mode change, a battery counted) was not in the log at all (seen
/// on the bench, 2026-11-18). A saturation event alone does not count: it
/// can come on every step.
pub static EVENT_OUTPUTS: crate::topic::EventOutputs = crate::topic::EventOutputs::new();
/// Commands for the core from the ground station (arm, disarm, mode); the
/// control interrupt hands them to `step`, where they get the core's
/// checks. Disarm is among them: it must not depend on the RC link.
pub static COMMANDS: crate::topic::Commands = crate::topic::Commands::new();
/// Ground-station heartbeats received (HEARTBEAT with `MAV_TYPE_GCS`, on
/// USB or the radio); the control interrupt gives the core one
/// `Inputs::gcs_heartbeat` per change: with `RC_NEED` 0 the ground station
/// is the supervising link and the core times it out.
static GCS_HEARTBEATS: AtomicU32 = AtomicU32::new(0);
/// `MAV_TYPE_GCS`.
const MAV_TYPE_GCS: u8 = 6;
/// MAVLink bytes and whole frames taken from the radio tunnel (status
/// line `syslink ... up B/F`): what the ground station's uplink really
/// delivers.
pub(crate) static RADIO_UP_BYTES: AtomicU32 = AtomicU32::new(0);
pub(crate) static RADIO_UP_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Ground-station heartbeats counted, for the same line.
pub(crate) fn gcs_heartbeats() -> u32 {
    GCS_HEARTBEATS.load(Ordering::Relaxed)
}
/// Barometer samples from the I/O task to the control loop.
static BARO: crate::topic::Baro = crate::topic::Baro::new();
static BARO_STATE: AtomicU8 = AtomicU8::new(BARO_NONE);
static BARO_ERRORS: AtomicU32 = AtomicU32::new(0);
/// The barometer in use: its index in `BaroDev::IDS` plus one; 0 none yet.
static BARO_CHIP: AtomicU8 = AtomicU8::new(0);
/// The I2C instance the F4 probes for its barometer (status line).
static BARO_BUS: AtomicU8 = AtomicU8::new(0);
/// Last IMU die temperature, 0.1 C: a second thermometer to cross-check
/// the barometer's temperature.
static IMU_TEMP_DC: core::sync::atomic::AtomicI32 = core::sync::atomic::AtomicI32::new(i32::MIN);
const BARO_NONE: u8 = 0;
const BARO_STARTING: u8 = 1;
const BARO_RUNNING: u8 = 2;
const BARO_NOT_IN_IMAGE: u8 = 3;
const BARO_NO_BUS: u8 = 4;
const BARO_BAD_INSTANCE: u8 = 5;
const BARO_BAD_PIN: u8 = 6;
const BARO_NO_DRIVER: u8 = 7;
/// No candidate answered a probe round yet (the F4's probe).
const BARO_PROBING: u8 = 8;
/// Boot status code, reported as STATUSTEXT ([`boot_text`]).
static BOOT: AtomicU8 = AtomicU8::new(BOOT_OK);
static IMU_ERRORS: AtomicU8 = AtomicU8::new(0);
/// Why the IMU's `init` failed, 0 when it did not: kind (1 chip id, 2 a
/// register that did not keep its value, 3 the bus) in bits 16.., then
/// two bytes of detail.
static IMU_INIT_DETAIL: AtomicU32 = AtomicU32::new(0);
/// A reboot to a bootloader was accepted: 0 none, [`TO_BOOTLOADER`],
/// [`TO_ROM_LOADER`].
static WANT_DFU: AtomicU8 = AtomicU8::new(0);
/// [`WANT_DFU`]: the board's bootloader (OxiBoot through the request word;
/// an interim bootloader through its stay value; the ROM loader on a
/// board without a layout).
const TO_BOOTLOADER: u8 = 1;
/// [`WANT_DFU`]: the chip's ROM loader, the explicit second command.
const TO_ROM_LOADER: u8 = 2;
/// A plain reboot was accepted (`PREFLIGHT_REBOOT_SHUTDOWN` param1 1).
static WANT_REBOOT: AtomicBool = AtomicBool::new(false);
/// Bench test: the control loop stops (spins) so the watchdog must reset.
static HANG_TEST: AtomicBool = AtomicBool::new(false);
static RESET: AtomicU8 = AtomicU8::new(0);
/// Outputs the output stage drives (one past the last; ADR-0048 AO2).
static MOTOR_COUNT: AtomicU8 = AtomicU8::new(0);
/// The heartbeat's `MAV_TYPE`, set at boot from the vehicle class built
/// (ADR-0052): 2 quadrotor, 1 fixed wing. Only in a build with a plane.
#[cfg(feature = "class-plane")]
static VEHICLE_MAV_TYPE: AtomicU8 = AtomicU8::new(2);
/// `MAV_CMD_USER_1`: bench beep on every ESC, param1 = tone 1..=5; refused
/// while armed (Oxipilot use, not a standard MAVLink meaning).
const CMD_ESC_BEEP: u16 = 31_010;
/// `MAV_CMD_DO_MOTOR_TEST` (ADR-0015): param1 output (1-based, board
/// order), param2 throttle type (0 = percent only), param3 percent, param4
/// timeout s (at most 3); a throttle of 0 stops the test.
const CMD_MOTOR_TEST: u16 = 209;
/// Bench profile chosen at this boot (parameter `BENCH_PROFILE`).
static BENCH: AtomicBool = AtomicBool::new(false);
/// Arming without Remote ID chosen at this boot (parameter
/// `RID_REQUIRED` false, and not the bench profile; ADR-0039).
static NO_RID: AtomicBool = AtomicBool::new(false);

/// Whether external power holds the motor outputs: the power co-processor
/// reports the vehicle charging or on USB power (ADR-0024 section 8).
/// Not under the bench profile: a bench run is on the cable by nature
/// (propellers off, motors capped, time-limited), and it is where the
/// log and the status lines are read over USB.
pub(crate) fn power_hold() -> bool {
    syslink::power_hold() && !BENCH.load(Ordering::Relaxed)
}

/// Integrity stamp, filled after the build by `fwstamp` (`oxi_board::fwstamp`).
#[used]
static FW_STAMP: fwstamp::Stamp = fwstamp::Stamp::PLACEHOLDER;
/// Boot check result: 0 ok, 1 unstamped, 2 mismatch.
static FW_CRC: AtomicU8 = AtomicU8::new(1);
/// What starts this firmware (`layout::STARTER`, from `build.rs`).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Starter {
    /// OxiBoot, from slot A after the image header.
    #[allow(dead_code, reason = "a build has one starter")]
    OxiBoot,
    /// The bootloader the board shipped with, from slot A's start
    /// (`[boot.interim]`).
    #[allow(dead_code, reason = "a build has one starter")]
    Interim,
    /// Nothing of ours: a board without a layout (`board.app_offset`).
    #[allow(dead_code, reason = "a build has one starter")]
    Direct,
}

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
// Task placement (ADR-0031), written by `build.rs` from `tasks.toml`, the
// MCU file's cores and the board's `[placement]` (or the MCU default):
// `IO_SWI` and the start lists `io_spawns!`/`io_root!` and
// `thread_spawns!`/`thread_root!`, each taking the `start!` macro of the
// executor it fills (`io_main`, `main`).
include!(concat!(env!("OUT_DIR"), "/placement.rs"));
// The topic modules of this file, declared after `placement.rs` so its
// start-list macros are in scope there.
mod commands;
mod io;
mod link;
mod setup;
mod telemetry;
mod usb_io;
use commands::*;
use io::*;
use link::*;
use setup::*;
use telemetry::*;
use usb_io::*;
/// The bus topics' types (ADR-0031 P4), written by `build.rs` from
/// `tasks.toml` and the placement: per topic a `Topic` alias with the
/// manifest's message type, depth and the lane its ends need, and its
/// `Subscriber` alias. The statics stay with the task that owns them.
#[allow(dead_code)] // every alias is written, not every subscriber is used
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}
/// Where this firmware starts in flash (its vector table).
const FLASH_BASE: usize = layout::APP_START;
/// Firmware region from there (slot A less the header and the TLV room).
const FIRMWARE_MAX: usize = layout::APP_LEN;
// The vector table is in slot A (at most one header after its start), and
// the board image is outside the firmware (build.rs, from the layout).
// Written as two bounds on `APP_START`, not as its distance from `SLOT_A`:
// under an interim bootloader or without a layout the two are equal, and a
// distance of 0 made the check read as trivially true.
const _: () =
    assert!(layout::SLOT_A <= layout::APP_START && layout::APP_START <= layout::SLOT_A + 0x400);
const _: () = assert!(
    layout::BOARD_IMAGE + platform_embassy::board::IMAGE_MAX <= FLASH_BASE
        || layout::BOARD_IMAGE >= FLASH_BASE + FIRMWARE_MAX
);
/// Core cycles per microsecond (the cycle counter runs at the core clock):
/// 168 on the F405, the MCU table's `sys_hz` on the H7. Every step and
/// bench time is cycles divided by this.
const CYCLES_PER_US: u32 = platform_embassy::SYSCLK_HZ / 1_000_000;

/// The control loop rate [`start_loop_timer`] runs, Hz: the board image's
/// `loop_hz` ([`fits_this_firmware`]), [`DEFAULT_LOOP_HZ`] without an image
/// or with a rate this firmware does not run (that boot is a fault). Written
/// once at boot, before the loop timer starts.
static LOOP_HZ: AtomicU16 = AtomicU16::new(DEFAULT_LOOP_HZ);

/// The control loop rate, Hz ([`LOOP_HZ`]).
pub fn loop_hz() -> u16 {
    LOOP_HZ.load(Ordering::Relaxed)
}

/// Loads the stored parameter and OSD tables (a pending save first) and
/// sets the profile flags they decide; returns the table, the bench
/// profile and `RID_REQUIRED`.
#[inline(always)]
fn load_params() -> (core_autopilot::params::Params, bool, bool) {
    let table = params::boot();
    osd::boot();
    let bench = table.system.bench_profile;
    BENCH.store(bench, Ordering::Relaxed);
    // ADR-0039: anything but a stored `false` keeps the requirement.
    let rid_required = table.system.rid_required;
    NO_RID.store(!bench && !rid_required, Ordering::Relaxed);
    (table, bench, rid_required)
}

/// Checks the flashed image against its stamp (~20 ms at 168 MHz).
fn check_firmware() {
    // SAFETY: a read of our own static; volatile so the compiler cannot use
    // the placeholder it was built with instead of what `fwstamp` wrote.
    let s = unsafe { core::ptr::read_volatile(&raw const FW_STAMP) };
    let at = (&raw const FW_STAMP as usize).wrapping_sub(FLASH_BASE);
    // SAFETY: the firmware region of this MCU's flash, read-only.
    let flash = unsafe { core::slice::from_raw_parts(FLASH_BASE as *const u8, FIRMWARE_MAX) };
    let v = match fwstamp::verify(flash, at, &s) {
        fwstamp::Verdict::Ok => 0,
        fwstamp::Verdict::Unstamped => 1,
        fwstamp::Verdict::Mismatch => 2,
    };
    FW_CRC.store(v, Ordering::Relaxed);
}

/// Whether a boot fault must keep the vehicle from arming: the image
/// check failed, the board setup is incomplete, or the parameter store did
/// not give the last saved table. The core refuses arming with
/// `PlatformFault` for the whole run; a reflash, a fixed board image or a
/// successful Save (which restarts) clears it.
fn platform_fault() -> bool {
    FW_CRC.load(Ordering::Relaxed) == 2 || boot_fault() || params::store_fault()
}

/// A boot code that means the board is not set up as its image says. A
/// board without a crystal (`BOOT_NO_HSE`) is a warning, not a fault: it
/// flies on the internal oscillator. Arming, the heartbeat's
/// `system_status`, the boot STATUSTEXT's severity and the LED all follow
/// this one answer.
fn boot_fault() -> bool {
    !matches!(BOOT.load(Ordering::Relaxed), BOOT_OK | BOOT_NO_HSE)
}

/// The arm-refusal text for `PlatformFault` (after "arm refused: ", 37
/// characters left in the STATUSTEXT): which fault, and what to do.
pub fn platform_fault_text() -> &'static str {
    if FW_CRC.load(Ordering::Relaxed) == 2 {
        "firmware CRC mismatch: reflash"
    } else if boot_fault() {
        "board setup fault (boot message)"
    } else {
        params::fault_text()
    }
}

fn firmware_text() -> &'static str {
    match FW_CRC.load(Ordering::Relaxed) {
        0 => "firmware crc ok",
        2 => "FIRMWARE CRC MISMATCH: reflash",
        _ => "firmware not stamped (dev build)",
    }
}

/// The firmware line: the image check and where the firmware runs
/// (ADR-0042 OB3): "firmware crc ok; L1 slot A", "...; slot A, interim",
/// or the address on a board not on a layout. At most 50 characters.
fn firmware_line(t: &mut TextBuf) {
    let _ = t.write_str(firmware_text());
    let _ = match layout::STARTER {
        Starter::OxiBoot => write!(t, "; {} slot A", layout::LAYOUT),
        Starter::Interim => write!(t, "; slot A, interim"),
        Starter::Direct => write!(t, "; at {:#010x}", layout::APP_START),
    };
}

const BOOT_OK: u8 = 0;
const BOOT_NO_IMAGE: u8 = 1;
const BOOT_NO_IMU: u8 = 2;
const BOOT_IMU_BUS: u8 = 3;
const BOOT_IMU_DRIVER: u8 = 4;
const BOOT_IMU_INIT: u8 = 5;
const BOOT_NO_HSE: u8 = 6;
const BOOT_APP_OFFSET: u8 = 7;
const BOOT_LOOP_RATE: u8 = 8;
const BOOT_CLASS_MULTIROTOR: u8 = 9;
const BOOT_CLASS_PLANE: u8 = 10;

/// The boot line before its reset cause: at most 33 characters, so
/// "; reset: BROWNOUT" still fits the 50 of a STATUSTEXT; each starts with
/// one of the prefixes the ground station reads as the boot line
/// (`Oxipilot `, `no board image`, `board image `, `imu `).
fn boot_text(code: u8) -> &'static str {
    match code {
        BOOT_NO_IMAGE => "no board image in flash",
        BOOT_NO_IMU => "board image has no imu sensor",
        BOOT_IMU_BUS => "imu bus could not be configured",
        BOOT_IMU_DRIVER => "imu driver not in this firmware",
        BOOT_IMU_INIT => "imu did not answer (WHO_AM_I)",
        BOOT_NO_HSE => "board image has no crystal",
        BOOT_APP_OFFSET => "board image app_offset mismatch",
        BOOT_LOOP_RATE => "board image loop_hz unsupported",
        BOOT_CLASS_MULTIROTOR => "board image needs multirotor",
        BOOT_CLASS_PLANE => "board image needs plane",
        _ => "Oxipilot ready",
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    #[cfg(feature = "bench-rescue")]
    if cfg!(feature = "bench-rescue") {
        bench_rescue::to_bootloader();
    }
    // Interrupts off: the control loop stops with everything else, so no
    // DShot frame goes out (an ESC without frames stops its motor) and
    // nothing feeds the watchdog. It resets the MCU within 50 ms, and a
    // watchdog reset blocks arming until a deliberate restart. Without
    // this a panic in an I/O task left the control loop flying with no
    // RC and no telemetry.
    cortex_m::interrupt::disable();
    // A timer PWM output keeps its duty without the loop: zero it and
    // release the pins (brushed motors have no ESC to stop them).
    platform_embassy::pwm::stop_all();
    loop {
        cortex_m::asm::nop();
    }
}

#[interrupt]
fn TIM6_DAC() {
    pac::TIM6.sr().modify(|w| w.set_uif(false));
    if HANG_TEST.load(Ordering::Relaxed) {
        // Deliberate stall at the highest priority: nothing feeds the
        // watchdog any more, it must reset the MCU within ~50 ms.
        loop {
            cortex_m::asm::nop();
        }
    }
    if SKIP_NEXT.swap(false, Ordering::Relaxed) {
        return;
    }
    let cycles = cortex_m::peripheral::DWT::cycle_count;
    let start = cycles();
    let had_baro;
    // Cycle counts at the section borders, and the step's load flags.
    let mut at = [start; 4];
    let mut flags: u32;
    let now_us = embassy_time::Instant::now().as_micros();
    // SAFETY: only this handler uses CTRL once the timer runs (IsrCell).
    let slot = unsafe { &mut *CTRL.0.get() };
    {
        let Some(c) = slot.as_mut() else { return };
        let t = Timestamp::from_micros(now_us.saturating_sub(c.t0_us));
        // The other image's clock (ADR-0031 P8b): its samples carry this
        // step's time base.
        #[cfg(oxi_shm)]
        hal_words::write_core_time(t.as_micros());
        let mut sample: Option<ImuSample> = None;
        if let Some(imu) = c.imu.as_mut() {
            match imu.read(t) {
                Ok(mut s) => {
                    #[allow(clippy::cast_possible_truncation, reason = "plausible range")]
                    IMU_TEMP_DC.store((s.temp_c * 10.0) as i32, Ordering::Relaxed);
                    #[cfg(oxi_family = "stm32h7")]
                    sensors_h7::count_sample();
                    s.gyro_rps = platform_embassy::board::mount(&c.mount, s.gyro_rps);
                    s.accel_mps2 = platform_embassy::board::mount(&c.mount, s.accel_mps2);
                    sample = Some(s);
                }
                Err(oxi_drivers::DriverError::DataNotReady) => {}
                Err(_) => {
                    let _ = IMU_ERRORS.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        at[0] = cycles();
        let imu = sample.as_slice();
        let n = BARO.published();
        let baro = if n == c.baro_seen {
            None
        } else {
            c.baro_seen = n;
            BARO.latest()
        };
        let mut ups = [core_types::ParamUpdate {
            t,
            id: core_types::ParamId::from_bytes([0; 16]),
            value: core_types::ParamValue::Bool(false),
        }; 4];
        let k = c.param_rx.drain_into(&mut ups);
        for u in &mut ups[..k] {
            u.t = t;
        }
        // As many as the core takes in one step; more wait in the topic.
        let mut cmds = [core_types::StampedCommand {
            t,
            source: core_types::CommandSource::GroundStation,
            command: core_types::Command::Disarm,
        }; core_types::MAX_COMMANDS_PER_STEP];
        let nc = c.cmd_rx.drain_into(&mut cmds);
        for x in &mut cmds[..nc] {
            x.t = t;
        }
        had_baro = baro.is_some();
        let n = battery::SAMPLE.published();
        let bat = if n == c.battery_seen {
            None
        } else {
            c.battery_seen = n;
            battery::SAMPLE.latest().map(|mut s| {
                s.t = t;
                s
            })
        };
        let n = rc::FRAME.published();
        let rc_in = if n == c.rc_seen {
            None
        } else {
            c.rc_seen = n;
            rc::FRAME.latest().map(|mut r| {
                r.t = t;
                r
            })
        };
        #[allow(
            clippy::cast_possible_truncation,
            reason = "wraps after 49 days, test ends first"
        )]
        let now_ms = (now_us / 1000) as u32;
        let n = gnss::FIX.published();
        let fix = if n == c.gnss_seen {
            None
        } else {
            c.gnss_seen = n;
            gnss::FIX.latest()
        };
        let n = mag::SAMPLE.published();
        let compass = if n == c.mag_seen {
            None
        } else {
            c.mag_seen = n;
            mag::SAMPLE.latest()
        };
        // ESC replies decoded since the last step (bidirectional DShot).
        let n = bdshot::SAMPLE.published();
        let rpm = if n == c.rpm_seen {
            None
        } else {
            c.rpm_seen = n;
            bdshot::SAMPLE.latest().map(|mut s| {
                s.t = t;
                s
            })
        };
        let n = GCS_HEARTBEATS.load(Ordering::Relaxed);
        let gcs_heartbeat = n != c.gcs_seen;
        c.gcs_seen = n;
        // A network's result (ADR-0054): one branch with NN_ENABLE 0.
        #[cfg(feature = "nn")]
        let nn_result = c.nn.take(c.ap.params());
        let fence = plans::fence_offered();
        let inputs = Inputs {
            imu,
            baro: baro.as_slice(),
            esc_rpm: rpm.as_slice(),
            battery: bat.as_slice(),
            gnss: fix.as_slice(),
            mag: compass.as_slice(),
            rc: rc_in,
            params: &ups[..k],
            commands: &cmds[..nc],
            // ADR-0018: an ESC link session has (or just had) the pins;
            // ADR-0024: the power co-processor reports charging or USB
            // (waived under the bench profile).
            motor_outputs_held: escid::held(now_ms) || power_hold(),
            // The last full 1 s window averaged at or above 80 %.
            system_overloaded: c.load.overloaded(),
            gcs_heartbeat,
            // A completed mission upload, or the mission loaded at boot
            // (ADR-0057 NP1, `plans.rs`).
            mission: plans::offered(),
            // The fence in force, when it changed (ADR-0057 NP6).
            fence: fence.as_ref().map(plans::FenceOffer::items),
            #[cfg(feature = "nn")]
            nn_result,
            ..Inputs::empty()
        };
        let before = cycles();
        let o = c.ap.step(t, &inputs);
        if inputs.mission.is_some() {
            plans::answered(&o);
        }
        plans::serve(&c.ap);
        let c0 = cycles();
        at[1] = c0.wrapping_sub(before);
        c.log.step(t, &inputs, &o);
        at[2] = cycles().wrapping_sub(c0);
        log::FEED_MAX_US.fetch_max(at[2] / CYCLES_PER_US, Ordering::Relaxed);
        flags = u32::from(had_baro)
            | u32::from(inputs.rc.is_some()) << 1
            | u32::from(nc > 0) << 2
            | u32::from(k > 0) << 3
            | u32::from(o.is_armed()) << 4
            | u32::from(!o.events.is_empty()) << 5;
        notices::scan(&o);
        if let Some(y) = c.yaw_osc.add(o.state.gyro_rps.z) {
            YAW_OSC.store(y, Ordering::Relaxed);
            YAW_OSC_MAX.fetch_max(y, Ordering::Relaxed);
        }
        let before = cycles();
        // While an ESC link session owns the motor pins no DShot frame is
        // sent at all (its masked section would cut a UART bit).
        let esc_owned = escid::after_step(o.is_armed());
        if let (false, Some(m)) = (esc_owned, c.motors.as_mut()) {
            let thr = usize::try_from(c.ap.params().rc.map_thr - 1).unwrap_or(2);
            m.update(
                &o,
                now_ms,
                rc::channel_up(thr),
                c.ap.params(),
                c.ap.battery(),
            );
        }
        at[3] = cycles().wrapping_sub(before);
        // The observation vector out, after the motors (ADR-0054).
        #[cfg(feature = "nn")]
        c.nn.after(&c.ap, &o);
        if o.events
            .iter()
            .any(|(_, e)| !matches!(e, core_types::Event::ActuatorSaturated))
        {
            EVENT_OUTPUTS.publish(o);
        }
        OUTPUTS.publish(o);
        c.since_table = c.since_table.saturating_add(1);
        if k > 0 || c.since_table >= c.table_every {
            flags |= 1 << 6;
            params::TABLE.publish(*c.ap.params());
            c.since_table = 0;
        }
        // Pre-arm answer (B7a): the core's own arm check, read-only, at
        // most every 100 ms and only on a step with room: one that so far
        // took less than half the worst step seen (so this never makes a
        // worst step), or less than half the loop period. The second
        // rule is for a board whose steps all take about the same time
        // (an IMU read over I2C dominates): there the first never held
        // and the vehicle never reported its arm check (Crazyflie,
        // 2026-11-19). The telemetry task reports the answer.
        c.since_prearm = c.since_prearm.saturating_add(1);
        let so_far_us = cycles().wrapping_sub(start) / CYCLES_PER_US;
        if c.since_prearm >= c.prearm_every
            && (so_far_us.saturating_mul(2) < LOOP_MAX_US.load(Ordering::Relaxed)
                || so_far_us.saturating_mul(2) < 1_000_000 / u32::from(loop_hz().max(1)))
        {
            c.since_prearm = 0;
            let low =
                c.ap.battery()
                    .below_warning(core_autopilot::params::battery(c.ap.params()));
            BATTERY_LOW.store(low, Ordering::Relaxed);
            let v = if flags & (1 << 4) != 0 {
                PREARM_ARMED
            } else {
                c.ap.arm_refusal(t)
                    .map_or(PREARM_OK, |r| PREARM_REFUSED | r as u32)
            };
            PREARM.store(v, Ordering::Relaxed);
            PREARM_MS.store(now_ms.max(1), Ordering::Relaxed);
        }
        c.wdg.feed();
    }
    let us = cycles().wrapping_sub(start) / CYCLES_PER_US;
    escid::note_step(us);
    if let Some(c) = slot.as_mut()
        && let Some(p) = c.load.add(us)
    {
        LOAD_PERCENT.store(p, Ordering::Relaxed);
        LOAD_MAX_PERCENT.store(c.load.max_percent(), Ordering::Relaxed);
    }
    LOOP_LAST_US.store(us, Ordering::Relaxed);
    if us > LOOP_MAX_US.fetch_max(us, Ordering::Relaxed) {
        #[allow(clippy::cast_possible_truncation, reason = "seconds since boot")]
        let parts = [
            us,
            (now_us / 1_000_000) as u32,
            at[0].wrapping_sub(start) / CYCLES_PER_US,
            at[1] / CYCLES_PER_US,
            at[2] / CYCLES_PER_US,
            at[3] / CYCLES_PER_US,
            flags,
        ];
        // An index loop (ADR-0026): measured, a `zip` here became a
        // `Zip::next` call once telemetry code used the same adapters.
        let mut k = 0;
        while k < WORST.len() && k < parts.len() {
            WORST[k].store(parts[k], Ordering::Relaxed);
            k += 1;
        }
    }
    if had_baro {
        BARO_STEP_MAX_US.fetch_max(us, Ordering::Relaxed);
    } else {
        PLAIN_STEP_MAX_US.fetch_max(us, Ordering::Relaxed);
    }
    if pac::TIM6.sr().read().uif() {
        // The next period already elapsed during this step: drop it and
        // leave the one after empty, so USB and telemetry keep running
        // and the overrun is visible on the ground station.
        pac::TIM6.sr().modify(|w| w.set_uif(false));
        let _ = OVERRUNS.fetch_add(1, Ordering::Relaxed);
        SKIP_NEXT.store(true, Ordering::Relaxed);
    }
}

/// ESC link tick (ADR-0018): 96 kHz at the top priority, only while an
/// ESC identification session runs (`platform_embassy::onewire`).
#[interrupt]
fn TIM7() {
    platform_embassy::onewire::on_tick();
}

#[embassy_executor::main]
async fn main(_thread: Spawner) {
    #[cfg(feature = "bench-rescue")]
    bench_rescue::early();
    if layout::APP_START != layout::FLASH_ORIGIN {
        // Linked after a bootloader (OxiBoot, or one the board keeps): the
        // vector table is ours to point to, whatever it left in VTOR.
        // SAFETY: a write of the vector table address, before any
        // interrupt is enabled; `FLASH_BASE` is where the linker put it.
        #[allow(clippy::cast_possible_truncation, reason = "32-bit address")]
        unsafe {
            (*cortex_m::peripheral::SCB::PTR)
                .vtor
                .write(FLASH_BASE as u32);
        }
    }
    handover::finish();
    platform_embassy::dfu::check(layout::ROM_LOADER);
    let reset = core_reset(platform_embassy::watchdog::take_reset_cause());
    // Before the watchdog: a pending save erases flash (the CPU stalls).
    #[cfg(oxi_family = "stm32f4")]
    let (table, bench, rid_required) = load_params();
    RESET.store(reset as u8, Ordering::Relaxed);
    let image = platform_embassy::board::load();
    let hse = image.ok().map(|b| b.hse_mhz).filter(|&m| m != NONE);
    // The sleep-mode clock enables are not the bootloader's to choose.
    #[cfg(oxi_family = "stm32h7")]
    platform_embassy::clock::run_in_sleep();
    #[cfg(oxi_dual_core)]
    let p = dual_core::init(clocks(hse, platform_embassy::board::setup().supply));
    #[cfg(not(oxi_dual_core))]
    let p = embassy_stm32::init(clocks(hse));
    // Flash accelerator: embassy-stm32 sets only the wait states. At
    // 168 MHz (5 wait states) code that runs from flash is slower without
    // the prefetch and the instruction and data caches (RM0090 3.5.2):
    // measured on the GEPRC F405, the worst control step fell from 804 to
    // 558 us with them (docs/work-packages.md). Safe for the motor output:
    // the DShot frame's edges wait for absolute cycle-counter times, so its
    // timing no longer depends on code speed (`platform_embassy::dshot`;
    // measured: every edge within a few cycles, accelerator on or off).
    // BC7d: the M7 has no ART accelerator here; its caches are the core's.
    #[cfg(oxi_family = "stm32f4")]
    pac::FLASH.acr().modify(|w| {
        w.set_prften(true);
        w.set_icen(true);
        w.set_dcen(true);
    });
    check_firmware();
    bench::run();
    #[cfg(feature = "plain-bench")]
    plainbench::run();

    // ADR-0033 BC7f: the sensor rails and idle chip selects, before any
    // bus is probed.
    #[cfg(oxi_family = "stm32h7")]
    if let Ok(b) = &image {
        sensors_h7::power_up(b);
    }
    // The H7's store is the board's FRAM (DL306): the parameters load once
    // its bus has its clocks and the rails are on, still before the
    // watchdog and the control loop.
    #[cfg(oxi_family = "stm32h7")]
    let (table, bench, rid_required) = {
        if let Ok(b) = &image {
            store_h7::attach(b);
        }
        load_params()
    };
    let mut boot = BOOT_OK;
    let (imu, rotation) = match &image {
        Ok(b) => match fits_this_firmware(b).and_then(|hz| {
            LOOP_HZ.store(hz, Ordering::Relaxed);
            setup_imu(b)
        }) {
            Ok((imu, r)) => (Some(imu), r),
            Err(code) => {
                boot = code;
                (None, 0)
            }
        },
        Err(_) => {
            boot = BOOT_NO_IMAGE;
            (None, 0)
        }
    };
    if boot == BOOT_OK && hse.is_none() {
        boot = BOOT_NO_HSE;
    }
    BOOT.store(boot, Ordering::Relaxed);
    let baro = match &image {
        Ok(b) => setup_baro(b),
        Err(_) => Err(BARO_NOT_IN_IMAGE),
    };
    let compass = image.as_ref().ok().and_then(mag::setup);
    let assignment = image
        .as_ref()
        .ok()
        .map(|b| ports::assign(b, &table))
        .unwrap_or_default();
    // Out of line: the control state (the output stage, the core and its
    // config, about 13 KB) is built in this call's frame, which is gone
    // before the executors start. Inline, every temporary stayed in
    // `main`'s poll frame, which thread mode keeps for good under every
    // interrupt (AO3 bench: the stack ran into .bss and USB never came up).
    let (t0_us, loop_hz) = install_ctrl(
        image.as_ref().ok(),
        &table,
        reset,
        bench,
        rid_required,
        imu,
        rotation,
    );
    start_loop_timer(loop_hz);

    // Every I/O task runs on an executor above thread mode; thread mode is
    // left to the flight log writer, whose flash waits then hold up only
    // the log (ADR-0013). Priority 0x70: below USB (0x60) and the control
    // loop (0x10). Which tasks go where is the generated placement.
    // SAFETY: `IO_SWI` is an interrupt the MCU file lists as free (its
    // peripheral's driver takes no interrupt); it serves only as the
    // executor's software interrupt.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        cp.NVIC.set_priority(IO_SWI, 0x70);
    }
    let io = IO_EXECUTOR.start(IO_SWI);
    let led = image.as_ref().ok().and_then(led::Led::from_image);
    let bat = image.as_ref().ok().and_then(battery::setup);
    let osd_chip = image.as_ref().ok().and_then(osd::setup);
    io.spawn(
        io_main(
            UsbPeri {
                otg: p.USB_OTG_FS,
                dp: p.PA12,
                dm: p.PA11,
            },
            assignment,
            baro,
            compass,
            t0_us,
            (led, bat, osd_chip),
        )
        .unwrap(),
    );
    // The neural-network executor (ADR-0054 section 8), in an NN-capable
    // image: below the I/O executor (0x70) and above thread mode, so the
    // control loop, USB and every I/O task preempt a network.
    #[cfg(feature = "nn")]
    {
        // SAFETY: `NN_SWI` is an interrupt the MCU file lists as free (its
        // peripheral's driver takes no interrupt); it serves only as the
        // executor's software interrupt.
        unsafe {
            let mut cp = cortex_m::Peripherals::steal();
            cp.NVIC.set_priority(NN_SWI, 0x80);
        }
        let nn_exec = NN_EXECUTOR.start(NN_SWI);
        macro_rules! start {
            (nn) => {
                nn_exec.spawn(nn::runner().unwrap())
            };
        }
        nn_spawns!(start);
    }
    // ADR-0042 OB3 (DL132): the start went through (clocks, board image,
    // parameters, the control loop running, the I/O executor started), so
    // OxiBoot's trial mark is cleared; three starts in a row that never
    // got here keep the board in OxiBoot instead.
    if layout::STARTER == Starter::OxiBoot {
        let _ = platform_embassy::boot_request::confirm();
    }
    // Thread mode's tasks, by their tasks.toml names.
    macro_rules! start {
        (log_writer) => {
            log::run(image.ok()).await
        };
    }
    thread_spawns!(start);
    thread_root!(start)
}

// The I/O executor and its software interrupt's handler (generated).
include!(concat!(env!("OUT_DIR"), "/executors.rs"));

// `Message` is used through `encode`'s bound.
#[allow(dead_code)]
fn _uses(_: &dyn Fn() -> u32) {}
const _: fn() = || {
    fn is_msg<M: Message>() {}
    is_msg::<Heartbeat>();
};
