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
mod escid;
mod gnss;
mod handover;
mod led;
mod log;
mod mag;
#[cfg(oxi_family = "stm32h7")]
mod mag_spi;
mod motors;
mod notices;
mod osd;
mod params;
#[cfg(feature = "plain-bench")]
mod plainbench;
mod ports;
mod rc;
#[cfg(oxi_family = "stm32h7")]
mod sensors_h7;
#[cfg(oxi_family = "stm32h7")]
mod store_h7;
mod syslink;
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
use oxi_drivers::usb::{OutState, OutWatch};
use oxi_drivers::{Baro, BaroDevice, Imu, ImuDevice};
use oxi_hal::Watchdog as _;
use oxi_log::download::{Reply, Request};
use oxi_mavlink::{
    Attitude, CommandAck, CommandLong, Data90, Endpoint, Frame, Heartbeat, LogData, LogEntry,
    LogRequestData, LogRequestEnd, LogRequestList, MAX_FRAME_LEN, ManualControl, Message,
    ParamRequestList, ParamRequestRead, ParamSet, Parser, SetMode, StatusText, SysStatus, Text50,
    cmd, custom_mode, encode, mode_flag, result, severity, state,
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
/// driver `sensors_h7` chose.
#[cfg(oxi_family = "stm32f4")]
type BaroStart = BaroProbe;
#[cfg(oxi_family = "stm32h7")]
type BaroStart = BaroDev;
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
const _: () =
    assert!(layout::APP_START >= layout::SLOT_A && layout::APP_START - layout::SLOT_A <= 0x400);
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
        _ => "Oxipilot ready",
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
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

/// Whether the board image fits this build: the same application offset
/// as the link address (`board.app_offset`, `OXI_BOARD` at build time) and
/// a loop rate this firmware runs (`oxi_board::load::loop_rate`); gives
/// that rate.
fn fits_this_firmware(b: &BoardImage) -> Result<u16, u8> {
    if usize::try_from(b.app_offset).ok() != Some(layout::APP_OFFSET) {
        Err(BOOT_APP_OFFSET)
    } else {
        oxi_board::load::loop_rate(b.loop_hz).ok_or(BOOT_LOOP_RATE)
    }
}

/// 168 MHz from the crystal named by the board image (1 MHz PLL input);
/// internal 16 MHz oscillator if there is none.
#[cfg(oxi_family = "stm32f4")]
fn clocks(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    let (src, prediv) = match hse_mhz {
        Some(m @ 4..=26) => {
            c.rcc.hse = Some(Hse {
                freq: Hertz(u32::from(m) * 1_000_000),
                mode: HseMode::Oscillator,
            });
            (PllSource::HSE, m)
        }
        _ => (PllSource::HSI, 16),
    };
    c.rcc.pll_src = src;
    c.rcc.pll = Some(Pll {
        prediv: PllPreDiv::from_bits(prediv),
        mul: PllMul::MUL336,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV7),
        divr: None,
    });
    c.rcc.ahb_pre = AHBPrescaler::DIV1;
    c.rcc.apb1_pre = APBPrescaler::DIV4;
    c.rcc.apb2_pre = APBPrescaler::DIV2;
    c.rcc.sys = Sysclk::PLL1_P;
    c
}

/// The H7 clock tree from the MCU table's `[clock]` (ADR-0033 BC7d) and
/// the board image's crystal.
#[cfg(oxi_family = "stm32h7")]
fn clocks(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    platform_embassy::clock::config(hse_mhz)
}

/// Creates and initialises the IMU named by the image, on the bus kind the
/// image gives it: SPI with its chip select, or I2C at its address. An I2C
/// IMU is read from the control loop (ADR-0024 D8), so its bus is marked as
/// shared with the loop interrupt: the barometer or compass on the same bus
/// then hold the loop off during their transactions instead of cutting into
/// a sample read.
#[cfg(oxi_family = "stm32f4")]
fn setup_imu(b: &BoardImage) -> Result<(ImuDev, u8), u8> {
    let s = b
        .sensors()
        .find(|s| s.family.as_str() == "imu")
        .ok_or(BOOT_NO_IMU)?;
    let bus = b.bus_of(s).ok_or(BOOT_IMU_BUS)?;
    let handle = match bus.kind {
        BusKind::I2c => {
            let i2c = I2cBus::init(bus).map_err(|_| BOOT_IMU_BUS)?;
            platform_embassy::i2c::share_with_interrupt(
                bus.instance,
                cortex_m::interrupt::InterruptNumber::number(pac::Interrupt::TIM6_DAC),
            );
            BusHandle::I2c(i2c, s.addr)
        }
        _ => {
            let spi = SpiBus::init(bus).map_err(|_| BOOT_IMU_BUS)?;
            let cs = Pin::from_code(s.cs).ok_or(BOOT_IMU_BUS)?;
            BusHandle::Spi(spi.device(cs))
        }
    };
    let mut imu =
        ImuDev::create(s.driver.as_str(), handle, SensorId(0)).map_err(|_| BOOT_IMU_DRIVER)?;
    imu.init().map_err(|e| {
        // What the driver saw, for the status line (kind, register or
        // expected value, value read).
        let d = match e {
            oxi_drivers::DriverError::WhoAmI { expected, got } => {
                1 << 16 | u32::from(expected) << 8 | u32::from(got)
            }
            oxi_drivers::DriverError::ConfigNotKept { reg, got } => {
                2 << 16 | u32::from(reg) << 8 | u32::from(got)
            }
            _ => 3 << 16,
        };
        IMU_INIT_DETAIL.store(d, Ordering::Relaxed);
        BOOT_IMU_INIT
    })?;
    Ok((imu, s.rotation))
}

/// The image's barometer bus and the chips that may sit there: the board
/// file's `type`, then its `alternatives` (a maker that ships different
/// chips by batch, ADR-0047 DM2).
#[cfg(oxi_family = "stm32f4")]
pub(crate) struct BaroProbe {
    bus: I2cBus,
    addr: u8,
    candidates: [oxi_board::image::Name; 1 + oxi_board::image::MAX_ALTERNATIVES],
}

/// The image's barometer bus and candidates (probed by the I/O task: the
/// chip may still be booting).
#[cfg(oxi_family = "stm32f4")]
fn setup_baro(b: &BoardImage) -> Result<BaroProbe, u8> {
    let index = b
        .sensors
        .iter()
        .position(|s| s.is_some_and(|s| s.family.as_str() == "baro"))
        .ok_or(BARO_NOT_IN_IMAGE)?;
    let s = b.sensors[index].ok_or(BARO_NOT_IN_IMAGE)?;
    let bus = b.bus_of(&s).ok_or(BARO_NO_BUS)?;
    BARO_BUS.store(bus.instance, Ordering::Relaxed);
    let i2c = I2cBus::init(bus).map_err(|e| match e {
        platform_embassy::i2c::I2cSetupError::BadInstance => BARO_BAD_INSTANCE,
        platform_embassy::i2c::I2cSetupError::MissingPin => BARO_BAD_PIN,
    })?;
    let mut candidates =
        [oxi_board::image::Name::default(); 1 + oxi_board::image::MAX_ALTERNATIVES];
    candidates[0] = s.driver;
    let setup = platform_embassy::board::setup();
    if let Some(a) = u8::try_from(index)
        .ok()
        .and_then(|i| setup.alternatives_of(i))
    {
        for (c, d) in candidates[1..].iter_mut().zip(a.drivers) {
            *c = d;
        }
    }
    if !candidates
        .iter()
        .any(|c| BaroDev::IDS.contains(&c.as_str()))
    {
        return Err(BARO_NO_DRIVER);
    }
    Ok(BaroProbe {
        bus: i2c,
        addr: s.addr,
        candidates,
    })
}

/// Probes the candidates every 100 ms until one answers by its chip id.
#[cfg(oxi_family = "stm32f4")]
async fn start_baro(p: BaroProbe) -> BaroDev {
    let names: [&str; 1 + oxi_board::image::MAX_ALTERNATIVES] =
        core::array::from_fn(|i| p.candidates[i].as_str());
    let mut bus = BusHandle::I2c(p.bus, p.addr);
    loop {
        match oxi_drivers::baro::probe(bus, &names, SensorId(0)) {
            Ok(d) => return d,
            Err(b) => bus = b,
        }
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        BARO_STATE.store(BARO_PROBING, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
}

/// `init` every 100 ms until the chip answers.
#[cfg(oxi_family = "stm32h7")]
async fn start_baro(mut dev: BaroDev) -> BaroDev {
    while dev.init().is_err() {
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
    dev
}

/// Barometer I/O (ADR-0002: I/O is async, the control loop is not): find
/// the chip, then a sample every 31 ms (32 Hz chip rate) to the control
/// loop. A bus error is counted and the read retried.
#[embassy_executor::task]
async fn baro_task(start: BaroStart, t0_us: u64) -> ! {
    let mut dev = start_baro(start).await;
    let chip = BaroDev::IDS
        .iter()
        .position(|&i| i == dev.id())
        .map_or(0, |i| i + 1);
    BARO_CHIP.store(u8::try_from(chip).unwrap_or(0), Ordering::Relaxed);
    BARO_STATE.store(BARO_RUNNING, Ordering::Relaxed);
    loop {
        embassy_time::Timer::after_millis(31).await;
        let now = embassy_time::Instant::now().as_micros();
        let t = Timestamp::from_micros(now.saturating_sub(t0_us));
        match dev.read(t) {
            Ok(s) => BARO.publish(s),
            Err(oxi_drivers::DriverError::DataNotReady) => {}
            Err(_) => {
                let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

fn baro_status() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let errs = BARO_ERRORS.load(Ordering::Relaxed);
    let _ = match (BARO_STATE.load(Ordering::Relaxed), BARO.latest()) {
        (BARO_RUNNING, Some(s)) => {
            // Integers only: float formatting would cost ~10 KB of flash.
            #[allow(clippy::cast_possible_truncation, reason = "plausible ranges")]
            let (pa, dc) = (s.pressure_pa as i32, (s.temp_c * 10.0) as i32);
            let it = IMU_TEMP_DC.load(Ordering::Relaxed);
            let why = IMU_INIT_DETAIL.load(Ordering::Relaxed);
            if why != 0 {
                let (a, b) = ((why >> 8) & 0xFF, why & 0xFF);
                match why >> 16 {
                    1 => write!(t, "baro {pa} Pa; imu id want {a:#04x} got {b:#04x}"),
                    2 => write!(t, "baro {pa} Pa; imu reg {a:#04x} reads {b:#04x}"),
                    _ => write!(t, "baro {pa} Pa; imu bus error at init"),
                }
            } else if it == i32::MIN {
                write!(t, "baro {pa} Pa; imu: no sample yet")
            } else {
                let chip = usize::from(BARO_CHIP.load(Ordering::Relaxed))
                    .checked_sub(1)
                    .and_then(|i| BaroDev::IDS.get(i))
                    .copied()
                    .unwrap_or("?");
                write!(
                    t,
                    "baro {chip} {pa} Pa {}{}.{} C imu {}{}.{} C err {errs}",
                    if dc < 0 { "-" } else { "" },
                    (dc / 10).abs(),
                    (dc % 10).abs(),
                    if it < 0 { "-" } else { "" },
                    (it / 10).abs(),
                    (it % 10).abs()
                )
            }
        }
        (BARO_STARTING | BARO_RUNNING, _) => write!(t, "baro: starting, err {errs}"),
        (BARO_PROBING, _) => write!(
            t,
            "baro i2c{}: no barometer answers, probe {errs}",
            BARO_BUS.load(Ordering::Relaxed)
        ),
        (code, _) => write!(
            t,
            "baro: {}",
            match code {
                BARO_NOT_IN_IMAGE => "not in board image",
                BARO_NO_BUS => "its bus is not in the image",
                BARO_BAD_INSTANCE => "bus is not i2c1..3",
                BARO_BAD_PIN => "bus pin invalid",
                BARO_NO_DRIVER => "driver not in this firmware",
                _ => "none",
            }
        ),
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// TIM6 update interrupt at `loop_hz` ([`LOOP_HZ`]; APB1 timer clock
/// 84 MHz, prescaled to 1 MHz: the reload is the period in microseconds).
fn start_loop_timer(loop_hz: u16) {
    #[cfg(oxi_family = "stm32f4")]
    pac::RCC.apb1enr().modify(|w| w.set_tim6en(true));
    // The H7: TIM6's clock bit and kernel clock from the MCU table.
    #[cfg(oxi_family = "stm32h7")]
    let psc = platform_embassy::clock::timer_1mhz(6).unwrap_or(0);
    let t = pac::TIM6;
    #[cfg(oxi_family = "stm32f4")]
    t.psc().write_value(83); // 1 MHz
    #[cfg(oxi_family = "stm32h7")]
    t.psc().write_value(psc); // 1 MHz
    let period_us = 1_000_000 / u32::from(loop_hz.max(1));
    #[allow(
        clippy::cast_possible_truncation,
        reason = "a supported rate: at most 65536 us"
    )]
    let arr = period_us.saturating_sub(1).min(0xFFFF) as u16;
    t.arr().write(|w| w.set_arr(arr)); // 999 at 1 kHz, 1999 at 500 Hz
    t.dier().modify(|w| w.set_uie(true));
    t.cr1().modify(|w| w.set_cen(true));
    // SAFETY: core peripherals are configured once here, before the
    // handler can run. The control loop gets the highest priority
    // (ADR-0002); USB is lowered below it so it can never delay a step.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        // The M7: I-cache on, the DWT unlocked before its counter starts.
        #[cfg(oxi_family = "stm32h7")]
        platform_embassy::memory::init(&mut cp.SCB);
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
        cp.NVIC.set_priority(pac::Interrupt::TIM6_DAC, 0x10);
        cp.NVIC.set_priority(pac::Interrupt::OTG_FS, 0x60);
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM6_DAC);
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
            ..Inputs::empty()
        };
        let before = cycles();
        let o = c.ap.step(t, &inputs);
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
    platform_embassy::dfu::check();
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
            p.USB_OTG_FS,
            p.PA12,
            p.PA11,
            assignment,
            baro,
            compass,
            t0_us,
            (led, bat, osd_chip),
        )
        .unwrap(),
    );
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

/// Builds the control state (the output stage, the core with its config,
/// the log feed) and puts it in [`CTRL`], before the loop timer starts.
/// Returns the step clock's start and the loop rate. Out of line
/// (`#[inline(never)]`) so its temporaries, about 13 KB, never sit in
/// `main`'s poll frame, which stays on the stack under every interrupt.
#[inline(never)]
#[allow(
    clippy::too_many_arguments,
    reason = "the boot state main has at this point"
)]
fn install_ctrl(
    image: Option<&BoardImage>,
    table: &core_autopilot::params::Params,
    reset: ResetCause,
    bench: bool,
    rid_required: bool,
    imu: Option<ImuDev>,
    rotation: u8,
) -> (u64, u16) {
    let motors = image.and_then(|b| motors::Motors::from_image(b, table));
    MOTOR_COUNT.store(
        motors
            .as_ref()
            .map_or(0, |m| u8::try_from(m.len()).unwrap_or(u8::MAX)),
        Ordering::Relaxed,
    );
    let loop_hz = loop_hz();
    let config = Config {
        loop_rate_hz: f32::from(loop_hz),
        reset_cause: reset,
        params: *table,
        // The frame the user chose (ADR-0016) and the rotors' spin the board
        // file states (ADR-0030): all the control path takes of a vehicle.
        // The core learns the hover thrust in flight
        // (`Autopilot::hover_thrust`).
        vehicle: core_vehicle::Vehicle::Multirotor(core_autopilot::params::vehicle(
            table,
            image.is_some_and(|b| b.spin_reversed),
        )),
        board_outputs: MOTOR_COUNT.load(Ordering::Relaxed),
        board_functions: image.map_or(
            core_autopilot::params::NO_BOARD_FUNCTIONS,
            motors::board_functions,
        ),
        platform_fault: platform_fault(),
        compliance: if bench {
            core_types::ComplianceConfig::bench()
        } else if !rid_required {
            core_types::ComplianceConfig::without_remote_id()
        } else {
            core_types::ComplianceConfig::regulated()
        },
        ..Config::multirotor_default()
    };
    // ADR-0028: where the log goes and in which mode, among what the board
    // offers; a refused or lowered choice is said at every connection.
    let choice = log::choose(image, table.system.log_dest, table.system.log_mode);
    // The header says the mode the log really has (replay trusts it).
    let mut header_params = config.params;
    let _ = core_autopilot::params::Table::set(
        &mut header_params,
        &core_types::ParamId::from_name("LOG_MODE"),
        core_types::ParamValue::I32(i32::from(choice.mode)),
        false,
    );
    let feed = log::Feed::new(
        &oxi_log::LogHeader {
            loop_rate_hz: config.loop_rate_hz,
            rng_seed: config.rng_seed,
            vehicle: config.vehicle,
            compliance: config.compliance,
            params: header_params,
            reset_cause: config.reset_cause,
            board_outputs: config.board_outputs,
            board_functions: config.board_functions,
            platform_fault: config.platform_fault,
        },
        log::Mode::from_param(i32::from(choice.mode)),
        loop_hz,
        // The bench timing test (ADR-0028): under the bench profile the
        // USB stream carries the armed pace while disarmed. Not to the
        // flash, whose ring the pacing protects (ADR-0013 amendment).
        bench && log::stream_selected_by(&choice),
    );
    let table_every = u16::try_from(steps_in_ms(250, loop_hz)).unwrap_or(u16::MAX);
    params::TABLE.publish(*table);
    let t0_us = embassy_time::Instant::now().as_micros();
    // Written in place (no named copy of the whole state on the stack).
    // SAFETY: the timer (the only other user) is not running yet.
    let slot = unsafe { &mut *CTRL.0.get() };
    *slot = Some(Ctrl {
        ap: Autopilot::new(config),
        log: feed,
        imu,
        mount: oxi_board::mounting::Mounting::new(rotation, &params::board_mounting(table)),
        t0_us,
        wdg: Iwdg::start(),
        motors,
        baro_seen: 0,
        rc_seen: 0,
        battery_seen: 0,
        gnss_seen: 0,
        mag_seen: 0,
        rpm_seen: 0,
        gcs_seen: 0,
        param_rx: params::CHANGES.subscribe(),
        cmd_rx: COMMANDS.subscribe(),
        since_table: table_every,
        table_every,
        since_prearm: 0,
        prearm_every: u16::try_from(steps_in_ms(100, loop_hz)).unwrap_or(u16::MAX),
        load: LoadWindow::for_rate(loop_hz),
        yaw_osc: YawOsc::new(loop_hz),
    });
    // The DShot drivers, in place in the control state.
    if let (Some(c), Some(b)) = (slot.as_ref(), image)
        && let Some(m) = c.motors.as_ref()
    {
        m.start_dshot(b, table);
    }
    (t0_us, loop_hz)
}

/// The I/O executor's root: starts every I/O task the generated placement
/// puts there (`io_spawns!`, in `tasks.toml` order), then runs its root
/// (`io_root!`, MAVLink over USB). Only `Send` values cross into it
/// (peripheral singletons, the board image, the baro driver); the USB stack
/// is built here, inside the executor that runs it. Each task's start code
/// is its arm of `start!`; whether it starts is decided here at boot, from
/// the board image (ADR-0008).
#[embassy_executor::task]
async fn io_main(
    usb_otg: embassy_stm32::Peri<'static, peripherals::USB_OTG_FS>,
    dp: embassy_stm32::Peri<'static, peripherals::PA12>,
    dm: embassy_stm32::Peri<'static, peripherals::PA11>,
    ports: ports::Assignment,
    baro: Result<BaroStart, u8>,
    compass: Option<mag::MagSetup>,
    t0_us: u64,
    extras: (
        Option<led::Led>,
        Option<battery::Monitor>,
        Option<osd::Setup>,
    ),
) -> ! {
    let (led, bat, osd_chip) = extras;
    // SAFETY: awaited in an Embassy task on the I/O executor (the case the
    // API exists for); the spawner stays on that executor.
    let spawner = unsafe { Spawner::for_current_executor() }.await;

    // USB CDC (MCU-fixed pins PA12/PA11, not board-specific).
    static EP_OUT: StaticCell<[u8; 256]> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<State> = StaticCell::new();
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = usb::Driver::new_fs(usb_otg, Irqs, dp, dm, EP_OUT.init([0; 256]), usb_cfg);
    let mut dev_cfg = embassy_usb::Config::new(0x1209, 0x0001);
    dev_cfg.manufacturer = Some("Oxipilot");
    dev_cfg.product = Some("Oxipilot FC");
    dev_cfg.serial_number = Some("0001");
    let mut builder = embassy_usb::Builder::new(
        driver,
        dev_cfg,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let class = CdcAcmClass::new(
        &mut builder,
        CDC_STATE.init(State::new()),
        USB_PACKET as u16,
    );
    static RESET_HOOK: StaticCell<UsbResetHook> = StaticCell::new();
    builder.handler(RESET_HOOK.init(UsbResetHook));
    let usb = builder.build();
    // `usb` is started by `mavlink_usb` (tasks.toml): the device first.
    spawner.spawn(usb_task(usb).unwrap());

    // The start code of each I/O task, by its tasks.toml name.
    macro_rules! start {
        (log_encoder) => {
            spawner.spawn(log::encoder().unwrap())
        };
        (escid) => {
            spawner.spawn(escid::task().unwrap())
        };
        (hover_save) => {
            spawner.spawn(params::hover_save_task().unwrap())
        };
        (bdshot) => {
            if bdshot::running() {
                spawner.spawn(bdshot::task().unwrap());
            }
        };
        (led) => {
            if let Some(l) = led {
                spawner.spawn(led::task(l).unwrap());
            }
        };
        (battery) => {
            if let Some(b) = bat {
                spawner.spawn(battery::task(b).unwrap());
            }
        };
        (osd) => {
            if let Some(o) = osd_chip {
                spawner.spawn(osd::task(o).unwrap());
            }
        };
        (rc) => {
            if let Some((u, rx)) = ports.rc.as_ref().and_then(rc::setup) {
                spawner.spawn(rc::task(u, rx).unwrap());
            }
        };
        (vtx) => {
            if let Some((u, f)) = ports.vtx.as_ref() {
                let tramp = *f == oxi_board::ports::UartFunction::Tramp;
                if let Some((u, rx)) = vtx::setup(u, tramp) {
                    spawner.spawn(vtx::task(u, rx, tramp).unwrap());
                }
            }
        };
        (gnss) => {
            if let Some((u, rx)) = ports.gnss.as_ref().and_then(gnss::setup) {
                spawner.spawn(gnss::task(u, rx, t0_us).unwrap());
            }
        };
        // Only in a build whose board file gives a port the traffic role.
        (adsb) => {
            #[cfg(oxi_traffic)]
            if let Some((u, rx)) = ports.traffic.as_ref().and_then(adsb::setup) {
                spawner.spawn(adsb::task(u, rx).unwrap());
            }
        };
        (mag) => {
            if let Some(m) = compass {
                spawner.spawn(mag::task(m, t0_us).unwrap());
            }
        };
        (baro) => {
            match baro {
                Ok(b) => {
                    BARO_STATE.store(BARO_STARTING, Ordering::Relaxed);
                    spawner.spawn(baro_task(b, t0_us).unwrap());
                }
                Err(code) => BARO_STATE.store(code, Ordering::Relaxed),
            }
        };
        // `radio_link` is started by `syslink` (tasks.toml).
        (syslink) => {
            if let Some(port) = ports.syslink.as_ref().and_then(syslink::setup) {
                spawner.spawn(syslink::task(port).unwrap());
                spawner.spawn(radio_link().unwrap());
            }
        };
        // `usb_rx` is started here too (tasks.toml): it owns the receive
        // half of the class, the link the send half.
        (mavlink_usb) => {{
            let (tx, rx) = class.split();
            spawner.spawn(usb_rx(rx).unwrap());
            mavlink_link(Transport::Usb(tx)).await
        }};
    }
    io_spawns!(start);
    io_root!(start)
}

/// MAVLink over the syslink co-processor's radio (ADR-0024 D4).
#[embassy_executor::task]
async fn radio_link() -> ! {
    mavlink_link(Transport::Radio(syslink::Tunnel)).await
}

// The I/O executor and its software interrupt's handler (generated).
include!(concat!(env!("OUT_DIR"), "/executors.rs"));

#[embassy_executor::task]
async fn usb_task(
    mut dev: embassy_usb::UsbDevice<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    dev.run().await
}

const VEHICLE: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

/// Downlink queue fill, bytes, under which the radio link has capacity to
/// spare for attitude: less than one tunnel piece waiting.
const RADIO_SPARE_BELOW: usize = 18;

/// MAVLink on a [`Transport`]: heartbeat 1 Hz, attitude 25 Hz, boot status
/// 1 Hz, reboot-to-bootloader command. On the radio the pace fits its few
/// hundred bytes a second (ADR-0024 §4): attitude at a third of the rate
/// at most and only into spare capacity,
/// no RC, servo or GPS streams, no log download; and `MANUAL_CONTROL` from
/// either transport becomes the virtual sticks of a board without a
/// receiver (`rc::virtual_sticks`).
async fn mavlink_link(mut class: Transport) -> ! {
    let mut seq: u8 = 0;
    let mut parser = Parser::new();
    let mut rx = [0u8; USB_PACKET];
    // When the last byte came in, ms: a frame left half-received this long
    // can no longer be completed (see `STALE_FRAME_MS`).
    let mut last_rx_ms: u64 = 0;
    // Diagnostic lines still to send after a USB receive event (re-arm,
    // read error, stale cut), and the event count they answer.
    let mut usb_show: u8 = 0;
    let mut usb_events_seen = USB_RX.events();
    let radio = class.is_radio();
    // The log stream (ADR-0028) only ever on USB: the radio carries a few
    // hundred bytes a second.
    let stream = !radio && log::stream_selected();
    let mut tx = log::StreamTx::new();
    loop {
        class.wait_connection().await;
        let mut tick: u32 = 0;
        // ADS-B traffic for this connection: reports from now on only.
        #[cfg(oxi_traffic)]
        let mut traffic = adsb::Forward::new();
        let mut imu_errors_seen = IMU_ERRORS.load(Ordering::Relaxed);
        if stream {
            // A host (again): the stream starts over at the header, so a
            // capture started now decodes.
            tx.restart();
        }
        // A refused or lowered log choice (ADR-0028), once per connection.
        for k in 0..2 {
            let mut t = TextBuf { b: [0; 50], n: 0 };
            if log::choice_warning(k, &mut t) {
                let st = StatusText {
                    severity: severity::WARNING,
                    text: Text50(t.b),
                };
                let mut b = [0u8; MAX_FRAME_LEN];
                let n = encode(&st, seq, VEHICLE, &mut b);
                seq = seq.wrapping_add(1);
                let _ = write(&mut class, &b[..n]).await;
            }
        }
        let mut next_tick = embassy_time::Instant::now();
        loop {
            // With the stream the loop turns every few milliseconds to
            // send it; the telemetry keeps its 40 ms pace by the clock.
            let now = embassy_time::Instant::now();
            let due = !stream || now >= next_tick;
            if due && stream {
                next_tick = if now > next_tick + TELEMETRY_TICK {
                    now + TELEMETRY_TICK
                } else {
                    next_tick + TELEMETRY_TICK
                };
            }
            // One slot per stream (0 attitude, 1 heartbeat, 2 text, 3 RC,
            // 4 servo, 5 GPS, 6 SYS_STATUS, 7 height, 8 ESC status), so no
            // stream overwrites another on a tick they share.
            let mut frames: [Option<[u8; MAX_FRAME_LEN]>; 9] = [None; 9];
            let mut lens = [0usize; 9];
            #[cfg(oxi_traffic)]
            let traffic_due = due && tick % if radio { 25 } else { 5 } == 1;
            if due {
                // On the radio the attitude only fills what the link has to
                // spare: at most a third of the rate, and only while the
                // downlink queue is nearly empty (Bluetooth carried about
                // 470 B/s on the first Crazyflie run, less than the streams).
                let o = OUTPUTS.latest().filter(|_| {
                    !radio
                        // A guaranteed share (2.5 Hz), so the ground always
                        // sees the attitude: at 15 packets a second down
                        // the filler never found room (Bluetooth,
                        // 2026-11-19: one ATTITUDE in a whole session).
                        || tick % 10 == 1
                        || (tick.is_multiple_of(3) && syslink::backlog() < RADIO_SPARE_BELOW)
                });
                let mut add =
                    |k: usize, m: &dyn Fn(&mut [u8; MAX_FRAME_LEN], u8) -> usize, seq: &mut u8| {
                        let mut b = [0u8; MAX_FRAME_LEN];
                        lens[k] = m(&mut b, *seq);
                        *seq = seq.wrapping_add(1);
                        frames[k] = Some(b);
                    };
                if let Some(o) = o {
                    add(0, &|b, s| encode(&attitude(&o), s, VEHICLE, b), &mut seq);
                }
                if !radio && tick.is_multiple_of(3) {
                    let rc = rc::channels_message();
                    add(3, &|b, s| encode(&rc, s, VEHICLE, b), &mut seq);
                }
                if !radio && tick % 3 == 1 {
                    let so = motors::output_message();
                    add(4, &|b, s| encode(&so, s, VEHICLE, b), &mut seq);
                }
                if !radio
                    && tick % 5 == 3
                    && let Some(e) = bdshot::status_message()
                {
                    // ESC_STATUS at 5 Hz while bidirectional DShot replies run
                    // (motor rpm, ADR-0025).
                    add(8, &|b, s| encode(&e, s, VEHICLE, b), &mut seq);
                }
                if !radio
                    && tick % 5 == 2
                    && let Some(g) = gnss::raw_message()
                {
                    // GPS_RAW_INT at 5 Hz while a GPS port runs.
                    add(5, &|b, s| encode(&g, s, VEHICLE, b), &mut seq);
                }
                if tick.is_multiple_of(25) {
                    let hb = heartbeat();
                    add(1, &|b, s| encode(&hb, s, VEHICLE, b), &mut seq);
                }
                if tick % 25 == 12 {
                    // Battery voltage (B1), 1 Hz; no current sensor read yet.
                    // B7a: the sensor, estimate and pre-arm bits and the load.
                    // Its own slot: tick 12 is also a GPS_RAW_INT tick.
                    let st = sys_status(&mut imu_errors_seen);
                    add(6, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                }
                if tick % if radio { 20 } else { 5 } == 4
                    && let Some(h) = height_message()
                {
                    // The estimator's height, 5 Hz on USB and 1.25 Hz on
                    // the radio (the attitude's guaranteed share comes out
                    // of it there), only while the height estimate is
                    // valid (40 B a frame).
                    add(7, &|b, s| encode(&h, s, VEHICLE, b), &mut seq);
                }
                if let Some(st) = notices::take() {
                    // An arm refusal or a mode change at once, not in the 1 Hz
                    // rotation; only the rotation's text slot gives way, never
                    // the heartbeat.
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if let Some((text, warn)) = escid::take_notice() {
                    // ESC identification results, one per ESC (ADR-0018).
                    let st = StatusText {
                        severity: if warn {
                            severity::WARNING
                        } else {
                            severity::INFO
                        },
                        text: Text50(text),
                    };
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if tick % 50 == 30
                    && let Some(code) = prearm_refusal()
                {
                    // B7a: every 2 s, between the rotation's lines, while
                    // disarmed and an arm request would be refused.
                    let st = notices::prearm_text(code);
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if !radio && tick % 25 == 18 && (usb_show > 0 || tick % 375 == 18) {
                    // The USB receive lines (bench 2026-11-21), one a second
                    // between the rotation's: all of them after a receive
                    // event, and every 15 s.
                    if usb_show == 0 {
                        usb_show = USB_LINES;
                    }
                    let st = usb_rx_text(USB_LINES - usb_show);
                    usb_show -= 1;
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                } else if tick.is_multiple_of(25) {
                    // Rotate the boot status, the loop timing and the baro.
                    // While the bench profile is on, every other message says
                    // so and the rotation runs at half speed, so every slot is
                    // still sent (odd seconds used to replace slots 1, 3, 5).
                    let second = tick / 25;
                    // The same holds while Remote ID is not required (ADR-0039).
                    let no_rid = NO_RID.load(Ordering::Relaxed);
                    let bench = BENCH.load(Ordering::Relaxed) || no_rid;
                    let bench_warning = bench && second % 2 == 1;
                    // One more slot while a syslink port runs, one while
                    // bidirectional DShot is asked for (`MOT_BIDIR` 1), one for
                    // the output timer groups and one on a board with an OSD
                    // chip, in that order after slot 19.
                    let sys = syslink::running();
                    let bd = bdshot::requested();
                    let og = motors::has_groups();
                    let osd_on = osd::present();
                    let slots =
                        20 + u32::from(sys) + u32::from(bd) + u32::from(og) + u32::from(osd_on);
                    // The ADS-B line, once a receiver was heard (a silent
                    // port says nothing).
                    #[cfg(oxi_traffic)]
                    let traffic_slot = adsb::heard().then_some(slots);
                    #[cfg(oxi_traffic)]
                    let slots = slots + u32::from(traffic_slot.is_some());
                    // The H7: the sensor bring-up lines (ADR-0033 BC7f).
                    #[cfg(oxi_family = "stm32h7")]
                    let h7_first = slots;
                    #[cfg(oxi_family = "stm32h7")]
                    let slots = slots + sensors_h7::LINES;
                    // Feature `plain-bench`: the bus lane costs, last.
                    #[cfg(feature = "plain-bench")]
                    let slots = slots + plainbench::LINES;
                    let turn = if bench { second / 2 } else { second };
                    let slot = turn % slots;
                    let st = match slot {
                        #[cfg(feature = "plain-bench")]
                        s if s + plainbench::LINES >= slots => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            plainbench::text(&mut t, s + plainbench::LINES - slots);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        #[cfg(oxi_family = "stm32h7")]
                        s if s >= h7_first && s < h7_first + sensors_h7::LINES => {
                            sensors_h7::text(s - h7_first)
                        }
                        #[cfg(oxi_traffic)]
                        s if Some(s) == traffic_slot => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            adsb::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        s if s >= 20 => extra_text(s - 20, sys, bd, og),
                        19 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            mag::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        18 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            gnss::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        16 => load_text(),
                        17 => yaw_osc_text(),
                        _ if bench_warning && no_rid => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(t, "REMOTE ID NOT REQUIRED (RID_REQUIRED 0)");
                            StatusText {
                                severity: severity::WARNING,
                                text: Text50(t.b),
                            }
                        }
                        _ if bench_warning => {
                            // From the core's constants: "BENCH PROFILE: no
                            // Remote ID, motors 50%, 60 s".
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "BENCH PROFILE: no Remote ID, motors {}%, {} s",
                                core_autopilot::BENCH_MOTOR_MAX_PCT,
                                core_autopilot::BENCH_ARM_LIMIT.as_micros() / 1_000_000
                            );
                            StatusText {
                                severity: severity::WARNING,
                                text: Text50(t.b),
                            }
                        }
                        15 => StatusText {
                            severity: severity::INFO,
                            text: Text50(escid::rotation_text()),
                        },
                        13 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            vtx::levels_text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        12 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            ports::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        11 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            log::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        10 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            vtx::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        8 | 9 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            if slot == 8 {
                                rc::link_text(&mut t);
                            } else {
                                rc::device_text(&mut t);
                            }
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        7 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "motors {} frames {} edge spread {} ua {}",
                                MOTOR_COUNT.load(Ordering::Relaxed),
                                motors::FRAMES.load(Ordering::Relaxed),
                                motors::EDGE_SPREAD_MAX.load(Ordering::Relaxed),
                                USB_ABORTS.load(Ordering::Relaxed)
                            );
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        5 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            bench::text(&mut t);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        6 => {
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            let _ = write!(
                                t,
                                "step max us baro {} plain {} notices lost {}",
                                BARO_STEP_MAX_US.load(Ordering::Relaxed),
                                PLAIN_STEP_MAX_US.load(Ordering::Relaxed),
                                notices::dropped()
                            );
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        0 => status(),
                        1 => timing(),
                        14 => worst_text(),
                        2 => baro_status(),
                        3 => {
                            // Every other round: the stored values not
                            // applied at boot, when there are any.
                            let mut t = TextBuf { b: [0; 50], n: 0 };
                            params::boot_status(&mut t, (turn / slots) % 2 == 1);
                            StatusText {
                                severity: severity::INFO,
                                text: Text50(t.b),
                            }
                        }
                        _ => StatusText {
                            severity: if FW_CRC.load(Ordering::Relaxed) == 2 {
                                severity::CRITICAL
                            } else {
                                severity::INFO
                            },
                            text: {
                                let mut t = TextBuf { b: [0; 50], n: 0 };
                                firmware_line(&mut t);
                                Text50(t.b)
                            },
                        },
                    };
                    add(2, &|b, s| encode(&st, s, VEHICLE, b), &mut seq);
                }
                tick = tick.wrapping_add(1);
            }
            let mut broken = false;
            for (f, n) in frames.iter().zip(lens) {
                // After a failed write the host is not taking packets: the
                // others would each wait out their timeout too.
                if !broken
                    && let Some(f) = f
                    && write(&mut class, &f[..n]).await.is_err()
                {
                    broken = true;
                }
            }
            // ADS-B traffic after the telemetry, a bounded number per pass;
            // what the ring dropped meanwhile is lost (the next reports
            // are newer).
            #[cfg(oxi_traffic)]
            if !broken && traffic_due {
                let most = if radio {
                    adsb::PER_PASS_RADIO
                } else {
                    adsb::PER_PASS_USB
                };
                for _ in 0..most {
                    let Some(r) = traffic.next() else {
                        break;
                    };
                    let mut b = [0u8; MAX_FRAME_LEN];
                    let n = encode(&r, seq, VEHICLE, &mut b);
                    seq = seq.wrapping_add(1);
                    if write(&mut class, &b[..n]).await.is_err() {
                        broken = true;
                        break;
                    }
                }
            }
            // Log download replies, for most of the 40 ms pace: the writer
            // reads them from the flash in thread mode.
            let streaming = log::download_active();
            if !broken && !radio && (streaming || log::download_pending()) {
                broken = send_log_replies(&mut class, &mut seq).await.is_err();
            }
            // The log stream (ADR-0028): what is queued, for a bounded
            // time, after the telemetry; a slow host leaves frames in the
            // ring, which then drops whole frames, never this loop's.
            if stream && !broken {
                match log::take_stream_command() {
                    Some(true) => tx.restart(),
                    Some(false) => tx.pause(true),
                    None => {}
                }
                if tx.on() {
                    broken = send_stream(&mut class, &mut seq, &mut tx).await.is_err();
                }
            }
            broken |= !class.alive();
            if broken {
                motors::stop_test();
                // The host is gone: the log must not stay paused (the
                // radio never serves the download).
                if !radio {
                    let _ = log::download_request(Request::End);
                }
                if stream {
                    // Nothing queued for a host that is not there.
                    tx.pause(false);
                }
                break;
            }
            // The ESC link session ends when this stops advancing.
            escid::LINK_SEEN_MS.store(
                u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX),
                Ordering::Relaxed,
            );
            // Incoming: wait briefly so the 25 Hz pace holds (a download
            // spent most of it sending; the stream turns the loop often).
            // On USB the bytes come from `usb_rx`, which keeps the endpoint
            // read whatever this loop is doing; ending the wait here
            // cancels nothing in the USB driver.
            let poll_ms = if streaming || stream { 5 } else { 40 };
            let now_ms = embassy_time::Instant::now().as_millis();
            if let Ok(n) = embassy_time::with_timeout(
                embassy_time::Duration::from_millis(poll_ms),
                class.read(&mut rx),
            )
            .await
            {
                last_rx_ms = embassy_time::Instant::now().as_millis();
                if radio {
                    let _ =
                        RADIO_UP_BYTES.fetch_add(u32::try_from(n).unwrap_or(0), Ordering::Relaxed);
                }
                for &b in rx.get(..n).unwrap_or(&[]) {
                    let mut next = parser.push(b);
                    // One byte can complete more than one frame (a resync
                    // finds the ones already buffered): take them all.
                    while let Some(f) = next {
                        handle_frame(&f, radio, &mut class, &mut seq).await;
                        next = parser.poll();
                    }
                }
            } else if parser.pending() > 0 && now_ms.saturating_sub(last_rx_ms) >= STALE_FRAME_MS {
                // A frame started and nothing came for a long pause: its
                // rest is lost (bench 2026-11-21: a host write the host gave
                // up on). A wrong length read from it would hold back
                // everything after it, so drop it and take what it hid.
                if !radio {
                    USB_RX.stale_cuts.fetch_add(1, Ordering::Relaxed);
                }
                while let Some(f) = parser.end_of_datagram() {
                    handle_frame(&f, radio, &mut class, &mut seq).await;
                }
            }
            if !radio {
                USB_RX.note_parser(parser.dropped(), parser.pending());
                let ev = USB_RX.events();
                if ev != usb_events_seen {
                    usb_events_seen = ev;
                    usb_show = USB_LINES;
                }
            }
            let dfu = WANT_DFU.load(Ordering::Relaxed);
            if dfu != 0 || WANT_REBOOT.load(Ordering::Relaxed) {
                // The ACK went out with the command; give it time to leave.
                embassy_time::Timer::after_millis(50).await;
                // Re-checked right before the reboot: armed since the
                // command arrived (RC switch) or an ESC link session
                // started cancels it.
                if is_armed() || escid::busy() {
                    WANT_DFU.store(0, Ordering::Relaxed);
                    WANT_REBOOT.store(false, Ordering::Relaxed);
                    send_ack(
                        cmd::PREFLIGHT_REBOOT_SHUTDOWN,
                        result::DENIED,
                        &mut class,
                        &mut seq,
                    )
                    .await;
                } else {
                    reboot(dfu);
                }
            }
        }
    }
}

/// The telemetry pace of the link loop.
const TELEMETRY_TICK: embassy_time::Duration = embassy_time::Duration::from_millis(40);

/// How long one link iteration sends the log stream at most (ADR-0028):
/// with the 5 ms poll the telemetry is never more than about 20 ms late.
const STREAM_SEND_WINDOW: embassy_time::Duration = embassy_time::Duration::from_millis(15);

/// Sends the queued log stream as LOGGING_DATA for up to
/// [`STREAM_SEND_WINDOW`] (ADR-0028), timing each write.
async fn send_stream(
    class: &mut Transport,
    seq: &mut u8,
    tx: &mut log::StreamTx,
) -> Result<(), EndpointError> {
    let until = embassy_time::Instant::now() + STREAM_SEND_WINDOW;
    while embassy_time::Instant::now() < until {
        let Some(m) = tx.next() else {
            break;
        };
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(&m, *seq, VEHICLE, &mut b);
        *seq = seq.wrapping_add(1);
        let t0 = embassy_time::Instant::now();
        write(class, &b[..n]).await?;
        tx.sent(
            &m,
            u32::try_from(t0.elapsed().as_micros()).unwrap_or(u32::MAX),
        );
    }
    Ok(())
}

/// How long one link iteration sends log download replies.
const LOG_SEND_WINDOW: embassy_time::Duration = embassy_time::Duration::from_millis(35);

/// LOG_REQUEST_LIST / LOG_REQUEST_DATA / LOG_REQUEST_END: queued for the
/// log writer, which answers from the flash (`log.rs`). While armed only
/// the end is taken; a list request gets a warning instead. False when the
/// frame is none of these.
async fn handle_log(f: &Frame, class: &mut Transport, seq: &mut u8) -> bool {
    let r = if let Some(m) = f.parse::<LogRequestList>() {
        Request::List {
            start: m.start,
            end: m.end,
        }
    } else if let Some(m) = f.parse::<LogRequestData>() {
        Request::Data {
            id: m.id,
            ofs: m.ofs,
            count: m.count,
        }
    } else if f.parse::<LogRequestEnd>().is_some() {
        Request::End
    } else {
        return false;
    };
    if r != Request::End && is_armed() {
        if matches!(r, Request::List { .. }) {
            let st = StatusText {
                severity: severity::WARNING,
                text: Text50::from_text("log download: not while armed"),
            };
            let mut b = [0u8; MAX_FRAME_LEN];
            let n = encode(&st, *seq, VEHICLE, &mut b);
            *seq = seq.wrapping_add(1);
            let _ = write(class, &b[..n]).await;
        }
        return true;
    }
    // A full queue drops the request: the ground asks again.
    let _ = log::download_request(r);
    true
}

/// Sends the writer's download replies for up to [`LOG_SEND_WINDOW`].
async fn send_log_replies(class: &mut Transport, seq: &mut u8) -> Result<(), EndpointError> {
    let until = embassy_time::Instant::now() + LOG_SEND_WINDOW;
    let mut idle = 0;
    while embassy_time::Instant::now() < until {
        let Some(r) = log::download_reply() else {
            // The writer fills the queue every millisecond; a few empty
            // looks mean there is nothing to send now.
            idle += 1;
            if idle > 3 {
                break;
            }
            embassy_time::Timer::after_millis(1).await;
            continue;
        };
        idle = 0;
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = match r {
            Reply::Entry {
                id,
                num_logs,
                last_log_num,
                size,
            } => encode(
                &LogEntry {
                    time_utc: 0,
                    size,
                    id,
                    num_logs,
                    last_log_num,
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
            Reply::Data {
                id,
                ofs,
                count,
                data,
            } => encode(
                &LogData {
                    ofs,
                    id,
                    count,
                    data: Data90(data),
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
        };
        *seq = seq.wrapping_add(1);
        write(class, &b[..n]).await?;
    }
    Ok(())
}

/// The OSD settings' MAVLink identity (ADR-0027): same system, component
/// 157. It sends only `PARAM_VALUE` (no heartbeat).
const OSD_ENDPOINT: Endpoint = Endpoint {
    sysid: VEHICLE.sysid,
    compid: osd::COMPONENT,
};

/// PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET, to the autopilot
/// or, addressed exactly to component 157, to the OSD settings (a
/// broadcast is answered by the autopilot alone, ADR-0027).
async fn handle_params(f: &Frame, class: &mut Transport, seq: &mut u8) {
    let (osd, reply) = if let Some(m) = f.parse::<ParamRequestList>() {
        let osd = m.target_component == osd::COMPONENT;
        let n = if osd { osd::count() } else { params::count() };
        for i in 0..n {
            send_param(osd, i, class, seq).await;
        }
        (osd, None)
    } else if let Some(r) = f.parse::<ParamRequestRead>() {
        let osd = r.target_component == osd::COMPONENT;
        let by_name = if osd {
            osd::index_of(r.param_id)
        } else {
            params::index_of(r.param_id)
        };
        (osd, usize::try_from(r.param_index).ok().or(by_name))
    } else if let Some(s) = f.parse::<ParamSet>() {
        if s.target_component == osd::COMPONENT {
            // Applied at once (the OSD task reads the table each frame).
            (true, osd::request_set(s.param_id, s.param_value))
        } else {
            let i = params::request_set(s.param_id, s.param_value);
            // The answer carries the value in effect: let the loop apply it.
            embassy_time::Timer::after_millis(5).await;
            (false, i)
        }
    } else {
        return;
    };
    if let Some(i) = reply {
        send_param(osd, i, class, seq).await;
    }
}

/// `PARAM_VALUE` of index `i`: the autopilot's, or the OSD settings' sent
/// as component 157.
async fn send_param(osd: bool, i: usize, class: &mut Transport, seq: &mut u8) {
    let (m, from) = if osd {
        (osd::value(i), OSD_ENDPOINT)
    } else {
        (params::value(i), VEHICLE)
    };
    let Some(m) = m else { return };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, from, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

/// The core command a `COMMAND_LONG` asks for: arm and disarm
/// (`COMPONENT_ARM_DISARM`, param1 exactly 1 or 0) or a flight mode
/// (`DO_SET_MODE`, param2 = `custom_mode`, an exact integer 1..=7) or
/// `NAV_LAND`, or `NAV_TAKEOFF` (the height above the ground in param7).
/// `None` when the command is not one of these; `Some(Err(result))` when
/// it is but its values are not accepted. Mode 0 never disarms here.
/// `THRUST_HOP` (31012) is the thrust hop (param1..3).
/// `PREFLIGHT_CALIBRATION` with param1 exactly 1 starts a gyro
/// calibration, with param5 exactly 1 the six-side accelerometer
/// calibration; every other calibration is not supported.
fn core_command(c: &CommandLong) -> Option<Result<core_types::Command, u8>> {
    use core_types::Command;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    if c.command == cmd::PREFLIGHT_CALIBRATION {
        return Some(if c.param1 == 1.0 {
            Ok(Command::CalibrateGyro)
        } else if c.param5 == 1.0 {
            Ok(Command::CalibrateAccel)
        } else if c.param2 == 1.0 {
            Ok(Command::CalibrateMag)
        } else {
            Err(result::UNSUPPORTED)
        });
    }
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    if c.command == cmd::COMPONENT_ARM_DISARM {
        // As PX4 and ArduPilot: param2 21196 forces a disarm (the core
        // takes it as a confirmed emergency stop, honoured in the air);
        // without it the core refuses a disarm in the air (`NotLanded`).
        return Some(if c.param1 == 1.0 {
            Ok(Command::Arm)
        } else if c.param1 == 0.0 && c.param2 == FORCE_DISARM {
            Ok(Command::EmergencyStop { confirm: true })
        } else if c.param1 == 0.0 {
            Ok(Command::Disarm)
        } else {
            Err(result::DENIED)
        });
    }
    if c.command == cmd::DO_SET_MODE {
        #[allow(clippy::cast_possible_truncation, reason = "checked to be exact below")]
        let code = c.param2 as i32;
        #[allow(
            clippy::float_cmp,
            clippy::cast_precision_loss,
            reason = "exact integer check; NaN casts to 0 and fails it"
        )]
        let exact = code as f32 == c.param2;
        // 1..=7, the `custom_mode` numbers (7 is Land, the ground
        // station's Land button).
        let mode = if exact {
            core_autopilot::params::mode_from_code(code)
        } else {
            None
        };
        return Some(mode.map(Command::SetMode).ok_or(result::DENIED));
    }
    if c.command == cmd::NAV_LAND {
        // "Land here", as SITL and PX4/ArduPilot take it (the Land action
        // of QGroundControl); the position parameters are not used.
        return Some(Ok(Command::Land));
    }
    if c.command == cmd::THRUST_HOP {
        // The thrust hop (ADR-0024): param1 the level motor command it
        // ramps to, param2 the ramp, param3 the hold, s. Values that are
        // not numbers, or a ceiling that is not above zero, never reach
        // the core; the core clamps the rest.
        let ok =
            c.param1.is_finite() && c.param1 > 0.0 && c.param2.is_finite() && c.param3.is_finite();
        return Some(if ok {
            Ok(Command::ThrustHop {
                ceiling: c.param1,
                ramp_s: c.param2,
                hold_s: c.param3,
            })
        } else {
            Err(result::DENIED)
        });
    }
    if c.command == cmd::NAV_TAKEOFF {
        // A take-off from where the vehicle stands, the height above it
        // in param7 (as ArduPilot and PX4 ground stations send a relative
        // take-off); the position parameters are not used. A height that
        // is not a positive number is refused, so it never reaches the
        // core as a take-off.
        return Some(if c.param7.is_finite() && c.param7 > 0.0 {
            Ok(Command::Takeoff { alt_m: c.param7 })
        } else {
            Err(result::DENIED)
        });
    }
    None
}

/// `MAV_CMD_COMPONENT_ARM_DISARM` param2 magic value that forces a disarm.
const FORCE_DISARM: f32 = 21196.0;

/// Starts, renews or stops a motor test; the limits that hold while it
/// runs are enforced in `motors.rs`.
fn motor_test(c: &CommandLong, armed: bool) -> u8 {
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    let count = f32::from(MOTOR_COUNT.load(Ordering::Relaxed));
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let ok = !armed
        && now >= motors::TEST_NOT_BEFORE_MS
        && c.param2 == 0.0
        && c.param1 >= 1.0
        && c.param1 <= count
        && (0.0..=100.0).contains(&c.param3)
        && c.param4 > 0.0;
    if !ok {
        motors::stop_test();
        return result::DENIED;
    }
    if c.param3 == 0.0 {
        motors::stop_test();
        return result::ACCEPTED;
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "checked ranges"
    )]
    {
        let ms = ((c.param4 * 1000.0) as u32).min(motors::TEST_MAX_MS);
        motors::start_test(
            c.param1 as u8,
            (c.param3 * 10.0) as u16,
            now.saturating_add(ms),
        );
    }
    result::ACCEPTED
}

async fn handle_command(c: &CommandLong, class: &mut Transport, seq: &mut u8) {
    // Addressed to another system: not ours to answer.
    if c.target_system != 0 && c.target_system != VEHICLE.sysid {
        return;
    }
    let reboot = c.command == cmd::PREFLIGHT_REBOOT_SHUTDOWN;
    let armed = is_armed();
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let save = c.command == cmd::PREFLIGHT_STORAGE && c.param1 == 1.0;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let hang = reboot && c.param1 == HANG_TEST_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let dfu = reboot && (c.param1 == 3.0 || c.param1 == ROM_LOADER_PARAM1);
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let rom = reboot && c.param1 == ROM_LOADER_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let replug = reboot && c.param1 == REPLUG_TEST_PARAM1;
    #[allow(clippy::float_cmp, reason = "exact protocol values")]
    let restart = reboot && c.param1 == 1.0;
    let esc_busy = escid::busy();
    let r = if esc_busy
        && (dfu
            || restart
            || hang
            || replug
            || save
            || c.command == CMD_MOTOR_TEST
            || c.command == CMD_ESC_BEEP
            || c.command == escid::CMD_ESC_IDENTIFY)
    {
        // ADR-0018: an ESC link session holds the motor pins; nothing that
        // drives them, stalls the CPU or resets the board meanwhile.
        result::DENIED
    } else if (dfu || restart || hang || replug) && armed {
        // They stop the control loop or drop the ground link: never in
        // flight.
        result::DENIED
    } else if replug {
        result::ACCEPTED
    } else if rom && layout::STARTER == Starter::Interim {
        // ADR-0033 BC7e: under the bootloader the board shipped with
        // (ADR-0042 9.2 stage 1) nothing of ours may reach its sectors, and
        // the chip's ROM loader could write them; the board is reloaded
        // through that bootloader (param1 3) only.
        result::UNSUPPORTED
    } else if dfu {
        #[allow(clippy::float_cmp, reason = "exact protocol values")]
        let to = if c.param1 == ROM_LOADER_PARAM1 {
            TO_ROM_LOADER
        } else {
            TO_BOOTLOADER
        };
        WANT_DFU.store(to, Ordering::Relaxed);
        result::ACCEPTED
    } else if restart {
        // Plain reboot (system reset), after the ACK, as the DFU reboot.
        WANT_REBOOT.store(true, Ordering::Relaxed);
        result::ACCEPTED
    } else if hang {
        result::ACCEPTED
    } else if save && armed {
        result::DENIED
    } else if c.command == cmd::LOGGING_START || c.command == cmd::LOGGING_STOP {
        // ADR-0028: the USB log stream starts over (header first) or
        // stops; only on USB and only with the stream as destination.
        if class.is_radio() || !log::stream_selected() {
            result::DENIED
        } else {
            log::stream_command(c.command == cmd::LOGGING_START);
            result::ACCEPTED
        }
    } else if c.command == cmd::REQUEST_MESSAGE {
        // Only COMPONENT_METADATA is sent on request (ADR-0048 AO1);
        // the streamed messages come anyway.
        if metadata_requested(c) {
            result::ACCEPTED
        } else {
            result::UNSUPPORTED
        }
    } else if let Some(k) = core_command(c) {
        match k {
            Ok(command) => {
                motors::stop_test();
                let refusals = notices::refusals();
                COMMANDS.publish(core_types::StampedCommand {
                    t: Timestamp::ZERO,
                    source: core_types::CommandSource::GroundStation,
                    command,
                });
                match Done::after(command) {
                    // Arm, disarm, mode: answer with what the core did, a
                    // few control steps later (the reason follows as
                    // STATUSTEXT). The telemetry loop waits 20 ms.
                    Some(done) => {
                        embassy_time::Timer::after_millis(VERDICT_WAIT_MS).await;
                        let refused = notices::refusals() != refusals;
                        if done.seen(OUTPUTS.latest().as_ref(), refused) {
                            result::ACCEPTED
                        } else {
                            result::DENIED
                        }
                    }
                    // Calibrations: "handed to the core"; the outcome is a
                    // STATUSTEXT.
                    None => result::ACCEPTED,
                }
            }
            Err(r) => {
                let why = if c.command == cmd::COMPONENT_ARM_DISARM {
                    // B8: every arm refusal is said, this one too.
                    Some("arm refused: param1 must be 1 (0 disarms)")
                } else if c.command == cmd::NAV_TAKEOFF {
                    Some("refused: take-off height (param7) must be > 0")
                } else if c.command == cmd::THRUST_HOP {
                    Some("refused: thrust hop needs param1 > 0, ramp, hold")
                } else {
                    None
                };
                if let Some(why) = why {
                    let st = StatusText {
                        severity: severity::WARNING,
                        text: Text50::from_text(why),
                    };
                    let mut b = [0u8; MAX_FRAME_LEN];
                    let n = encode(&st, *seq, VEHICLE, &mut b);
                    *seq = seq.wrapping_add(1);
                    let _ = write(class, &b[..n]).await;
                }
                r
            }
        }
    } else if save && !params::fits() {
        // Never claim a save that cannot happen.
        result::FAILED
    } else if c.command == CMD_MOTOR_TEST {
        motor_test(c, armed)
    } else if c.command == CMD_ESC_BEEP {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "checked range"
        )]
        let tone = c.param1 as u8;
        if armed || !(1.0..=5.0).contains(&c.param1) {
            result::DENIED
        } else {
            motors::BEEP_TONE.store(tone, Ordering::Relaxed);
            motors::BEEP_LEFT.store(motors::beep_frames(), Ordering::Relaxed);
            result::ACCEPTED
        }
    } else if c.command == escid::CMD_ESC_IDENTIFY {
        #[allow(clippy::float_cmp, reason = "exact protocol value")]
        let all = c.param1 == 0.0;
        let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
        if all && escid::try_start(armed, now, MOTOR_COUNT.load(Ordering::Relaxed)).is_ok() {
            result::ACCEPTED
        } else {
            result::DENIED
        }
    } else if save {
        escid::SAVE_PENDING.store(true, Ordering::Relaxed);
        result::ACCEPTED
    } else {
        result::UNSUPPORTED
    };
    send_ack(c.command, r, class, seq).await;
    if c.command == cmd::REQUEST_MESSAGE && r == result::ACCEPTED {
        send_metadata(class, seq).await;
    }
    if save && !armed && params::fits() {
        // Across a reset: the next boot erases and writes sector 10
        // before the control loop and the watchdog start.
        embassy_time::Timer::after_millis(50).await;
        // Armed since the command arrived (RC switch): no reset in flight.
        if is_armed() {
            escid::SAVE_PENDING.store(false, Ordering::Relaxed);
            send_ack(c.command, result::DENIED, class, seq).await;
        } else {
            params::save(true);
            // Returned: nothing was saved, no reset is coming.
            escid::SAVE_PENDING.store(false, Ordering::Relaxed);
        }
    }
    if replug && r == result::ACCEPTED {
        // The cable pull, without a hand on the cable: the pull-up goes
        // away, the host sees the device leave, and two seconds later it
        // comes back and is enumerated again. The ACK below is written
        // while the host is gone, so a packet is waiting in the USB core
        // exactly as after a real pull with a battery in.
        embassy_time::Timer::after_millis(20).await;
        pac::USB_OTG_FS.dctl().modify(|w| w.set_sdis(true));
        send_ack(c.command, result::ACCEPTED, class, seq).await;
        embassy_time::Timer::after_millis(2000).await;
        pac::USB_OTG_FS.dctl().modify(|w| w.set_sdis(false));
    }
    if hang && !armed {
        // After the ACK is out, so the ground station sees it accepted.
        embassy_time::Timer::after_millis(20).await;
        if is_armed() {
            send_ack(c.command, result::DENIED, class, seq).await;
        } else {
            HANG_TEST.store(true, Ordering::Relaxed);
        }
    }
}

/// How long a ground station command waits for the core's verdict, ms: 20
/// control steps; the command is handed over in the next one.
const VERDICT_WAIT_MS: u64 = 20;

/// What the core's outputs show once it has carried out a command whose
/// `COMMAND_ACK` reflects its answer.
#[derive(Clone, Copy)]
enum Done {
    /// Armed (`true`) or disarmed.
    Armed(bool),
    /// In this mode (already being in it counts, as in PX4).
    Mode(FlightMode),
    /// A take-off: in AltHold and the core refused nothing meanwhile (it
    /// may have been in AltHold already, on the ground).
    Takeoff,
    /// A thrust hop: still armed and the core refused nothing meanwhile
    /// (the hop's start is its own STATUSTEXT).
    Hop,
    /// Land: in Land (already in it counts), or, during a thrust hop
    /// (which Land ends without a mode change), still armed and nothing
    /// refused.
    Land,
}

impl Done {
    /// For arm, disarm, emergency stop and mode commands; `None` for the
    /// others (calibrations).
    const fn after(command: core_types::Command) -> Option<Self> {
        use core_types::Command;
        match command {
            Command::Arm => Some(Self::Armed(true)),
            Command::Disarm
            | Command::EmergencyStop { .. }
            | Command::SetMode(FlightMode::Disarmed) => Some(Self::Armed(false)),
            Command::SetMode(FlightMode::Land) => Some(Self::Land),
            Command::SetMode(m) => Some(Self::Mode(m)),
            Command::Land => Some(Self::Land),
            Command::Takeoff { .. } => Some(Self::Takeoff),
            Command::ThrustHop { .. } => Some(Self::Hop),
            _ => None,
        }
    }

    /// `refused`: the core refused a command or an arm since this one was
    /// handed over.
    fn seen(self, o: Option<&Outputs>, refused: bool) -> bool {
        match self {
            Self::Armed(a) => o.is_some_and(Outputs::is_armed) == a,
            Self::Mode(m) => o.is_some_and(|o| o.mode == m),
            Self::Takeoff => !refused && o.is_some_and(|o| o.mode == FlightMode::AltHold),
            Self::Hop => !refused && o.is_some_and(Outputs::is_armed),
            Self::Land => {
                o.is_some_and(|o| o.mode == FlightMode::Land || (!refused && o.is_armed()))
            }
        }
    }
}

/// Whether the core's latest outputs say armed (none yet: not armed).
pub(crate) fn is_armed() -> bool {
    OUTPUTS.latest().is_some_and(|o| o.is_armed())
}

/// `MAV_CMD_REQUEST_MESSAGE` for `COMPONENT_METADATA` (param1 397).
fn metadata_requested(c: &CommandLong) -> bool {
    #[allow(clippy::float_cmp, reason = "exact protocol value")]
    let asked = c.param1 == 397.0;
    asked
}

/// `COMPONENT_METADATA`: the general metadata file of this image's board,
/// by URI and CRC-32 (written at build, ADR-0048 AO1).
async fn send_metadata(class: &mut Transport, seq: &mut u8) {
    let m = oxi_mavlink::ComponentMetadata {
        time_boot_ms: u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX),
        file_crc: metadata::GENERAL_CRC,
        uri: oxi_mavlink::Text100::from_text(metadata::GENERAL_URI),
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

async fn send_ack(command: u16, r: u8, class: &mut Transport, seq: &mut u8) {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&CommandAck { command, result: r }, *seq, VEHICLE, &mut b);
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value that enters the chip's
/// ROM loader (not a MAVLink value; refused while armed). The explicit
/// second command of ADR-0042 part 3: the ROM loader can overwrite
/// OxiBoot, so param1 3 ("stay in the bootloader") never goes there on a
/// board with a layout. For OxiBoot's first install and recovery.
const ROM_LOADER_PARAM1: f32 = 97.0;

/// Carries out an accepted reboot ([`WANT_DFU`], else a plain one).
/// Under OxiBoot it writes the request word first (`STAY` to stay on USB,
/// `BOOT` so a plain reboot starts the firmware without OxiBoot's USB
/// wait); under an interim bootloader its stay value; on a board without a
/// layout the ROM loader is the bootloader.
fn reboot(dfu: u8) -> ! {
    use platform_embassy::boot_request;
    match (dfu, layout::STARTER) {
        (TO_ROM_LOADER, _) | (TO_BOOTLOADER, Starter::Direct) => {
            platform_embassy::dfu::reboot_to_rom_loader()
        }
        (TO_BOOTLOADER, _) => boot_request::reset_with(layout::STAY_WORD),
        (_, Starter::OxiBoot) => boot_request::reset_with(oxi_board::boot_request::BOOT),
        _ => cortex_m::peripheral::SCB::sys_reset(),
    }
}

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value for the bench
/// watchdog test (not a MAVLink value; refused while armed).
const HANG_TEST_PARAM1: f32 = 99.0;

/// `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 value for the bench USB
/// replug test: the board leaves the bus for two seconds and comes back
/// (not a MAVLink value; refused while armed).
const REPLUG_TEST_PARAM1: f32 = 98.0;

const fn core_reset(c: oxi_hal::ResetCause) -> ResetCause {
    match c {
        oxi_hal::ResetCause::PowerOn => ResetCause::PowerOn,
        oxi_hal::ResetCause::Pin => ResetCause::Pin,
        oxi_hal::ResetCause::Software => ResetCause::Software,
        oxi_hal::ResetCause::Watchdog => ResetCause::Watchdog,
        oxi_hal::ResetCause::Brownout => ResetCause::Brownout,
        oxi_hal::ResetCause::Unknown => ResetCause::Unknown,
    }
}

/// How long one USB packet may wait for the host. A host that listens takes
/// a packet within a millisecond or two.
const USB_WRITE_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_millis(100);

/// Writes one USB packet, giving up after [`USB_WRITE_TIMEOUT`].
///
/// The board does not sense VBUS, so a pulled cable is not reported while a
/// battery keeps the board alive: an unbounded write then waits for ever,
/// and after the cable comes back the link stays silent until a reboot
/// (seen on the bench, 2026-11-17). A write that times out counts as a lost
/// link: the caller drops the frame and waits for the connection again.
async fn write_packet(class: &mut Usb, chunk: &[u8]) -> Result<(), EndpointError> {
    match embassy_time::with_timeout(USB_WRITE_TIMEOUT, class.write_packet(chunk)).await {
        Ok(r) => r,
        Err(_) => {
            // The backstop for a host that is there but not reading, and
            // for a pull the reset hook has not seen yet.
            abort_usb_in_transfers();
            Err(EndpointError::Disabled)
        }
    }
}

/// USB packets given up on since boot (status slot 7 shows it).
static USB_ABORTS: AtomicU32 = AtomicU32::new(0);

/// Cancels the IN transfers the host never took.
///
/// A packet handed to the USB core stays "enabled" (`EPENA`) until the host
/// takes it. The driver waits for that before the next write, and software
/// cannot clear the bit: only a finished transfer or an endpoint disable
/// does. embassy-usb-synopsys-otg 0.3.3 disables an endpoint only when the
/// stack turns it off, which a bus reset does not do. So after a cable pull
/// with the board still powered, the packet that was waiting blocks every
/// later write, also once the host is back (fixed upstream, not released
/// yet). The way out is the core's own: NAK, wait until it holds, disable,
/// wait until the core lets go, flush the endpoint's FIFO.
///
/// Runs in the I/O executor (never in the control interrupt) and waits at
/// most [`USB_ABORT_WAIT_US`] twice per endpoint; interrupts are off only
/// around the register updates.
fn abort_usb_in_transfers() {
    let r = pac::USB_OTG_FS;
    let wait = |done: &dyn Fn() -> bool| {
        let t0 = embassy_time::Instant::now();
        while !done() && t0.elapsed().as_micros() < USB_ABORT_WAIT_US {}
    };
    let mut any = false;
    // Endpoint 0 belongs to the stack's control pipe.
    for i in 1..4usize {
        if !r.diepctl(i).read().epena() {
            continue;
        }
        any = true;
        critical_section::with(|_| r.diepctl(i).modify(|w| w.set_snak(true)));
        wait(&|| r.diepint(i).read().inepne());
        critical_section::with(|_| {
            r.diepctl(i).modify(|w| {
                w.set_snak(true);
                w.set_epdis(true);
            });
        });
        wait(&|| !r.diepctl(i).read().epena());
        critical_section::with(|_| {
            // Write one to clear.
            r.diepint(i).write(|w| w.set_epdisd(true));
            r.grstctl().write(|w| {
                w.set_txfflsh(true);
                w.set_txfnum(i as _);
            });
        });
        wait(&|| !r.grstctl().read().txfflsh());
    }
    if any {
        USB_ABORTS.fetch_add(1, Ordering::Relaxed);
    }
}

/// Longest wait for the USB core in one step of an abort, microseconds.
const USB_ABORT_WAIT_US: u64 = 2_000;

/// Cancels stale IN transfers at every bus reset, so the link is back as
/// soon as the host has configured the device again.
struct UsbResetHook;

impl embassy_usb::Handler for UsbResetHook {
    fn reset(&mut self) {
        abort_usb_in_transfers();
    }
}

/// The CDC data endpoints' packet size, bytes (USB full speed bulk).
const USB_PACKET: usize = 64;

/// How long a half-received frame may wait for its rest, ms. A host write
/// reaches the board in back-to-back packets; a pause this long means the
/// rest was lost (the host gave up on the write).
const STALE_FRAME_MS: u64 = 500;

/// How often `usb_rx` looks at the OUT endpoint while no packet comes, ms.
const USB_RX_CHECK_MS: u64 = 2;

/// Bytes from `usb_rx` to the USB link: more than one long host write.
static USB_RX_BYTES: Pipe<CriticalSectionRawMutex, 512> = Pipe::new();

/// The USB receive path's counters and register snapshots (bench
/// 2026-11-21), shown by [`usb_rx_text`].
struct UsbRxStats {
    /// Packets the driver delivered, their bytes, the empty ones.
    packets: AtomicU32,
    bytes: AtomicU32,
    zero: AtomicU32,
    /// Reads that returned `Disabled` / `BufferOverflow`.
    disabled: AtomicU32,
    overflow: AtomicU32,
    /// Re-arms by reason: NAK held, disabled after a full packet, disabled
    /// for `DISABLED_REARM_MS`.
    rearm_nak: AtomicU32,
    rearm_full: AtomicU32,
    rearm_idle: AtomicU32,
    /// Longest time between two looks at the endpoint, ms.
    gap_max_ms: AtomicU32,
    /// Waits because the link had not taken the bytes yet.
    pipe_waits: AtomicU32,
    /// The link's parser: bytes skipped, bytes held now, half frames cut
    /// after a pause (`STALE_FRAME_MS`), frames handled.
    parser_dropped: AtomicU32,
    parser_pending: AtomicU32,
    stale_cuts: AtomicU32,
    frames: AtomicU32,
    /// Registers when a re-arm was decided (before it): DOEPCTL, DOEPTSIZ,
    /// DOEPINT, GINTSTS, GRXSTSR (the FIFO's top entry, not popped).
    snap: [AtomicU32; 5],
}

impl UsbRxStats {
    const fn new() -> Self {
        Self {
            packets: AtomicU32::new(0),
            bytes: AtomicU32::new(0),
            zero: AtomicU32::new(0),
            disabled: AtomicU32::new(0),
            overflow: AtomicU32::new(0),
            rearm_nak: AtomicU32::new(0),
            rearm_full: AtomicU32::new(0),
            rearm_idle: AtomicU32::new(0),
            gap_max_ms: AtomicU32::new(0),
            pipe_waits: AtomicU32::new(0),
            parser_dropped: AtomicU32::new(0),
            parser_pending: AtomicU32::new(0),
            stale_cuts: AtomicU32::new(0),
            frames: AtomicU32::new(0),
            snap: [const { AtomicU32::new(0) }; 5],
        }
    }

    /// The count of events worth showing at once (errors, re-arms, cuts).
    fn events(&self) -> u32 {
        [
            &self.zero,
            &self.disabled,
            &self.overflow,
            &self.rearm_nak,
            &self.rearm_full,
            &self.rearm_idle,
            &self.stale_cuts,
        ]
        .iter()
        .fold(0u32, |s, a| s.wrapping_add(a.load(Ordering::Relaxed)))
    }

    fn note_parser(&self, dropped: u32, pending: usize) {
        self.parser_dropped.store(dropped, Ordering::Relaxed);
        self.parser_pending.store(
            u32::try_from(pending).unwrap_or(u32::MAX),
            Ordering::Relaxed,
        );
    }
}

static USB_RX: UsbRxStats = UsbRxStats::new();

/// How many USB receive lines [`usb_rx_text`] has.
const USB_LINES: u8 = 4;

/// USB receive line `k` (0..[`USB_LINES`]).
fn usb_rx_text(k: u8) -> StatusText {
    let s = &USB_RX;
    let l = |a: &AtomicU32| a.load(Ordering::Relaxed);
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = match k {
        0 => write!(
            t,
            "usbrx p{} b{} z{} d{} o{} w{}",
            l(&s.packets),
            l(&s.bytes),
            l(&s.zero),
            l(&s.disabled),
            l(&s.overflow),
            l(&s.pipe_waits)
        ),
        1 => write!(
            t,
            "usbrx r{}/{}/{} g{} f{} x{} n{} c{}",
            l(&s.rearm_nak),
            l(&s.rearm_full),
            l(&s.rearm_idle),
            l(&s.gap_max_ms),
            l(&s.frames),
            l(&s.parser_dropped),
            l(&s.parser_pending),
            l(&s.stale_cuts)
        ),
        2 => write!(
            t,
            "usbR c{:08x} s{:08x} i{:x} g{:08x} q{:08x}",
            l(&s.snap[0]),
            l(&s.snap[1]),
            l(&s.snap[2]),
            l(&s.snap[3]),
            l(&s.snap[4])
        ),
        _ => {
            let v = usb_out_regs();
            write!(
                t,
                "usbL c{:08x} s{:08x} i{:x} g{:08x} q{:08x}",
                v[0], v[1], v[2], v[3], v[4]
            )
        }
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// The CDC data OUT endpoint's index: the only bulk OUT one (0 is the
/// control pipe).
fn usb_out_index() -> Option<usize> {
    use embassy_stm32::pac::otg::vals::Eptyp;
    let r = pac::USB_OTG_FS;
    (1..4usize).find(|&i| {
        let c = r.doepctl(i).read();
        c.usbaep() && c.eptyp() == Eptyp::BULK
    })
}

/// DOEPCTL, DOEPTSIZ, DOEPINT of the CDC OUT endpoint, GINTSTS and
/// GRXSTSR (read only: the FIFO's top entry is not popped). Zeros for the
/// endpoint while it is not configured.
fn usb_out_regs() -> [u32; 5] {
    let r = pac::USB_OTG_FS;
    let (c, s, i) = usb_out_index().map_or((0, 0, 0), |i| {
        (
            r.doepctl(i).read().0,
            r.doeptsiz(i).read().0,
            r.doepint(i).read().0,
        )
    });
    [c, s, i, r.gintsts().read().0, r.grxstsr().read().0]
}

/// The receive half of the USB class.
type UsbRx =
    embassy_usb::class::cdc_acm::Receiver<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>;

/// The USB receive task: keeps the CDC OUT endpoint read whatever the link
/// loop is doing (its writes can take up to 100 ms a packet) and hands the
/// bytes on through [`USB_RX_BYTES`].
///
/// Bench, 2026-11-21: a single host write of two or more packets timed out
/// on the host; the driver (embassy-usb-synopsys-otg 0.3.3) re-arms an OUT
/// endpoint only when it hands a packet to a reader and then by clearing
/// NAK alone. Here every packet is taken as soon as it is there, and the
/// endpoint is looked at on every poll of the read, at least every
/// [`USB_RX_CHECK_MS`] (dropping the driver's read is harmless: it holds no
/// state while pending). The driver's `Disabled` (not configured) waits
/// for the host to configure the device again.
#[embassy_executor::task]
async fn usb_rx(mut rx: UsbRx) -> ! {
    let mut buf = [0u8; USB_PACKET];
    let mut last_look_ms: Option<u64> = None;
    loop {
        rx.wait_connection().await;
        let mut watch = OutWatch::new();
        loop {
            let r = embassy_time::with_timeout(
                embassy_time::Duration::from_millis(USB_RX_CHECK_MS),
                usb_read_packet(&mut rx, &mut buf, &mut watch, &mut last_look_ms),
            )
            .await;
            match r {
                Err(_) => {}
                Ok(Ok(0)) => {
                    USB_RX.zero.fetch_add(1, Ordering::Relaxed);
                }
                Ok(Ok(n)) => {
                    USB_RX.packets.fetch_add(1, Ordering::Relaxed);
                    USB_RX
                        .bytes
                        .fetch_add(u32::try_from(n).unwrap_or(0), Ordering::Relaxed);
                    let bytes = buf.get(..n).unwrap_or(&[]);
                    let k = USB_RX_BYTES.try_write(bytes).unwrap_or(0);
                    if k < bytes.len() {
                        USB_RX.pipe_waits.fetch_add(1, Ordering::Relaxed);
                        USB_RX_BYTES.write_all(bytes.get(k..).unwrap_or(&[])).await;
                    }
                }
                Ok(Err(EndpointError::BufferOverflow)) => {
                    USB_RX.overflow.fetch_add(1, Ordering::Relaxed);
                }
                Ok(Err(EndpointError::Disabled)) => {
                    USB_RX.disabled.fetch_add(1, Ordering::Relaxed);
                    last_look_ms = None;
                    break;
                }
            }
        }
    }
}

/// Reads one USB packet and looks at the CDC OUT endpoint on every poll.
///
/// Every poll of the driver's read runs in a critical section. When it is
/// pending the driver holds no packet; when it has just returned one it
/// holds none either (it released its buffer in that poll). In both cases
/// the USB interrupt cannot deliver a packet before the look, so an
/// endpoint that NAKs or is disabled is not receiving and nothing is lost
/// by arming it; [`OutWatch`] decides, and the arm is the reference
/// stacks' one.
async fn usb_read_packet(
    rx: &mut UsbRx,
    buf: &mut [u8],
    watch: &mut OutWatch,
    last_look_ms: &mut Option<u64>,
) -> Result<usize, EndpointError> {
    let mut read = core::pin::pin!(rx.read_packet(buf));
    core::future::poll_fn(|cx| {
        critical_section::with(|_| {
            let p = read.as_mut().poll(cx);
            match &p {
                core::task::Poll::Ready(Ok(n)) => {
                    watch.delivered(*n, USB_PACKET);
                    usb_out_check(watch, last_look_ms);
                }
                core::task::Poll::Pending => usb_out_check(watch, last_look_ms),
                core::task::Poll::Ready(Err(_)) => {}
            }
            p
        })
    })
    .await
}

/// The look of [`usb_read_packet`]; inside its critical section, with the
/// driver holding no packet.
fn usb_out_check(watch: &mut OutWatch, last_look_ms: &mut Option<u64>) {
    let now_ms = embassy_time::Instant::now().as_millis();
    if let Some(last) = *last_look_ms {
        let gap = u32::try_from(now_ms.saturating_sub(last)).unwrap_or(u32::MAX);
        USB_RX.gap_max_ms.fetch_max(gap, Ordering::Relaxed);
    }
    *last_look_ms = Some(now_ms);
    let r = pac::USB_OTG_FS;
    let Some(i) = usb_out_index() else { return };
    let c = r.doepctl(i).read();
    let ep = OutState {
        active: true,
        enabled: c.epena(),
        nak: c.naksts(),
        fifo_pending: r.gintsts().read().rxflvl(),
    };
    let full = watch.last_full();
    if !watch.check(ep, now_ms) {
        return;
    }
    let reason = if ep.nak {
        &USB_RX.rearm_nak
    } else if full {
        &USB_RX.rearm_full
    } else {
        &USB_RX.rearm_idle
    };
    reason.fetch_add(1, Ordering::Relaxed);
    for (a, v) in USB_RX.snap.iter().zip(usb_out_regs()) {
        a.store(v, Ordering::Relaxed);
    }
    // NAK while the size is written, then one packet, NAK clear, enabled:
    // as the driver does when it enables the endpoint.
    r.doepctl(i).modify(|w| w.set_snak(true));
    r.doeptsiz(i).modify(|w| {
        w.set_xfrsiz(USB_PACKET as u32);
        w.set_pktcnt(1);
    });
    r.doepctl(i).modify(|w| {
        w.set_cnak(true);
        w.set_epena(true);
    });
}

/// Writes a frame: in 64-byte USB packets, or into the radio tunnel
/// (which never fails: a frame the radio has no room for is dropped).
async fn write(class: &mut Transport, bytes: &[u8]) -> Result<(), EndpointError> {
    let class = match class {
        Transport::Usb(c) => c,
        Transport::Radio(t) => {
            t.send(bytes).await;
            return Ok(());
        }
    };
    for chunk in bytes.chunks(USB_PACKET) {
        write_packet(class, chunk).await?;
    }
    if bytes.len().is_multiple_of(USB_PACKET) {
        write_packet(class, &[]).await?;
    }
    Ok(())
}

/// The send half of the USB serial class MAVLink runs on (the receive half
/// is `usb_rx`'s).
type Usb =
    embassy_usb::class::cdc_acm::Sender<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>;

/// A MAVLink transport (ADR-0024 D4): the same handling serves USB and the
/// radio tunnel of a syslink co-processor; only the bytes' way in and out
/// and the telemetry pace differ.
enum Transport {
    /// USB CDC (the bench and ground-station cable).
    Usb(Usb),
    /// MAVLink 2 in CRTP over syslink (`syslink::Tunnel`).
    Radio(syslink::Tunnel),
}

impl Transport {
    async fn wait_connection(&mut self) {
        match self {
            Self::Usb(c) => c.wait_connection().await,
            Self::Radio(t) => t.wait_connection().await,
        }
    }

    /// Received bytes: from `usb_rx` on USB, from the tunnel on the radio.
    async fn read(&mut self, buf: &mut [u8]) -> usize {
        match self {
            Self::Usb(_) => USB_RX_BYTES.read(buf).await,
            Self::Radio(t) => t.read(buf).await,
        }
    }

    const fn is_radio(&self) -> bool {
        matches!(self, Self::Radio(_))
    }

    /// Whether the link is still there (USB notices a lost host by its
    /// write timeout instead).
    fn alive(&self) -> bool {
        match self {
            Self::Usb(_) => true,
            Self::Radio(_) => syslink::alive(),
        }
    }
}

/// One received frame, handled the same on both transports.
async fn handle_frame(f: &Frame, radio: bool, class: &mut Transport, seq: &mut u8) {
    if radio {
        let _ = RADIO_UP_FRAMES.fetch_add(1, Ordering::Relaxed);
    } else {
        USB_RX.frames.fetch_add(1, Ordering::Relaxed);
    }
    if let Some(c) = f.parse::<CommandLong>() {
        handle_command(&c, class, seq).await;
    } else if let Some(m) = f.parse::<SetMode>() {
        // The same handler and rules as `DO_SET_MODE` (answered with its
        // COMMAND_ACK, as PX4 does).
        let c = CommandLong::from_set_mode(&m);
        handle_command(&c, class, seq).await;
    } else if let Some(m) = f.parse::<ManualControl>() {
        let _ = rc::virtual_sticks(m.sticks(), syslink::rssi_dbm());
    } else if let Some(h) = f.parse::<Heartbeat>() {
        if h.mav_type == MAV_TYPE_GCS {
            let _ = GCS_HEARTBEATS.fetch_add(1, Ordering::Relaxed);
        }
    } else if radio || !handle_log(f, class, seq).await {
        handle_params(f, class, seq).await;
    }
}

/// Flight mode as `custom_mode` (the contract `sim-runner` uses too).
const fn mode_to_custom(m: FlightMode) -> u32 {
    match m {
        FlightMode::Disarmed => custom_mode::DISARMED,
        FlightMode::Manual => custom_mode::MANUAL,
        FlightMode::Stabilize => custom_mode::STABILIZE,
        FlightMode::AltHold => custom_mode::ALT_HOLD,
        FlightMode::PositionHold => custom_mode::POSITION_HOLD,
        FlightMode::Mission => custom_mode::MISSION,
        FlightMode::ReturnToLaunch => custom_mode::RETURN_TO_LAUNCH,
        FlightMode::Land => custom_mode::LAND,
        FlightMode::SafetyOverride => custom_mode::SAFETY_OVERRIDE,
    }
}

/// The vehicle's heartbeat: armed flag and flight mode from the core's
/// latest outputs, so the ground station never shows an armed vehicle as
/// disarmed.
fn heartbeat() -> Heartbeat {
    let o = OUTPUTS.latest();
    let armed = o.as_ref().is_some_and(Outputs::is_armed);
    // A board without a crystal is a warning (it arms), not a fault.
    let healthy = !boot_fault() && FW_CRC.load(Ordering::Relaxed) != 2;
    Heartbeat {
        custom_mode: o.map_or(custom_mode::DISARMED, |o| mode_to_custom(o.mode)),
        mav_type: 2,
        autopilot: 0,
        base_mode: mode_flag::CUSTOM_MODE_ENABLED | if armed { mode_flag::SAFETY_ARMED } else { 0 },
        system_status: if !healthy || o.is_some_and(|o| o.mode == FlightMode::SafetyOverride) {
            state::CRITICAL
        } else if armed {
            state::ACTIVE
        } else {
            state::STANDBY
        },
        mavlink_version: 3,
    }
}

/// The latest pre-arm answer (B7a), if taken within the last second:
/// `Some(None)` armed or an arm request would be accepted, `Some(Some(code))`
/// refused with that `RejectReason` code; `None`: not known.
fn prearm_state() -> Option<Option<u32>> {
    let at = PREARM_MS.load(Ordering::Relaxed);
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    if at == 0 || now.saturating_sub(at) > 1000 {
        return None;
    }
    match PREARM.load(Ordering::Relaxed) {
        PREARM_ARMED | PREARM_OK => Some(None),
        v if v & PREARM_REFUSED != 0 => Some(Some(v & 0xFF)),
        _ => None,
    }
}

/// The reason code of the `prearm:` line: disarmed and refused now.
fn prearm_refusal() -> Option<u32> {
    if is_armed() {
        return None;
    }
    prearm_state().flatten()
}

/// `SYS_STATUS` (B7a). Each sensor bit is set present and enabled only
/// when the board image has that sensor (an unknown image: none), and
/// healthy as its task reports it; the estimate (`AHRS`) and the core's
/// arm check (`PREARM_CHECK`) are always present. `imu_seen` is the IMU
/// error count at the last report: a new error makes the gyro and the
/// accelerometer unhealthy for one report.
fn sys_status(imu_seen: &mut u8) -> SysStatus {
    let boot = BOOT.load(Ordering::Relaxed);
    let errors = IMU_ERRORS.load(Ordering::Relaxed);
    let imu = match boot {
        BOOT_NO_IMAGE | BOOT_NO_IMU => None,
        BOOT_IMU_BUS | BOOT_IMU_DRIVER | BOOT_IMU_INIT => Some(false),
        _ => Some(errors == *imu_seen),
    };
    *imu_seen = errors;
    let baro = match BARO_STATE.load(Ordering::Relaxed) {
        BARO_NONE | BARO_NOT_IN_IMAGE => None,
        s => Some(s == BARO_RUNNING),
    };
    let o = OUTPUTS.latest();
    let attitude = o
        .as_ref()
        .is_some_and(|o| o.state.flags.supports_attitude_control());
    let armed = o.as_ref().is_some_and(Outputs::is_armed);
    let prearm = armed || prearm_state() == Some(None);
    let load = LOAD_PERCENT.load(Ordering::Relaxed);
    // The bits themselves are built where the SITL builds them too.
    oxi_report::sys_status(&oxi_report::Health {
        imu,
        mag: mag::health(),
        baro,
        gps: gnss::health(),
        rc: rc::health(),
        logging: log::health(),
        battery_v: battery::voltage_v(),
        battery_a: None,
        battery_low: BATTERY_LOW.load(Ordering::Relaxed),
        ahrs: attitude,
        prearm,
        load_percent: (load != u32::MAX).then_some(load),
    })
}

/// `LOCAL_POSITION_NED` from the latest estimate, `None` while its height
/// is not valid (`oxi_report::local_position`).
fn height_message() -> Option<oxi_mavlink::LocalPositionNed> {
    let o = OUTPUTS.latest()?;
    let ms = u32::try_from(o.state.t.as_micros() / 1000).unwrap_or(u32::MAX);
    oxi_report::local_position(&o.state, o.height_m, ms)
}

fn status() -> StatusText {
    let code = BOOT.load(Ordering::Relaxed);
    let reset = oxi_report::reset_cause(RESET.load(Ordering::Relaxed));
    // B7a: every boot line carries the reset cause (the texts leave room
    // for "; reset: BROWNOUT"); a watchdog or brown-out reset makes it
    // critical (`oxi_report::boot_text`, shared with the SITL).
    let problem = (code != BOOT_OK).then(|| boot_text(code));
    // No crystal: a warning, as for arming (`boot_fault`).
    let problem_severity = if boot_fault() {
        severity::CRITICAL
    } else {
        severity::WARNING
    };
    oxi_report::boot_text(problem, reset, problem_severity)
}

/// Fixed-buffer text for STATUSTEXT without allocation.
struct TextBuf {
    b: [u8; 50],
    n: usize,
}

impl core::fmt::Write for TextBuf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if self.n < 50 {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
        Ok(())
    }
}

/// The bidirectional DShot line (`bdshot::text`), a warning while the
/// replies are missing.
/// Rotation slot `20 + k`: the `k`-th of the lines that are on (syslink,
/// bidirectional DShot, output groups, OSD).
fn extra_text(k: u32, sys: bool, bd: bool, og: bool) -> StatusText {
    let mut k = k;
    if sys {
        if k == 0 {
            let mut t = TextBuf { b: [0; 50], n: 0 };
            syslink::text(&mut t);
            return StatusText {
                severity: severity::INFO,
                text: Text50(t.b),
            };
        }
        k -= 1;
    }
    if bd {
        if k == 0 {
            return bdshot_text();
        }
        k -= 1;
    }
    if og {
        if k == 0 {
            // The output timer groups' protocols (ADR-0048 AO3), a warning
            // when an OUT_TIMk was refused.
            let mut t = TextBuf { b: [0; 50], n: 0 };
            let warn = motors::groups_text(&mut t);
            return StatusText {
                severity: if warn {
                    severity::WARNING
                } else {
                    severity::INFO
                },
                text: Text50(t.b),
            };
        }
        k -= 1;
    }
    let _ = k;
    let mut t = TextBuf { b: [0; 50], n: 0 };
    osd::text(&mut t);
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

fn bdshot_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let warn = bdshot::text(&mut t);
    StatusText {
        severity: if warn {
            severity::WARNING
        } else {
            severity::INFO
        },
        text: Text50(t.b),
    }
}

/// The slowest step taken apart: "worst 1080 @12s i40 a800 l26 m120 bra".
/// i/a/l/m: us in the IMU read, `Autopilot::step`, the log feed and the
/// motor frames. Letters: b barometer sample, r RC frame, c command,
/// p parameter change, a armed, e the step raised events, t parameter
/// table published.
fn worst_text() -> StatusText {
    let w = |i: usize| WORST.get(i).map_or(0, |a| a.load(Ordering::Relaxed));
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = write!(
        t,
        "worst {} @{}s i{} a{} l{} m{} ",
        w(0),
        w(1),
        w(2),
        w(3),
        w(4),
        w(5)
    );
    for (bit, letter) in "brcpaet".chars().enumerate() {
        if w(6) & (1 << bit) != 0 {
            let _ = t.write_char(letter);
        }
    }
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// The 1 s average step load: "load 1s avg 20% max 23%, arm limit 80%".
/// At most 46 characters (two percentages of up to six digits).
fn yaw_osc_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let y = YAW_OSC.load(Ordering::Relaxed);
    let m = YAW_OSC_MAX.load(Ordering::Relaxed);
    let _ = write!(
        t,
        "yaw osc {} Hz {} dps, max {} Hz {} dps",
        y >> 16,
        (y & 0xFFFF) / 10,
        m >> 16,
        (m & 0xFFFF) / 10
    );
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

fn load_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = match LOAD_PERCENT.load(Ordering::Relaxed) {
        u32::MAX => write!(t, "load 1s avg -, arm limit {OVERLOAD_PERCENT}%"),
        p => write!(
            t,
            "load 1s avg {p}% max {}%, arm limit {OVERLOAD_PERCENT}%",
            LOAD_MAX_PERCENT.load(Ordering::Relaxed)
        ),
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

fn timing() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = write!(
        t,
        "loop us last {} max {} overruns {} imu err {}",
        LOOP_LAST_US.load(Ordering::Relaxed),
        LOOP_MAX_US.load(Ordering::Relaxed),
        OVERRUNS.load(Ordering::Relaxed),
        IMU_ERRORS.load(Ordering::Relaxed),
    );
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

fn attitude(o: &Outputs) -> Attitude {
    let e = o.state.att.to_euler();
    let ms = o.state.t.as_micros() / 1000;
    Attitude {
        time_boot_ms: u32::try_from(ms).unwrap_or(u32::MAX),
        roll: e.x,
        pitch: e.y,
        yaw: e.z,
        rollspeed: o.state.gyro_rps.x,
        pitchspeed: o.state.gyro_rps.y,
        yawspeed: o.state.gyro_rps.z,
    }
}

// `Message` is used through `encode`'s bound.
#[allow(dead_code)]
fn _uses(_: &dyn Fn() -> u32) {}
const _: fn() = || {
    fn is_msg<M: Message>() {}
    is_msg::<Heartbeat>();
};
