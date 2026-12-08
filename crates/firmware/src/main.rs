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
mod control;
mod io;
mod link;
mod setup;
mod shared;
mod telemetry;
mod usb_io;
use commands::*;
use io::*;
use link::*;
use setup::*;
use shared::*;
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
const CYCLES_PER_US: u32 = platform_embassy::cycles::PER_US;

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
    control::control_tick();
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
