// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware for the TI K3 family (ADR-0059): the flight controller
//! on the AM67A's MAIN R5F, started by Linux through remoteproc.
//!
//! The K3 build's crate root, beside `main.rs` (the STM32 one), built from
//! `crates/firmware-k3/Cargo.toml` (ADR-0059 Decision 5). It declares the
//! firmware's shared modules, links the board image in, and starts the
//! family's own parts: the RTI watchdog (through the shared control
//! state), the loop timer (`platform_embassy::loop_timer`, VIM priority 0)
//! calling the same `control::control_tick` as the STM32's `TIM6_DAC`, and
//! the I/O executor with the RPMsg link to Linux (`link/transport_k3.rs`).
#![no_std]
#![no_main]
// todo(K4): the board's ports (RC, GNSS, VTX, syslink, OSD, battery,
// an external compass) are started in stage K4, as `io.rs` starts them on the STM32;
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
mod log_host_k3;
mod mag;
mod mag_spi;
mod motors;
mod notices;
// The parameter store (the firmware's `param_flash`, as on the STM32).
use platform_embassy::param_flash;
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
use embassy_k3::executor::{Executor, InterruptExecutor, SOFT_IRQ};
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
/// The board image of the board file the image was built for (`build.rs`).
mod board_image {
    include!(concat!(env!("OUT_DIR"), "/board_image.rs"));
}

/// The barometer of a K3 image: on SPI or I2C, as on the H7.
type BaroDev = BaroDevice<sensors::BaroSpi, I2cBus>;
/// What the barometer task starts from: the barometer `sensors` chose.
type BaroStart = sensors::BaroProbe;

/// The log destinations this family writes (ADR-0028): the host's file
/// over the log's RPMsg endpoint (`log_host_k3.rs`).
const LOG_DESTS: [u8; 1] = [oxi_board::logdest::HOST];

/// The board image, linked in (the R5F has no flash slot for one): the
/// platform layer reads it at `__oxi_board_image`, which the link points
/// here (`build.rs`).
#[unsafe(no_mangle)]
#[used]
static OXI_BOARD_IMAGE: [u8; 2048] = board_image::BYTES;

/// The I/O executor: the RPMsg router and the MAVLink link.
static IO_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

/// The I/O executor's VIM priority: below the loop (0) and the RPMsg
/// wake-up (6, embassy-k3's), above thread mode.
const IO_PRIORITY: u8 = 8;

/// Whether the outputs were armed at the last step: the arming edge
/// releases a watchdog trip (ADR-0059 Decision 10).
static WAS_ARMED: AtomicBool = AtomicBool::new(false);

fn io_irq() {
    // SAFETY: the handler `IO_EXECUTOR.start` registered for its interrupt.
    unsafe { IO_EXECUTOR.on_interrupt() }
}

/// The control loop's interrupt (the K3's `TIM6_DAC`): one step, then the
/// overrun count from the timer and the trip release on arming.
fn control_irq() {
    if HANG_TEST.load(Ordering::Relaxed) {
        // Deliberate stall at the highest IRQ priority: nothing feeds the
        // watchdog, whose FIQ must cut the outputs within ~50 ms.
        loop {
            core::hint::spin_loop();
        }
    }
    control::control_tick();
    OVERRUNS.store(platform_embassy::loop_timer::overruns(), Ordering::Relaxed);
    let armed = is_armed();
    if armed && !WAS_ARMED.load(Ordering::Relaxed) {
        platform_embassy::pwm::release_trips();
    }
    WAS_ARMED.store(armed, Ordering::Relaxed);
}

#[aarch32_rt::entry]
fn main() -> ! {
    let _p = embassy_k3::init(embassy_k3::Config::default());
    // Linux restarts the core; the R5F keeps no reset cause of its own.
    let reset = ResetCause::Unknown;
    RESET.store(reset as u8, Ordering::Relaxed);
    let (table, bench, rid_required) = load_params();
    let image = platform_embassy::board::load();
    bench::run();
    // The IMU, then the barometer and the board compass, from the board
    // image (`sensors.rs`, as on the H7), all before the loop starts.
    if let Ok(b) = &image {
        sensors::power_up(b);
    }
    let mut boot = BOOT_OK;
    let (imu, rotation) = match &image {
        Ok(b) => match fits_this_firmware(b).and_then(|hz| {
            LOOP_HZ.store(hz, Ordering::Relaxed);
            sensors::setup_imu(b)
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
    BOOT.store(boot, Ordering::Relaxed);
    let baro = match &image {
        Ok(b) => sensors::setup_baro(b),
        Err(_) => Err(BARO_NOT_IN_IMAGE),
    };
    let compass = image.as_ref().ok().and_then(mag::setup);
    let (t0_us, loop_hz) = install_ctrl(
        image.as_ref().ok(),
        &table,
        reset,
        bench,
        rid_required,
        imu,
        rotation,
    );
    // Without the loop there is no vehicle: the boot line says the loop
    // rate is not run.
    if platform_embassy::loop_timer::start(loop_hz, control_irq).is_err() {
        BOOT.store(BOOT_LOOP_RATE, Ordering::Relaxed);
    }

    let io = IO_EXECUTOR.start(SOFT_IRQ[0], IO_PRIORITY, io_irq);
    io.spawn(rpmsg_router().unwrap());
    io.spawn(rpmsg_link().unwrap());
    // Normal log mode: the step's records encoded into blocks, below the
    // loop and above the writer (the STM32's `log_encoder`).
    io.spawn(log::encoder().unwrap());
    match baro {
        Ok(b) => {
            BARO_STATE.store(BARO_STARTING, Ordering::Relaxed);
            io.spawn(baro_task(b, t0_us).unwrap());
        }
        Err(code) => BARO_STATE.store(code, Ordering::Relaxed),
    }
    if let Some(m) = compass {
        io.spawn(mag::task(m, t0_us).unwrap());
    }
    if log::selected(oxi_board::logdest::HOST) {
        io.spawn(log_host_k3::log_host().unwrap());
    }

    // Thread mode: the flight log writer, as on the STM32 (ADR-0013).
    static THREAD: StaticCell<Executor> = StaticCell::new();
    let image = image.ok();
    THREAD
        .init(Executor::new())
        .run(move |s| s.spawn(log_writer(image).unwrap()))
}

/// The firmware line of the boot texts: the image is an ELF Linux loads
/// into the R5F's memory (no flash, no stamp, no slot).
pub(crate) fn firmware_line(t: &mut TextBuf) {
    let _ = t.write_str("firmware loaded by Linux (remoteproc)");
}

#[embassy_executor::task]
async fn log_writer(image: Option<BoardImage>) -> ! {
    log::run(image).await
}
