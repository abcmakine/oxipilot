// SPDX-License-Identifier: BSD-3-Clause
//! The Cortex-M4 image of a two-core STM32H7 (ADR-0031 P8, ADR-0033 BC8),
//! built from `crates/firmware-m4/Cargo.toml` (chip feature `-cm4`).
//!
//! The M7 releases this core after its `init_primary` and, when the
//! placement puts a task here, after it formatted the shared region
//! (`dual_core.rs`). Here the HAL takes the clocks the M7 set up
//! (`init_secondary`, embassy's `SharedData` at the same address in both
//! images; its time driver on TIM12, this core's NVIC only), then a
//! thread-mode executor runs:
//!
//! - the alive count (`hal_words`), about once a millisecond, which the
//!   M7 shows in a status line;
//! - stage P8b, the GNSS task when the board's `[placement]` puts it here
//!   (`cfg(oxi_m4_gnss)`): attach to the region the M7 formatted (a
//!   bounded wait; a region never formatted or holding another layout
//!   leaves the task unstarted and says so in the M4's state word), wait
//!   for the M7 to finish its own set-up (the GPIO ports are shared), take
//!   the GPS port of the board image, and run `gnss.rs` (the same file as
//!   the M7's) publishing on the `Shm` topics, stamped with the M7's core
//!   time.
//!
//! The GPS port is the board file's default (the port whose function has
//! the GPS role): this image has no parameters, so a `SERn_FUNC` that
//! moves the GPS elsewhere is not followed here. What later stages add:
//! the HSEM doorbell (P8), the link and the log here (P8c), compass and
//! barometer (P8d, ADR-0033 BC8).
#![no_std]
#![no_main]

use core::mem::MaybeUninit;

use cortex_m_rt::entry;
use embassy_executor::{Executor, Spawner};
use embassy_stm32::SharedData;
use static_cell::StaticCell;

#[allow(dead_code, reason = "the M7's readers are compiled here too")]
#[path = "gnss.rs"]
mod gnss;
#[allow(dead_code, reason = "the M7's side of the words is compiled here too")]
#[path = "hal_words.rs"]
mod hal_words;
#[path = "remote.rs"]
mod remote;

/// The bus topics of this image (ADR-0031 P8b), written by
/// `crates/firmware-m4/build.rs` from the same join as the M7's.
#[allow(dead_code, reason = "every alias is written, not every one is used")]
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}

use hal_words::M4State;

// SAFETY: one linker-defined symbol, the shared region's start; only read
// through a shared reference to `MaybeUninit` (no assumption on its bytes).
unsafe extern "C" {
    /// Embassy's record shared by the two cores' HALs, written by the M7's
    /// `init_primary`. A linker symbol at the shared region's start
    /// (`crates/firmware-m4/build.rs`), not a `static` of this image: an
    /// uninitialised static that this image never writes lets the compiler
    /// assume its contents, and the wait for the M7 was folded into an
    /// endless loop (P8a, 2026-12-09).
    static OXI_SHARED_DATA: MaybeUninit<SharedData>;
}

/// The thread-mode executor (the only one of this image).
static EXECUTOR: StaticCell<Executor> = StaticCell::new();

/// How long the M4 waits for the M7 to format the region, ms (the M7
/// formats before it releases this core, so the first try succeeds).
#[cfg(oxi_m4_gnss)]
const REGION_WAIT_MS: u64 = 2000;

#[entry]
fn main() -> ! {
    // SAFETY: the symbol is the shared region's first bytes, mapped in
    // both images and reserved for `SharedData` in the M7's link.
    let _p = embassy_stm32::init_secondary(unsafe { &*core::ptr::addr_of!(OXI_SHARED_DATA) });
    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        spawner.spawn(alive().unwrap());
        spawner.spawn(start(spawner).unwrap());
    })
}

/// The alive count, about once a millisecond.
#[embassy_executor::task]
async fn alive() -> ! {
    let mut n: u32 = 0;
    loop {
        n = n.wrapping_add(1);
        hal_words::set_m4_alive(n);
        embassy_time::Timer::after_millis(1).await;
    }
}

/// Starts the tasks the placement puts here.
#[embassy_executor::task]
async fn start(spawner: Spawner) {
    #[cfg(oxi_m4_gnss)]
    {
        let state = start_gnss(spawner).await;
        hal_words::set_m4_state(state);
    }
    #[cfg(not(oxi_m4_gnss))]
    {
        let _ = spawner;
        hal_words::set_m4_state(M4State::Running);
    }
}

/// Attaches the region, waits for the M7, starts the GNSS task.
#[cfg(oxi_m4_gnss)]
async fn start_gnss(spawner: Spawner) -> M4State {
    use oxi_board::ports::{Role, UartFunction, check};
    use oxi_bus::shm::{Region, ShmError};

    hal_words::set_m4_state(M4State::Waiting);
    // SAFETY: `ORIGIN` and `LENGTH` are the bus's part of the MCU table's
    // `[shared]` region (generated from it): SRAM4 past `hal_bytes`, mapped
    // by both images, with no section of either linked into it (this
    // image's RAM starts past the region). Called once, here.
    let words = unsafe { platform_embassy::shared::words(topic::shm::ORIGIN, topic::shm::LENGTH) };
    let since = embassy_time::Instant::now();
    let region = loop {
        match Region::attach(words, topic::shm::LAYOUT) {
            Ok(r) => break r,
            Err(ShmError::NotFormatted) if since.elapsed().as_millis() < REGION_WAIT_MS => {
                embassy_time::Timer::after_millis(1).await;
            }
            Err(ShmError::NotFormatted) => return M4State::NoRegion,
            Err(_) => return M4State::WrongLayout,
        }
    };
    if gnss::attach(&region).is_err() {
        return M4State::WrongLayout;
    }
    hal_words::set_m4_state(M4State::WaitingM7);
    while !hal_words::m7_ready() {
        embassy_time::Timer::after_millis(10).await;
    }
    let Ok(image) = platform_embassy::board::load() else {
        return M4State::NoPort;
    };
    let gps = image.uarts.iter().flatten().find(|u| {
        UartFunction::from_name(u.function.as_str()).map(UartFunction::role) == Some(Role::Gps)
            && check(UartFunction::Ubx, u.caps()).is_ok()
    });
    let Some(port) = gps.and_then(gnss::setup) else {
        return M4State::NoPort;
    };
    // The time stamps come from the M7's core time (`oxi_core_time_shared`).
    spawner.spawn(gnss::task(port, 0).unwrap());
    M4State::Running
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // The M4 has no watchdog of its own here: it stops counting, which the
    // M7's status line shows.
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::nop();
    }
}
