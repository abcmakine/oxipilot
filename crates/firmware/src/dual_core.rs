// SPDX-License-Identifier: BSD-3-Clause
//! The control core's side of a two-core MCU (ADR-0031 P7 and P8,
//! ADR-0033 BC8).
//!
//! The HAL starts with `init_primary`, which writes embassy's
//! [`SharedData`] at the start of the region both images map
//! (`mcu/stm32h757.toml [shared]`, section `.oxi_shared` in both link
//! scripts). Then the M7 releases the M4 (`RCC_GCR.BOOT_C2`; with the
//! option bit BCM4 clear the M4 waits for it), but only when the M4's boot
//! address holds a vector table whose stack pointer lies in RAM: a load
//! without an M4 image leaves the M4 waiting.
//!
//! Stage P8a: the M4 image (`crates/firmware-m4`, `src/main_m4.rs`)
//! starts its HAL with `init_secondary` and counts at [`M4_ALIVE`]; a
//! status line shows the count. What the option bytes say (BCM4, BCM7, the
//! M4's boot addresses) is read at boot and shown too.

use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::SharedData;
use embassy_stm32::pac;

use crate::{StatusText, Text50, TextBuf, severity};

/// Embassy's record shared by the two cores' HALs, at the start of the
/// shared region in both images.
#[unsafe(link_section = ".oxi_shared")]
static SHARED_DATA: MaybeUninit<SharedData> = MaybeUninit::uninit();

/// The M4's alive count: a word of the shared region the M4 image
/// increments (`main_m4.rs`, the same address), past `SharedData`.
pub(crate) const M4_ALIVE: usize = 0x3800_0100;

/// `FLASH_OPTSR_CUR` read at boot.
static OPTSR: AtomicU32 = AtomicU32::new(0);
/// `FLASH_BOOT4_CUR` read at boot: the M4's two boot addresses.
static BOOT4: AtomicU32 = AtomicU32::new(0);
/// `RCC_GCR` read at boot (before the release).
static GCR: AtomicU32 = AtomicU32::new(0);
/// What the release did: 0 not tried, 1 released, 2 no M4 image.
static RELEASE: AtomicU32 = AtomicU32::new(0);

/// `FLASH_OPTSR_CUR.BCM4` (RM0399): the M4 boots at reset.
const BCM4: u32 = 1 << 22;
/// `FLASH_OPTSR_CUR.BCM7`.
const BCM7: u32 = 1 << 23;
/// Offset of `FLASH_BOOT4_CUR` in the flash interface (RM0399).
const BOOT4_CUR: usize = 0x48;

/// Status lines of this module.
pub(crate) const LINES: u32 = 2;

/// Starts the HAL on the control core, then the M4.
pub(crate) fn init(config: embassy_stm32::Config) -> embassy_stm32::Peripherals {
    read_boot_state();
    let p = embassy_stm32::init_primary(config, &SHARED_DATA);
    release_m4();
    p
}

fn read_boot_state() {
    OPTSR.store(pac::FLASH.optsr_cur().read().0, Ordering::Relaxed);
    // SAFETY: a read of a read-only register inside the flash interface's
    // block (RM0399 FLASH_BOOT4_CUR); the metadata the PAC is built from
    // lists it under another name for single-core parts only.
    let boot4 = unsafe {
        core::ptr::read_volatile(
            pac::FLASH
                .as_ptr()
                .cast::<u8>()
                .add(BOOT4_CUR)
                .cast::<u32>(),
        )
    };
    BOOT4.store(boot4, Ordering::Relaxed);
    GCR.store(pac::RCC.gcr().read().0, Ordering::Relaxed);
}

/// Releases the M4 when its boot address (`BOOT_CM4_ADD0`) holds a vector
/// table: an initial stack pointer in SRAM1-4 (`0x30000000..0x38010000`).
fn release_m4() {
    let at = ((BOOT4.load(Ordering::Relaxed) & 0xFFFF) << 16) as usize;
    // SAFETY: a read of the first word at the M4's boot address, which the
    // option bytes place in flash (bank 2 on the Cube Orange+).
    let sp = unsafe { core::ptr::read_volatile(at as *const u32) };
    if !(0x3000_0000..=0x3801_0000).contains(&sp) {
        RELEASE.store(2, Ordering::Relaxed);
        return;
    }
    // SAFETY: the alive word is in the shared region, outside every
    // section of this image; zeroed before the M4 runs.
    unsafe { core::ptr::write_volatile(M4_ALIVE as *mut u32, 0) };
    pac::RCC.gcr().modify(|w| w.set_boot_c2(true));
    RELEASE.store(1, Ordering::Relaxed);
}

/// Status line `k`: 0 the option bytes (at most 47 characters: `cores
/// bcm4 B bcm7 B m4 ADDR0/ADDR1 gcr G`), 1 the M4 (`m4 released alive N`).
pub(crate) fn text(k: u32) -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    if k == 0 {
        let o = OPTSR.load(Ordering::Relaxed);
        let b = BOOT4.load(Ordering::Relaxed);
        let _ = write!(
            t,
            "cores bcm4 {} bcm7 {} m4 {:08x}/{:08x} gcr {:x}",
            u8::from(o & BCM4 != 0),
            u8::from(o & BCM7 != 0),
            (b & 0xFFFF) << 16,
            b & 0xFFFF_0000,
            GCR.load(Ordering::Relaxed)
        );
    } else {
        // SAFETY: a read of the shared alive word (see `release_m4`).
        let alive = unsafe { core::ptr::read_volatile(M4_ALIVE as *const u32) };
        let state = match RELEASE.load(Ordering::Relaxed) {
            1 => "released",
            2 => "no image",
            _ => "not tried",
        };
        let _ = write!(t, "m4 {state} alive {alive}");
    }
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}
