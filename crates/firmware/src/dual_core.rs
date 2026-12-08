// SPDX-License-Identifier: BSD-3-Clause
//! The control core's side of a two-core MCU (ADR-0031 P7, ADR-0033 BC8).
//!
//! Stage P7 runs everything on the M7: the HAL starts with
//! `init_primary`, which writes embassy's [`SharedData`] for a second
//! image that does not exist yet, and the M4 is never released. What the
//! M4 would do at reset is the option bytes' (BCM4, its boot addresses):
//! read once at boot and said in a status line, so the bench sees them
//! without a debugger and without writing anything.
//!
//! [`SharedData`] lies in `.bss` until P8 gives it its fixed place in
//! SRAM4, the region both images map (`mcu/stm32h757.toml [shared]`).

use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_stm32::SharedData;
use embassy_stm32::pac;

use crate::{StatusText, Text50, TextBuf, severity};

/// Embassy's record shared by the two cores' HALs.
static SHARED_DATA: MaybeUninit<SharedData> = MaybeUninit::uninit();

/// `FLASH_OPTSR_CUR` read at boot.
static OPTSR: AtomicU32 = AtomicU32::new(0);
/// `FLASH_BOOT4_CUR` read at boot: the M4's two boot addresses.
static BOOT4: AtomicU32 = AtomicU32::new(0);
/// `RCC_GCR` read at boot: whether the M4 was released.
static GCR: AtomicU32 = AtomicU32::new(0);

/// `FLASH_OPTSR_CUR.BCM4` (RM0399): the M4 boots at reset.
const BCM4: u32 = 1 << 22;
/// `FLASH_OPTSR_CUR.BCM7`.
const BCM7: u32 = 1 << 23;
/// Offset of `FLASH_BOOT4_CUR` in the flash interface (RM0399).
const BOOT4_CUR: usize = 0x48;

/// Starts the HAL on the control core and keeps the option bytes for
/// [`text`].
pub(crate) fn init(config: embassy_stm32::Config) -> embassy_stm32::Peripherals {
    read_boot_state();
    embassy_stm32::init_primary(config, &SHARED_DATA)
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

/// Status line (at most 47 characters): `cores bcm4 B bcm7 B m4 ADDR0/ADDR1
/// gcr G`, the addresses and `RCC_GCR` in hex.
pub(crate) fn text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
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
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}
