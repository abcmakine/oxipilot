// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot on the STM32H7 family (ADR-0042, "H7 family"): the start
//! sequence of part 3 around the library's decision and write path.
//! Prepared without a board: built and checked for size, not yet run (the
//! bench steps are in the ADR). The flash driver is `stm32h7_flash`, the
//! clocks and USB `stm32h7_usb`; the rules are the library's `h7_flash`,
//! `h7_mark` and `handover::h7` (host-tested).
//!
//! 1. If the option bytes start IWDG1, stretch and feed it.
//! 2. Backup-domain access; read the request word (RTC backup register 0)
//!    and the ECC-fault mark (register 1).
//! 3. Read the board image region unless the mark says it faulted.
//! 4. Clocks (`stm32h7_usb::config`).
//! 5. Read the button and VBUS; check the firmware in slot A unless the
//!    mark says it faulted.
//! 6. Decide. Start: write the trial mark, put the chip back to its reset
//!    state (`handover::h7::PLAN`: caches off first), jump. DFU: serve the
//!    three regions until a download ends (reset) or the wait runs out
//!    (start). Off: idle.
//!
//! A read of a half-written flash word (a power cut while programming)
//! is a double ECC error and a bus fault: the fault handler records the
//! region in the mark and resets, so the next start skips it.
//!
//! Nothing here names a board or a chip: the layout, the sectors, the
//! program unit and the pins come from the MCU table and the board image.

use cortex_m_rt::{ExceptionFrame, entry, exception};
use embassy_stm32::gpio::{AnyPin, Input, Level, Output, Pull, Speed};
use embassy_stm32::pac;
use oxi_board::boot_request::{self, Request};

use oxiboot::bootdata::{self, BootConfig, Source};
use oxiboot::check::{self, Refusal};
use oxiboot::chip::{CHIP, VERSION};
use oxiboot::decide::{self, Action, Inputs};
use oxiboot::writer::Target;
use oxiboot::{h7_flash, h7_mark, handover};

use crate::stm32h7_usb::{self, End, UsbPins};

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// A double ECC error on a flash read arrives here (and any other fault):
/// the region it names is added to the mark, then the chip resets.
// SAFETY: cortex-m-rt requires the handler to be `unsafe fn`; its body
// only reads the flash status registers and writes one backup register
// (access enabled in `main` before any flash read), then resets.
#[exception]
unsafe fn HardFault(_: &ExceptionFrame) -> ! {
    let f = pac::FLASH;
    let sr = [f.bank(0).sr().read().0, f.bank(1).sr().read().0];
    let far = [f.bank(0).far().read().0, f.bank(1).far().read().0];
    let old = mark_read();
    let new = h7_mark::fault_mark(old, sr, far, &CHIP);
    if new != old {
        mark_write(new);
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// A view of the flash, `len` bytes at `addr` (memory-mapped).
pub fn mapped(addr: u32, len: u32) -> &'static [u8] {
    // SAFETY: `addr..addr + len` is inside the chip's flash (the layout's
    // regions, checked at build time by `oxi_board::layout`), which is
    // always mapped and readable; the slice is only read, and a write to
    // the same range goes through the flash controller. A word that does
    // not read back (double ECC error) faults into `HardFault`, which
    // never returns here.
    unsafe { core::slice::from_raw_parts(addr as *const u8, len as usize) }
}

// --- watchdog, backup registers ---------------------------------------------

/// Only when the option bytes start IWDG1 at reset (see the F4 build).
fn watchdog_stretch() {
    if !h7_flash::hardware_watchdog(pac::FLASH.optsr_cur().read().0) {
        return;
    }
    let w = pac::IWDG1;
    w.kr().write(|k| k.set_key(pac::iwdg::vals::Key::ENABLE));
    w.pr()
        .write(|p| p.set_pr(pac::iwdg::vals::Pr::DIVIDE_BY256));
    w.rlr().write(|r| r.set_rl(0x0FFF));
    feed();
}

/// Feeds IWDG1 (harmless when it is not running).
pub fn feed() {
    pac::IWDG1
        .kr()
        .write(|k| k.set_key(pac::iwdg::vals::Key::RESET));
}

/// The RTC's bus clock and backup-domain write access, before the first
/// backup register is read or written (the fault handler included).
fn backup_access() {
    pac::RCC.apb4enr().modify(|r| r.set_rtcapben(true));
    pac::PWR.cr1().modify(|r| r.set_dbp(true));
    cortex_m::asm::dsb();
}

fn request_read() -> u32 {
    pac::RTC.bkpr(0).read().bkp()
}

fn request_write(w: u32) {
    pac::RTC.bkpr(0).write(|r| r.set_bkp(w));
}

fn mark_read() -> u32 {
    pac::RTC.bkpr(h7_mark::MARK_REGISTER).read().bkp()
}

fn mark_write(w: u32) {
    pac::RTC
        .bkpr(h7_mark::MARK_REGISTER)
        .write(|r| r.set_bkp(w));
}

// --- pins ---------------------------------------------------------------------

/// A pin by its code (`port << 4 | number`, the board image's form).
fn pin(code: u8) -> embassy_stm32::Peri<'static, AnyPin> {
    // SAFETY: OxiBoot owns the whole chip; every pin it takes this way
    // comes from the board image (LED, button) or the MCU table (VBUS),
    // is taken once, and is not one of the pins the HAL handed out by
    // type (USB's PA11 and PA12 are not board-image pins).
    unsafe { AnyPin::steal(code) }
}

fn read_line(code: u8, pull: Pull) -> bool {
    if code == oxi_board::image::NONE {
        return false;
    }
    let i = Input::new(pin(code), pull);
    cortex_m::asm::delay(2000);
    i.is_high()
}

// --- start ----------------------------------------------------------------------

/// The core's steps and the H7 plan (caches off first), then the firmware.
fn jump(e: check::Entry) -> ! {
    crate::arm::hand_over(handover::h7::PLAN, e)
}

fn idle() -> ! {
    loop {
        feed();
        cortex_m::asm::delay(1_000_000);
    }
}

#[entry]
fn main() -> ! {
    watchdog_stretch();
    backup_access();
    let request = Request::decode(request_read());
    let skip = h7_mark::skip(mark_read());
    let cfg = if skip.board_image {
        BootConfig::defaults(
            &CHIP,
            Source::Damaged(oxi_board::image::ImageError::BadChecksum),
        )
    } else {
        bootdata::read(
            mapped(CHIP.board_image.origin, CHIP.board_image.length),
            &CHIP,
        )
    };
    let p = embassy_stm32::init(stm32h7_usb::config());
    backup_access();
    feed();

    let button = cfg.button.is_some_and(|b| {
        let pull = if b.high { Pull::Down } else { Pull::Up };
        read_line(b.pin, pull) == b.high
    });
    let vbus = read_line(cfg.vbus, Pull::Down);
    let entry = if skip.slot_a {
        Err(Refusal::Vectors)
    } else {
        check::firmware(
            mapped(CHIP.slot_a.origin, CHIP.slot_a.length),
            &CHIP,
            VERSION,
        )
    };
    feed();
    let action = decide::decide(&Inputs {
        request,
        button,
        vbus,
        firmware: entry.is_ok(),
        wait_ms: cfg.wait_ms,
    });
    let timeout_ms = match (action, entry) {
        (Action::Jump { trial }, Ok(e)) => {
            request_write(Request::trial_word(trial));
            jump(e)
        }
        (Action::Off, _) => {
            request_write(0);
            idle()
        }
        (Action::Dfu { timeout_ms, .. }, _) => {
            request_write(0);
            timeout_ms
        }
        (Action::Jump { .. }, Err(_)) => None, // decide never does this
    };

    let mut cp =
        cortex_m::Peripherals::take().unwrap_or_else(|| cortex_m::peripheral::SCB::sys_reset());
    let led = cfg.led.map(|l| {
        (
            Output::new(pin(l.pin), Level::from(!l.high), Speed::Low),
            l.high,
        )
    });
    let usb_pins = UsbPins {
        otg: p.USB_OTG_FS,
        dp: p.PA12,
        dm: p.PA11,
    };
    match stm32h7_usb::serve(usb_pins, cfg.uid(), timeout_ms, led, &mut cp) {
        // A download ended: the region it rewrote is whole again (the
        // mark), then start again as on the F4.
        End::Downloaded(t) => {
            mark_write(h7_mark::after_download(mark_read(), t));
            request_write(if t == Target::Firmware {
                boot_request::BOOT
            } else {
                boot_request::STAY
            });
            cortex_m::peripheral::SCB::sys_reset()
        }
        // The wait ran out with no download: start the firmware (the
        // decision gave a timeout only with a valid one).
        End::TimedOut => match entry {
            Ok(e) => {
                request_write(Request::trial_word(decide::next_trial(request)));
                jump(e)
            }
            Err(_) => cortex_m::peripheral::SCB::sys_reset(),
        },
        End::Stopped => cortex_m::peripheral::SCB::sys_reset(),
    }
}
