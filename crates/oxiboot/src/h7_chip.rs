// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot on the STM32H7 family (ADR-0042, "H7 family"): the start
//! sequence of part 3 around the library's decision and write path, with
//! the family's rules from [`oxiboot::h7`] (host-tested). Prepared without
//! a board: built and checked for size, not yet run (the bench steps are
//! in the ADR).
//!
//! 1. If the option bytes start IWDG1, stretch and feed it.
//! 2. Backup-domain access; read the request word (RTC backup register 0)
//!    and the ECC-fault mark (register 1).
//! 3. Read the board image region unless the mark says it faulted.
//! 4. Clocks: the core stays on the HSI (64 MHz), USB takes HSI48 trimmed
//!    by the CRS from the host's start-of-frame: no PLL, no crystal.
//! 5. Read the button and VBUS; check the firmware in slot A unless the
//!    mark says it faulted.
//! 6. Decide. Start: write the trial mark, put the chip back to its reset
//!    state (`h7::PLAN`: caches off first), jump. DFU: USB with the three
//!    regions until a download ends (reset) or the wait runs out (start).
//!    Off: idle.
//!
//! A read of a half-written flash word (a power cut while programming)
//! is a double ECC error and a bus fault: the fault handler records the
//! region in the mark and resets, so the next start skips it.
//!
//! Nothing here names a board or a chip: the layout, the sectors, the
//! program unit and the pins come from the MCU table and the board image.

use core::cell::Cell;
use core::future::poll_fn;
use core::ptr::write_volatile;
use core::task::Poll;

use cortex_m_rt::{ExceptionFrame, entry, exception};
use embassy_stm32::gpio::{AnyPin, Input, Level, Output, Pull, Speed};
use embassy_stm32::pac;
use embassy_stm32::rcc::{Hsi48Config, Sysclk, VoltageScale, mux::Usbsel};
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use embassy_usb::class::dfu::consts::{DfuAttributes, Status};
use embassy_usb::class::dfu::dfu_mode::{self, DfuState};
use embassy_usb::control::{InResponse, OutResponse, Request as ControlRequest};
use embassy_usb::msos::{self, windows_version};
use embassy_usb::types::{InterfaceNumber, StringIndex};
use embassy_usb::{Builder, UsbVersion};
use oxi_board::boot_request::{self, Request};

use oxiboot::bootdata::{self, BootConfig, Source};
use oxiboot::check::{self, Refusal};
use oxiboot::chip::{CHIP, VERSION};
use oxiboot::decide::{self, Action, Inputs};
use oxiboot::h7;
use oxiboot::ident;
use oxiboot::writer::{CHUNK, Fault, Flash, Target, Writer};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// The DFU transfer size (one chunk; the H7 write path gathers two).
const BLOCK: usize = CHUNK;
/// The same WinUSB interface GUID as the F4 build: the host tool finds
/// OxiBoot by it whatever the chip.
const DEVICE_INTERFACE_GUIDS: &[&str] = &["{7C4A55E2-3B0D-4F57-9F0B-0B1A7E5D2C42}"];
/// The DWT's lock access key (the Cortex-M7 keeps the DWT locked).
const DWT_UNLOCK: u32 = 0xC5AC_CE55;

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
    let new = h7::fault_mark(old, sr, far, &CHIP);
    if new != old {
        mark_write(new);
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// A view of the flash, `len` bytes at `addr` (memory-mapped).
fn mapped(addr: u32, len: u32) -> &'static [u8] {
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
    if !h7::hardware_watchdog(pac::FLASH.optsr_cur().read().0) {
        return;
    }
    let w = pac::IWDG1;
    w.kr().write(|k| k.set_key(pac::iwdg::vals::Key::ENABLE));
    w.pr()
        .write(|p| p.set_pr(pac::iwdg::vals::Pr::DIVIDE_BY256));
    w.rlr().write(|r| r.set_rl(0x0FFF));
    feed();
}

fn feed() {
    pac::IWDG1
        .kr()
        .write(|k| k.set_key(pac::iwdg::vals::Key::RESET));
}

/// The RTC's bus clock and backup-domain write access, once, before the
/// first backup register is read or written (the fault handler included).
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
    pac::RTC.bkpr(h7::MARK_REGISTER).read().bkp()
}

fn mark_write(w: u32) {
    pac::RTC.bkpr(h7::MARK_REGISTER).write(|r| r.set_bkp(w));
}

fn rcc_config() -> Config {
    let mut c = Config::default();
    c.rcc.sys = Sysclk::HSI;
    c.rcc.pll1 = None;
    c.rcc.hse = None;
    c.rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    c.rcc.mux.usbsel = Usbsel::HSI48;
    c.rcc.voltage_scale = VoltageScale::Scale3;
    c
}

// --- time ---------------------------------------------------------------------

/// Milliseconds from the cycle counter (wraps handled).
struct Ms {
    last: u32,
    cycles_per_ms: u32,
    acc: u32,
    ms: u32,
}

impl Ms {
    fn new(sys_hz: u32) -> Self {
        Self {
            last: cortex_m::peripheral::DWT::cycle_count(),
            cycles_per_ms: (sys_hz / 1000).max(1),
            acc: 0,
            ms: 0,
        }
    }
    fn now(&mut self) -> u32 {
        let c = cortex_m::peripheral::DWT::cycle_count();
        self.acc = self.acc.wrapping_add(c.wrapping_sub(self.last));
        self.last = c;
        self.ms = self.ms.wrapping_add(self.acc / self.cycles_per_ms);
        self.acc %= self.cycles_per_ms;
        self.ms
    }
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

// --- flash ----------------------------------------------------------------------

/// The flash controller, driven from the library's rules: sectors by bank
/// and number (`h7::place`), whole flash words (`h7::words_ok`), the
/// status read by `h7::outcome` (a double ECC error refuses).
struct H7Flash;

impl H7Flash {
    fn bank(b: u8) -> pac::flash::Bank {
        pac::FLASH.bank(usize::from(b))
    }

    fn unlock(b: u8) {
        let r = Self::bank(b);
        if r.cr().read().0 & h7::CR_LOCK != 0 {
            r.keyr().write_value(h7::KEYS[0]);
            r.keyr().write_value(h7::KEYS[1]);
        }
    }

    fn finish(b: u8) -> Result<(), Fault> {
        let r = Self::bank(b);
        let mut sr = r.sr().read().0;
        while !h7::idle(sr) {
            feed();
            sr = r.sr().read().0;
        }
        r.cr().write_value(pac::flash::regs::Cr(h7::CR_PSIZE_X32));
        h7::outcome(sr).map_err(|_| Fault)
    }
}

impl Flash for H7Flash {
    fn erase(&mut self, n: usize) -> Result<(), Fault> {
        let p = h7::place(&CHIP, n).ok_or(Fault)?;
        let r = Self::bank(p.bank);
        Self::unlock(p.bank);
        feed();
        r.ccr().write_value(pac::flash::regs::Ccr(h7::CCR_ALL));
        let cr = h7::erase_cr(p.snb);
        r.cr().write_value(pac::flash::regs::Cr(cr));
        r.cr().write_value(pac::flash::regs::Cr(cr | h7::CR_START));
        cortex_m::asm::dsb();
        let res = Self::finish(p.bank);
        feed();
        res
    }

    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        if !h7::words_ok(addr, data.len(), CHIP.program_bytes) {
            return Err(Fault);
        }
        let bank = h7::bank_of(addr).ok_or(Fault)?;
        let r = Self::bank(bank);
        Self::unlock(bank);
        let unit = CHIP.program_bytes as usize;
        for (i, word) in data.chunks_exact(unit).enumerate() {
            feed();
            r.ccr().write_value(pac::flash::regs::Ccr(h7::CCR_ALL));
            r.cr().write_value(pac::flash::regs::Cr(h7::PROGRAM_CR));
            cortex_m::asm::dsb();
            let at = addr + (i * unit) as u32;
            for (k, w) in word.chunks_exact(4).enumerate() {
                let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                // SAFETY: `at` is a flash-word boundary inside the bank
                // (`words_ok`), erased by the write path before; with PG
                // set, these eight aligned 32-bit writes fill the
                // controller's word buffer in order, as RM0433 requires,
                // and nothing else writes the flash meanwhile.
                unsafe { write_volatile((at + 4 * k as u32) as *mut u32, v) };
            }
            cortex_m::asm::dsb();
            Self::finish(bank)?;
        }
        Ok(())
    }

    fn view(&self, addr: u32, len: u32) -> &[u8] {
        mapped(addr, len)
    }
}

// --- DFU ----------------------------------------------------------------------

struct Sink<'a> {
    writer: Writer<H7Flash, { h7::BUFFER }>,
    alt: &'a Cell<u8>,
    started: &'a Cell<bool>,
    leave: &'a Cell<Option<Target>>,
    done: Option<Target>,
}

fn status(code: u8) -> Status {
    match code {
        0x01 => Status::ErrTarget,
        0x04 => Status::ErrErase,
        0x06 => Status::ErrProg,
        0x07 => Status::ErrVerify,
        0x08 => Status::ErrAddress,
        _ => Status::ErrUnknown,
    }
}

impl dfu_mode::Handler for Sink<'_> {
    fn start(&mut self) -> Result<(), Status> {
        self.started.set(true);
        self.done = None;
        let t = Target::from_alt(self.alt.get()).ok_or(Status::ErrTarget)?;
        self.writer.start(t).map_err(|e| status(e.dfu_status()))
    }
    fn write(&mut self, data: &[u8]) -> Result<(), Status> {
        self.writer.write(data).map_err(|e| status(e.dfu_status()))
    }
    fn finish(&mut self) -> Result<(), Status> {
        let t = self.writer.finish().map_err(|e| status(e.dfu_status()))?;
        self.done = Some(t);
        Ok(())
    }
    fn system_reset(&mut self) {
        self.leave.set(self.done);
    }
}

/// The alternate settings (one per region) around embassy-usb's DFU
/// state machine, as in the F4 build.
struct Regions<'a> {
    dfu: DfuState<Sink<'a>>,
    alt: &'a Cell<u8>,
    names: [Option<StringIndex>; 3],
}

impl embassy_usb::Handler for Regions<'_> {
    fn reset(&mut self) {
        embassy_usb::Handler::reset(&mut self.dfu);
    }
    fn set_alternate_setting(&mut self, _iface: InterfaceNumber, alt: u8) {
        self.alt.set(alt);
    }
    fn control_out(&mut self, req: ControlRequest, data: &[u8]) -> Option<OutResponse> {
        self.dfu.control_out(req, data)
    }
    fn control_in<'a>(
        &'a mut self,
        req: ControlRequest,
        buf: &'a mut [u8],
    ) -> Option<InResponse<'a>> {
        self.dfu.control_in(req, buf)
    }
    fn get_string(&mut self, index: StringIndex, _lang: u16) -> Option<&str> {
        let i = self.names.iter().position(|&n| n == Some(index))?;
        Target::from_alt(u8::try_from(i).ok()?).map(Target::name)
    }
}

// --- start ----------------------------------------------------------------------

/// The core's steps and the H7 plan (caches off first), then the firmware.
fn jump(e: check::Entry) -> ! {
    crate::arm::hand_over(h7::PLAN, e)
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
    let word = request_read();
    let request = Request::decode(word);
    let skip = h7::skip(mark_read());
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
    let p = embassy_stm32::init(rcc_config());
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
    let timeout = match (action, entry) {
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

    // --- USB DFU ---
    let mut cp =
        cortex_m::Peripherals::take().unwrap_or_else(|| cortex_m::peripheral::SCB::sys_reset());
    // SAFETY: the DWT's lock access register takes only this key; writing
    // it unlocks the cycle counter's registers and changes nothing else.
    unsafe { cp.DWT.lar.write(DWT_UNLOCK) };
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();
    let mut led = cfg.led.map(|l| {
        (
            Output::new(pin(l.pin), Level::from(!l.high), Speed::Low),
            l.high,
        )
    });

    let mut ep_out = [0u8; 256];
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = Driver::new_fs(p.USB_OTG_FS, Irqs, p.PA12, p.PA11, &mut ep_out, usb_cfg);
    let ids = if oxi_board::usb_id::OXIBOOT.assigned {
        oxi_board::usb_id::OXIBOOT
    } else {
        oxi_board::usb_id::UsbId {
            vid: 0x1209,
            pid: 0x0001,
            assigned: false,
        }
    };
    let mut dev = embassy_usb::Config::new(ids.vid, ids.pid);
    dev.manufacturer = Some("Oxipilot");
    let mut product = [0u8; ident::LEN];
    dev.product = Some(ident::product(&mut product, &CHIP, VERSION, cfg.uid()));
    dev.device_release = 0xB000 | (VERSION >> 16) as u16 & 0x0FFF;
    dev.bcd_usb = UsbVersion::TwoOne;
    dev.max_packet_size_0 = 64;

    let mut config_desc = [0u8; 256];
    let mut bos_desc = [0u8; 64];
    let mut msos_desc = [0u8; 256];
    let mut control = [0u8; BLOCK + 64];
    let mut builder = Builder::new(
        driver,
        dev,
        &mut config_desc,
        &mut bos_desc,
        &mut msos_desc,
        &mut control,
    );
    builder.msos_descriptor(windows_version::WIN8_1, 0x20);
    builder.msos_feature(msos::CompatibleIdFeatureDescriptor::new("WINUSB", ""));
    builder.msos_feature(msos::RegistryPropertyFeatureDescriptor::new(
        "DeviceInterfaceGUIDs",
        msos::PropertyData::RegMultiSz(DEVICE_INTERFACE_GUIDS),
    ));

    let alt = Cell::new(0u8);
    let started = Cell::new(false);
    let leave = Cell::new(None);
    let sink = Sink {
        writer: Writer::new(H7Flash, CHIP, VERSION),
        alt: &alt,
        started: &started,
        leave: &leave,
        done: None,
    };
    let attrs = DfuAttributes::CAN_DOWNLOAD | DfuAttributes::WILL_DETACH;
    let mut names = [None; 3];
    {
        let mut func = builder.function(0x00, 0x00, 0x00);
        let mut iface = func.interface();
        for (i, _) in Target::ALL.iter().enumerate() {
            let s = iface.string();
            names[i] = Some(s);
            let mut a = iface.alt_setting(0xFE, 0x01, 0x02, Some(s));
            a.descriptor(
                0x21,
                &[
                    attrs.bits(),
                    0xC4,
                    0x09, // detach timeout 2500 ms (unused in DFU mode)
                    (BLOCK & 0xFF) as u8,
                    (BLOCK >> 8) as u8,
                    0x10,
                    0x01, // DFU 1.1
                ],
            );
        }
    }
    let mut regions = Regions {
        dfu: DfuState::new(sink, attrs),
        alt: &alt,
        names,
    };
    builder.handler(&mut regions);
    let mut device = builder.build();

    let mut ms = Ms::new(h7::SYS_HZ);
    let t0 = ms.now();
    let mut left_at: Option<(u32, Target)> = None;
    let supervise = poll_fn(|cx| {
        feed();
        let now = ms.now();
        if let Some((l, ledhigh)) = led.as_mut() {
            let on = (now / 200).is_multiple_of(2);
            l.set_level(Level::from(on == *ledhigh));
        }
        if let (None, Some(t)) = (left_at, leave.get()) {
            left_at = Some((now, t));
        }
        if let Some((at, t)) = left_at
            && now.wrapping_sub(at) > 100
        {
            return Poll::Ready(Some(t));
        }
        if let Some(limit) = timeout
            && !started.get()
            && now.wrapping_sub(t0) > limit
        {
            return Poll::Ready(None);
        }
        cx.waker().wake_by_ref();
        Poll::Pending
    });
    let out = embassy_futures::block_on(embassy_futures::select::select(device.run(), supervise));
    match out {
        // A download ended: the region it rewrote is whole again (the
        // mark), then start again as on the F4.
        embassy_futures::select::Either::Second(Some(t)) => {
            mark_write(h7::after_download(mark_read(), t));
            request_write(if t == Target::Firmware {
                boot_request::BOOT
            } else {
                boot_request::STAY
            });
            cortex_m::peripheral::SCB::sys_reset()
        }
        embassy_futures::select::Either::Second(None) => match entry {
            Ok(e) => {
                request_write(Request::trial_word(decide::next_trial(request)));
                jump(e)
            }
            Err(_) => cortex_m::peripheral::SCB::sys_reset(),
        },
        embassy_futures::select::Either::First(_) => cortex_m::peripheral::SCB::sys_reset(),
    }
}
