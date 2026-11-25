// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot on the STM32F4 family (ADR-0042 OB2): the start sequence of
//! part 3 around the library's decision and write path.
//!
//! 1. Stretch and feed the independent watchdog (if a hardware-watchdog
//!    option bit started it, a 2 s sector erase would outlast its reset
//!    value).
//! 2. Read the request word (RTC backup register 0).
//! 3. Read the board image region; the crystal from it, or measured.
//! 4. Clocks: the PLL at 168 MHz with 48 MHz for USB.
//! 5. Read the button and VBUS; check the firmware in slot A.
//! 6. Decide. Start: write the trial mark, put the chip back to its reset
//!    clocks and peripherals, jump. DFU: USB with the three regions until a
//!    download ends (reset) or the wait runs out (start). Off: idle.
//!
//! Nothing here drives a pin other than the LED; the board image names it.

use core::cell::Cell;
use core::future::poll_fn;
use core::task::Poll;

use cortex_m_rt::entry;
use embassy_stm32::gpio::{AnyPin, Input, Level, Output, Pull, Speed};
use embassy_stm32::pac;
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllSource,
    Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{Config, bind_interrupts, peripherals};
use embassy_usb::class::dfu::consts::{DfuAttributes, Status};
use embassy_usb::class::dfu::dfu_mode::{self, DfuState};
use embassy_usb::control::{InResponse, OutResponse, Request as ControlRequest};
use embassy_usb::msos::{self, windows_version};
use embassy_usb::types::{InterfaceNumber, StringIndex};
use embassy_usb::{Builder, UsbVersion};
use oxi_board::boot_request::{self, Request};

use oxiboot::chip::{CHIP, VERSION};
use oxiboot::decide::{self, Action, Inputs};
use oxiboot::writer::{CHUNK, Fault, Flash, Target, Writer};
use oxiboot::{bootdata, check, clock, ident};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// The DFU transfer size (one write-path chunk per block).
const BLOCK: usize = CHUNK;
/// Our WinUSB device interface GUID (any fixed GUID: the host tool finds
/// OxiBoot by it on Windows).
const DEVICE_INTERFACE_GUIDS: &[&str] = &["{7C4A55E2-3B0D-4F57-9F0B-0B1A7E5D2C42}"];

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// A view of the flash, `len` bytes at `addr` (memory-mapped).
fn mapped(addr: u32, len: u32) -> &'static [u8] {
    // SAFETY: `addr..addr + len` is inside the chip's flash (the layout's
    // regions, checked at build time by `oxi_board::layout`), which is
    // always mapped and readable; the slice is only read, and a write to
    // the same range goes through the flash controller, not this slice.
    unsafe { core::slice::from_raw_parts(addr as *const u8, len as usize) }
}

// --- watchdog, request word -------------------------------------------------

fn watchdog_stretch() {
    let w = pac::IWDG;
    w.kr().write(|k| k.set_key(pac::iwdg::vals::Key::ENABLE));
    w.pr()
        .write(|p| p.set_pr(pac::iwdg::vals::Pr::DIVIDE_BY256));
    w.rlr().write(|r| r.set_rl(0x0FFF));
    feed();
}

fn feed() {
    pac::IWDG
        .kr()
        .write(|k| k.set_key(pac::iwdg::vals::Key::RESET));
}

fn request_read() -> u32 {
    pac::RTC.bkpr(0).read().bkp()
}

fn request_write(w: u32) {
    pac::RCC.apb1enr().modify(|r| r.set_pwren(true));
    pac::PWR.cr1().modify(|r| r.set_dbp(true));
    pac::RTC.bkpr(0).write(|r| r.set_bkp(w));
}

// --- crystal ------------------------------------------------------------------

/// Measures the crystal against the HSI (the core still runs on it, 16 MHz
/// after reset): TIM11's input 1 is switched to the crystal divided by
/// RTCPRE, and the timer counts HSI ticks over 64 captures of every 8th
/// edge. `None`: no crystal started.
fn measure_hse() -> Option<u8> {
    const RTCPRE: u32 = 31;
    const ICPSC: u32 = 8;
    const PERIODS: u32 = 64;
    let rcc = pac::RCC;
    rcc.cr().modify(|w| w.set_hseon(true));
    let mut n = 0u32;
    while !rcc.cr().read().hserdy() {
        n += 1;
        if n > 400_000 {
            rcc.cr().modify(|w| w.set_hseon(false));
            return None;
        }
    }
    rcc.cfgr().modify(|w| w.set_rtcpre(RTCPRE as u8));
    rcc.apb2enr().modify(|w| w.set_tim11en(true));
    let t = pac::TIM11;
    // TIM11_OR.TI1_RMP = 0b10: HSE_RTC on input 1 (RM0090, not opened).
    t.or().write_value(0b10);
    t.psc().write_value(0);
    t.arr().write(|w| w.set_arr(0xFFFF));
    t.ccmr_input(0).write(|w| {
        w.set_ccs(0, pac::timer::vals::CcmrInputCcs::TI4);
        w.set_icpsc(0, 3); // every 8th edge
    });
    t.ccer().write(|w| w.set_cce(0, true));
    t.egr().write(|w| w.set_ug(true));
    t.cr1().write(|w| w.set_cen(true));
    let capture = || {
        let mut k = 0u32;
        loop {
            if t.sr().read().ccif(0) {
                return Some(t.ccr(0).read().ccr());
            }
            k += 1;
            if k > 200_000 {
                return None;
            }
        }
    };
    let mut ticks = 0u32;
    let mut ok = true;
    if let Some(mut last) = capture() {
        for _ in 0..PERIODS {
            match capture() {
                Some(c) => {
                    ticks += u32::from(c.wrapping_sub(last));
                    last = c;
                }
                None => {
                    ok = false;
                    break;
                }
            }
        }
    } else {
        ok = false;
    }
    t.cr1().write(|w| w.set_cen(false));
    t.or().write_value(0);
    rcc.apb2enr().modify(|w| w.set_tim11en(false));
    rcc.cfgr().modify(|w| w.set_rtcpre(0));
    rcc.cr().modify(|w| w.set_hseon(false));
    if !ok {
        return None;
    }
    clock::hse_mhz(16_000_000, ticks, PERIODS, RTCPRE * ICPSC)
}

fn rcc_config(hse_mhz: Option<u8>) -> (Config, u32) {
    let mut c = Config::default();
    let src = u32::from(hse_mhz.unwrap_or(16));
    let pll = clock::pll_for(src).unwrap_or(clock::Pll {
        prediv: 8,
        mul: 168,
        divp: 2,
        divq: 7,
    });
    if let Some(mhz) = hse_mhz {
        c.rcc.hse = Some(Hse {
            freq: Hertz(u32::from(mhz) * 1_000_000),
            mode: HseMode::Oscillator,
        });
        c.rcc.pll_src = PllSource::HSE;
    } else {
        c.rcc.pll_src = PllSource::HSI;
    }
    c.rcc.pll = Some(Pll {
        prediv: PllPreDiv::from_bits(pll.prediv),
        mul: PllMul::from_bits(pll.mul),
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::from_bits(pll.divq)),
        divr: None,
    });
    c.rcc.ahb_pre = AHBPrescaler::DIV1;
    c.rcc.apb1_pre = APBPrescaler::DIV4;
    c.rcc.apb2_pre = APBPrescaler::DIV2;
    c.rcc.sys = Sysclk::PLL1_P;
    (c, pll.sys_hz(src))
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

struct F4Flash {
    f: embassy_stm32::flash::Flash<'static, embassy_stm32::flash::Blocking>,
}

impl Flash for F4Flash {
    fn erase(&mut self, n: usize) -> Result<(), Fault> {
        let s = CHIP.sectors.get(n).ok_or(Fault)?;
        let from = s.origin - embassy_stm32::flash::FLASH_BASE as u32;
        feed();
        let r = self
            .f
            .blocking_erase(from, from + s.length)
            .map_err(|_| Fault);
        feed();
        r
    }
    fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), Fault> {
        feed();
        let off = addr - embassy_stm32::flash::FLASH_BASE as u32;
        self.f.blocking_write(off, data).map_err(|_| Fault)
    }
    fn view(&self, addr: u32, len: u32) -> &[u8] {
        mapped(addr, len)
    }
}

// --- DFU ----------------------------------------------------------------------

struct Sink<'a> {
    writer: Writer<F4Flash>,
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
        // Called while the host's GETSTATUS is answered: the main loop
        // resets a little later, so the answer still goes out.
        self.leave.set(self.done);
    }
}

/// embassy-usb's DFU state machine serves one alternate setting; this
/// wrapper adds ours (one per region) and their names, and tells the sink
/// which one the host chose.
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

/// Puts clocks and peripherals back to their reset state, then starts the
/// firmware at `e`.
fn jump(e: check::Entry) -> ! {
    cortex_m::interrupt::disable();
    // SAFETY: interrupts are off and nothing else runs; these are the
    // core's own registers (SysTick, NVIC) written to their reset values.
    unsafe {
        let p = cortex_m::Peripherals::steal();
        p.SYST.csr.write(0);
        for i in 0..8 {
            p.NVIC.icer[i].write(0xFFFF_FFFF);
            p.NVIC.icpr[i].write(0xFFFF_FFFF);
        }
    }
    let rcc = pac::RCC;
    // Every peripheral OxiBoot used (USB, GPIO, timers, PWR) through its
    // reset line; the backup domain (the request word) is not on these.
    rcc.ahb1rstr()
        .write_value(pac::rcc::regs::Ahb1rstr(0xFFFF_FFFF));
    rcc.ahb1rstr().write_value(pac::rcc::regs::Ahb1rstr(0));
    rcc.ahb2rstr()
        .write_value(pac::rcc::regs::Ahb2rstr(0xFFFF_FFFF));
    rcc.ahb2rstr().write_value(pac::rcc::regs::Ahb2rstr(0));
    rcc.apb1rstr()
        .write_value(pac::rcc::regs::Apb1rstr(0xFFFF_FFFF));
    rcc.apb1rstr().write_value(pac::rcc::regs::Apb1rstr(0));
    rcc.apb2rstr()
        .write_value(pac::rcc::regs::Apb2rstr(0xFFFF_FFFF));
    rcc.apb2rstr().write_value(pac::rcc::regs::Apb2rstr(0));
    // Back to the HSI, PLL and crystal off (the firmware sets its own).
    rcc.cr().modify(|w| w.set_hsion(true));
    while !rcc.cr().read().hsirdy() {}
    rcc.cfgr().write_value(pac::rcc::regs::Cfgr(0));
    while rcc.cfgr().read().sws() != pac::rcc::vals::Sw::HSI {}
    rcc.cr().modify(|w| {
        w.set_pllon(false);
        w.set_hseon(false);
        w.set_csson(false);
    });
    rcc.cir().write_value(pac::rcc::regs::Cir(0x00FF_0000));
    // SAFETY: `e` passed `check::firmware`: its vector table is in slot A
    // on the table's alignment, its stack pointer inside RAM and its reset
    // vector a Thumb address inside the firmware. VTOR is written first so
    // the firmware's own vectors serve its first exception; `bootload`
    // loads the stack pointer and branches to the reset vector, never
    // returning.
    unsafe {
        let p = cortex_m::Peripherals::steal();
        p.SCB.vtor.write(e.vtor);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
        // The firmware expects the core as a reset leaves it: interrupts
        // not masked. Every interrupt line is disabled and cleared above
        // and SysTick is off, so nothing can fire between here and the
        // firmware's own setup. (Bench, OB4: without this the firmware
        // started with PRIMASK set and never served an interrupt.)
        p.SCB.icsr.write((1 << 25) | (1 << 27)); // clear pending SysTick and PendSV
        cortex_m::interrupt::enable();
        cortex_m::asm::bootload(e.vtor as *const u32)
    }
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
    let word = request_read();
    let request = Request::decode(word);
    let cfg = bootdata::read(
        mapped(CHIP.board_image.origin, CHIP.board_image.length),
        &CHIP,
    );
    let hse = cfg.hse_mhz.or_else(measure_hse);
    let (config, sys_hz) = rcc_config(hse);
    let p = embassy_stm32::init(config);
    feed();

    let button = cfg.button.is_some_and(|b| {
        let pull = if b.high { Pull::Down } else { Pull::Up };
        read_line(b.pin, pull) == b.high
    });
    let vbus = read_line(cfg.vbus, Pull::Down);
    let entry = check::firmware(
        mapped(CHIP.slot_a.origin, CHIP.slot_a.length),
        &CHIP,
        VERSION,
    );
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
        // Until the registry's pair is assigned (DL105): the test pair the
        // firmware uses today, told apart by its release number (DL131).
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
    let flash = F4Flash {
        f: embassy_stm32::flash::Flash::new_blocking(p.FLASH),
    };
    let sink = Sink {
        writer: Writer::new(flash, CHIP, VERSION),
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

    let mut ms = Ms::new(sys_hz);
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
        // A download ended: start again; after the firmware, straight into
        // it; after the board image or OxiBoot, back into OxiBoot.
        embassy_futures::select::Either::Second(Some(t)) => {
            request_write(if t == Target::Firmware {
                boot_request::BOOT
            } else {
                boot_request::STAY
            });
            cortex_m::peripheral::SCB::sys_reset()
        }
        // The wait ran out with no download: start the firmware (checked
        // above; the decision gave a timeout only with a valid one).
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
