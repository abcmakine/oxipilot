// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot's clocks and USB DFU device on the STM32H7: the core on the HSI
//! (64 MHz, no PLL), USB on HSI48 trimmed by the CRS from the host's
//! start-of-frame, so no crystal is measured or needed (the board image's
//! crystal is not read on the H7). The device serves the write path's
//! three regions, one DFU alternate setting each, until a download ends
//! or the wait runs out.

use core::cell::Cell;
use core::future::poll_fn;
use core::task::Poll;

use embassy_stm32::gpio::{Level, Output};
use embassy_stm32::rcc::{APBPrescaler, Hsi48Config, Sysclk, VoltageScale, mux::Usbsel};
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::{Config, Peri, bind_interrupts, peripherals};
use embassy_usb::class::dfu::consts::{DfuAttributes, Status};
use embassy_usb::class::dfu::dfu_mode::{self, DfuState};
use embassy_usb::control::{InResponse, OutResponse, Request as ControlRequest};
use embassy_usb::msos::{self, windows_version};
use embassy_usb::types::{InterfaceNumber, StringIndex};
use embassy_usb::{Builder, UsbVersion};

use oxiboot::chip::{CHIP, VERSION};
use oxiboot::h7_flash::BUFFER;
use oxiboot::ident;
use oxiboot::writer::{CHUNK, Target, Writer};

use crate::stm32h7_flash::H7Flash;
use crate::stm32h7_time::{self, Ms};

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

/// The core clock OxiBoot runs on: the HSI at its reset frequency.
pub const SYS_HZ: u32 = 64_000_000;
/// The DFU transfer size (one chunk; the H7 write path gathers two).
const BLOCK: usize = CHUNK;
/// The same WinUSB interface GUID as the F4 build: the host tool finds
/// OxiBoot by it whatever the chip.
const DEVICE_INTERFACE_GUIDS: &[&str] = &["{7C4A55E2-3B0D-4F57-9F0B-0B1A7E5D2C42}"];
/// After a download, the time the status answer gets before the reset.
const LEAVE_MS: u32 = 100;
/// The LED's blink half-period while in DFU.
const BLINK_MS: u32 = 200;

/// The clock configuration: HSI core, HSI48 with CRS for USB, voltage
/// scale 3 (its reset value). At scale 3 the APB buses run at most at
/// 50 MHz, so the 64 MHz HSI is halved for all four (embassy asserts the
/// limit; a panic there reset the chip in a loop on the first bench).
pub fn config() -> Config {
    let mut c = Config::default();
    c.rcc.sys = Sysclk::HSI;
    c.rcc.pll1 = None;
    c.rcc.hse = None;
    c.rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    c.rcc.mux.usbsel = Usbsel::HSI48;
    c.rcc.voltage_scale = VoltageScale::Scale3;
    c.rcc.apb1_pre = APBPrescaler::DIV2;
    c.rcc.apb2_pre = APBPrescaler::DIV2;
    c.rcc.apb3_pre = APBPrescaler::DIV2;
    c.rcc.apb4_pre = APBPrescaler::DIV2;
    c
}

/// How the USB session ended.
pub enum End {
    /// A download to this region finished.
    Downloaded(Target),
    /// The wait ran out with no download.
    TimedOut,
    /// The USB stack stopped.
    Stopped,
}

/// The LED blinked while in DFU: the pin and whether high is on.
pub type Led = (Output<'static>, bool);

/// The USB OTG FS peripheral and its pins.
pub struct UsbPins {
    /// The peripheral.
    pub otg: Peri<'static, peripherals::USB_OTG_FS>,
    /// D+.
    pub dp: Peri<'static, peripherals::PA12>,
    /// D-.
    pub dm: Peri<'static, peripherals::PA11>,
}

struct Sink<'a> {
    writer: Writer<H7Flash, BUFFER>,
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

/// Serves DFU until a download ends, the wait (`timeout_ms`, `None`: no
/// limit) runs out before any download began, or USB stops.
pub fn serve(
    usb_pins: UsbPins,
    uid: &str,
    timeout_ms: Option<u32>,
    mut led: Option<Led>,
    cp: &mut cortex_m::Peripherals,
) -> End {
    stm32h7_time::start(cp);
    let mut ep_out = [0u8; 256];
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = Driver::new_fs(
        usb_pins.otg,
        Irqs,
        usb_pins.dp,
        usb_pins.dm,
        &mut ep_out,
        usb_cfg,
    );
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
    dev.product = Some(ident::product(&mut product, &CHIP, VERSION, uid));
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

    let mut ms = Ms::new(SYS_HZ);
    let t0 = ms.now();
    let mut left_at: Option<(u32, Target)> = None;
    let supervise = poll_fn(|cx| {
        crate::stm32h7::feed();
        let now = ms.now();
        if let Some((l, high)) = led.as_mut() {
            let on = (now / BLINK_MS).is_multiple_of(2);
            l.set_level(Level::from(on == *high));
        }
        if let (None, Some(t)) = (left_at, leave.get()) {
            left_at = Some((now, t));
        }
        if let Some((at, t)) = left_at
            && now.wrapping_sub(at) > LEAVE_MS
        {
            return Poll::Ready(End::Downloaded(t));
        }
        if let Some(limit) = timeout_ms
            && !started.get()
            && now.wrapping_sub(t0) > limit
        {
            return Poll::Ready(End::TimedOut);
        }
        cx.waker().wake_by_ref();
        Poll::Pending
    });
    match embassy_futures::block_on(embassy_futures::select::select(device.run(), supervise)) {
        embassy_futures::select::Either::Second(end) => end,
        embassy_futures::select::Either::First(_) => End::Stopped,
    }
}
