// SPDX-License-Identifier: BSD-3-Clause
//! The I/O executor's root task (`io_main`): builds the USB stack and
//! starts the tasks the placement puts there; the USB device task.

use core::sync::atomic::Ordering;

use embassy_executor::Spawner;
use embassy_stm32::{peripherals, usb};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use static_cell::StaticCell;

#[cfg(oxi_traffic)]
use crate::adsb;
use crate::baro::baro_task;
#[cfg(oxi_dshot_capture)]
use crate::bdshot;
#[cfg(not(oxi_dual_core))]
use crate::gnss;
use crate::link::mavlink_link;
use crate::shared::{BARO_STARTING, BARO_STATE};
#[cfg(oxi_dual_core)]
use crate::target::hal_words;
use crate::target::stack;
use crate::target::transport::{Transport, radio_link};
use crate::target::usb_io::{USB_PACKET, UsbResetHook, UsbTx, usb_rx};
use crate::target::{BaroStart, Irqs};
use crate::{battery, escid, led, log, mag, osd, params, ports, rc, syslink, vtx};

/// The USB full-speed peripheral and its two data pins (MCU-fixed, PA12
/// and PA11, not board-specific): what `io_main` builds the USB stack on.
pub(crate) struct UsbPeri {
    pub(crate) otg: embassy_stm32::Peri<'static, peripherals::USB_OTG_FS>,
    pub(crate) dp: embassy_stm32::Peri<'static, peripherals::PA12>,
    pub(crate) dm: embassy_stm32::Peri<'static, peripherals::PA11>,
}

/// The I/O executor's root: starts every I/O task the generated placement
/// puts there (`io_spawns!`, in `tasks.toml` order), then runs its root
/// (`io_root!`, MAVLink over USB). Only `Send` values cross into it
/// (peripheral singletons, the board image, the baro driver); the USB stack
/// is built here, inside the executor that runs it. Each task's start code
/// is its arm of `start!`; whether it starts is decided here at boot, from
/// the board image (ADR-0008).
#[embassy_executor::task]
pub(crate) async fn io_main(
    usb: UsbPeri,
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
    let UsbPeri { otg, dp, dm } = usb;
    let driver = usb::Driver::new_fs(otg, Irqs, dp, dm, EP_OUT.init([0; 256]), usb_cfg);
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
            // The reply decoder exists only where the MCU has reply
            // capture (`oxi_dshot_capture`).
            #[cfg(oxi_dshot_capture)]
            if bdshot::running() {
                spawner.spawn(bdshot::task().unwrap());
            }
        };
        (led) => {
            if let Some(l) = led {
                spawner.spawn(led::task(l).unwrap());
            }
        };
        (stack) => {
            spawner.spawn(stack::task().unwrap());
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
            if let Some(port) = ports.gnss.as_ref().and_then(gnss::setup) {
                spawner.spawn(gnss::task(port, t0_us).unwrap());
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
            mavlink_link(Transport::Usb(UsbTx::new(tx))).await
        }};
    }
    io_spawns!(start);
    // The other image configures its pins from here on (ADR-0031 P8b): the
    // GPIO registers are shared, and their read-modify-writes from two
    // cores must not overlap with this image's set-up.
    #[cfg(oxi_shm)]
    hal_words::set_m7_ready();
    io_root!(start)
}

#[embassy_executor::task]
pub(crate) async fn usb_task(
    mut dev: embassy_usb::UsbDevice<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>,
) -> ! {
    dev.run().await
}
