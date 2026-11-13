// SPDX-License-Identifier: GPL-3.0-or-later
//! RC receiver link (CRSF / ExpressLRS) on the UART the board image names
//! `crsf`.
//!
//! Bench stage: the bytes are parsed and counted, the receiver is pinged
//! once a second and its `DEVICE_INFO` answer is kept, and the first four
//! channels are shown in STATUSTEXT. **Nothing is handed to the core yet**,
//! so RC cannot arm or move anything; that is the next step, after the link
//! is proven.

use core::sync::atomic::{AtomicU16, AtomicU32, AtomicUsize, Ordering};

use oxi_board::image::BoardImage;
use oxi_bus::Topic;
use oxi_drivers::Rc as _;
use oxi_drivers::rc::crsf::{self, DeviceInfo};
use platform_embassy::uart::{IDLE, Ring, Uart};

/// CRSF on ExpressLRS receivers (default; configurable on the receiver).
pub const BAUD: u32 = 420_000;

/// Bytes from the USART interrupt.
pub static RX: Ring<512> = Ring::new();
/// Register block of the RC USART (0: none), for the interrupt handler.
pub static BASE: AtomicUsize = AtomicUsize::new(0);
static GOOD: AtomicU32 = AtomicU32::new(0);
static BAD: AtomicU32 = AtomicU32::new(0);
static INFOS: AtomicU32 = AtomicU32::new(0);
static PINGS: AtomicU32 = AtomicU32::new(0);
static DEVICE: Topic<DeviceInfo, 1> = Topic::new();
static CH: [AtomicU16; 4] = [const { AtomicU16::new(0) }; 4];
/// USART instance in use (0: none found).
pub static INSTANCE: AtomicUsize = AtomicUsize::new(0);

/// The USART for RC from the image, set up at [`BAUD`].
pub fn setup(b: &BoardImage) -> Option<Uart> {
    let u = b
        .uarts
        .iter()
        .flatten()
        .find(|u| u.function.as_str() == "crsf")?;
    let uart = Uart::init(u, BAUD).ok()?;
    BASE.store(uart.base(), Ordering::Release);
    INSTANCE.store(usize::from(u.instance), Ordering::Relaxed);
    Some(uart)
}

/// Interrupt body for whichever USART carries RC.
pub fn on_interrupt() {
    let base = BASE.load(Ordering::Acquire);
    if base != 0 {
        Uart::from_base(base).on_interrupt(&RX);
    }
}

/// Parses the stream and pings the receiver once a second.
#[embassy_executor::task]
pub async fn task(uart: Uart) -> ! {
    let mut parser = crsf::Driver::new(core_types::SensorId(0));
    let mut tick: u32 = 0;
    loop {
        while let Some(v) = RX.pop() {
            if v == IDLE {
                parser.idle();
                continue;
            }
            if let Some(rc) = parser.push(v.to_le_bytes()[0], core_types::Timestamp::ZERO) {
                for (slot, &us) in CH.iter().zip(rc.channels.iter()) {
                    slot.store(us, Ordering::Relaxed);
                }
            }
        }
        let c = parser.counters();
        GOOD.store(c.good, Ordering::Relaxed);
        BAD.store(c.bad_crc, Ordering::Relaxed);
        INFOS.store(c.device_info, Ordering::Relaxed);
        if let Some(d) = parser.device() {
            DEVICE.publish(d);
        }
        if tick.is_multiple_of(1000) {
            uart.write(&crsf::ping_frame());
            let _ = PINGS.fetch_add(1, Ordering::Relaxed);
        }
        tick = tick.wrapping_add(1);
        embassy_time::Timer::after_millis(1).await;
    }
}

/// `rc usart2 rx B ok G bad X ping P info I`.
pub fn link_text(t: &mut impl core::fmt::Write) {
    let _ = write!(
        t,
        "rc usart{} rx {} ok {} bad {} ping {} info {}",
        INSTANCE.load(Ordering::Relaxed),
        RX.received(),
        GOOD.load(Ordering::Relaxed),
        BAD.load(Ordering::Relaxed),
        PINGS.load(Ordering::Relaxed),
        INFOS.load(Ordering::Relaxed)
    );
}

/// `rc dev <name> v<a.b.c> ch <1..4>` or a note when nothing answered.
pub fn device_text(t: &mut impl core::fmt::Write) {
    let ch = |i: usize| CH[i].load(Ordering::Relaxed);
    match DEVICE.latest() {
        Some(d) => {
            let v = d.sw_version;
            let _ = write!(
                t,
                "rc dev {} v{}.{}.{} ch {} {} {} {}",
                d.name_str(),
                (v >> 16) & 0xFF,
                (v >> 8) & 0xFF,
                v & 0xFF,
                ch(0),
                ch(1),
                ch(2),
                ch(3)
            );
        }
        None => {
            let _ = write!(
                t,
                "rc: no device answer yet; ch {} {} {} {}",
                ch(0),
                ch(1),
                ch(2),
                ch(3)
            );
        }
    }
}
