// SPDX-License-Identifier: GPL-3.0-or-later
//! Syslink to a radio and power co-processor (ADR-0024) on the UART the
//! board image names `syslink`, honouring the port's flow-control input.
//!
//! The protocol decisions are `oxi_crtp::link::Session`'s (host-tested);
//! this task only moves bytes and time: DMA reception into the syslink
//! parser, the session's frames out on the UART, the line rate from the
//! board file (`baud`, else syslink's own), the flow pin as an input
//! (pull-up as the board file says). What arrives is routed:
//!
//! - radio packets on the MAVLink port feed [`Tunnel`], the second MAVLink
//!   transport (`main.rs` serves it like USB, with a slower telemetry
//!   pace); the downlink pieces come from the tunnel's queue;
//! - battery reports go to the core as `BatterySample` through
//!   `battery::SAMPLE`, the same path as an ADC battery pin;
//! - the radio's RSSI is kept for telemetry and the virtual sticks' link
//!   quality;
//! - the battery report's charging and USB-power flags hold the motor
//!   outputs ([`power_hold`]): arming is refused while the vehicle charges
//!   or runs on USB power (ADR-0024 section 8).
//!
//! Other CRTP ports (the stock commander, console, platform) are counted
//! and ignored: pilot input comes as MAVLink `MANUAL_CONTROL` in the
//! tunnel (ADR-0024 D2).

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};

use core_types::{BatterySample, SensorId, Timestamp};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use oxi_board::image::NONE;
use oxi_crtp::link::{Received, Session};
use oxi_crtp::syslink::{self, MAX_FRAME, Parser};
use oxi_crtp::tunnel::{self, TxQueue};
use platform_embassy::gpio::Pin;
use platform_embassy::uart::{DmaRx, Uart};
use static_cell::StaticCell;

/// DMA buffer for the syslink USART (1 Mbaud: 100 bytes a millisecond).
static RX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
/// MAVLink bytes going down the radio, cut into pieces when a slot opens.
static DOWN: Mutex<CriticalSectionRawMutex, RefCell<TxQueue<512>>> =
    Mutex::new(RefCell::new(TxQueue::new()));
/// MAVLink bytes that came up the radio.
static UP: Pipe<CriticalSectionRawMutex, 256> = Pipe::new();

/// The last radio packet, ms since boot (0: none yet).
static RADIO_MS: AtomicU32 = AtomicU32::new(0);
/// RSSI, dBm (`i32::MIN`: none fresh).
static RSSI: AtomicI32 = AtomicI32::new(i32::MIN);
static RADIO_RX: AtomicU32 = AtomicU32::new(0);
static RADIO_TX: AtomicU32 = AtomicU32::new(0);
static BAD: AtomicU32 = AtomicU32::new(0);
static UP_LOST: AtomicU32 = AtomicU32::new(0);
static FLOW_STOPS: AtomicU32 = AtomicU32::new(0);
/// The last battery report said charging or USB powered. Kept until a
/// report says otherwise: a co-processor that stops reporting does not
/// release it.
static POWER_HOLD: AtomicBool = AtomicBool::new(false);
/// USART instance in use (0: no syslink port).
static INSTANCE: AtomicU32 = AtomicU32::new(0);

/// The port and its flow-control input.
pub struct Port {
    uart: Uart,
    rx: DmaRx,
    flow: Option<Pin>,
}

/// Sets the syslink UART up from the image at its `baud` (else syslink's
/// rate), receiving by DMA, and the flow pin as an input.
pub fn setup(u: &oxi_board::image::Uart) -> Option<Port> {
    let baud = if u.baud != 0 { u.baud } else { syslink::BAUD };
    let uart = Uart::init(u, baud).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 1024]))?;
    let flow = (u.flow != NONE).then(|| Pin::from_code(u.flow)).flatten();
    if let Some(p) = flow {
        p.input(u.flow_pull_up);
    }
    INSTANCE.store(u32::from(u.instance), Ordering::Relaxed);
    Some(Port { uart, rx, flow })
}

fn now_ms() -> u32 {
    u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX)
}

/// Runs the session: every millisecond, drain the receive buffer, then
/// send what the session says while the flow line allows it.
#[embassy_executor::task]
pub async fn task(mut port: Port) -> ! {
    let mut parser = Parser::new();
    let mut session = Session::new();
    let mut out = [0u8; MAX_FRAME];
    loop {
        let now = now_ms();
        while let Some(b) = port.rx.pop() {
            let Some(f) = parser.push(b) else { continue };
            match session.receive(&f, now) {
                Received::Radio(p) => {
                    RADIO_MS.store(now.max(1), Ordering::Relaxed);
                    if let Some(bytes) = tunnel::payload(&p) {
                        // A piece that does not fit is dropped whole; the
                        // MAVLink parser resynchronises on the next frame.
                        if UP.free_capacity() < bytes.len() || UP.try_write(bytes).is_err() {
                            let _ = UP_LOST.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
                Received::Battery(b) => {
                    POWER_HOLD.store(b.charging || b.usb_powered, Ordering::Relaxed);
                    #[allow(
                        clippy::cast_possible_truncation,
                        clippy::cast_sign_loss,
                        reason = "a pack voltage, positive and small"
                    )]
                    crate::battery::PACK_MV.store((b.voltage_v * 1000.0) as u32, Ordering::Relaxed);
                    crate::battery::SAMPLE.publish(BatterySample {
                        t: Timestamp::ZERO,
                        id: SensorId(0),
                        voltage_v: b.voltage_v,
                        current_a: None,
                    });
                }
                Received::Nothing => {}
            }
        }
        if !session.link_alive(now) {
            // Telemetry queued for a ground station that went away is stale.
            DOWN.lock(|q| q.borrow_mut().clear());
        }
        let stop = || port.flow.is_some_and(Pin::is_high);
        while let Some(f) =
            session.poll(now, stop(), || DOWN.lock(|q| q.borrow_mut().next_packet()))
        {
            if let Some(n) = f.encode(&mut out) {
                port.uart.write(out.get(..n).unwrap_or(&[]));
            }
        }
        let c = session.counters();
        RADIO_RX.store(c.radio_rx, Ordering::Relaxed);
        RADIO_TX.store(c.radio_tx, Ordering::Relaxed);
        FLOW_STOPS.store(c.flow_stops, Ordering::Relaxed);
        BAD.store(parser.stats().bad_checksum, Ordering::Relaxed);
        RSSI.store(
            session.rssi_dbm(now).map_or(i32::MIN, i32::from),
            Ordering::Relaxed,
        );
        embassy_time::Timer::after_millis(1).await;
    }
}

/// Whether the radio link is alive (radio packets within
/// `oxi_crtp::link::LINK_TIMEOUT_MS`).
pub fn alive() -> bool {
    let t = RADIO_MS.load(Ordering::Relaxed);
    t != 0 && now_ms().wrapping_sub(t) <= oxi_crtp::link::LINK_TIMEOUT_MS
}

/// Whether a syslink port runs.
pub fn running() -> bool {
    INSTANCE.load(Ordering::Relaxed) != 0
}

/// The power co-processor reports the vehicle charging or on USB power:
/// the motor outputs are held (`Inputs::motor_outputs_held`, arming
/// refused). False on a board without a syslink port.
pub fn power_hold() -> bool {
    POWER_HOLD.load(Ordering::Relaxed)
}

/// The radio's RSSI, dBm, while fresh (Crazyradio only).
pub fn rssi_dbm() -> Option<i16> {
    i16::try_from(RSSI.load(Ordering::Relaxed)).ok()
}

/// How long a tunnel write waits for room before the frame is dropped.
const SEND_WAIT_MS: u64 = 60;

/// The radio side of MAVLink (ADR-0024 D4): frames down into the piece
/// queue, bytes up from the radio. A zero-sized handle on the statics.
pub struct Tunnel;

impl Tunnel {
    /// Until radio packets arrive.
    pub async fn wait_connection(&mut self) {
        while !alive() {
            embassy_time::Timer::after_millis(50).await;
        }
    }

    /// Queues one whole frame, waiting up to [`SEND_WAIT_MS`] for room;
    /// a frame that still does not fit is dropped (the radio is slower
    /// than the telemetry; replies wait, stale telemetry goes).
    pub async fn send(&mut self, frame: &[u8]) {
        let t0 = embassy_time::Instant::now();
        loop {
            if DOWN.lock(|q| q.borrow().free() >= frame.len()) || !alive() {
                break;
            }
            if t0.elapsed().as_millis() >= SEND_WAIT_MS {
                break;
            }
            embassy_time::Timer::after_millis(2).await;
        }
        let _ = DOWN.lock(|q| q.borrow_mut().push_frame(frame));
    }

    /// Bytes from the radio (waits for at least one).
    pub async fn read(&mut self, buf: &mut [u8]) -> usize {
        UP.read(buf).await
    }
}

/// Bytes waiting in the downlink queue. The telemetry that only fills
/// spare capacity (attitude) is sent while this is small, so replies,
/// the heartbeat and the height never queue behind it.
pub fn backlog() -> usize {
    DOWN.lock(|q| q.borrow().len())
}

/// `syslink rx R tx T bad B fl F rssi -55 dr D/U`: radio packets in and
/// out, bad frames, flow-control stops, signal, frames dropped down / up.
/// Short names: a status text holds 50 characters and the counters grow
/// (the longer form lost its drop counts on the first Crazyflie run).
pub fn text(t: &mut impl core::fmt::Write) {
    let _ = write!(
        t,
        "syslink rx {} tx {} bad {} fl {} rssi {} dr {}/{}",
        RADIO_RX.load(Ordering::Relaxed),
        RADIO_TX.load(Ordering::Relaxed),
        BAD.load(Ordering::Relaxed),
        FLOW_STOPS.load(Ordering::Relaxed),
        rssi_dbm().unwrap_or(0),
        DOWN.lock(|q| q.borrow().dropped()),
        UP_LOST.load(Ordering::Relaxed)
    );
}
