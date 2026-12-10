// SPDX-License-Identifier: BSD-3-Clause
//! The STM32 families' MAVLink transports (ADR-0024 D4): USB CDC and the
//! radio tunnel of a syslink co-processor. Moved here from `link.rs`
//! unchanged (ADR-0059 K2); the USB receive statistics the link loop
//! reads are reached through [`Transport`]'s methods, so the loop is the
//! same on every family.

use core::sync::atomic::Ordering;

use embassy_stm32::{peripherals, usb};
use embassy_usb::driver::EndpointError;
use oxi_mavlink::StatusText;

use crate::link::mavlink_link;
use crate::syslink;
use crate::target::usb_io::{
    USB_ABORTS, USB_LINES, USB_PACKET, USB_RX, USB_RX_BYTES, UsbTx, usb_rx_text, write_packet,
};

/// Bytes the link loop reads at a time: one USB packet.
pub(crate) const RX_CHUNK: usize = USB_PACKET;

/// The receive diagnostic lines the link loop rotates through.
pub(crate) const RX_LINES: u8 = USB_LINES;

/// Why a frame could not be written.
pub(crate) type WriteError = EndpointError;

/// MAVLink over the syslink co-processor's radio (ADR-0024 D4).
#[embassy_executor::task]
pub(crate) async fn radio_link() -> ! {
    mavlink_link(Transport::Radio(syslink::Tunnel)).await
}

/// Writes a frame: in 64-byte USB packets, or into the radio tunnel
/// (which never fails: a frame the radio has no room for is dropped).
pub(crate) async fn write(class: &mut Transport, bytes: &[u8]) -> Result<(), EndpointError> {
    let class = match class {
        Transport::Usb(c) => c,
        Transport::Radio(t) => {
            t.send(bytes).await;
            return Ok(());
        }
    };
    for chunk in bytes.chunks(USB_PACKET) {
        write_packet(class, chunk).await?;
    }
    if bytes.len().is_multiple_of(USB_PACKET) {
        write_packet(class, &[]).await?;
    }
    Ok(())
}

/// The send half of the USB serial class MAVLink runs on (the receive half
/// is `usb_rx`'s).
pub(crate) type Usb =
    embassy_usb::class::cdc_acm::Sender<'static, usb::Driver<'static, peripherals::USB_OTG_FS>>;

/// A MAVLink transport (ADR-0024 D4): the same handling serves USB and the
/// radio tunnel of a syslink co-processor; only the bytes' way in and out
/// and the telemetry pace differ.
pub(crate) enum Transport {
    /// USB CDC (the bench and ground-station cable).
    Usb(UsbTx),
    /// MAVLink 2 in CRTP over syslink (`syslink::Tunnel`).
    Radio(syslink::Tunnel),
}

impl Transport {
    pub(crate) async fn wait_connection(&mut self) {
        match self {
            Self::Usb(c) => c.class.wait_connection().await,
            Self::Radio(t) => t.wait_connection().await,
        }
    }

    /// Received bytes: from `usb_rx` on USB, from the tunnel on the radio.
    pub(crate) async fn read(&mut self, buf: &mut [u8]) -> usize {
        match self {
            Self::Usb(_) => USB_RX_BYTES.read(buf).await,
            Self::Radio(t) => t.read(buf).await,
        }
    }

    pub(crate) const fn is_radio(&self) -> bool {
        matches!(self, Self::Radio(_))
    }

    /// Whether the link is still there (USB notices a lost host by its
    /// write timeout instead).
    pub(crate) fn alive(&self) -> bool {
        match self {
            Self::Usb(_) => true,
            Self::Radio(_) => syslink::alive(),
        }
    }

    /// The USB receive events so far (re-arms, read errors, stale cuts):
    /// a change brings the receive lines out.
    pub(crate) fn rx_events(&self) -> u32 {
        USB_RX.events()
    }

    /// Receive line `k` (0..[`RX_LINES`]).
    pub(crate) fn rx_text(&self, k: u8) -> StatusText {
        usb_rx_text(k)
    }

    /// Counts a frame received over USB.
    pub(crate) fn note_frame(&self) {
        USB_RX.frames.fetch_add(1, Ordering::Relaxed);
    }

    /// Counts a half frame cut after a pause.
    pub(crate) fn note_stale_cut(&self) {
        USB_RX.stale_cuts.fetch_add(1, Ordering::Relaxed);
    }

    /// The parser's skipped and held bytes, for the receive lines.
    pub(crate) fn note_parser(&self, dropped: u32, pending: usize) {
        USB_RX.note_parser(dropped, pending);
    }

    /// Writes given up on (USB IN aborts), for the motors line.
    pub(crate) fn tx_aborts(&self) -> u32 {
        USB_ABORTS.load(Ordering::Relaxed)
    }
}
