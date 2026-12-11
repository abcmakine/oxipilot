// SPDX-License-Identifier: BSD-3-Clause
//! DMA1/2 streams behind the DMAMUX on the STM32H7 (ADR-0033 BC7d): a
//! stream takes any request by number, written into the multiplexer
//! channel of that stream. Controllers, multiplexer and channel numbers
//! come from the MCU table (`[periph.dma1]`, `[periph.dma2]`,
//! `[periph.dmamux1]`, `[dma_mux] pool`); the stream and the request
//! number from the board image (BC7b: the solver's `dmaD.sS.rR`).

use crate::family;
use crate::periph::{rd, set_bit, wr};

/// Stream control: enable, memory increment, circular.
const CR_EN: u32 = 1 << 0;
const CR_CIRC: u32 = 1 << 8;
const CR_MINC: u32 = 1 << 10;
/// Polls of `EN` reading back clear before the stream counts as stuck (a
/// running stream stops within one item: a few bus cycles).
const DISABLE_SPIN_LIMIT: u32 = 100_000;
/// A stream's flags in its interrupt flag clear register: FEIF, DMEIF,
/// TEIF, HTIF, TCIF (bit 1 is reserved).
const STREAM_FLAGS: u32 = 0b11_1101;

/// The flag clear register (`LIFCR` for streams 0..3, `HIFCR` for 4..7)
/// of `stream` on the controller at `controller_base`, and the shift of
/// the stream's flags in it (0, 6, 16, 22).
fn flag_clear(controller_base: usize, stream: u8) -> (usize, u32) {
    let s = usize::from(stream % 8);
    let ifcr = controller_base + if s < 4 { 0x08 } else { 0x0C };
    (ifcr, [0u32, 6, 16, 22][s % 4])
}

/// A stream's register block (`SxCR`); `None` for a controller or
/// stream the table does not have.
pub(crate) fn stream_base(controller: u8, stream: u8) -> Option<usize> {
    let base = match controller {
        1 => family::DMA1.0,
        2 => family::DMA2.0,
        _ => return None,
    };
    (stream < 8).then(|| base + 0x10 + 0x18 * usize::from(stream))
}

/// Starts circular peripheral-to-memory transfers of bytes from `periph`
/// into `buf` on `controller`/`stream` with multiplexer request
/// `request`. Returns the stream's register block (its `NDTR` is at +4).
///
/// # Safety
/// `periph` is a data register of this MCU; `buf` is `len` bytes that
/// stay valid and are written only by the DMA from now on; the stream is
/// used by nothing else.
pub(crate) unsafe fn start_circular_rx(
    controller: u8,
    stream: u8,
    request: u8,
    periph: usize,
    buf: *mut u8,
    len: u32,
) -> Option<usize> {
    let s = stream_base(controller, stream)?;
    let (controller_base, enable, bit) = if controller == 1 {
        family::DMA1
    } else {
        family::DMA2
    };
    let ch0 = family::DMAMUX_CHANNEL0
        .get(usize::from(controller))
        .copied()
        .flatten()?;
    let ccr = family::DMAMUX1_BASE + 4 * (usize::from(ch0) + usize::from(stream));
    // SAFETY: the caller's contract; the controller's clock bit, the
    // multiplexer channel of this stream, the stream's registers,
    // configured while the stream is disabled, and its controller's flag
    // clear register (write-one-to-clear: only this stream's bits).
    unsafe {
        set_bit(enable, u32::from(bit));
        wr(s, 0);
        // A stream a bootloader left running stops at the end of its
        // current item; one that never reads back disabled (no clock) must
        // not hang the start (as every flag wait, ADR-0033 BC7f).
        if !oxi_board::bringup::spin_until(DISABLE_SPIN_LIMIT, || rd(s) & CR_EN == 0) {
            return None;
        }
        wr(ccr, u32::from(request));
        wr(s + 0x08, periph as u32);
        wr(s + 0x0C, buf as u32);
        wr(s + 0x04, len);
        wr(s + 0x14, 0); // direct mode
        // The reference manual asks for the stream's flags to be clear
        // before EN is set: a transfer error left from a bootloader's use
        // would stop the stream again at once.
        let (ifcr, shift) = flag_clear(controller_base, stream);
        wr(ifcr, STREAM_FLAGS << shift);
        wr(s, CR_MINC | CR_CIRC);
        wr(s, CR_MINC | CR_CIRC | CR_EN);
    }
    Some(s)
}
