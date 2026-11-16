// SPDX-License-Identifier: GPL-3.0-or-later
//! DShot output by CPU-timed GPIO ("bitbang"), from the board image's
//! motor pins.
//!
//! All motors are sent in parallel: for each of the 16 bits every pin goes
//! high, the pins whose bit is 0 go low at 3/8 of the bit, the rest at 3/4.
//! Timing comes from the DWT cycle counter (168 MHz); the frame (~27 us at
//! DShot600) runs with interrupts masked so no other handler can stretch a
//! bit. It is called from the control interrupt, so it never competes with
//! the step. A DMA-driven version can replace it later without changing the
//! caller.
//!
//! **Warning: the waveform depends on execution speed.** The edges aim at
//! nominal targets, but with the flash accelerator off this loop is slower
//! than a DShot600 bit: on the GEPRC F405 each bit is ~335 cycles (not
//! 280), high times 107 / 209 cycles, low after a 1 bit ~126 cycles, frame
//! ~32 us. That stretched signal is what these ESCs accept. Changing the
//! compiler options, the flash accelerator or this loop changes the
//! waveform. Owner's battery tests (2026-11-17, props off, no scope):
//! - this code, accelerator off, DShot600: clean; nothing moves disarmed
//!   for 30 s, motors spin on arm (the only good result);
//! - edge-table version with a cache warm-up, true DShot600 (bit 280,
//!   high 105 / 210): no spin when armed;
//! - the same at DShot300: spins armed, but motors twitch now and then
//!   while disarmed, also with stop frames only;
//! - the same at DShot150: nothing moves disarmed, no spin on arm.
//!
//! Why the ESCs reject a nominal waveform is not understood. The fix is a
//! timer + DMA output checked with a logic analyser (roadmap B10).
//!
//! **Safety:** pins are driven low at construction and between frames (a
//! low line is "no signal" for an ESC, never throttle). What value goes out
//! is decided by the caller; this module only puts frames on the wire.

use core::ptr::write_volatile;

use cortex_m::peripheral::DWT;

use crate::gpio::Pin;

/// Most motor outputs on one board.
pub const MAX_MOTORS: usize = 8;
/// GPIO ports the motor pins may span.
const MAX_PORTS: usize = 4;
const GPIO_BASE: usize = 0x4002_0000;
const BSRR: usize = 0x18;
const SYSCLK_HZ: u32 = 168_000_000;

/// Motor outputs ready to send frames.
pub struct Dshot {
    n: usize,
    /// Per motor: index into `ports`, and the pin's bit.
    motor: [(usize, u32); MAX_MOTORS],
    /// Per port: BSRR address and the mask of all its motor pins.
    ports: [(usize, u32); MAX_PORTS],
    n_ports: usize,
    bit: u32,
    t0h: u32,
    t1h: u32,
}

impl Dshot {
    /// Sets up the pins as push-pull outputs, driven low. `bit_rate` is the
    /// DShot rate in bit/s (600 000 for DShot600). Pins beyond
    /// [`MAX_MOTORS`] or ports beyond four are ignored.
    #[must_use]
    pub fn new(pins: &[Pin], bit_rate: u32) -> Self {
        let mut d = Self {
            n: 0,
            motor: [(0, 0); MAX_MOTORS],
            ports: [(0, 0); MAX_PORTS],
            n_ports: 0,
            bit: SYSCLK_HZ / bit_rate.max(1),
            t0h: 0,
            t1h: 0,
        };
        d.t0h = d.bit * 3 / 8;
        d.t1h = d.bit * 3 / 4;
        for &p in pins.iter().take(MAX_MOTORS) {
            p.output(false);
            let addr = GPIO_BASE + 0x400 * usize::from(p.port()) + BSRR;
            let bit = 1u32 << p.num();
            let idx = if let Some(i) = d.ports[..d.n_ports].iter().position(|x| x.0 == addr) {
                i
            } else if d.n_ports < MAX_PORTS {
                d.ports[d.n_ports] = (addr, 0);
                d.n_ports += 1;
                d.n_ports - 1
            } else {
                continue;
            };
            d.ports[idx].1 |= bit;
            d.motor[d.n] = (idx, bit);
            d.n += 1;
        }
        d
    }

    /// Number of motor outputs.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.n
    }

    /// Whether there are no motor outputs.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// Sends one 16-bit frame per motor (already encoded, MSB first);
    /// missing frames are sent as 0 bits (no valid frame).
    pub fn send(&self, frames: &[u16]) {
        // Pins to drop at 3/8 of each bit (those whose bit is 0), per port.
        let mut zero = [[0u32; MAX_PORTS]; 16];
        for (m, &(port, bit)) in self.motor[..self.n].iter().enumerate() {
            let f = frames.get(m).copied().unwrap_or(0);
            for (b, row) in zero.iter_mut().enumerate() {
                if f & (0x8000 >> b) == 0 {
                    row[port] |= bit;
                }
            }
        }
        let ports = &self.ports[..self.n_ports];
        cortex_m::interrupt::free(|_| {
            let start = DWT::cycle_count();
            for (b, row) in zero.iter().enumerate() {
                #[allow(clippy::cast_possible_truncation, reason = "b < 16")]
                let t = start.wrapping_add(self.bit * b as u32);
                wait_until(t);
                for &(addr, all) in ports {
                    // SAFETY: BSRR of a GPIO port that holds motor pins;
                    // writing it only sets the listed pins.
                    unsafe { write_volatile(addr as *mut u32, all) };
                }
                wait_until(t.wrapping_add(self.t0h));
                for (&(addr, _), &z) in ports.iter().zip(row.iter()) {
                    // SAFETY: as above; the upper half resets pins.
                    unsafe { write_volatile(addr as *mut u32, z << 16) };
                }
                wait_until(t.wrapping_add(self.t1h));
                for &(addr, all) in ports {
                    // SAFETY: as above.
                    unsafe { write_volatile(addr as *mut u32, all << 16) };
                }
            }
        });
    }
}

fn wait_until(t: u32) {
    #[allow(
        clippy::cast_possible_wrap,
        reason = "signed distance on a wrapping counter"
    )]
    while (DWT::cycle_count().wrapping_sub(t) as i32) < 0 {}
}
