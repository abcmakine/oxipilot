// SPDX-License-Identifier: BSD-3-Clause
//! In-memory fake implementations (for host tests and SITL).
//!
//! Exposed with the `mock` feature. These are only reference behaviours that
//! apply the contract; they are not real hardware drivers. The conformance
//! test (`hal-conformance`) is designed to run the same contract tests on both
//! these and a real port.

use core::cell::Cell;

use crate::clock::Clock;
use crate::error::ErrorKind;
use crate::id::{Rng, UniqueId};
use crate::pwm::{OutputProtocol, PwmOut, validate_raw};
use crate::storage::{Region, Storage, check_erase, check_range};

/// A clock advanced by hand. SITL's accelerated time is produced this way.
#[derive(Debug, Default)]
pub struct MockClock {
    now: Cell<u64>,
}

impl MockClock {
    /// A clock that starts from zero.
    #[must_use]
    pub const fn new() -> Self {
        Self { now: Cell::new(0) }
    }

    /// Advances the time. By the monotonicity contract it cannot be moved back.
    pub fn advance_us(&self, dt_us: u64) {
        self.now.set(self.now.get().saturating_add(dt_us));
    }
}

impl Clock for MockClock {
    fn now_us(&self) -> u64 {
        self.now.get()
    }

    fn resolution_ns(&self) -> u32 {
        1_000
    }
}

/// In-memory storage with NOR flash semantics. `P` is the size of the
/// parameter region and `L` the size of the log region (bytes).
#[derive(Debug)]
pub struct MemStorage<const P: usize, const L: usize> {
    params: [u8; P],
    log: [u8; L],
    erase_size: u32,
}

impl<const P: usize, const L: usize> MemStorage<P, L> {
    /// Fully erased (0xFF) storage.
    #[must_use]
    pub const fn new(erase_size: u32) -> Self {
        Self {
            params: [0xFF; P],
            log: [0xFF; L],
            erase_size,
        }
    }

    fn region_mut(&mut self, r: Region) -> &mut [u8] {
        match r {
            Region::Params => &mut self.params,
            Region::Log => &mut self.log,
        }
    }
}

#[allow(clippy::cast_possible_truncation, reason = "test sizes fit in u32")]
impl<const P: usize, const L: usize> Storage for MemStorage<P, L> {
    type Error = ErrorKind;

    fn capacity(&self, region: Region) -> u32 {
        match region {
            Region::Params => P as u32,
            Region::Log => L as u32,
        }
    }

    fn erase_size(&self, _region: Region) -> u32 {
        self.erase_size
    }

    fn read(&mut self, region: Region, offset: u32, buf: &mut [u8]) -> Result<(), ErrorKind> {
        check_range(self.capacity(region), offset, buf.len())?;
        let o = offset as usize;
        buf.copy_from_slice(&self.region_mut(region)[o..o + buf.len()]);
        Ok(())
    }

    fn write(&mut self, region: Region, offset: u32, data: &[u8]) -> Result<(), ErrorKind> {
        check_range(self.capacity(region), offset, data.len())?;
        let o = offset as usize;
        let dst = &mut self.region_mut(region)[o..o + data.len()];
        if dst.iter().any(|&b| b != 0xFF) {
            return Err(ErrorKind::InvalidState);
        }
        dst.copy_from_slice(data);
        Ok(())
    }

    fn erase(&mut self, region: Region, offset: u32, len: u32) -> Result<(), ErrorKind> {
        check_erase(self.capacity(region), self.erase_size, offset, len)?;
        let o = offset as usize;
        self.region_mut(region)[o..o + len as usize].fill(0xFF);
        Ok(())
    }
}

/// An output group that records the last written values.
#[derive(Debug)]
pub struct MockPwm {
    protocol: OutputProtocol,
    channels: u8,
    /// The last raw values of the channels.
    pub values: [u16; 16],
    /// Number of successful writes.
    pub writes: u32,
}

impl MockPwm {
    /// A stopped output group with `channels` channels (at most 16).
    #[must_use]
    pub fn new(protocol: OutputProtocol, channels: u8) -> Self {
        Self {
            protocol,
            channels: channels.min(16),
            values: [protocol.stop_value(); 16],
            writes: 0,
        }
    }

    fn is_stopped(&self) -> bool {
        let stop = self.protocol.stop_value();
        self.values[..usize::from(self.channels)]
            .iter()
            .all(|&v| v == stop)
    }
}

impl PwmOut for MockPwm {
    type Error = ErrorKind;

    fn configure(&mut self, protocol: OutputProtocol) -> Result<(), ErrorKind> {
        if !self.is_stopped() {
            return Err(ErrorKind::InvalidState);
        }
        self.protocol = protocol;
        self.values = [protocol.stop_value(); 16];
        Ok(())
    }

    fn protocol(&self) -> OutputProtocol {
        self.protocol
    }

    fn channel_count(&self) -> u8 {
        self.channels
    }

    fn write_raw(&mut self, values: &[u16]) -> Result<(), ErrorKind> {
        validate_raw(self.protocol, self.channels, values)?;
        self.values[..values.len()].copy_from_slice(values);
        self.writes += 1;
        Ok(())
    }

    fn stop(&mut self) -> Result<(), ErrorKind> {
        self.values = [self.protocol.stop_value(); 16];
        Ok(())
    }
}

/// A seeded, deterministic generator (xorshift64). It is **not**
/// cryptographic; it only stands in for the hardware RNG in tests and SITL.
#[derive(Debug)]
pub struct SeededRng {
    state: u64,
}

impl SeededRng {
    /// Builds from a seed. A zero seed locks up xorshift; it is replaced with a
    /// constant value.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
        }
    }
}

impl Rng for SeededRng {
    type Error = core::convert::Infallible;

    fn fill_bytes(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
        for chunk in buf.chunks_mut(8) {
            let mut x = self.state;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            self.state = x;
            chunk.copy_from_slice(&x.to_le_bytes()[..chunk.len()]);
        }
        Ok(())
    }
}

/// A fixed identity.
#[derive(Debug)]
pub struct FixedId(pub [u8; 12]);

impl UniqueId for FixedId {
    fn unique_id(&self) -> &[u8] {
        &self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clock_does_not_go_back() {
        let c = MockClock::new();
        c.advance_us(500);
        c.advance_us(u64::MAX);
        assert_eq!(c.now_us(), u64::MAX);
    }

    #[test]
    fn invalid_write_changes_no_channel() {
        let mut p = MockPwm::new(OutputProtocol::DShot600, 4);
        p.write_raw(&[100, 200, 300, 400]).unwrap();
        // The third value is an ESC command (7): the whole write must be rejected, no partial write.
        assert_eq!(
            p.write_raw(&[500, 600, 7, 800]),
            Err(ErrorKind::OutOfBounds)
        );
        assert_eq!(&p.values[..4], &[100, 200, 300, 400]);
        assert_eq!(p.writes, 1);
    }

    #[test]
    fn protocol_does_not_change_while_the_motor_spins() {
        let mut p = MockPwm::new(OutputProtocol::DShot600, 4);
        p.write_raw(&[500; 4]).unwrap();
        assert_eq!(
            p.configure(OutputProtocol::Pwm { freq_hz: 400 }),
            Err(ErrorKind::InvalidState)
        );
        p.stop().unwrap();
        assert_eq!(p.configure(OutputProtocol::Pwm { freq_hz: 400 }), Ok(()));
        assert_eq!(p.values[0], 1000);
    }

    #[test]
    fn seeded_rng_is_deterministic() {
        let (mut a, mut b) = (SeededRng::new(42), SeededRng::new(42));
        let (mut x, mut y) = ([0u8; 13], [0u8; 13]);
        a.fill_bytes(&mut x).unwrap();
        b.fill_bytes(&mut y).unwrap();
        assert_eq!(x, y);
        let mut z = [0u8; 13];
        SeededRng::new(43).fill_bytes(&mut z).unwrap();
        assert_ne!(x, z);
    }
}
