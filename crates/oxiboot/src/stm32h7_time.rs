// SPDX-License-Identifier: BSD-3-Clause
//! Milliseconds for OxiBoot's USB wait on the STM32H7, from the core's
//! cycle counter (the Cortex-M7 keeps the DWT locked until its key is
//! written).

/// The DWT's lock access key.
const DWT_UNLOCK: u32 = 0xC5AC_CE55;

/// Unlocks and starts the cycle counter.
pub fn start(cp: &mut cortex_m::Peripherals) {
    // SAFETY: the DWT's lock access register takes only this key; writing
    // it unlocks the cycle counter's registers and changes nothing else.
    unsafe { cp.DWT.lar.write(DWT_UNLOCK) };
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();
}

/// Milliseconds from the cycle counter (wraps handled).
pub struct Ms {
    last: u32,
    cycles_per_ms: u32,
    acc: u32,
    ms: u32,
}

impl Ms {
    /// A clock counting from now at `sys_hz`.
    pub fn new(sys_hz: u32) -> Self {
        Self {
            last: cortex_m::peripheral::DWT::cycle_count(),
            cycles_per_ms: (sys_hz / 1000).max(1),
            acc: 0,
            ms: 0,
        }
    }

    /// Milliseconds since [`Ms::new`] (wrapping).
    pub fn now(&mut self) -> u32 {
        let c = cortex_m::peripheral::DWT::cycle_count();
        self.acc = self.acc.wrapping_add(c.wrapping_sub(self.last));
        self.last = c;
        self.ms = self.ms.wrapping_add(self.acc / self.cycles_per_ms);
        self.acc %= self.cycles_per_ms;
        self.ms
    }
}
