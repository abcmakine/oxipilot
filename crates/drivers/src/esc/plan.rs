// SPDX-License-Identifier: BSD-3-Clause
//! The output stage's table (ADR-0048 AO2 3.2): which driver each output
//! is on, resolved once at boot from the board image's outputs.
//!
//! Two drivers at most: one DShot instance (one bit rate: the first DShot
//! output's; the outputs at another rate wait for ADR-0048 AO3 and stay
//! silent) and one timer-PWM instance for the brushed, PWM and OneShot125
//! outputs (each timer gets its own frequency there). An output is
//! numbered by its place in the image, never by its place in a driver, so
//! an output that cannot be driven leaves a gap; nothing after it moves.

/// How the board image says an output is driven.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// No usable pin, or no output there.
    None,
    /// DShot at this bit rate, bit/s.
    Dshot(u32),
    /// Brushed motor: timer duty.
    Brushed,
    /// Servo-type pulse: PWM (`false`) or OneShot125 (`true`).
    Pulse {
        /// OneShot125.
        oneshot: bool,
    },
}

/// Where one output went.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// Not driven: its pin is left as reset made it.
    None,
    /// Index in the DShot instance.
    Dshot(u8),
    /// Index in the timer-PWM instance.
    Pwm(u8),
}

/// The resolved table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan<const N: usize> {
    /// Per output, in image order.
    pub slots: [Slot; N],
    /// Outputs on the DShot instance.
    pub dshot: usize,
    /// Its bit rate (0: no DShot output).
    pub dshot_rate: u32,
    /// Outputs on the timer-PWM instance.
    pub pwm: usize,
    /// One past the last output that is driven (the count the core checks
    /// motor functions against).
    pub len: usize,
}

/// The table for `drives` (image order), with at most `max_dshot` DShot
/// and `max_pwm` timer-PWM outputs; outputs past `N` are ignored.
#[must_use]
pub fn plan<const N: usize>(drives: &[Drive], max_dshot: usize, max_pwm: usize) -> Plan<N> {
    let mut p = Plan {
        slots: [Slot::None; N],
        dshot: 0,
        dshot_rate: 0,
        pwm: 0,
        len: 0,
    };
    let mut k = 0;
    while k < N && k < drives.len() {
        let slot = match drives[k] {
            Drive::None => Slot::None,
            Drive::Dshot(rate) => {
                if p.dshot_rate == 0 {
                    p.dshot_rate = rate;
                }
                if rate == p.dshot_rate && p.dshot < max_dshot {
                    p.dshot += 1;
                    Slot::Dshot(u8::try_from(p.dshot - 1).unwrap_or(u8::MAX))
                } else {
                    Slot::None
                }
            }
            Drive::Brushed | Drive::Pulse { .. } => {
                if p.pwm < max_pwm {
                    p.pwm += 1;
                    Slot::Pwm(u8::try_from(p.pwm - 1).unwrap_or(u8::MAX))
                } else {
                    Slot::None
                }
            }
        };
        if slot != Slot::None {
            p.len = k + 1;
        }
        p.slots[k] = slot;
        k += 1;
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    const D600: Drive = Drive::Dshot(600_000);
    const PWM: Drive = Drive::Pulse { oneshot: false };

    #[test]
    fn four_dshot_motors_keep_their_order() {
        let p: Plan<16> = plan(&[D600; 4], 8, 16);
        assert_eq!(
            p.slots[..4],
            [
                Slot::Dshot(0),
                Slot::Dshot(1),
                Slot::Dshot(2),
                Slot::Dshot(3)
            ]
        );
        assert_eq!((p.dshot, p.dshot_rate, p.pwm, p.len), (4, 600_000, 0, 4));
        assert_eq!(p.slots[4], Slot::None);
    }

    #[test]
    fn six_pwm_outputs_go_to_the_timer_driver() {
        let p: Plan<16> = plan(&[PWM; 6], 8, 16);
        assert_eq!(p.slots[5], Slot::Pwm(5));
        assert_eq!((p.dshot, p.pwm, p.len), (0, 6, 6));
    }

    #[test]
    fn an_output_that_cannot_be_driven_leaves_a_gap_and_nothing_moves() {
        let p: Plan<16> = plan(&[D600, Drive::None, D600], 8, 16);
        assert_eq!(p.slots[..3], [Slot::Dshot(0), Slot::None, Slot::Dshot(1)]);
        assert_eq!(p.len, 3);
        // A second DShot rate waits for AO3: silent, not shifted.
        let p: Plan<16> = plan(&[D600, Drive::Dshot(300_000), PWM], 8, 16);
        assert_eq!(p.slots[..3], [Slot::Dshot(0), Slot::None, Slot::Pwm(0)]);
        // More than the drivers hold: the rest silent.
        let p: Plan<16> = plan(&[D600; 10], 8, 16);
        assert_eq!((p.slots[8], p.dshot, p.len), (Slot::None, 8, 8));
    }

    #[test]
    fn brushed_and_pulse_share_the_timer_driver_and_dshot_mixes_in() {
        let p: Plan<16> = plan(&[Drive::Brushed, D600, PWM], 8, 16);
        assert_eq!(p.slots[..3], [Slot::Pwm(0), Slot::Dshot(0), Slot::Pwm(1)]);
        let none: Plan<16> = plan(&[], 8, 16);
        assert_eq!(none.len, 0);
    }
}
