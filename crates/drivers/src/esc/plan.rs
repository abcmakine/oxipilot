// SPDX-License-Identifier: BSD-3-Clause
//! The output stage's table (ADR-0048 3.2), resolved once at boot from the
//! board image's outputs and the `OUT_TIMk` parameters.
//!
//! **Timer groups** (ADR-0048 2.4, AO3): the outputs on one timer share
//! its counter, so they share protocol and rate. Groups are numbered in
//! order of their first output ([`groups`]); group *k* takes `OUT_TIMk`
//! ([`resolve`]): 0 the board file's protocol, -5/-4/-3 DShot 150/300/600,
//! -1 OneShot125, 50..490 PWM at that rate. A value the group cannot run
//! (not in that list, any choice on a brushed group, DShot on pins
//! without DMA, a rate the timer clock cannot make) keeps the board file's protocol and is reported, so
//! the output still works.
//!
//! **Drivers** ([`plan`]): one DShot instance per DShot bit rate (at most
//! [`DSHOT_RATES`], one frame each a step) and one timer-PWM instance for
//! the brushed, PWM and OneShot125 outputs (each timer its own rate
//! there). The DShot places are numbered instance by instance, so each
//! instance's outputs are one run of places. An output is numbered by its
//! place in the image, never by its place in a driver, so an output that
//! cannot be driven leaves a gap; nothing after it moves.

/// How an output is driven.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Drive {
    /// No usable pin, or no output there.
    None,
    /// DShot at this bit rate, bit/s.
    Dshot(u32),
    /// Brushed motor: timer duty at this frequency, Hz.
    Brushed(u32),
    /// Servo-type PWM pulse at this rate, Hz.
    Pwm(u32),
    /// OneShot125 pulse.
    Oneshot,
}

/// Where one output went.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// Not driven: its pin is left as reset made it.
    None,
    /// Place among all DShot outputs (instance by instance, see
    /// [`Plan::dshot`]).
    Dshot(u8),
    /// Index in the timer-PWM instance.
    Pwm(u8),
}

/// DShot instances at most: one per bit rate (150, 300, 600 kbit/s).
pub const DSHOT_RATES: usize = 3;

/// Timer groups with a parameter (`OUT_TIM1` .. `OUT_TIM8`).
pub const MAX_GROUPS: usize = 8;

/// An output in no group: no timer, or past the eighth group.
pub const NO_GROUP: u8 = u8::MAX;

/// One DShot instance: its rate and its run of places.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DshotRun {
    /// Bit rate, bit/s (0: unused).
    pub rate: u32,
    /// First place.
    pub start: usize,
    /// Places.
    pub len: usize,
}

/// The resolved table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan<const N: usize> {
    /// Per output, in image order.
    pub slots: [Slot; N],
    /// The DShot instances, in order of their first output; unused ones
    /// have rate 0.
    pub dshot: [DshotRun; DSHOT_RATES],
    /// DShot outputs in all instances.
    pub dshot_total: usize,
    /// Outputs on the timer-PWM instance.
    pub pwm: usize,
    /// One past the last output that is driven (the count the core checks
    /// motor functions against).
    pub len: usize,
}

/// The timer group of each output (0-based, in order of the group's first
/// output) from each output's timer (`timers[k]`, 0: no timer). An output
/// without a timer, or on a ninth or later timer, is [`NO_GROUP`].
#[must_use]
pub fn groups<const N: usize>(timers: &[u8]) -> [u8; N] {
    let mut out = [NO_GROUP; N];
    let mut seen = [0u8; MAX_GROUPS];
    let mut n = 0;
    let mut k = 0;
    while k < N && k < timers.len() {
        let t = timers[k];
        if t != 0 {
            let mut g = 0;
            while g < n && seen[g] != t {
                g += 1;
            }
            if g == n && n < MAX_GROUPS {
                seen[n] = t;
                n += 1;
            }
            if g < n {
                out[k] = u8::try_from(g).unwrap_or(NO_GROUP);
            }
        }
        k += 1;
    }
    out
}

/// Why a group's `OUT_TIMk` was not taken (the board file's protocol runs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The value is none of 0, -5, -4, -3, -1, 50..490.
    NotAProtocol,
    /// A brushed group (a transistor, not an ESC) has no protocol choice.
    Brushed,
    /// The group cannot run it: DShot on pins without DMA in the image, or
    /// a rate its timer clock cannot make.
    Timer,
}

/// What `OUT_TIMk = value` asks for: `Ok(None)` the board default,
/// `Ok(Some(d))` a protocol, `Err` a value that is none.
///
/// # Errors
/// [`Refused::NotAProtocol`] for a value outside the list.
pub const fn request(value: i32) -> Result<Option<Drive>, Refused> {
    match value {
        0 => Ok(None),
        -5 => Ok(Some(Drive::Dshot(150_000))),
        -4 => Ok(Some(Drive::Dshot(300_000))),
        -3 => Ok(Some(Drive::Dshot(600_000))),
        -1 => Ok(Some(Drive::Oneshot)),
        50..=490 => Ok(Some(Drive::Pwm(value.unsigned_abs()))),
        _ => Err(Refused::NotAProtocol),
    }
}

/// The protocol a group runs: its board file's (`board`, the drive of its
/// outputs) unless `value` (`OUT_TIMk`) asks for another that `makes` says
/// its timer can run. A refused value keeps `board` and says why.
pub fn resolve(
    board: Drive,
    value: i32,
    makes: impl Fn(Drive) -> bool,
) -> (Drive, Option<Refused>) {
    let asked = match request(value) {
        Ok(None) => return (board, None),
        Ok(Some(d)) => d,
        Err(e) => return (board, Some(e)),
    };
    match board {
        Drive::None => (Drive::None, None),
        Drive::Brushed(_) => (board, Some(Refused::Brushed)),
        _ if asked == board => (board, None),
        _ if makes(asked) => (asked, None),
        _ => (board, Some(Refused::Timer)),
    }
}

/// The table for `drives` (image order), with at most `max_dshot` DShot
/// outputs in all and `max_pwm` timer-PWM outputs; outputs past `N` are
/// ignored. DShot outputs at a fourth bit rate (there are three) stay
/// silent.
#[must_use]
pub fn plan<const N: usize>(drives: &[Drive], max_dshot: usize, max_pwm: usize) -> Plan<N> {
    let unused = DshotRun {
        rate: 0,
        start: 0,
        len: 0,
    };
    let mut p = Plan {
        slots: [Slot::None; N],
        dshot: [unused; DSHOT_RATES],
        dshot_total: 0,
        pwm: 0,
        len: 0,
    };
    // Pass 1: which DShot outputs fit, and in which instance.
    let mut inst = [u8::MAX; N];
    let mut k = 0;
    while k < N && k < drives.len() {
        if let Drive::Dshot(rate) = drives[k] {
            let mut i = 0;
            while i < DSHOT_RATES && p.dshot[i].rate != 0 && p.dshot[i].rate != rate {
                i += 1;
            }
            if i < DSHOT_RATES && p.dshot_total < max_dshot {
                p.dshot[i].rate = rate;
                p.dshot[i].len += 1;
                p.dshot_total += 1;
                inst[k] = u8::try_from(i).unwrap_or(u8::MAX);
            }
        }
        k += 1;
    }
    let mut i = 1;
    while i < DSHOT_RATES {
        p.dshot[i].start = p.dshot[i - 1].start + p.dshot[i - 1].len;
        i += 1;
    }
    // Pass 2: the places.
    let mut used = [0usize; DSHOT_RATES];
    let mut k = 0;
    while k < N && k < drives.len() {
        let slot = match drives[k] {
            Drive::None => Slot::None,
            Drive::Dshot(_) => {
                let i = usize::from(inst[k]);
                if i < DSHOT_RATES {
                    let place = p.dshot[i].start + used[i];
                    used[i] += 1;
                    Slot::Dshot(u8::try_from(place).unwrap_or(u8::MAX))
                } else {
                    Slot::None
                }
            }
            Drive::Brushed(_) | Drive::Pwm(_) | Drive::Oneshot => {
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
    const D300: Drive = Drive::Dshot(300_000);
    const PWM: Drive = Drive::Pwm(400);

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
        assert_eq!(
            p.dshot[0],
            DshotRun {
                rate: 600_000,
                start: 0,
                len: 4
            }
        );
        assert_eq!((p.dshot[1].rate, p.dshot_total, p.pwm, p.len), (0, 4, 0, 4));
        assert_eq!(p.slots[4], Slot::None);
    }

    #[test]
    fn six_pwm_outputs_go_to_the_timer_driver() {
        let p: Plan<16> = plan(&[PWM; 6], 8, 16);
        assert_eq!(p.slots[5], Slot::Pwm(5));
        assert_eq!((p.dshot_total, p.pwm, p.len), (0, 6, 6));
    }

    #[test]
    fn a_second_dshot_rate_gets_its_own_instance_and_is_driven() {
        let p: Plan<16> = plan(&[D600, D300, D600, PWM], 8, 16);
        // Instance 0 (600) holds places 0..2, instance 1 (300) place 2.
        assert_eq!(
            p.slots[..4],
            [Slot::Dshot(0), Slot::Dshot(2), Slot::Dshot(1), Slot::Pwm(0)]
        );
        assert_eq!(
            (p.dshot[0].rate, p.dshot[0].start, p.dshot[0].len),
            (600_000, 0, 2)
        );
        assert_eq!(
            (p.dshot[1].rate, p.dshot[1].start, p.dshot[1].len),
            (300_000, 2, 1)
        );
        assert_eq!(p.len, 4);
        // A fourth rate has no instance: silent, nothing shifted.
        let d150 = Drive::Dshot(150_000);
        let odd = Drive::Dshot(1_200_000);
        let p: Plan<16> = plan(&[D600, D300, d150, odd, D600], 8, 16);
        assert_eq!(p.slots[3], Slot::None);
        assert_eq!(p.slots[4], Slot::Dshot(1));
    }

    #[test]
    fn an_output_that_cannot_be_driven_leaves_a_gap_and_nothing_moves() {
        let p: Plan<16> = plan(&[D600, Drive::None, D600], 8, 16);
        assert_eq!(p.slots[..3], [Slot::Dshot(0), Slot::None, Slot::Dshot(1)]);
        assert_eq!(p.len, 3);
        // More than the drivers hold: the rest silent.
        let p: Plan<16> = plan(&[D600; 10], 8, 16);
        assert_eq!((p.slots[8], p.dshot_total, p.len), (Slot::None, 8, 8));
        // The cap counts every DShot instance together.
        let mut mixed = [D600; 10];
        mixed[0] = D300;
        let p: Plan<16> = plan(&mixed, 8, 16);
        assert_eq!((p.dshot_total, p.slots[8]), (8, Slot::None));
    }

    #[test]
    fn brushed_and_pulse_share_the_timer_driver_and_dshot_mixes_in() {
        let p: Plan<16> = plan(&[Drive::Brushed(32_000), D600, Drive::Oneshot], 8, 16);
        assert_eq!(p.slots[..3], [Slot::Pwm(0), Slot::Dshot(0), Slot::Pwm(1)]);
        let none: Plan<16> = plan(&[], 8, 16);
        assert_eq!(none.len, 0);
    }

    #[test]
    fn groups_follow_the_first_output_of_each_timer() {
        // GEPRC: TIM1 x3 then TIM8; the Cube: TIM1 x4 then TIM4 x2.
        let g: [u8; 16] = groups(&[1, 1, 1, 8]);
        assert_eq!(g[..5], [0, 0, 0, 1, NO_GROUP]);
        let g: [u8; 16] = groups(&[1, 1, 1, 1, 4, 4]);
        assert_eq!(g[..6], [0, 0, 0, 0, 1, 1]);
        // A timer seen again later joins its group; no timer, no group.
        let g: [u8; 16] = groups(&[2, 4, 0, 2]);
        assert_eq!(g[..4], [0, 1, NO_GROUP, 0]);
        // A ninth timer has no OUT_TIMk: no group (board default).
        let g: [u8; 16] = groups(&[1, 2, 3, 4, 5, 8, 9, 10, 11]);
        assert_eq!((g[7], g[8]), (7, NO_GROUP));
    }

    #[test]
    fn out_tim_values_follow_the_px4_list() {
        assert_eq!(request(0), Ok(None));
        assert_eq!(request(-5), Ok(Some(Drive::Dshot(150_000))));
        assert_eq!(request(-4), Ok(Some(D300)));
        assert_eq!(request(-3), Ok(Some(D600)));
        assert_eq!(request(-1), Ok(Some(Drive::Oneshot)));
        assert_eq!(request(50), Ok(Some(Drive::Pwm(50))));
        assert_eq!(request(490), Ok(Some(Drive::Pwm(490))));
        // Bidirectional (-8..-6) is MOT_BIDIR here; -2 and 1..49 mean nothing.
        for v in [-8, -6, -2, 1, 49, 491] {
            assert_eq!(request(v), Err(Refused::NotAProtocol));
        }
    }

    #[test]
    fn a_choice_the_group_cannot_run_keeps_the_board_default() {
        let any = |_| true;
        let none = |_| false;
        // GEPRC group 2 to PWM 400 Hz.
        assert_eq!(resolve(D600, 400, any), (PWM, None));
        assert_eq!(resolve(D600, 0, none), (D600, None));
        assert_eq!(resolve(D600, 7, any), (D600, Some(Refused::NotAProtocol)));
        assert_eq!(resolve(PWM, -1, none), (PWM, Some(Refused::Timer)));
        let b = Drive::Brushed(328_125);
        assert_eq!(resolve(b, -3, any), (b, Some(Refused::Brushed)));
        // Asking for what the board already runs is no refusal.
        assert_eq!(resolve(PWM, 400, none), (PWM, None));
        // No output: nothing to choose.
        assert_eq!(resolve(Drive::None, -3, any), (Drive::None, None));
    }
}
