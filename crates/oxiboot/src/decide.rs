// SPDX-License-Identifier: BSD-3-Clause
//! The boot decision (ADR-0042 part 3; PX4's order of checks, part 2).
//!
//! | # | Condition (first that holds) | Action |
//! |---|---|---|
//! | 1 | request word [`OFF`](oxi_board::boot_request::OFF) | start nothing, no USB |
//! | 2 | request word [`STAY`](oxi_board::boot_request::STAY) | USB DFU, no timeout |
//! | 3 | the board's button pressed | USB DFU, no timeout |
//! | 4 | no valid firmware in slot A | USB DFU, no timeout |
//! | 5 | trial mark at [`TRIAL_MAX`] (started that often, never confirmed) | USB DFU, no timeout |
//! | 6 | request word [`BOOT`](oxi_board::boot_request::BOOT) | start the firmware |
//! | 7 | VBUS present and a wait above 0 | USB DFU for the wait, then start the firmware unless a download began |
//! | 8 | otherwise | start the firmware |
//!
//! Every start writes the trial mark first (one more than the word held,
//! 1 after any other word); the firmware clears the word after a healthy
//! start (ADR-0042 OB3). Every other path clears the word.

use oxi_board::boot_request::{Request, TRIAL_MAX};

/// OxiBoot's wait with USB power when the board image says nothing
/// (ADR-0042 Decision 4: PX4's 5 s).
pub const WAIT_DEFAULT_MS: u32 = 5000;

/// What OxiBoot read at start.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Inputs {
    /// The request word.
    pub request: Request,
    /// The board's force-bootloader button is pressed (`false` without one).
    pub button: bool,
    /// USB power is present.
    pub vbus: bool,
    /// Slot A holds a firmware that passed every check.
    pub firmware: bool,
    /// The wait with USB power, ms.
    pub wait_ms: u32,
}

/// Why OxiBoot stays on USB (shown by the LED pattern and the identity
/// string).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Why {
    /// The firmware asked ([`Request::Stay`]).
    Asked,
    /// The button was pressed.
    Button,
    /// No valid firmware.
    NoFirmware,
    /// The firmware was started [`TRIAL_MAX`] times without confirming.
    Unconfirmed,
    /// USB power at start: the wait window.
    Vbus,
}

/// What OxiBoot does.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Action {
    /// Write the trial mark `trial` and start the firmware.
    Jump {
        /// The trial count to write before the jump.
        trial: u8,
    },
    /// Run USB DFU. With a timeout: start the firmware when it runs out
    /// and no download has begun.
    Dfu {
        /// `None`: no timeout.
        timeout_ms: Option<u32>,
        /// Why.
        why: Why,
    },
    /// Start nothing; stay quiet until a reset.
    Off,
}

/// The trial count the next start writes.
#[must_use]
pub fn next_trial(r: Request) -> u8 {
    match r {
        Request::Trial(n) => n.saturating_add(1).min(TRIAL_MAX),
        _ => 1,
    }
}

/// The wait with USB power from the board image's `wait_ms`
/// (`oxi_board::image::boot::WAIT_DEFAULT` or no image: the default).
#[must_use]
pub fn wait_ms(board: Option<u16>) -> u32 {
    match board {
        Some(oxi_board::image::boot::WAIT_DEFAULT) | None => WAIT_DEFAULT_MS,
        Some(ms) => u32::from(ms),
    }
}

/// The decision table above.
#[must_use]
pub fn decide(i: &Inputs) -> Action {
    let stay = |why| Action::Dfu {
        timeout_ms: None,
        why,
    };
    match i.request {
        Request::Off => return Action::Off,
        Request::Stay => return stay(Why::Asked),
        _ => {}
    }
    if i.button {
        return stay(Why::Button);
    }
    if !i.firmware {
        return stay(Why::NoFirmware);
    }
    if i.request == Request::Trial(TRIAL_MAX) {
        return stay(Why::Unconfirmed);
    }
    let jump = Action::Jump {
        trial: next_trial(i.request),
    };
    if i.request == Request::Boot {
        return jump;
    }
    if i.vbus && i.wait_ms > 0 {
        return Action::Dfu {
            timeout_ms: Some(i.wait_ms),
            why: Why::Vbus,
        };
    }
    jump
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL_REQUESTS: [Request; 7] = [
        Request::None,
        Request::Stay,
        Request::Boot,
        Request::Off,
        Request::Trial(1),
        Request::Trial(2),
        Request::Trial(TRIAL_MAX),
    ];

    fn inputs(request: Request, button: bool, vbus: bool, firmware: bool) -> Inputs {
        Inputs {
            request,
            button,
            vbus,
            firmware,
            wait_ms: 5000,
        }
    }

    /// The table, written out as rows independently of `decide`'s code.
    fn expected(i: &Inputs) -> Action {
        let stay = |why| Action::Dfu {
            timeout_ms: None,
            why,
        };
        let trial = match i.request {
            Request::Trial(n) => (n + 1).min(TRIAL_MAX),
            _ => 1,
        };
        if i.request == Request::Off {
            Action::Off
        } else if i.request == Request::Stay {
            stay(Why::Asked)
        } else if i.button {
            stay(Why::Button)
        } else if !i.firmware {
            stay(Why::NoFirmware)
        } else if i.request == Request::Trial(TRIAL_MAX) {
            stay(Why::Unconfirmed)
        } else if i.request == Request::Boot || !i.vbus {
            Action::Jump { trial }
        } else {
            Action::Dfu {
                timeout_ms: Some(5000),
                why: Why::Vbus,
            }
        }
    }

    #[test]
    fn every_combination_follows_the_table() {
        let mut n = 0;
        for r in ALL_REQUESTS {
            for button in [false, true] {
                for vbus in [false, true] {
                    for fw in [false, true] {
                        let i = inputs(r, button, vbus, fw);
                        assert_eq!(decide(&i), expected(&i), "{i:?}");
                        n += 1;
                    }
                }
            }
        }
        assert_eq!(n, 56);
    }

    #[test]
    fn without_usb_power_a_valid_firmware_starts_at_once() {
        let a = decide(&inputs(Request::None, false, false, true));
        assert_eq!(a, Action::Jump { trial: 1 });
    }

    #[test]
    fn with_usb_power_it_waits_then_starts() {
        let a = decide(&inputs(Request::None, false, true, true));
        assert_eq!(
            a,
            Action::Dfu {
                timeout_ms: Some(5000),
                why: Why::Vbus
            }
        );
        // A board's wait of 0 starts at once even with USB power.
        let mut i = inputs(Request::None, false, true, true);
        i.wait_ms = 0;
        assert_eq!(decide(&i), Action::Jump { trial: 1 });
    }

    #[test]
    fn a_request_to_stay_never_times_out_even_without_firmware_or_usb() {
        for fw in [false, true] {
            for vbus in [false, true] {
                assert_eq!(
                    decide(&inputs(Request::Stay, false, vbus, fw)),
                    Action::Dfu {
                        timeout_ms: None,
                        why: Why::Asked
                    }
                );
            }
        }
    }

    #[test]
    fn no_firmware_is_never_started() {
        for r in ALL_REQUESTS {
            for vbus in [false, true] {
                let a = decide(&inputs(r, false, vbus, false));
                assert!(!matches!(a, Action::Jump { .. }), "{r:?}");
            }
        }
    }

    #[test]
    fn three_unconfirmed_starts_keep_oxiboot_on_usb() {
        let mut r = Request::None;
        for want in 1..=TRIAL_MAX {
            let a = decide(&inputs(r, false, false, true));
            assert_eq!(a, Action::Jump { trial: want });
            r = Request::Trial(want);
        }
        assert_eq!(
            decide(&inputs(r, false, false, true)),
            Action::Dfu {
                timeout_ms: None,
                why: Why::Unconfirmed
            }
        );
    }

    #[test]
    fn the_board_wait_overrides_the_default() {
        assert_eq!(wait_ms(None), 5000);
        assert_eq!(wait_ms(Some(oxi_board::image::boot::WAIT_DEFAULT)), 5000);
        assert_eq!(wait_ms(Some(3000)), 3000);
        assert_eq!(wait_ms(Some(0)), 0);
    }
}
