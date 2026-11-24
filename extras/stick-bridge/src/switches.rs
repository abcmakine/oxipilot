// SPDX-License-Identifier: BSD-3-Clause
//! The arm and stop switches as pure logic (ADR-0038, decision 6; stage
//! SB4): which command, if any, goes to the vehicle this turn.
//!
//! - **Arming is an edge and a single request.** The arm switch going
//!   from off to on asks the vehicle to arm, only while the stick stream
//!   is running, the throttle is at the bottom and the stop switch is
//!   off. An edge that does not meet this is dropped: the switch has to
//!   be cycled. The request is repeated a few times until the vehicle
//!   reports armed (the link loses frames), then never again: a vehicle
//!   that disarmed itself is not armed again by a switch still on.
//! - **Off is off.** The arm switch going to off, and the stop switch
//!   being on, ask for the forced disarm (an RC arm switch cuts the
//!   motors in the air too), repeated until the vehicle reports disarmed.
//! - **No radio, no command.** When the controller is gone nothing is
//!   sent; the vehicle's RC-loss rule acts. The switch then has to be
//!   seen off before it can arm again.
//!
//! The vehicle decides whether it arms (its own checks); this only asks.

use crate::stream::{Sticks, THROTTLE_LOW};

/// Time between two arm requests, ms.
pub const ARM_RETRY_MS: u64 = 400;
/// How many arm requests one switch edge makes at most.
pub const ARM_TRIES: u8 = 5;
/// Time between two forced disarms while the vehicle still reports armed, ms.
pub const DISARM_RETRY_MS: u64 = 250;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Arm,
    /// The forced disarm (`COMPONENT_ARM_DISARM`, param2 21196).
    ForceDisarm,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Want {
    Nothing,
    Armed { tries: u8 },
    Disarmed,
}

pub struct Switches {
    /// The arm switch as last seen while the stream ran.
    arm_was: Option<bool>,
    want: Want,
    last_sent_ms: Option<u64>,
    note: &'static str,
}

impl Default for Switches {
    fn default() -> Self {
        Self {
            arm_was: None,
            want: Want::Nothing,
            last_sent_ms: None,
            note: "",
        }
    }
}

impl Switches {
    /// What the last edge led to, for the status line.
    pub const fn note(&self) -> &'static str {
        self.note
    }

    /// One turn. `sticks` is `None` while the stream is not being sent;
    /// `vehicle_armed` is what a fresh heartbeat says (`None`: not heard);
    /// `may_arm` is false where arming is not allowed at all (a cable).
    pub fn step(
        &mut self,
        now_ms: u64,
        sticks: Option<&Sticks>,
        vehicle_armed: Option<bool>,
        may_arm: bool,
    ) -> Option<Action> {
        let Some(s) = sticks else {
            self.arm_was = None;
            self.want = Want::Nothing;
            return None;
        };
        let arm = s.arm.unwrap_or(false);
        let stop = s.stop.unwrap_or(false);
        let rising = self.arm_was == Some(false) && arm;
        let falling = self.arm_was == Some(true) && !arm;
        self.arm_was = Some(arm);

        if stop {
            if self.want != Want::Disarmed {
                self.note = "stop switch: disarming";
                self.want = Want::Disarmed;
                self.last_sent_ms = None;
            }
        } else if falling {
            self.note = "arm switch off: disarming";
            self.want = Want::Disarmed;
            self.last_sent_ms = None;
        } else if rising {
            if !may_arm {
                self.note = "arm switch ignored: no arming on this link";
            } else if s.throttle > THROTTLE_LOW {
                self.note = "arm switch ignored: throttle not at the bottom";
            } else {
                self.note = "arm switch on: asking the vehicle to arm";
                self.want = Want::Armed { tries: 0 };
                self.last_sent_ms = None;
            }
        }

        let due = |every: u64| {
            self.last_sent_ms
                .is_none_or(|t| now_ms.saturating_sub(t) >= every)
        };
        match self.want {
            Want::Nothing => None,
            Want::Armed { .. } if vehicle_armed == Some(true) => {
                self.note = "armed";
                self.want = Want::Nothing;
                None
            }
            Want::Armed { tries } if tries >= ARM_TRIES => {
                if due(ARM_RETRY_MS) {
                    self.note = "the vehicle did not arm (see its messages); cycle the switch";
                    self.want = Want::Nothing;
                }
                None
            }
            Want::Armed { tries } => due(ARM_RETRY_MS).then(|| {
                self.want = Want::Armed { tries: tries + 1 };
                self.last_sent_ms = Some(now_ms);
                Action::Arm
            }),
            Want::Disarmed if vehicle_armed == Some(false) => {
                self.note = "disarmed";
                self.want = Want::Nothing;
                None
            }
            Want::Disarmed => due(DISARM_RETRY_MS).then(|| {
                self.last_sent_ms = Some(now_ms);
                Action::ForceDisarm
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OFF: Sticks = Sticks {
        roll: 0,
        pitch: 0,
        throttle: 0,
        yaw: 0,
        arm: Some(false),
        stop: Some(false),
    };
    const ON: Sticks = Sticks {
        arm: Some(true),
        ..OFF
    };

    /// Runs `ms` in 40 ms turns and collects the actions with their times.
    fn run(
        sw: &mut Switches,
        from_ms: u64,
        ms: u64,
        s: Option<&Sticks>,
        armed: Option<bool>,
    ) -> Vec<(u64, Action)> {
        (0..ms / 40)
            .filter_map(|i| {
                let t = from_ms + i * 40;
                sw.step(t, s, armed, true).map(|a| (t, a))
            })
            .collect()
    }

    #[test]
    fn the_switch_going_on_asks_once_and_repeats_until_the_vehicle_is_armed() {
        let mut sw = Switches::default();
        assert!(run(&mut sw, 0, 200, Some(&OFF), Some(false)).is_empty());
        let asked = run(&mut sw, 200, 1000, Some(&ON), Some(false));
        assert_eq!(
            asked,
            vec![(200, Action::Arm), (600, Action::Arm), (1000, Action::Arm)]
        );
        assert!(run(&mut sw, 1200, 2000, Some(&ON), Some(true)).is_empty());
        assert_eq!(sw.note(), "armed");
    }

    #[test]
    fn a_vehicle_that_disarmed_itself_is_not_armed_again_by_the_switch_left_on() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        let _ = run(&mut sw, 200, 400, Some(&ON), Some(false));
        let _ = run(&mut sw, 600, 400, Some(&ON), Some(true));
        assert!(run(&mut sw, 1000, 5000, Some(&ON), Some(false)).is_empty());
    }

    #[test]
    fn a_vehicle_that_refuses_is_asked_a_few_times_and_then_left_alone() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        let asked = run(&mut sw, 200, 10_000, Some(&ON), Some(false));
        assert_eq!(asked.len(), usize::from(ARM_TRIES));
        assert!(sw.note().starts_with("the vehicle did not arm"));
    }

    #[test]
    fn a_switch_already_on_when_the_stream_starts_does_not_arm() {
        let mut sw = Switches::default();
        assert!(run(&mut sw, 0, 2000, Some(&ON), Some(false)).is_empty());
    }

    #[test]
    fn the_switch_going_on_with_the_throttle_up_is_dropped_until_cycled() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        let up = Sticks {
            throttle: 400,
            ..ON
        };
        assert!(run(&mut sw, 200, 1000, Some(&up), Some(false)).is_empty());
        assert!(
            run(&mut sw, 1200, 1000, Some(&ON), Some(false)).is_empty(),
            "lowering the throttle afterwards does not arm"
        );
        let _ = run(&mut sw, 2200, 200, Some(&OFF), Some(false));
        assert_eq!(run(&mut sw, 2400, 40, Some(&ON), Some(false)).len(), 1);
    }

    #[test]
    fn the_switch_going_off_forces_a_disarm_until_the_vehicle_reports_it() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        let _ = run(&mut sw, 200, 400, Some(&ON), Some(false));
        let _ = run(&mut sw, 600, 400, Some(&ON), Some(true));
        let sent = run(&mut sw, 1000, 600, Some(&OFF), Some(true));
        assert_eq!(
            sent,
            vec![
                (1000, Action::ForceDisarm),
                (1280, Action::ForceDisarm),
                (1560, Action::ForceDisarm)
            ]
        );
        assert!(run(&mut sw, 1600, 1000, Some(&OFF), Some(false)).is_empty());
        assert_eq!(sw.note(), "disarmed");
    }

    #[test]
    fn the_stop_switch_disarms_whatever_the_arm_switch_says_and_blocks_arming() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        let _ = run(&mut sw, 200, 400, Some(&ON), Some(true));
        let stop = Sticks {
            stop: Some(true),
            ..ON
        };
        let sent = run(&mut sw, 600, 300, Some(&stop), Some(true));
        assert_eq!(sent.first(), Some(&(600, Action::ForceDisarm)));
        // The arm switch cycled while the stop switch is on does not arm.
        let stop_off = Sticks {
            stop: Some(true),
            ..OFF
        };
        let _ = run(&mut sw, 900, 200, Some(&stop_off), Some(false));
        let again = run(&mut sw, 1100, 1000, Some(&stop), Some(false));
        assert!(again.iter().all(|a| a.1 == Action::ForceDisarm));
    }

    #[test]
    fn a_vehicle_not_heard_is_still_told_to_disarm() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&ON), None);
        let sent = run(&mut sw, 200, 1000, Some(&OFF), None);
        assert_eq!(sent.len(), 4);
    }

    #[test]
    fn without_the_radio_nothing_is_sent_and_the_switch_must_be_seen_off_again() {
        let mut sw = Switches::default();
        let _ = run(&mut sw, 0, 200, Some(&OFF), Some(false));
        assert!(run(&mut sw, 200, 1000, None, Some(true)).is_empty());
        assert!(
            run(&mut sw, 1200, 1000, Some(&ON), Some(false)).is_empty(),
            "the radio coming back with the switch on is not an edge"
        );
    }

    #[test]
    fn where_arming_is_not_allowed_the_switch_only_disarms() {
        let mut sw = Switches::default();
        assert_eq!(sw.step(0, Some(&OFF), Some(false), false), None);
        assert_eq!(sw.step(40, Some(&ON), Some(false), false), None);
        assert_eq!(sw.note(), "arm switch ignored: no arming on this link");
        assert_eq!(
            sw.step(80, Some(&OFF), Some(true), false),
            Some(Action::ForceDisarm)
        );
    }

    #[test]
    fn a_radio_without_an_arm_switch_never_arms() {
        let mut sw = Switches::default();
        let bare = Sticks {
            arm: None,
            stop: None,
            ..OFF
        };
        assert!(run(&mut sw, 0, 3000, Some(&bare), Some(false)).is_empty());
    }
}
