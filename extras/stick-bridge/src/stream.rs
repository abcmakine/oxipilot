// SPDX-License-Identifier: Apache-2.0
//! The stick stream as pure logic: what the mapping makes of a sample, and
//! whether it may be sent (ADR-0038, decision 6).
//!
//! - Nothing is sent before the throttle has been seen at the bottom with
//!   the arm and stop switches off. A throttle left up, or a switch left
//!   on, never reaches the vehicle as the first thing it hears.
//! - Once sending, the stream goes on while the controller is there. When
//!   it disappears the stream stops, the vehicle's own RC-loss rule takes
//!   over, and the start condition has to be met again.

use oxi_mavlink::ManualControl;

use crate::input::Sample;
use crate::mapping::Mapping;

/// The throttle counts as at the bottom below this (of 1000).
pub const THROTTLE_LOW: i32 = 30;

/// What the vehicle gets from one sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sticks {
    /// Right positive, -1000..1000.
    pub roll: i32,
    /// Forward positive, -1000..1000.
    pub pitch: i32,
    /// 0..1000.
    pub throttle: i32,
    /// Clockwise positive, -1000..1000.
    pub yaw: i32,
    /// The arm switch, if the radio has one mapped.
    pub arm: Option<bool>,
    /// The stop switch, if the radio has one mapped.
    pub stop: Option<bool>,
}

impl Sticks {
    /// The sticks of a sample; `None` until all four are mapped.
    pub fn read(map: &Mapping, s: &Sample) -> Option<Self> {
        Some(Self {
            roll: map.roll?.centred(s),
            pitch: map.pitch?.centred(s),
            throttle: map.throttle?.throttle(s),
            yaw: map.yaw?.centred(s),
            arm: map.arm.map(|sw| sw.on(s)),
            stop: map.kill.map(|sw| sw.on(s)),
        })
    }

    /// The MAVLink message for the vehicle `target`.
    pub fn message(&self, target: u8) -> ManualControl {
        let axis = |v: i32| i16::try_from(v.clamp(-1000, 1000)).unwrap_or(0);
        ManualControl {
            x: axis(self.pitch),
            y: axis(self.roll),
            z: axis(self.throttle.max(0)),
            r: axis(self.yaw),
            buttons: 0,
            target,
        }
    }
}

/// Why the stream is, or is not, being sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gate {
    NoController,
    ThrottleUp,
    ArmOn,
    StopOn,
    Sending,
}

impl Gate {
    pub const fn text(self) -> &'static str {
        match self {
            Self::NoController => "NOT SENDING: no controller",
            Self::ThrottleUp => {
                "NOT SENDING: push the throttle up once, then pull it to the bottom"
            }
            Self::ArmOn => "NOT SENDING: put the arm switch to disarmed",
            Self::StopOn => "NOT SENDING: put the stop switch to normal",
            Self::Sending => "sending",
        }
    }
}

#[derive(Default)]
pub struct Stream {
    sending: bool,
}

impl Stream {
    /// One turn: the sticks now (`None`: no controller, or no mapping for
    /// it). Returns whether this turn's sticks are sent.
    pub fn step(&mut self, sticks: Option<&Sticks>) -> Gate {
        let Some(s) = sticks else {
            self.sending = false;
            return Gate::NoController;
        };
        if self.sending {
            return Gate::Sending;
        }
        if s.throttle > THROTTLE_LOW {
            return Gate::ThrottleUp;
        }
        if s.arm == Some(true) {
            return Gate::ArmOn;
        }
        if s.stop == Some(true) {
            return Gate::StopOn;
        }
        self.sending = true;
        Gate::Sending
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REST: Sticks = Sticks {
        roll: 0,
        pitch: 0,
        throttle: 0,
        yaw: 0,
        arm: Some(false),
        stop: Some(false),
    };

    #[test]
    fn a_throttle_left_up_is_not_sent_until_it_was_seen_at_the_bottom() {
        let mut st = Stream::default();
        let up = Sticks {
            throttle: 500,
            ..REST
        };
        assert_eq!(st.step(Some(&up)), Gate::ThrottleUp);
        assert_eq!(st.step(Some(&REST)), Gate::Sending);
        assert_eq!(
            st.step(Some(&up)),
            Gate::Sending,
            "once started, the throttle is free"
        );
    }

    #[test]
    fn an_arm_or_stop_switch_left_on_holds_the_stream_back() {
        let mut st = Stream::default();
        assert_eq!(
            st.step(Some(&Sticks {
                arm: Some(true),
                ..REST
            })),
            Gate::ArmOn
        );
        assert_eq!(
            st.step(Some(&Sticks {
                stop: Some(true),
                ..REST
            })),
            Gate::StopOn
        );
        assert_eq!(st.step(Some(&REST)), Gate::Sending);
    }

    #[test]
    fn a_radio_without_those_switches_starts_on_the_throttle_alone() {
        let mut st = Stream::default();
        let bare = Sticks {
            arm: None,
            stop: None,
            ..REST
        };
        assert_eq!(st.step(Some(&bare)), Gate::Sending);
    }

    #[test]
    fn a_controller_that_disappears_stops_the_stream_and_must_start_again() {
        let mut st = Stream::default();
        assert_eq!(st.step(Some(&REST)), Gate::Sending);
        assert_eq!(st.step(None), Gate::NoController);
        let up = Sticks {
            throttle: 700,
            ..REST
        };
        assert_eq!(st.step(Some(&up)), Gate::ThrottleUp);
    }

    #[test]
    fn the_message_is_pitch_roll_throttle_yaw_on_mavlinks_axes() {
        let s = Sticks {
            roll: 100,
            pitch: -200,
            throttle: 300,
            yaw: 400,
            ..REST
        };
        let m = s.message(1);
        assert_eq!(
            (m.x, m.y, m.z, m.r, m.buttons, m.target),
            (-200, 100, 300, 400, 0, 1)
        );
        // As the firmware reads it: AETR in microseconds.
        assert_eq!(m.sticks(), [1550, 1400, 1300, 1700]);
    }

    #[test]
    fn sticks_need_all_four_axes_mapped() {
        assert_eq!(Sticks::read(&Mapping::default(), &Sample::default()), None);
    }
}
