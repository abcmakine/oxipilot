// SPDX-License-Identifier: BSD-3-Clause
//! The stick stream as pure logic: what the mapping makes of a sample, and
//! whether it may be sent (ADR-0038, decision 6).
//!
//! - The stream starts as soon as the controller and its mapping are
//!   there, whatever the sticks and switches say (DL52: the start rule of
//!   decision 6 is withdrawn on the owner's word). What keeps a switch
//!   left on from arming is in `switches.rs`: arming is an edge.
//! - A throttle axis that has not reported yet is sent as zero: where
//!   the system reports an axis only once it moves, its value until then
//!   is the middle, which is not where the stick is.
//! - When the controller disappears the stream stops and the vehicle's
//!   own RC-loss rule takes over.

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
            throttle: {
                let t = map.throttle?;
                if s.unseen.contains(&t.axis) {
                    0
                } else {
                    t.throttle(s)
                }
            },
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

/// Whether the stream is being sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gate {
    NoController,
    Sending,
}

impl Gate {
    /// The gate for this turn's sticks (`None`: no controller, or no
    /// mapping for it).
    pub const fn of(sticks: Option<&Sticks>) -> Self {
        match sticks {
            Some(_) => Self::Sending,
            None => Self::NoController,
        }
    }

    pub const fn text(self) -> &'static str {
        match self {
            Self::NoController => "NOT SENDING: no controller",
            Self::Sending => "sending",
        }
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
    fn the_stream_runs_whenever_the_controller_is_there() {
        let anything = Sticks {
            throttle: 700,
            arm: Some(true),
            stop: Some(true),
            ..REST
        };
        assert_eq!(Gate::of(Some(&anything)), Gate::Sending);
        assert_eq!(Gate::of(None), Gate::NoController);
    }

    #[test]
    fn a_throttle_axis_that_has_not_reported_is_sent_as_zero() {
        use crate::mapping::Stick;
        let stick = |axis| {
            Some(Stick {
                axis,
                low: -1000,
                high: 1000,
            })
        };
        let map = Mapping {
            roll: stick(0),
            pitch: stick(1),
            throttle: stick(2),
            yaw: stick(3),
            ..Mapping::default()
        };
        let mut sample = Sample {
            axes: (0..4).map(|c| (c, 0)).collect(),
            buttons: Vec::new(),
            unseen: vec![2],
        };
        assert_eq!(Sticks::read(&map, &sample).map(|s| s.throttle), Some(0));
        sample.unseen.clear();
        assert_eq!(Sticks::read(&map, &sample).map(|s| s.throttle), Some(500));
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
