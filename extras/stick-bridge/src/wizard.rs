// SPDX-License-Identifier: BSD-3-Clause
//! The mapping wizard as pure logic: it is given the time and the
//! controller's sample, asks for one movement at a time and recognises it
//! by itself. Nobody presses "next": holding a stick at its end for a
//! moment is the confirmation.
//!
//! - A stick is learned in two holds: one end, then the other. The axis is
//!   the one that travelled and now rests near an end; its direction comes
//!   from which end was asked first.
//! - A switch is learned by flipping it on and back: the element that
//!   changed against the resting sample, and returned to it.
//! - An element that already has a meaning is never taken again.

use std::collections::BTreeMap;

use crate::input::Sample;
use crate::mapping::{Mapping, Stick, Switch};

/// A stick end has to be held this long, ms.
pub const HOLD_MS: u64 = 450;
/// A switch position has to be held this long, ms.
pub const SWITCH_HOLD_MS: u64 = 300;
/// Hands off this long before a switch is asked for, ms.
pub const SETTLE_MS: u64 = 1200;
/// How long "got it" stays before the next step, ms.
pub const CONFIRM_MS: u64 = 900;
/// An axis moving less than this is standing still.
const JITTER: i32 = 40;
/// A stick end is at least this far from the centre.
const END: i32 = 600;
/// The axis has to have travelled this far in the step to be the stick.
const TRAVEL: i32 = 600;
/// The two ends of a stick are at least this far apart.
const SPAN: i32 = 1200;
/// A switch position is at least this far from its resting value.
const FLIP: i32 = 500;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Roll,
    Pitch,
    Throttle,
    Yaw,
    Arm,
    Kill,
    Done,
}

impl Step {
    /// The steps that ask for something, in order.
    pub const ASKED: [Self; 6] = [
        Self::Roll,
        Self::Pitch,
        Self::Throttle,
        Self::Yaw,
        Self::Arm,
        Self::Kill,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Self::Roll => "Roll",
            Self::Pitch => "Pitch",
            Self::Throttle => "Throttle",
            Self::Yaw => "Yaw",
            Self::Arm => "Arm switch",
            Self::Kill => "Stop switch",
            Self::Done => "Done",
        }
    }

    const fn is_switch(self) -> bool {
        matches!(self, Self::Arm | Self::Kill)
    }

    fn next(self) -> Self {
        let i = Self::ASKED.iter().position(|s| *s == self);
        i.and_then(|i| Self::ASKED.get(i + 1).copied())
            .unwrap_or(Self::Done)
    }

    fn previous(self) -> Self {
        match Self::ASKED.iter().position(|s| *s == self) {
            Some(0) => Self::Roll,
            Some(i) => Self::ASKED[i - 1],
            None => Self::Kill,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Hands off, so that the resting sample can be taken (switches).
    Settle,
    /// The first movement is awaited.
    First,
    /// The second movement is awaited.
    Second,
    /// Recognised; shown for a moment.
    Confirmed,
}

/// What the picture next to the instruction shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cue {
    Left,
    Right,
    Up,
    Down,
    HandsOff,
    FlipOn,
    FlipBack,
    Tick,
}

pub struct Wizard {
    pub map: Mapping,
    step: Step,
    phase: Phase,
    now: u64,
    phase_since: u64,
    /// Per axis: the value it last settled around and since when.
    anchors: BTreeMap<u32, (i32, u64)>,
    /// Per axis: lowest and highest value seen in this step.
    ranges: BTreeMap<u32, (i32, i32)>,
    first: Option<(u32, i32)>,
    base: Option<Sample>,
    hold: f32,
}

impl Default for Wizard {
    fn default() -> Self {
        Self::new()
    }
}

impl Wizard {
    pub fn new() -> Self {
        Self {
            map: Mapping::default(),
            step: Step::Roll,
            phase: Phase::First,
            now: 0,
            phase_since: 0,
            anchors: BTreeMap::new(),
            ranges: BTreeMap::new(),
            first: None,
            base: None,
            hold: 0.0,
        }
    }

    /// A wizard that starts from a mapping made earlier: nothing is asked
    /// again when it has the four sticks ("Ask again" still goes back).
    pub fn loaded(map: Mapping) -> Self {
        let mut w = Self::new();
        if map.has_sticks() {
            w.step = Step::Done;
        }
        w.map = map;
        w
    }

    pub const fn step(&self) -> Step {
        self.step
    }

    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// How far the current hold has come, 0..1.
    pub const fn hold(&self) -> f32 {
        self.hold
    }

    /// Whether `step` has been answered (or passed).
    pub fn is_done(&self, step: Step) -> bool {
        let at = |s: Step| {
            Step::ASKED
                .iter()
                .position(|x| *x == s)
                .unwrap_or(Step::ASKED.len())
        };
        at(step) < at(self.step)
    }

    /// Starts over from the first step.
    pub fn restart(&mut self) {
        self.map = Mapping::default();
        self.enter(Step::Roll);
    }

    /// Goes one step back and asks it again.
    pub fn back(&mut self) {
        let to = if self.phase == Phase::First || self.phase == Phase::Settle {
            self.step.previous()
        } else {
            self.step
        };
        self.enter(if self.step == Step::Done {
            Step::Kill
        } else {
            to
        });
    }

    /// Leaves the current switch unset and goes on; sticks cannot be
    /// skipped.
    pub fn skip(&mut self) {
        if self.step.is_switch() {
            self.enter(self.step.next());
        }
    }

    fn enter(&mut self, step: Step) {
        self.step = step;
        self.set_stick(None);
        self.set_switch(None);
        self.ranges.clear();
        self.first = None;
        self.base = None;
        self.hold = 0.0;
        self.phase = if step.is_switch() {
            Phase::Settle
        } else {
            Phase::First
        };
        self.phase_since = self.now;
    }

    fn go(&mut self, phase: Phase) {
        self.phase = phase;
        self.phase_since = self.now;
        self.hold = 0.0;
    }

    fn set_stick(&mut self, stick: Option<Stick>) {
        match self.step {
            Step::Roll => self.map.roll = stick,
            Step::Pitch => self.map.pitch = stick,
            Step::Throttle => self.map.throttle = stick,
            Step::Yaw => self.map.yaw = stick,
            _ => {}
        }
    }

    fn set_switch(&mut self, switch: Option<Switch>) {
        match self.step {
            Step::Arm => self.map.arm = switch,
            Step::Kill => self.map.kill = switch,
            _ => {}
        }
    }

    fn still_ms(&self, code: u32) -> u64 {
        self.anchors
            .get(&code)
            .map_or(0, |a| self.now.saturating_sub(a.1))
    }

    /// One turn: the time in milliseconds from any origin, and the sample.
    pub fn tick(&mut self, now_ms: u64, sample: &Sample) {
        self.now = now_ms;
        for &(code, v) in &sample.axes {
            let a = self.anchors.entry(code).or_insert((v, now_ms));
            if (v - a.0).abs() > JITTER {
                *a = (v, now_ms);
            }
            let r = self.ranges.entry(code).or_insert((v, v));
            *r = (r.0.min(v), r.1.max(v));
        }
        if self.step == Step::Done {
            return;
        }
        match (self.phase, self.step.is_switch()) {
            (Phase::Confirmed, _) => {
                if now_ms.saturating_sub(self.phase_since) >= CONFIRM_MS {
                    self.enter(self.step.next());
                }
            }
            (Phase::First, false) => self.stick_first(sample),
            (Phase::Second, false) => self.stick_second(sample),
            (Phase::Settle, _) => self.settle(sample),
            (Phase::First, true) => self.switch_first(sample),
            (Phase::Second, true) => self.switch_second(sample),
        }
    }

    fn stick_first(&mut self, sample: &Sample) {
        let best = sample
            .axes
            .iter()
            .filter(|a| !self.map.uses_axis(a.0) && a.1.abs() >= END)
            .filter_map(|&(code, v)| {
                let (lo, hi) = self.ranges.get(&code).copied()?;
                (hi - lo >= TRAVEL).then_some((hi - lo, code, v))
            })
            .max();
        let Some((_, code, v)) = best else {
            self.hold = 0.0;
            return;
        };
        let held = self.still_ms(code);
        self.hold = progress(held, HOLD_MS);
        if held >= HOLD_MS {
            self.first = Some((code, v));
            self.go(Phase::Second);
        }
    }

    fn stick_second(&mut self, sample: &Sample) {
        let Some((code, first)) = self.first else {
            self.go(Phase::First);
            return;
        };
        let Some(v) = sample.axis(code).filter(|v| (v - first).abs() >= SPAN) else {
            self.hold = 0.0;
            return;
        };
        let held = self.still_ms(code);
        self.hold = progress(held, HOLD_MS);
        if held >= HOLD_MS {
            // The throttle is asked up first, the others left or back first.
            let (low, high) = if self.step == Step::Throttle {
                (v, first)
            } else {
                (first, v)
            };
            self.set_stick(Some(Stick {
                axis: code,
                low,
                high,
            }));
            self.go(Phase::Confirmed);
        }
    }

    fn settle(&mut self, sample: &Sample) {
        let quiet = sample
            .axes
            .iter()
            .filter(|a| !self.map.uses_axis(a.0))
            .map(|a| self.still_ms(a.0))
            .min()
            .unwrap_or(u64::MAX)
            .min(self.now.saturating_sub(self.phase_since));
        self.hold = progress(quiet, SETTLE_MS);
        if quiet >= SETTLE_MS && !(sample.axes.is_empty() && sample.buttons.is_empty()) {
            self.base = Some(sample.clone());
            self.go(Phase::First);
        }
    }

    fn switch_first(&mut self, sample: &Sample) {
        let Some(base) = self.base.clone() else {
            self.go(Phase::Settle);
            return;
        };
        let button = sample.buttons.iter().find(|&&(code, pressed)| {
            pressed && !self.map.uses_button(code) && base.button(code) == Some(false)
        });
        if let Some(&(code, _)) = button {
            self.set_switch(Some(Switch::Button { button: code }));
            self.go(Phase::Second);
            return;
        }
        let axis = sample
            .axes
            .iter()
            .filter(|a| !self.map.uses_axis(a.0))
            .filter_map(|&(code, v)| {
                let moved = (v - base.axis(code)?).abs();
                (moved >= FLIP).then_some((moved, code, v))
            })
            .max();
        let Some((_, code, v)) = axis else {
            self.hold = 0.0;
            return;
        };
        let held = self.still_ms(code);
        self.hold = progress(held, SWITCH_HOLD_MS);
        if held >= SWITCH_HOLD_MS {
            self.set_switch(Some(Switch::Axis { axis: code, on: v }));
            self.go(Phase::Second);
        }
    }

    fn switch_second(&mut self, sample: &Sample) {
        let found = match self.step {
            Step::Arm => self.map.arm,
            _ => self.map.kill,
        };
        // "Back" is judged against the learned position, not the resting
        // sample: a controller reports an axis only once it has moved, so
        // the resting value of the switch may not have been known.
        let back = match found {
            Some(Switch::Button { button }) => sample.button(button) == Some(false),
            Some(Switch::Axis { axis, on }) => sample
                .axis(axis)
                .is_some_and(|v| (v - on).abs() >= FLIP && self.still_ms(axis) >= SWITCH_HOLD_MS),
            None => false,
        };
        if back {
            self.go(Phase::Confirmed);
        }
    }

    /// The instruction: a headline, a line under it, and the picture.
    pub fn prompt(&self) -> (String, String, Cue) {
        let name = self.step.name();
        let stick = |first: &str, second: &str, cue1: Cue, cue2: Cue| match self.phase {
            Phase::Second => (
                format!("Now {name} fully {second}"),
                "Hold it there until the bar fills.".to_owned(),
                cue2,
            ),
            Phase::Confirmed => (format!("{name}: got it"), String::new(), Cue::Tick),
            _ => (
                format!("{name}: push it fully {first}"),
                "Hold it there until the bar fills.".to_owned(),
                cue1,
            ),
        };
        let switch = |rest: &str, on: &str| match self.phase {
            Phase::Settle => (
                format!("{name}: put it in its {rest} position"),
                "Then take your hands off the radio for a second.".to_owned(),
                Cue::HandsOff,
            ),
            Phase::First => (
                format!("Flip the {} to {on}", name.to_lowercase()),
                "Only that switch; leave the sticks alone.".to_owned(),
                Cue::FlipOn,
            ),
            Phase::Second => (
                format!("Now flip it back to {rest}"),
                String::new(),
                Cue::FlipBack,
            ),
            Phase::Confirmed => (format!("{name}: got it"), String::new(), Cue::Tick),
        };
        match self.step {
            Step::Roll | Step::Yaw => stick("LEFT", "RIGHT", Cue::Left, Cue::Right),
            Step::Pitch => stick("BACK (towards you)", "FORWARD", Cue::Down, Cue::Up),
            Step::Throttle => stick("UP", "DOWN", Cue::Up, Cue::Down),
            Step::Arm => switch("DISARMED", "ARMED"),
            Step::Kill => switch("NORMAL", "STOP"),
            Step::Done => (
                "All set".to_owned(),
                "Move the sticks and switches: the picture must follow your hands. Then save."
                    .to_owned(),
                Cue::Tick,
            ),
        }
    }
}

fn progress(held_ms: u64, of_ms: u64) -> f32 {
    #[allow(clippy::cast_precision_loss)]
    let f = held_ms as f32 / of_ms as f32;
    f.clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mapping_made_earlier_is_not_asked_for_again() {
        let text = "[roll]\naxis = 0\nlow = -1000\nhigh = 1000\n[pitch]\naxis = 1\nlow = -1000\nhigh = 1000\n\
                    [throttle]\naxis = 2\nlow = -1000\nhigh = 1000\n[yaw]\naxis = 3\nlow = -1000\nhigh = 1000\n";
        let map = Mapping::from_toml(text).unwrap();
        let w = Wizard::loaded(map.clone());
        assert_eq!(w.step(), Step::Done);
        assert_eq!(w.map, map);
        assert_eq!(Wizard::loaded(Mapping::default()).step(), Step::Roll);
    }

    /// A radio with six axes (0..5) and two buttons, driven in 10 ms turns.
    struct Bench {
        w: Wizard,
        now: u64,
        s: Sample,
    }

    impl Bench {
        fn new() -> Self {
            Self::with(&[])
        }

        /// A radio that has been lying there with these axes off centre.
        fn with(axes: &[(u32, i32)]) -> Self {
            let mut b = Self {
                w: Wizard::new(),
                now: 0,
                s: Sample {
                    axes: (0..6).map(|c| (c, 0)).collect(),
                    buttons: vec![(0, false), (1, false)],
                    unseen: Vec::new(),
                },
            };
            for &(axis, v) in axes {
                b.set(axis, v);
            }
            b.run(100);
            b
        }

        fn set(&mut self, axis: u32, v: i32) {
            self.s.axes.iter_mut().find(|a| a.0 == axis).unwrap().1 = v;
        }

        fn run(&mut self, ms: u64) {
            for _ in 0..ms / 10 {
                self.now += 10;
                self.w.tick(self.now, &self.s);
            }
        }

        /// One stick step: first end, second end, back to `rest`.
        fn stick(&mut self, axis: u32, first: i32, second: i32, rest: i32) {
            self.set(axis, first);
            self.run(HOLD_MS + 50);
            self.set(axis, second);
            self.run(HOLD_MS + 50);
            self.set(axis, rest);
            self.run(CONFIRM_MS + 50);
        }

        fn four_sticks(&mut self) {
            self.stick(0, -1000, 1000, 0);
            self.stick(1, -1000, 1000, 0);
            self.stick(2, 1000, -1000, -1000);
            self.stick(3, -1000, 1000, 0);
        }
    }

    #[test]
    fn a_stick_is_learned_from_two_holds_without_a_button() {
        let mut b = Bench::new();
        b.stick(0, -1000, 1000, 0);
        assert_eq!(
            b.w.map.roll,
            Some(Stick {
                axis: 0,
                low: -1000,
                high: 1000
            })
        );
        assert_eq!(b.w.step(), Step::Pitch);
    }

    #[test]
    fn a_reversed_axis_keeps_the_pilots_left_as_low() {
        let mut b = Bench::new();
        b.stick(0, 980, -990, 0);
        assert_eq!(
            b.w.map.roll,
            Some(Stick {
                axis: 0,
                low: 980,
                high: -990
            })
        );
    }

    #[test]
    fn the_throttle_is_asked_up_first_and_still_has_down_as_low() {
        let mut b = Bench::with(&[(2, -1000)]);
        b.stick(0, -1000, 1000, 0);
        b.stick(1, -1000, 1000, 0);
        assert_eq!(b.w.step(), Step::Throttle);
        b.stick(2, 1000, -1000, -1000);
        assert_eq!(
            b.w.map.throttle,
            Some(Stick {
                axis: 2,
                low: -1000,
                high: 1000
            })
        );
    }

    #[test]
    fn a_nudge_is_not_a_stick_end() {
        let mut b = Bench::new();
        b.set(0, -400);
        b.run(2000);
        assert_eq!(b.w.phase(), Phase::First);
        assert_eq!(b.w.map.roll, None);
    }

    #[test]
    fn a_stick_passing_through_the_end_without_a_hold_is_not_taken() {
        let mut b = Bench::new();
        b.set(0, -1000);
        b.run(HOLD_MS - 100);
        b.set(0, 0);
        b.run(1000);
        assert_eq!(b.w.phase(), Phase::First);
    }

    #[test]
    fn an_axis_resting_at_an_end_is_not_taken_until_it_travels() {
        let mut b = Bench::with(&[(2, -1000)]); // a throttle left down
        b.run(3000);
        assert_eq!(b.w.map.roll, None);
        assert_eq!(b.w.phase(), Phase::First);
    }

    #[test]
    fn an_axis_with_a_meaning_is_not_taken_twice() {
        let mut b = Bench::new();
        b.stick(0, -1000, 1000, 0);
        b.stick(0, -1000, 1000, 0); // the roll axis again, in the pitch step
        assert_eq!(b.w.step(), Step::Pitch);
        assert_eq!(b.w.map.pitch, None);
    }

    #[test]
    fn a_switch_on_an_axis_is_learned_by_flipping_it_on_and_back() {
        let mut b = Bench::with(&[(5, -1000)]);
        b.four_sticks();
        assert_eq!(b.w.step(), Step::Arm);
        b.run(SETTLE_MS + 50);
        assert_eq!(b.w.phase(), Phase::First);
        b.set(5, 1000);
        b.run(SWITCH_HOLD_MS + 50);
        assert_eq!(b.w.map.arm, Some(Switch::Axis { axis: 5, on: 1000 }));
        assert_eq!(
            b.w.phase(),
            Phase::Second,
            "it waits for the switch to come back"
        );
        b.run(2000);
        assert_eq!(b.w.step(), Step::Arm);
        b.set(5, -1000);
        b.run(SWITCH_HOLD_MS + CONFIRM_MS + 50);
        assert_eq!(b.w.step(), Step::Kill);
    }

    #[test]
    fn a_stick_moved_in_a_switch_step_is_not_the_switch() {
        let mut b = Bench::new();
        b.four_sticks();
        b.run(SETTLE_MS + 50);
        b.set(0, 1000); // roll, already mapped
        b.run(1000);
        assert_eq!(b.w.map.arm, None);
    }

    #[test]
    fn a_switch_on_a_button_is_learned_too() {
        let mut b = Bench::new();
        b.four_sticks();
        b.run(SETTLE_MS + 50);
        b.s.buttons[1].1 = true;
        b.run(50);
        assert_eq!(b.w.map.arm, Some(Switch::Button { button: 1 }));
        b.s.buttons[1].1 = false;
        b.run(CONFIRM_MS + 50);
        assert_eq!(b.w.step(), Step::Kill);
    }

    #[test]
    fn the_stop_switch_can_be_skipped_but_a_stick_cannot() {
        let mut b = Bench::new();
        b.w.skip();
        assert_eq!(b.w.step(), Step::Roll);
        b.four_sticks();
        b.w.skip();
        b.w.skip();
        assert_eq!(b.w.step(), Step::Done);
        assert!(b.w.map.has_sticks());
        assert_eq!(b.w.map.kill, None);
    }

    #[test]
    fn going_back_asks_the_previous_step_again_and_forgets_its_answer() {
        let mut b = Bench::new();
        b.stick(0, -1000, 1000, 0);
        assert_eq!(b.w.step(), Step::Pitch);
        b.w.back();
        assert_eq!(b.w.step(), Step::Roll);
        assert_eq!(b.w.map.roll, None);
    }

    #[test]
    fn a_controller_that_reports_nothing_never_settles() {
        let mut w = Wizard::new();
        w.enter(Step::Arm);
        for t in 0..500 {
            w.tick(t * 10, &Sample::default());
        }
        assert_eq!(w.phase(), Phase::Settle);
    }
}
