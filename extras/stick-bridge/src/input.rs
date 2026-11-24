// SPDX-License-Identifier: BSD-3-Clause
//! What the operating system reports for the game controllers, raw: every
//! axis and button under the code the system gives it, with no gamepad
//! layout laid over it. A radio's channels are not an Xbox pad's sticks
//! and triggers, so nothing here guesses a meaning.
//!
//! An axis is scaled to -1000..1000, the scale `MANUAL_CONTROL` uses.

use std::collections::{BTreeMap, BTreeSet};

use gilrs_core::{EventType, Gilrs};

/// The values of one controller at one moment.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Sample {
    /// Every axis: (code, value in -1000..1000), ordered by code.
    pub axes: Vec<(u32, i32)>,
    /// Every button: (code, pressed), ordered by code.
    pub buttons: Vec<(u32, bool)>,
    /// Axes that have not reported a value yet. Some systems (Windows)
    /// report an axis only once it moves; until then its value above is
    /// 0, which is not where the stick is.
    pub unseen: Vec<u32>,
}

impl Sample {
    /// The value of the axis `code`, if the controller has it.
    pub fn axis(&self, code: u32) -> Option<i32> {
        self.axes.iter().find(|a| a.0 == code).map(|a| a.1)
    }

    /// Whether the button `code` is pressed, if the controller has it.
    pub fn button(&self, code: u32) -> Option<bool> {
        self.buttons.iter().find(|b| b.0 == code).map(|b| b.1)
    }
}

/// Which controller a sample comes from.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Info {
    pub name: String,
    pub vendor: u16,
    pub product: u16,
}

#[derive(Default)]
struct Pad {
    axes: BTreeMap<u32, i32>,
    buttons: BTreeMap<u32, bool>,
    /// Axes that have reported at least once.
    seen: BTreeSet<u32>,
}

/// The controllers, polled.
pub struct Input {
    gilrs: Gilrs,
    pads: BTreeMap<usize, Pad>,
}

/// How many controller slots are looked at when the tool starts.
const SLOTS: usize = 16;

impl Input {
    pub fn new() -> Result<Self, String> {
        let gilrs =
            Gilrs::new().map_err(|e| format!("game controller input is not available: {e}"))?;
        let mut input = Self {
            gilrs,
            pads: BTreeMap::new(),
        };
        for id in 0..SLOTS {
            input.attach(id);
        }
        Ok(input)
    }

    /// Lists a connected controller's elements, all at rest until it
    /// reports otherwise.
    fn attach(&mut self, id: usize) {
        let Some(pad) = self.gilrs.gamepad(id).filter(|p| p.is_connected()) else {
            return;
        };
        let entry = self.pads.entry(id).or_default();
        for code in pad.axes() {
            let _ = entry.axes.entry(code.into_u32()).or_insert(0);
        }
        for code in pad.buttons() {
            let _ = entry.buttons.entry(code.into_u32()).or_insert(false);
        }
    }

    /// Takes every waiting event; true when something changed.
    pub fn poll(&mut self) -> bool {
        let mut changed = false;
        while let Some(ev) = self.gilrs.next_event() {
            changed = true;
            match ev.event {
                EventType::Connected => self.attach(ev.id),
                EventType::Disconnected => {
                    let _ = self.pads.remove(&ev.id);
                }
                EventType::ButtonPressed(code) => self.button(ev.id, code.into_u32(), true),
                EventType::ButtonReleased(code) => self.button(ev.id, code.into_u32(), false),
                EventType::AxisValueChanged(raw, code) => {
                    let range = self
                        .gilrs
                        .gamepad(ev.id)
                        .and_then(|p| p.axis_info(code))
                        .map(|i| (i.min, i.max));
                    self.attach(ev.id);
                    if let Some(pad) = self.pads.get_mut(&ev.id) {
                        let _ = pad.axes.insert(code.into_u32(), scale(raw, range));
                        let _ = pad.seen.insert(code.into_u32());
                    }
                }
                _ => changed = false,
            }
        }
        changed
    }

    fn button(&mut self, id: usize, code: u32, pressed: bool) {
        self.attach(id);
        if let Some(pad) = self.pads.get_mut(&id) {
            let _ = pad.buttons.insert(code, pressed);
        }
    }

    /// Every connected controller, lowest id first.
    pub fn controllers(&self) -> Vec<(usize, Info, Sample)> {
        self.pads
            .iter()
            .map(|(&id, pad)| {
                let info = self.gilrs.gamepad(id).map_or_else(Info::default, |p| Info {
                    name: p.name().to_owned(),
                    vendor: p.vendor_id().unwrap_or(0),
                    product: p.product_id().unwrap_or(0),
                });
                let sample = Sample {
                    axes: pad.axes.iter().map(|(&c, &v)| (c, v)).collect(),
                    buttons: pad.buttons.iter().map(|(&c, &v)| (c, v)).collect(),
                    unseen: pad
                        .axes
                        .keys()
                        .filter(|c| !pad.seen.contains(c))
                        .copied()
                        .collect(),
                };
                (id, info, sample)
            })
            .collect()
    }

    /// The first connected controller: the one the mapping is made for.
    pub fn first(&self) -> Option<(Info, Sample)> {
        self.controllers().into_iter().next().map(|c| (c.1, c.2))
    }
}

/// A raw axis value on the -1000..1000 scale, from the range the system
/// reports for it; without a usable range the value is only clamped.
pub fn scale(raw: i32, range: Option<(i32, i32)>) -> i32 {
    let Some((min, max)) = range.filter(|r| r.1 > r.0) else {
        return raw.clamp(-1000, 1000);
    };
    let span = i64::from(max) - i64::from(min);
    let at = (i64::from(raw) - i64::from(min)).clamp(0, span);
    let scaled = (at * 2000 + span / 2) / span - 1000;
    i32::try_from(scaled).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_axis_is_scaled_from_its_reported_range() {
        assert_eq!(scale(0, Some((-32768, 32767))), 0);
        assert_eq!(scale(-32768, Some((-32768, 32767))), -1000);
        assert_eq!(scale(32767, Some((-32768, 32767))), 1000);
        assert_eq!(scale(0, Some((0, 1023))), -1000);
        assert_eq!(scale(1023, Some((0, 1023))), 1000);
    }

    #[test]
    fn a_value_outside_its_range_is_held_at_the_end() {
        assert_eq!(scale(99_999, Some((-100, 100))), 1000);
        assert_eq!(scale(i32::MIN, Some((-100, 100))), -1000);
    }

    #[test]
    fn an_axis_without_a_range_is_clamped_not_divided_by_zero() {
        assert_eq!(scale(5000, None), 1000);
        assert_eq!(scale(7, Some((3, 3))), 7);
    }
}
