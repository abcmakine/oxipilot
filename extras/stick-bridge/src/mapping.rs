// SPDX-License-Identifier: BSD-3-Clause
//! A radio's mapping: which axis is which stick, which element is which
//! switch, and what the vehicle gets from a sample. Written as a TOML file
//! per radio (ADR-0038: the mapping is data, not code).

use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::input::{Info, Sample};

/// A stick: an axis and its two ends, on the -1000..1000 scale. `low` is
/// the value at left, back or down; `high` at right, forward or up. A
/// reversed axis simply has `low` above `high`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stick {
    pub axis: u32,
    pub low: i32,
    pub high: i32,
}

impl Stick {
    /// Where the stick is between its ends, 0..1000; an axis the
    /// controller does not have, or a stick with no travel, reads 0.
    fn travel(&self, s: &Sample) -> i32 {
        let span = i64::from(self.high) - i64::from(self.low);
        let (Some(v), true) = (s.axis(self.axis), span != 0) else {
            return 0;
        };
        let at = (i64::from(v) - i64::from(self.low)) * 1000 / span;
        i32::try_from(at.clamp(0, 1000)).unwrap_or(0)
    }

    /// A centred stick (roll, pitch, yaw): -1000..1000.
    pub fn centred(&self, s: &Sample) -> i32 {
        self.travel(s) * 2 - 1000
    }

    /// The throttle: 0..1000.
    pub fn throttle(&self, s: &Sample) -> i32 {
        self.travel(s)
    }
}

/// A switch: an axis at one of its positions, or a button held down.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Switch {
    Axis { axis: u32, on: i32 },
    Button { button: u32 },
}

/// How close an axis has to be to a switch's position to count as on.
const SWITCH_WINDOW: i32 = 300;

impl Switch {
    /// Whether the switch is on; an element the controller does not have
    /// is off.
    pub fn on(&self, s: &Sample) -> bool {
        match *self {
            Self::Axis { axis, on } => s.axis(axis).is_some_and(|v| (v - on).abs() < SWITCH_WINDOW),
            Self::Button { button } => s.button(button).unwrap_or(false),
        }
    }
}

/// The whole mapping; what is not set yet is `None`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Mapping {
    pub roll: Option<Stick>,
    pub pitch: Option<Stick>,
    pub throttle: Option<Stick>,
    pub yaw: Option<Stick>,
    pub arm: Option<Switch>,
    pub kill: Option<Switch>,
}

impl Mapping {
    /// Whether the axis `code` already has a meaning.
    pub fn uses_axis(&self, code: u32) -> bool {
        let sticks = [self.roll, self.pitch, self.throttle, self.yaw];
        let switches = [self.arm, self.kill];
        sticks.iter().flatten().any(|s| s.axis == code)
            || switches
                .iter()
                .flatten()
                .any(|s| matches!(*s, Switch::Axis { axis, .. } if axis == code))
    }

    /// Whether the button `code` already has a meaning.
    pub fn uses_button(&self, code: u32) -> bool {
        [self.arm, self.kill]
            .iter()
            .flatten()
            .any(|s| matches!(*s, Switch::Button { button } if button == code))
    }

    /// Whether the four sticks are all set: the least a mapping needs.
    pub fn has_sticks(&self) -> bool {
        self.roll.is_some() && self.pitch.is_some() && self.throttle.is_some() && self.yaw.is_some()
    }

    /// Reads a mapping file: the sections `roll`, `pitch`, `throttle`,
    /// `yaw` (`axis`, `low`, `high`) and `arm`, `kill` (`axis` and `on`,
    /// or `button`). Lines before the first section name the controller
    /// and are not needed to fly.
    pub fn from_toml(text: &str) -> Result<Self, String> {
        let mut sections: BTreeMap<String, BTreeMap<String, i64>> = BTreeMap::new();
        let mut section = None;
        for (n, line) in text.lines().enumerate() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if let Some(name) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
                section = Some(name.trim().to_owned());
                let _ = sections.entry(name.trim().to_owned()).or_default();
                continue;
            }
            let Some(name) = &section else { continue };
            let bad = || format!("line {}: expected `key = number`", n + 1);
            let (key, value) = line.split_once('=').ok_or_else(bad)?;
            let value = value.trim().parse().map_err(|_| bad())?;
            let _ = sections
                .entry(name.clone())
                .or_default()
                .insert(key.trim().to_owned(), value);
        }
        let get = |name: &str, key: &str| -> Result<Option<i64>, String> {
            Ok(sections.get(name).and_then(|s| s.get(key)).copied())
        };
        let need = |name: &str, key: &str| -> Result<i64, String> {
            get(name, key)?.ok_or_else(|| format!("[{name}] has no `{key}`"))
        };
        let code = |v: i64| u32::try_from(v).map_err(|_| format!("{v} is not an element code"));
        let value = |v: i64| i32::try_from(v).map_err(|_| format!("{v} is out of range"));
        let stick = |name: &str| -> Result<Option<Stick>, String> {
            if !sections.contains_key(name) {
                return Ok(None);
            }
            Ok(Some(Stick {
                axis: code(need(name, "axis")?)?,
                low: value(need(name, "low")?)?,
                high: value(need(name, "high")?)?,
            }))
        };
        let switch = |name: &str| -> Result<Option<Switch>, String> {
            if !sections.contains_key(name) {
                return Ok(None);
            }
            if let Some(button) = get(name, "button")? {
                return Ok(Some(Switch::Button {
                    button: code(button)?,
                }));
            }
            Ok(Some(Switch::Axis {
                axis: code(need(name, "axis")?)?,
                on: value(need(name, "on")?)?,
            }))
        };
        Ok(Self {
            roll: stick("roll")?,
            pitch: stick("pitch")?,
            throttle: stick("throttle")?,
            yaw: stick("yaw")?,
            arm: switch("arm")?,
            kill: switch("kill")?,
        })
    }

    /// The mapping file's text.
    pub fn to_toml(&self, info: &Info) -> String {
        let mut t = String::from(
            "# Written by `stick-bridge map`. Axis values are on the tool's scale\n\
             # (-1000..1000): `low` is the stick at left, back or down, `high` at\n\
             # right, forward or up; `on` is the switch position that arms or stops.\n",
        );
        let name: String = info
            .name
            .chars()
            .filter(|c| !c.is_control() && *c != '"' && *c != '\\')
            .collect();
        let _ = writeln!(t, "controller = \"{name}\"");
        let _ = writeln!(t, "vendor = {}\nproduct = {}", info.vendor, info.product);
        let sticks = [
            ("roll", self.roll),
            ("pitch", self.pitch),
            ("throttle", self.throttle),
            ("yaw", self.yaw),
        ];
        for (key, stick) in sticks {
            if let Some(s) = stick {
                let _ = writeln!(
                    t,
                    "\n[{key}]\naxis = {}\nlow = {}\nhigh = {}",
                    s.axis, s.low, s.high
                );
            }
        }
        for (key, switch) in [("arm", self.arm), ("kill", self.kill)] {
            match switch {
                Some(Switch::Axis { axis, on }) => {
                    let _ = writeln!(t, "\n[{key}]\naxis = {axis}\non = {on}");
                }
                Some(Switch::Button { button }) => {
                    let _ = writeln!(t, "\n[{key}]\nbutton = {button}");
                }
                None => {}
            }
        }
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(axes: &[(u32, i32)], buttons: &[(u32, bool)]) -> Sample {
        Sample {
            axes: axes.to_vec(),
            buttons: buttons.to_vec(),
            unseen: Vec::new(),
        }
    }

    #[test]
    fn a_centred_stick_reads_its_ends_and_its_middle() {
        let s = Stick {
            axis: 1,
            low: -1000,
            high: 1000,
        };
        assert_eq!(s.centred(&sample(&[(1, -1000)], &[])), -1000);
        assert_eq!(s.centred(&sample(&[(1, 0)], &[])), 0);
        assert_eq!(s.centred(&sample(&[(1, 1000)], &[])), 1000);
    }

    #[test]
    fn a_reversed_axis_is_turned_by_its_ends() {
        let s = Stick {
            axis: 1,
            low: 900,
            high: -900,
        };
        assert_eq!(s.centred(&sample(&[(1, 900)], &[])), -1000);
        assert_eq!(s.centred(&sample(&[(1, -900)], &[])), 1000);
        assert_eq!(s.throttle(&sample(&[(1, 900)], &[])), 0);
    }

    #[test]
    fn a_value_past_an_end_stays_at_the_end() {
        let s = Stick {
            axis: 1,
            low: -800,
            high: 800,
        };
        assert_eq!(s.throttle(&sample(&[(1, -1000)], &[])), 0);
        assert_eq!(s.throttle(&sample(&[(1, 1000)], &[])), 1000);
    }

    #[test]
    fn a_missing_axis_or_a_stick_without_travel_is_throttle_zero() {
        let s = Stick {
            axis: 1,
            low: -1000,
            high: 1000,
        };
        assert_eq!(s.throttle(&sample(&[], &[])), 0);
        let flat = Stick {
            axis: 1,
            low: 5,
            high: 5,
        };
        assert_eq!(flat.throttle(&sample(&[(1, 5)], &[])), 0);
    }

    #[test]
    fn a_switch_on_an_axis_is_on_only_near_its_position() {
        let sw = Switch::Axis { axis: 5, on: 1000 };
        assert!(sw.on(&sample(&[(5, 1000)], &[])));
        assert!(!sw.on(&sample(&[(5, 0)], &[])));
        assert!(!sw.on(&sample(&[(5, -1000)], &[])));
    }

    #[test]
    fn a_switch_the_controller_does_not_have_is_off() {
        assert!(!Switch::Axis { axis: 5, on: 0 }.on(&sample(&[], &[])));
        assert!(!Switch::Button { button: 2 }.on(&sample(&[], &[])));
    }

    #[test]
    fn the_file_names_each_stick_and_switch_that_is_set() {
        let m = Mapping {
            roll: Some(Stick {
                axis: 65536,
                low: -1000,
                high: 1000,
            }),
            arm: Some(Switch::Axis {
                axis: 65541,
                on: 1000,
            }),
            kill: Some(Switch::Button { button: 3 }),
            ..Mapping::default()
        };
        let info = Info {
            name: "Radio \"X\"".into(),
            vendor: 4617,
            product: 20308,
        };
        let t = m.to_toml(&info);
        assert!(t.contains("controller = \"Radio X\"\nvendor = 4617\nproduct = 20308\n"));
        assert!(t.contains("\n[roll]\naxis = 65536\nlow = -1000\nhigh = 1000\n"));
        assert!(t.contains("\n[arm]\naxis = 65541\non = 1000\n"));
        assert!(t.contains("\n[kill]\nbutton = 3\n"));
        assert!(!t.contains("[pitch]"));
    }

    #[test]
    fn an_element_with_a_meaning_is_reported_as_used() {
        let m = Mapping {
            yaw: Some(Stick {
                axis: 3,
                low: -1000,
                high: 1000,
            }),
            arm: Some(Switch::Axis { axis: 5, on: 1000 }),
            kill: Some(Switch::Button { button: 2 }),
            ..Mapping::default()
        };
        assert!(m.uses_axis(3) && m.uses_axis(5) && !m.uses_axis(4));
        assert!(m.uses_button(2) && !m.uses_button(3));
        assert!(!m.has_sticks());
    }

    #[test]
    fn a_written_file_reads_back_as_the_same_mapping() {
        let m = Mapping {
            roll: Some(Stick {
                axis: 65536,
                low: -1000,
                high: 996,
            }),
            pitch: Some(Stick {
                axis: 65537,
                low: 1000,
                high: -1000,
            }),
            throttle: Some(Stick {
                axis: 65538,
                low: -1000,
                high: 1000,
            }),
            yaw: Some(Stick {
                axis: 65539,
                low: -1000,
                high: 1000,
            }),
            arm: Some(Switch::Axis {
                axis: 65540,
                on: 1000,
            }),
            kill: Some(Switch::Button { button: 3 }),
        };
        let info = Info {
            name: "HID # radio = x".into(),
            vendor: 1,
            product: 2,
        };
        assert_eq!(Mapping::from_toml(&m.to_toml(&info)), Ok(m));
    }

    #[test]
    fn a_file_with_a_stick_half_written_is_refused_and_says_what_is_missing() {
        let e = Mapping::from_toml(
            "[roll]
axis = 1
low = -1000
",
        )
        .unwrap_err();
        assert_eq!(e, "[roll] has no `high`");
        assert!(
            Mapping::from_toml(
                "[arm]
axis = x
"
            )
            .unwrap_err()
            .contains("line 2")
        );
    }

    #[test]
    fn a_file_without_a_section_is_a_mapping_with_nothing_set() {
        assert_eq!(
            Mapping::from_toml(
                "controller = \"x\"
"
            ),
            Ok(Mapping::default())
        );
    }
}
