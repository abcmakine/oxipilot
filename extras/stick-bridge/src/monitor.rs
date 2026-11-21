// SPDX-License-Identifier: Apache-2.0
//! The monitor: what the operating system reports for each controller.
//!
//! Values are printed as they arrive, without filters or a dead band: an
//! axis as -1000..1000 (the scale `MANUAL_CONTROL` uses), a button as zero
//! or one. Each value is shown as `controller:code=value`; the code is
//! what a mapping file names.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

use gilrs::{EventType, GamepadId, GilrsBuilder};

/// How long one wait for an event lasts; also the table's refresh period.
const TICK: Duration = Duration::from_millis(200);

/// An element of a controller: (controller, is a button, code).
type Key = (usize, bool, u32);

/// Runs the monitor until `seconds` have passed (`None`: for ever).
pub fn run(seconds: Option<u64>) -> Result<(), String> {
    let mut gilrs = GilrsBuilder::new()
        .with_default_filters(false)
        .build()
        .map_err(|e| format!("game controller input is not available: {e}"))?;

    let mut found = 0;
    for (id, pad) in gilrs.gamepads() {
        found += 1;
        println!("controller {}: {}", usize::from(id), describe(&pad));
    }
    if found == 0 {
        println!("no controller yet; plug the radio in (EdgeTX: USB Joystick)");
    }
    println!("move every stick and switch; a line is printed when something changes");

    let started = Instant::now();
    let mut state: BTreeMap<Key, i32> = BTreeMap::new();
    let mut dirty = false;
    let mut printed = started;
    loop {
        if seconds.is_some_and(|s| started.elapsed() >= Duration::from_secs(s)) {
            break;
        }
        if let Some(ev) = gilrs.next_event_blocking(Some(TICK)) {
            dirty |= apply(&mut state, &gilrs, ev.id, &ev.event);
        }
        if dirty && printed.elapsed() >= TICK {
            dirty = false;
            printed = Instant::now();
            println!("{}", line(&state));
        }
    }
    summary(&state);
    Ok(())
}

fn describe(pad: &gilrs::Gamepad<'_>) -> String {
    format!(
        "{} ({}), vendor {:04x} product {:04x}",
        pad.name(),
        pad.os_name(),
        pad.vendor_id().unwrap_or(0),
        pad.product_id().unwrap_or(0),
    )
}

/// Takes one event into the table; true when a value changed.
fn apply(
    state: &mut BTreeMap<Key, i32>,
    gilrs: &gilrs::Gilrs,
    id: GamepadId,
    event: &EventType,
) -> bool {
    let pad = usize::from(id);
    let (key, value) = match *event {
        EventType::AxisChanged(_, v, code) => ((pad, false, code.into_u32()), scale(v)),
        EventType::ButtonChanged(_, v, code) => ((pad, true, code.into_u32()), i32::from(v > 0.5)),
        EventType::Connected => {
            println!(
                "controller {pad} connected: {}",
                describe(&gilrs.gamepad(id))
            );
            return false;
        }
        EventType::Disconnected => {
            println!("controller {pad} disconnected");
            state.retain(|k, _| k.0 != pad);
            return true;
        }
        _ => return false,
    };
    state.insert(key, value) != Some(value)
}

/// An axis value (-1..1) on `MANUAL_CONTROL`'s scale; not a number is 0.
fn scale(v: f32) -> i32 {
    if v.is_nan() {
        return 0;
    }
    #[allow(clippy::cast_possible_truncation)]
    let scaled = (v.clamp(-1.0, 1.0) * 1000.0).round() as i32;
    scaled
}

fn line(state: &BTreeMap<Key, i32>) -> String {
    let mut axes = String::new();
    let mut pressed = String::new();
    for (&(pad, button, code), &v) in state {
        if button {
            if v != 0 {
                let _ = write!(pressed, " {pad}:{code}");
            }
        } else {
            let _ = write!(axes, " {pad}:{code}={v:>5}");
        }
    }
    format!("axes{axes} | buttons down{pressed}")
}

fn summary(state: &BTreeMap<Key, i32>) {
    let axes = state.keys().filter(|k| !k.1).count();
    let buttons = state.keys().filter(|k| k.1).count();
    println!("seen: {axes} axes and {buttons} buttons moved");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_axis_is_scaled_to_a_thousand_and_clamped() {
        assert_eq!(scale(0.0), 0);
        assert_eq!(scale(0.5), 500);
        assert_eq!(scale(-1.0), -1000);
        assert_eq!(scale(3.0), 1000);
    }

    #[test]
    fn a_value_that_is_not_a_number_reads_as_centre() {
        assert_eq!(scale(f32::NAN), 0);
    }

    #[test]
    fn the_line_shows_axes_and_only_the_buttons_held_down() {
        let mut s = BTreeMap::new();
        s.insert((0, false, 3), -250);
        s.insert((0, true, 7), 1);
        s.insert((0, true, 8), 0);
        assert_eq!(line(&s), "axes 0:3= -250 | buttons down 0:7");
    }
}
