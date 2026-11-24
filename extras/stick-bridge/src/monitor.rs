// SPDX-License-Identifier: BSD-3-Clause
//! The monitor: what the operating system reports for each controller, as
//! text. A line is printed when something changes: every axis as
//! `controller:code=value` (-1000..1000, raw, no dead band) and the codes
//! of the buttons held down.

use std::fmt::Write as _;
use std::time::{Duration, Instant};

use crate::input::{Input, Sample};

/// How often the controllers are looked at.
const TICK: Duration = Duration::from_millis(10);
/// The shortest time between two printed lines.
const PRINT: Duration = Duration::from_millis(200);

/// Runs the monitor until `seconds` have passed (`None`: for ever).
pub fn run(seconds: Option<u64>) -> Result<(), String> {
    let mut input = Input::new()?;
    let pads = input.controllers();
    for (id, info, sample) in &pads {
        println!(
            "controller {id}: {} (vendor {:04x}, product {:04x}), {} axes, {} buttons",
            info.name,
            info.vendor,
            info.product,
            sample.axes.len(),
            sample.buttons.len()
        );
    }
    if pads.is_empty() {
        println!("no controller yet; plug the radio in (EdgeTX: USB Joystick)");
    }
    println!("move every stick and switch; a line is printed when something changes");

    let started = Instant::now();
    let mut printed = started;
    let mut dirty = false;
    while seconds.is_none_or(|s| started.elapsed() < Duration::from_secs(s)) {
        dirty |= input.poll();
        if dirty && printed.elapsed() >= PRINT {
            dirty = false;
            printed = Instant::now();
            for (id, _, sample) in input.controllers() {
                println!("{}", line(id, &sample));
            }
        }
        std::thread::sleep(TICK);
    }
    Ok(())
}

fn line(id: usize, sample: &Sample) -> String {
    let mut s = String::from("axes");
    for &(code, v) in &sample.axes {
        let _ = write!(s, " {id}:{code}={v:>5}");
    }
    s.push_str(" | buttons down");
    for &(code, _) in sample.buttons.iter().filter(|b| b.1) {
        let _ = write!(s, " {id}:{code}");
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_line_shows_axes_and_only_the_buttons_held_down() {
        let s = Sample {
            axes: vec![(3, -250)],
            buttons: vec![(7, true), (8, false)],
            unseen: Vec::new(),
        };
        assert_eq!(line(0, &s), "axes 0:3= -250 | buttons down 0:7");
    }
}
