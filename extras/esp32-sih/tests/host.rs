// SPDX-License-Identifier: BSD-3-Clause
//! The same flight on the host, on one thread and on two threads over the
//! `Smp` topics: it takes off, holds near 2 m, lands softly and disarms, and
//! both ways give the same flight bit for bit. `cargo test -- --nocapture`
//! prints the report to compare with the ESP32's.

use std::time::Instant;

use core_types::FlightMode;
use esp32_sih::{Pilot, Plant};

fn clock() -> impl FnMut() -> u64 + Send {
    let start = Instant::now();
    move || u64::try_from(start.elapsed().as_micros()).unwrap_or(u64::MAX)
}

#[test]
fn the_flight_is_the_same_on_one_thread_and_on_two() {
    let (mut plant, mut pilot) = (Plant::new(), Pilot::new());
    let tm = esp32_sih::fly(&mut plant, &mut pilot, clock());
    let mut s = String::new();
    esp32_sih::write_flight(&mut s, "host", &plant.report, &pilot.report).unwrap();
    esp32_sih::write_timing(&mut s, pilot.report.steps, &tm).unwrap();
    println!("{s}");
    let r = plant.report;
    assert!(
        (1.5..2.5).contains(&r.hover_alt_m),
        "hover {}",
        r.hover_alt_m
    );
    let (_, v) = r.touchdown.expect("it lands");
    assert!(v < 1.0, "touchdown {v} m/s");
    assert_eq!(pilot.report.final_mode, Some(FlightMode::Disarmed));

    let (mut plant2, mut pilot2) = (Plant::new(), Pilot::new());
    std::thread::scope(|sc| {
        sc.spawn(|| esp32_sih::plant_loop(&mut plant2, clock()));
        esp32_sih::pilot_loop(&mut pilot2, None, clock());
    });
    let mut s2 = String::new();
    esp32_sih::write_flight(&mut s2, "host", &plant2.report, &pilot2.report).unwrap();
    let one = s.lines().take(8).collect::<Vec<_>>().join("\n");
    assert_eq!(s2.trim_end(), one, "two threads fly differently");
}
