// SPDX-License-Identifier: BSD-3-Clause
//! The same flight on the host: it takes off, holds near 2 m, lands softly
//! and disarms. `cargo test -- --nocapture` prints the report to compare
//! with the ESP32's.

use std::time::Instant;

use core_types::FlightMode;

#[test]
fn the_flight_takes_off_holds_and_lands_on_the_host() {
    let start = Instant::now();
    let r = esp32_sih::fly(|| u64::try_from(start.elapsed().as_micros()).unwrap_or(u64::MAX));
    let mut s = String::new();
    esp32_sih::write_report(&mut s, "host", &r).unwrap();
    println!("{s}");
    assert!(
        (1.5..2.5).contains(&r.hover_alt_m),
        "hover {}",
        r.hover_alt_m
    );
    let (_, v) = r.touchdown.expect("it lands");
    assert!(v < 1.0, "touchdown {v} m/s");
    assert_eq!(r.final_mode, Some(FlightMode::Disarmed));
}
