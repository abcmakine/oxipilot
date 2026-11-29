// SPDX-License-Identifier: BSD-3-Clause
//! The flight of `esp32_sih` on an ESP32 at 240 MHz, three ways:
//!
//! 1. one core: plant and pilot one after the other;
//! 2. two cores over the `Smp` topics, as fast as they go: the plant on the
//!    APP core, the pilot on the PRO core;
//! 3. two cores, the pilot paced as a flight controller: each step starts
//!    at its own tick, with a period above the worst step of run 2.
//!
//! The report goes to UART0 (the USB serial bridge) and is printed again
//! every five seconds, so a monitor opened late still sees it.
#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicBool, Ordering};

use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::main;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sih::{Pilot, PilotLoop, PilotReport, Plant, PlantLoop, PlantReport, Timing};
use static_cell::ConstStaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

/// The APP core's stack: one per run, since a started core keeps its stack.
type AppStack = Stack<16384>;
static STACK_FREE: ConstStaticCell<AppStack> = ConstStaticCell::new(Stack::new());
static STACK_PACED: ConstStaticCell<AppStack> = ConstStaticCell::new(Stack::new());

struct Uart;

impl Write for Uart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        esp_println::print!("{s}");
        Ok(())
    }
}

fn now(start: Instant) -> impl FnMut() -> u64 + Send {
    move || start.elapsed().as_micros()
}

struct TwoCores {
    plant: PlantReport,
    pilot: PilotReport,
    p: PlantLoop,
    q: PilotLoop,
    wall_ms: u64,
}

/// One run on two cores: the plant on the APP core (on `stack`), the pilot
/// here on the PRO core.
fn two_cores(
    cpu: &mut CpuControl<'_>,
    stack: &'static mut AppStack,
    period_us: Option<u64>,
) -> TwoCores {
    let mut plant = Plant::new();
    let mut pilot = Pilot::new();
    let done = AtomicBool::new(false);
    let mut p = PlantLoop::default();
    let start = Instant::now();
    let guard = cpu.start_app_core(stack, || {
        p = esp32_sih::plant_loop(&mut plant, now(start));
        done.store(true, Ordering::Release);
    });
    let q = esp32_sih::pilot_loop(&mut pilot, period_us, now(start));
    while !done.load(Ordering::Acquire) {
        core::hint::spin_loop();
    }
    drop(guard);
    TwoCores {
        plant: plant.report,
        pilot: pilot.report,
        p,
        q,
        wall_ms: start.elapsed().as_millis(),
    }
}

fn print_two(name: &str, r: &TwoCores, period_us: Option<u64>) {
    let mut w = Uart;
    let _ = esp32_sih::write_flight(&mut w, name, &r.plant, &r.pilot);
    let n = u64::from(r.pilot.steps.max(1));
    let _ = writeln!(
        w,
        "core step    : {} us mean, {} us worst (PRO core)",
        r.q.step_us.0 / n,
        r.q.step_us.1
    );
    let _ = writeln!(
        w,
        "plant step   : {} us mean, {} us worst (APP core)",
        r.p.work_us.0 / n,
        r.p.work_us.1
    );
    let _ = writeln!(
        w,
        "cross-core   : {} us mean, {} us worst (motors to plant)",
        r.p.latency_us.0 / n,
        r.p.latency_us.1
    );
    if let Some(p) = period_us {
        let _ = writeln!(w, "period       : {p} us ({} Hz)", 1_000_000 / p);
        let _ = writeln!(
            w,
            "tick jitter  : {} us mean, {} us worst",
            r.q.late_us.0 / n,
            r.q.late_us.1
        );
        let _ = writeln!(
            w,
            "overruns     : {} of {}, readings late {}",
            r.q.overruns, r.pilot.steps, r.q.frame_late
        );
    }
    let _ = writeln!(w, "wall time    : {} ms\n", r.wall_ms);
}

#[main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let mut cpu = CpuControl::new(p.CPU_CTRL);
    esp_println::println!("oxipilot sih: three flights of 22 s simulated");

    let (mut plant, mut pilot) = (Plant::new(), Pilot::new());
    let start = Instant::now();
    let one: Timing = esp32_sih::fly(&mut plant, &mut pilot, now(start));
    let one_ms = start.elapsed().as_millis();
    let (one_plant, one_pilot) = (plant.report, pilot.report);
    drop((plant, pilot));

    let two = two_cores(&mut cpu, STACK_FREE.take(), None);
    // The flight controller's period: the worst step of run 2 plus a
    // quarter, rounded up to 500 µs.
    let worst = two.q.step_us.1 + two.q.step_us.1 / 4;
    let period = worst.div_ceil(500) * 500;
    let fc = two_cores(&mut cpu, STACK_PACED.take(), Some(period));

    loop {
        let mut w = Uart;
        let _ = esp32_sih::write_flight(&mut w, "esp32, one core", &one_plant, &one_pilot);
        let _ = esp32_sih::write_timing(&mut w, one_pilot.steps, &one);
        let _ = writeln!(w, "wall time    : {one_ms} ms\n");
        print_two("esp32, two cores (Smp)", &two, None);
        print_two("esp32, two cores, paced", &fc, Some(period));
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(5) {}
    }
}
