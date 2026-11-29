# esp32-sih

The Oxipilot core in a simulated flight on an ESP32 (ESP-WROOM-32, two
Xtensa LX6 cores at 240 MHz). The board needs no sensors: the sensor models
and the physics (the plant) and the core (the pilot) run on the chip, as
`sim-runner` does on the host. It is a portability check, not a flight
controller: there is no ESP32 board file and no driver, and it is not part
of the gates.

The flight: a ground station is up from the start, it arms at 5 s, commands
a take-off to 2 m at 5.5 s and a landing at 15 s; the run ends at 22 s, at
1 kHz. The plant and the pilot exchange one plain message each way per
step (`src/frame.rs`). The board flies it three times:

1. on one core, plant and pilot one after the other;
2. on two cores over `oxi-bus` `Smp` topics (ADR-0031): the plant on the
   APP core, the pilot on the PRO core, as fast as they go;
3. on two cores with the pilot paced as a flight controller: each step
   starts at its tick, the period the worst step of run 2 plus a quarter.

It prints the three reports on its serial port every five seconds.

## The hot path in IRAM

The ESP32 runs code from flash through a 32 KB cache, and the step misses
it. `ld/rwtext_hook.x` moves the step (with what LTO inlined into it), the
estimator, the controllers and libm's trigonometry, about 124 KB, into the
chip's internal RAM; esp-hal includes the file when
`ESP_HAL_CONFIG_USE_RWTEXT_LD_HOOK` is set (`.cargo/config.toml`), and
`build.rs` puts `ld/` on the linker's path. It is placement only: no
source changes. IRAM is nearly full (the first try with all of libm
overflowed by 6.6 KB).

## Bench (2026-11-29, flash QIO 80 MHz, the hot path in IRAM)

| | one core | two cores | two cores, paced |
|---|---|---|---|
| flight (heights, touchdown, mode, events, motor sum) | the host's, bit for bit | the same | the same |
| core step, mean / worst | 263 / 770 us | 261 / 685 us | 261 / 682 us |
| plant step, mean / worst | 81 / 490 us | 93 / 552 us | 93 / 551 us |
| motors to plant across cores, mean / worst | - | 2 / 39 us | 2 / 34 us |
| period, tick jitter mean / worst | - | - | 1000 us (1 kHz), 4 / 519 us |
| overruns, late readings | - | - | 0, 0 of 22000 |
| wall time for 22 s simulated | 7.6 s | 8.2 s | 22.0 s (real time) |

The paced run is a real 1 kHz loop: 22 s of flight in 22 s. Before the
IRAM placement the core step was 1246 us mean, 2275 us worst (flash QIO
80 MHz) and 3680 us mean (DIO 40 MHz, espflash's default); for scale, the
GEPRC F405 at 168 MHz measures about 205 us typical, 603 us worst
(book, "Timing"). The worst tick jitter (519 us) was not looked into.

## On the host

```
cargo test --release -- --nocapture
```

flies it on one thread and on two threads over the same `Smp` topics,
checks that both give the same flight, and prints the report.

## On the board

Once: the Espressif Rust toolchain (`espup install --targets esp32`),
`espflash`, and the board's USB serial driver (CP210x on most
ESP-WROOM-32 boards). The Xtensa linker must be on `PATH`
(`~/.rustup/toolchains/esp/xtensa-esp-elf/bin`, or run the
`export-esp` script `espup` writes).

```
cargo +esp esp                     # build
espflash flash --chip esp32 --flash-mode qio --flash-freq 80mhz --monitor \
    target/xtensa-esp32-none-elf/release/esp32
```
