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

## Bench (2026-11-29, flash QIO 80 MHz)

| | one core | two cores | two cores, paced |
|---|---|---|---|
| flight (heights, touchdown, mode, events, motor sum) | the host's, bit for bit | the same | the same |
| core step, mean / worst | 1246 / 2275 us | 1175 / 2255 us | 1179 / 2264 us |
| plant step, mean / worst | 286 / 581 us | 78 / 636 us | 78 / 637 us |
| motors to plant across cores, mean / worst | - | 11 / 40 us | 11 / 46 us |
| period, tick jitter mean / worst | - | - | 3000 us, 24 / 595 us |
| overruns, late readings | - | - | 0, 0 of 22000 |

With the flash at DIO 40 MHz (espflash's default) the one-core step was
3680 us mean. The core keeps its 1 kHz model time: a real 1 kHz loop does
not fit on this chip (the worst step is above 1 ms), so the paced run is a
333 Hz wall clock for 1 kHz of simulated time.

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
