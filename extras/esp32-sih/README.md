# esp32-sih

The Oxipilot core in a simulated flight on an ESP32 (ESP-WROOM-32, Xtensa
LX6 at 240 MHz). The board needs no sensors: the physics, the sensor models
and the core run in lockstep on the chip, as `sim-runner` does on the host.
It is a portability check, not a flight controller: there is no ESP32 board
file and no driver, and it is not part of the gates.

The flight: a ground station is up from the start, it arms at 5 s, commands
a take-off to 2 m at 5.5 s and a landing at 15 s; the run ends at 22 s, at
1 kHz. The chip prints a report on its serial port every five seconds:

```
oxipilot sih on esp32 (xtensa lx6, 240 MHz)
steps        : 22000
max altitude : ...
```

## On the host

```
cargo test --release -- --nocapture
```

prints the same report (`oxipilot sih on host`); the heights, the
touchdown, the final mode and the motor sum should match the board's.

## On the board

Once: the Espressif Rust toolchain (`espup install --targets esp32`),
`espflash`, and the board's USB serial driver (CP210x on most
ESP-WROOM-32 boards). The Xtensa linker must be on `PATH`
(`~/.rustup/toolchains/esp/xtensa-esp-elf/bin`, or run the
`export-esp` script `espup` writes).

```
cargo +esp esp         # build
cargo +esp esp-run     # build, write and show the serial output
```
