# Firmware boot and watchdog

Crates: `crates/firmware` (the binary), `crates/platform-embassy`.

## Boot sequence (GEPRC F405)

1. **DFU request?** A magic word in reset-surviving RAM means "enter the
   ST bootloader": jump to system memory before anything else.
2. **Reset cause** from `RCC_CSR` (power-on, pin, software, watchdog,
   brown-out), flags cleared.
3. **Parameters:** a pending save is written to sector 10, then the
   stored table is loaded over the defaults ([storage](parameters.md)).
   `BENCH_PROFILE` from that table picks the compliance profile.
4. **Board image** from sector 11; clocks from its crystal value
   (168 MHz system, 48 MHz USB).
5. **Firmware integrity:** CRC-32 of the flash against the stamp written
   by `fwstamp` (~20 ms). A mismatch is a CRITICAL STATUSTEXT and a
   critical heartbeat.
6. **Estimator bench:** the estimator's parts are timed on the board with
   the cycle counter (~0.5 s) and reported over MAVLink.
7. **Sensors from the image:** IMU on SPI (WHO_AM_I checked), barometer on
   I2C (initialised by its I/O task, retried while the chip boots).
8. **Core:** `Autopilot::new(Config)` with the reset cause, the loaded
   parameters and the compliance profile.
9. **Watchdog starts**, then the 1 kHz control timer; then USB and the
   MAVLink link.

A failing step is reported, not hidden: the boot code goes into
STATUSTEXT and the heartbeat shows CRITICAL.

## Watchdog

**Hardware:** the independent watchdog (IWDG), 50 ms nominal (34-94 ms
over the LSI tolerance), is fed after every completed control step. A
stalled loop resets the board; a stalled USB task does not. A system
reset stops it, so the DFU path is unaffected.

**After a watchdog or brown-out reset** the core refuses to arm
(`UnexpectedReset`) until a deliberate restart; disarm is always allowed.
What to do after a reset *in the air* (ArduPilot resumes armed) is an open
decision.

**Virtual:** `sim-runner` models the same watchdog on simulated time;
`Sim::hang_core` stops the core, and the restarted core is disarmed with
motors off and refuses to arm. The bench test on hardware is
`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with `param1 = 99`, which spins the
loop on purpose.
