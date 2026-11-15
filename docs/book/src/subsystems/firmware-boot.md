# Firmware boot and watchdog

Crates: `crates/firmware` (the binary), `crates/platform-embassy`.

## Where things are (`crates/firmware/src`)

Three execution contexts, by priority (ADR-0002):

| Context | Runs | Must not |
|---|---|---|
| TIM6 interrupt, 1 kHz, priority 0x10 | IMU read, `Autopilot::step`, DShot frames, log copy | wait, allocate, or take more than ~0.85 ms (measured armed; an overrun skips a step and starves everything below) |
| I/O executor (UART4 interrupt, 0x70) | USB and MAVLink, RC, VTX, baro, log encoder | block the control loop (they only exchange data through topics, atomics and SPSC queues) |
| Thread mode | flight-log writer (flash erase and program) | - (lowest; stalls here only fill the ring) |

| File | What it does |
|---|---|
| `main.rs` | Boot sequence below, the TIM6 handler (`TIM6_DAC`), the MAVLink loop (`mavlink_link`: telemetry, STATUSTEXT rotation, commands, parameters), heartbeat contract |
| `params.rs` | Parameter table at boot and save across a reset; read-only `SERn_ALLOW` served after the core's parameters |
| `ports.rs` | Serial port roles at boot (ADR-0014): `SERn_FUNC` + `RC_PROTO` checked against the board, `Assignment` for the tasks |
| `rc.rs` | CRSF task: DMA receive, parse, ping; `FRAME` topic to the core, `RC_CHANNELS` |
| `vtx.rs` | Video transmitter task, SmartAudio or Tramp: frequency, power level, pit mode from `VTX_*` (ADR-0017) |
| `led.rs` | Status LED patterns (armed, failsafe, boot fault) |
| `motors.rs` | The one place that decides what goes to the ESCs: output roles (`OUTn_FUNC`), direction (`MOT_REV`), motor test, beeps (ADR-0015) |
| `notices.rs` | Arm refusals, refused commands and mode changes as one-shot STATUSTEXT |
| `log.rs` | Flight log: feed in the control interrupt, `encoder` task, `run` writer, `LOG_MODE` (ADR-0013) |
| `bench.rs` | Boot-time timing of the estimator on the board |

Board-specific facts (pins, buses, sensors, ports, motor pins) never live
here: they come from the board image ([board definition](board-image.md)).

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
   parameters, the compliance profile, the vehicle on the `FRAME_TYPE`
   frame and the board's motor output count.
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
