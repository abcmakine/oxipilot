# Introduction

<p align="center"><img src="logo.svg" width="120" alt="Oxipilot logo"></p>

Oxipilot is an open-source autopilot written in Rust with **one core for
air, land and sea vehicles**; today it flies multirotors only, and the
other vehicle classes come later
(ADR-0046). This guide explains how it is built and why,
so that every contributor extends it the same way.

The project plan (`docs/plan/project-plan.md`, Turkish) is the
source of the goals; architecture decisions are recorded as ADRs
(`docs/adr/`). This guide describes the system **as it is now** and links
to both. Where the code does not yet do what the plan asks, the page says
so.

## Start here

For a newcomer, human or AI session alike, five pages in this order give
the whole system; each opens with a diagram:

1. [Layers and the core contract](architecture/overview.md): which crate
   may depend on which, and the one entry point `Autopilot::step`.
2. [Life of a control step](architecture/control-step.md): from the timer
   interrupt to the motors, and which tasks and bus topics surround it.
3. [Modes, arming and failsafe](subsystems/modes-and-failsafe.md): what
   the vehicle does, and what it does when something is lost.
4. [Running on a board](getting-started/board.md): from a board file to a
   running board (board image, build, stamp, flash, boot).
5. [Input-complete log and replay](subsystems/log-and-replay.md): how a
   flight comes back to the host and is re-run in the same core.

Then keep the [Code map](reference/code-map.md) and the
[Glossary](reference/glossary.md) open, read the
[Binding rules](contributing/rules.md) before changing code, and use the
[how-to guides](guides/index.md) when you extend the system. What is done
and what is next is not in this guide: `docs/work-packages.md` (the record)
and `docs/roadmap.md` (the plan); an AI session also reads `CLAUDE.md`.

## The five pillars (plan §4)

1. **One binary, boards by configuration** - a board is a TOML file turned
   into a board image that the firmware reads at boot (ADR-0008).
2. **Tiered capability, one code base** - Tier 0 (STM32F405) to Tier 2
   (Cortex-A) by compile-time features, not forks (ADR-0009).
3. **Domain-independent core** - InEKF estimation and PX4's cascaded control (ADR-0030); the
   vehicle type lives only in the vehicle plug-in and allocation layer.
4. **Compliance by design** - geofence, Remote ID and traffic management
   are an isolated module that is verified on its own.
5. **Deterministic and replayable** - `Autopilot::step(t, &Inputs) ->
   Outputs` is pure; input-complete logs replay bit for bit (ADR-0006).

## Where we are (2026-11-21; plan §7, Phase 1 "first flight")

Nothing has flown a real flight yet. Two boards run the firmware: the
**GEPRC F405** on the bench (propellers off; it runs the current main) and
the **Crazyflie 2.1+**, the first-flight vehicle (ADR-0024), which is
flashed, linked over its radio and Bluetooth and has done thrust hops;
repeated 70 % hops on 2026-11-21 tipped over during the ramp down. Since
HL1 a hop that left the ground lands through Land (no fall), its rate
integrator waits on the ground, and a clipped gyro is seen; whether that
stops the tip-over is not yet seen on the vehicle. The control law is PX4's cascade (ADR-0030; INDI,
ADR-0020, was removed); the gates run locally (`bash tools/ci/kapilar.sh`,
GitHub Actions is off).

| Phase 1 item | Status |
|---|---|
| HAL: STM32F4 port | Running on the GEPRC F405 and the Crazyflie 2.1+: clocks, SPI, I2C, USB, timers, flash, watchdog; the Crazyflie's syslink radio link and brushed motor outputs |
| Drivers: ICM-42688-P, BMP280/DPS310, u-blox, SBUS/CRSF, DShot | IMU, DPS310, CRSF (channels to the core, arm and mode switches), DShot (motor order, direction and motor test checked props off) and the battery voltage (ADC, read against a multimeter on 2026-11-18) on the board; GNSS and compass tasks exist and are build-checked, never tried on the board; bidirectional DShot is code only |
| Reduced InEKF, SITL then replay | Done; rate split (ADR-0012) measured on the board |
| Attitude control | PX4's attitude P and rate PID with its take-off handling and hover thrust estimate (ADR-0030), the mixer of ADR-0019: done in SITL; on the Crazyflie in thrust hops, the tip-over in the ramp down open, see work-packages |
| Quadrotor vehicle plug-in | Done; quad +, hexa X/+, octo X/+ as well, one firmware (ADR-0016) |
| MAVLink 2 + QGroundControl compatibility | MAVLink 2 with OxiDeck (ADR-0011); QGroundControl not yet verified |
| Compliance v1: geofence, basic Remote ID | Done; bench profile for the desk |
| Binary logging + host decoder | On-board flight log on the SPI flash (`LOG_MODE`: normal PX4-like rates, or replay with every input) and replay on the host; download over MAVLink (`logget`) and the decoder `logdec` (CSV, summary, gyro spectrum) |
| **Gate:** stabilize and position-hold flight on an F405 | **Not yet flown** - on the GEPRC, arming from the transmitter (also with a 6S pack, props off, 2026-11-18), motor order and direction are done on the bench; on the Crazyflie, open-loop thrust hops without a height in the loop. Next: the cause of the Crazyflie's tip-over, then a first hover |

The work log with every package and measurement is `docs/work-packages.md`.
