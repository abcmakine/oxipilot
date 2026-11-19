# Introduction

<p align="center"><img src="logo.svg" width="120" alt="Oxipilot logo"></p>

Oxipilot is an open-source autopilot written in Rust with **one core for
air, land and sea vehicles**. This guide explains how it is built and why,
so that every contributor extends it the same way.

The project plan (`docs/plan/project-plan.md`, Turkish) is the
source of the goals; architecture decisions are recorded as ADRs
(`docs/adr/`). This guide describes the system **as it is now** and links
to both. Where the code does not yet do what the plan asks, the page says
so.

**New here?** Read [Life of a control step](architecture/control-step.md)
and [Life of a ground-station command](architecture/ground-command.md)
first, keep the [Code map](reference/code-map.md) and the
[Glossary](reference/glossary.md) open, and use the
[how-to guides](guides/index.md) when you extend the system.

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

## Where we are (plan §7, Phase 1 "first flight")

| Phase 1 item | Status |
|---|---|
| HAL: STM32F4 port | Running on a GEPRC F405: clocks, SPI, I2C, USB, timers, flash, watchdog |
| Drivers: ICM-42688-P, BMP280/DPS310, u-blox, SBUS/CRSF, DShot | IMU, DPS310, CRSF (channels to the core, arm and mode switches), DShot (motor order, direction and motor test checked props off) and the battery voltage (ADC, read against a multimeter on 2026-11-18) on the board; GNSS and compass tasks exist and are build-checked, never tried on the board; bidirectional DShot is code only |
| Reduced InEKF, SITL then replay | Done; rate split (ADR-0012) measured on the board |
| Attitude control | PX4's rate PID and attitude P (ADR-0030; INDI before it): done in SITL; on the Crazyflie in first hops, see work-packages |
| Quadrotor vehicle plug-in | Done; quad +, hexa X/+, octo X/+ as well, one firmware (ADR-0016) |
| MAVLink 2 + QGroundControl compatibility | MAVLink 2 with OxiDeck (ADR-0011); QGroundControl not yet verified |
| Compliance v1: geofence, basic Remote ID | Done; bench profile for the desk |
| Binary logging + host decoder | On-board flight log on the SPI flash (`LOG_MODE`: normal PX4-like rates, or replay with every input) and replay on the host; download over MAVLink (`logget`) and the decoder `logdec` (CSV, summary, gyro spectrum) |
| **Gate:** stabilize and position-hold flight on an F405 | **Not yet flown** - arming from the transmitter (also with a 6S pack, props off, 2026-11-18), motor order and direction are done on the bench; next: the battery-dependent checks, `BENCH_PROFILE` off and a first hover in Stabilize |

The work log with every package and measurement is `docs/work-packages.md`.
