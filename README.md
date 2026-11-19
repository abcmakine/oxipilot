<p align="center"><img src="docs/assets/logo.svg" width="128" alt="Oxipilot logo"></p>

# Oxipilot

An open-source autopilot written in Rust, with one core for air, land and sea
vehicles.

**Status:** Phase 1. Stabilize, AltHold, PositionHold, Return-to-launch,
the PX4-equivalent failsafe chain, GNSS-free flight, MAVLink 2 and the
sensor drivers are implemented and tested in simulation (built-in physics
and JSBSim). It has **not flown on hardware yet**.

Seen on the board (STM32F405, GEPRC F405, bench, propellers off): 1 kHz
loop, IMU, barometer, ExpressLRS receiver with arm and mode switches,
DShot motors (order and direction), on-board log with download over USB,
parameters in flash, VTX control, the pre-arm report, and (2026-11-18) a
6S battery voltage read against a multimeter and arming with RC.

Code only, not yet verified on a board: GNSS and compass (and compass
calibration), the stored hover thrust, battery warning and critical levels
on a real discharge, bidirectional DShot replies, and everything for the
Crazyflie 2.1 track (second board file, syslink radio link, brushed
motors; nothing flashed or flown). Details and dates:
[`docs/work-packages.md`](docs/work-packages.md) and the plan of what comes
next, [`docs/roadmap.md`](docs/roadmap.md). How it works and how to
contribute: the developer guide in [`docs/book`](docs/book/src/SUMMARY.md)
(`mdbook serve docs/book`).

## Why

- **One binary, boards by configuration.** Adding a flight controller is one
  TOML file, checked against the MCU capability table and the driver
  manifest; no code change, no rebuild.
- **Tiered capability, one code base.** The same source from STM32F405 up to
  Cortex-A, scaled by compile-time features. Tier 0 is not a stripped-down
  fork.
- **Domain-independent core.** An invariant EKF (InEKF) estimator and PX4's
  cascaded control (attitude P, rate PID; ADR-0030). The vehicle type lives only in the vehicle plug-in layer:
  multirotor, fixed wing, rover, USV.
- **Compliance by design.** Geofence, Remote ID and traffic-management
  integration are an isolated module that can be verified on its own, not
  sprinkled through the control loop.
- **Deterministic and replayable.** `Autopilot::step(t, &Inputs) -> Outputs`
  is a pure function: time is an argument, there is no global state and no
  allocation after init. Input-complete logs replay bit for bit.

## Tier profiles

| | Tier 0 | Tier 1 | Tier 2 |
|---|---|---|---|
| Target | F405/F411 | F7/H7 | Linux / Cortex-A |
| Estimation | Reduced InEKF (15 states) | Full InEKF | VIO / SLAM fusion |
| Control | Cascade (rate PID) | Cascade + TinyMPC | + learned policy |
| Compliance module | full | full | full |

## Repository layout

    crates/core-*          core: estimation, control, allocation, mission, compliance
                           no_std, NO HAL dependency, tested on the host
    crates/hal             traits only (Apache-2.0)
    crates/drivers         drivers generic over the HAL traits (imu, baro, gnss, rc, esc)
    crates/mavlink         MAVLink 2 framing and messages (Apache-2.0)
    crates/platform-*      host / HIL / Embassy adapters
    crates/firmware        binary: the only place everything is wired together
    sim/                   physics, sensor models, runner, JSBSim bridge
    scenarios/             regression and stress scenarios
    tools/                 logdec, logget, replay, paramgen, sizecheck, boardlint
    boards/                board definition TOMLs
    mcu/                   MCU capability tables
    docs/adr/              architecture decision records

The ground control station, **OxiDeck**, lives in its own repository and
talks to the autopilot only over MAVLink 2 (ADR-0011).

## Binding rules

These are CI gates, not suggestions (ADR-0002, ADR-0003):

1. Core crates cannot see the HAL.
2. Time is an argument, not a call: no `now()` in the core.
3. No global mutable state; two autopilot instances can run side by side.
4. No dynamic allocation after init; no `f64`; no panics in the core.
5. A PR that exceeds the F405 size budget is rejected.

## Development

    cargo test                                        # host tests
    cargo clippy --all-targets -- -D warnings         # lint
    bash tools/ci/kapilar.sh                          # every CI gate
    cargo run --release -p sim-runner -- --alt 10 --duration 3    # SITL flight
    cargo run --release -p sim-runner -- --mavlink 127.0.0.1:14550 # SITL + QGC/OxiDeck
    cd crates/firmware && cargo build --release       # F405 binary

The toolchain is pinned in `rust-toolchain.toml`; deterministic builds are a
precondition for golden-log comparison.

## License

Two layers: the core is **GPL-3.0-or-later** (a commercial license is also
available), the interface and tooling layer is **Apache-2.0**. Details:
`docs/lisanslama.md` and ADR-0004.

Contributions require a signed CLA (`CONTRIBUTING.md`).
