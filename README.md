<p align="center"><img src="docs/assets/logo.svg" width="128" alt="Oxipilot logo"></p>

# Oxipilot

An open-source autopilot written in Rust, with one core for air, land and sea
vehicles.

## Status (2026-11-21)

Phase 1, before the first flight: **nothing has flown a real flight yet.**

- **In simulation** (built-in physics and JSBSim): Stabilize, AltHold,
  PositionHold, Return, Land, the PX4-style failsafe chain, GNSS-free
  flight, the commanded take-off and the thrust hop, MAVLink 2.
- **Control law:** the InEKF estimator feeding PX4's cascade, attitude P
  and rate PID with PX4's take-off handling and hover thrust estimate
  (ADR-0030, which replaced the earlier INDI rate law), into a mixer that
  is the pseudo-inverse of the frame's effectiveness matrix (ADR-0019).
- **GEPRC F405** (bench, propellers off): runs the current main. Seen on
  it: the 1 kHz loop, IMU, barometer, ExpressLRS receiver with arm and mode
  switches, DShot motor order and direction, the on-board log and its
  download, parameters in flash, VTX control, the pre-arm report, a 6S
  battery voltage read against a multimeter, arming with RC.
- **Crazyflie 2.1+** (the first-flight vehicle, ADR-0024): flashed, linked
  over its radio and Bluetooth, thrust hops done. Repeated 70 % hops on
  2026-11-21 tipped over during the ramp down; the root cause is open.
- **Code only**, not verified on a board: GNSS, compass and its
  calibration, the hover thrust learned in flight, the battery levels on a
  real discharge, bidirectional DShot replies.

Details and dates: [`docs/work-packages.md`](docs/work-packages.md); what
comes next: [`docs/roadmap.md`](docs/roadmap.md). How it works and how to
contribute: the developer guide in [`docs/book`](docs/book/src/SUMMARY.md)
(`mdbook serve docs/book`), starting with its
[Start here](docs/book/src/introduction.md#start-here) reading path.

## How it fits together

![Layers and the dependency rule: the ground station talks MAVLink 2 only;
firmware, sim-runner and host tools run the core; the core never depends
on the HAL; Apache-2.0 crates never depend on GPL crates](docs/book/src/diagrams/layers.svg)

The core (`core-*`) is a pure function of time and inputs; the firmware,
the simulator and the replay tool are the only things that call it.
Hardware reaches it only through the platform side, and the ground station
only through MAVLink 2.

![One control step: the TIM6 interrupt reads the clock once, gathers the
newest sensor samples into Inputs, calls Autopilot::step (estimator,
modes and failsafe, attitude P, rate PID, mixer) and hands the Outputs to
the motors, the log and the telemetry](docs/book/src/diagrams/control-step.svg)

One control step runs in a timer interrupt, not in async code: the clock
is read once, the newest samples go into `Inputs`, and
`Autopilot::step` returns the motor commands. More diagrams (tasks and
topics, board files to boot, modes and failsafe, log and replay) are in
the developer guide.

## Why

- **One binary, boards by configuration.** Adding a flight controller is one
  TOML file, checked against the MCU capability table, the driver manifest
  and the task manifest, and turned into a board image the firmware reads
  at boot; no code change. A rebuild is needed only for a board that keeps
  its own bootloader (the Crazyflie) or places tasks on other cores.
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

    crates/core-*          core: estimation, control, allocation, vehicle, mission,
                           compliance, autopilot; no_std, NO HAL dependency, host-tested
    crates/bus, params, log, drivers, report, osd
                           platform side (GPL): topics, parameter store, flight log,
                           drivers over the HAL traits, MAVLink reports, analog OSD
    crates/hal, board, mavlink, plain, crtp, esc
                           interfaces (Apache-2.0): HAL traits, board files and image,
                           MAVLink 2, safe word conversion, Crazyflie link, ESC link
    crates/platform-*      Embassy (STM32F4) platform; host and HIL are placeholders
    crates/firmware        the binary: the only place everything is wired together;
                           tasks.toml is its task manifest
    sim/                   physics, sensor and vehicle models, runner, JSBSim bridge
    scenarios/             TOML scenarios: regression, battery, ground station
    tools/                 boardlint, fwstamp, hotpath, logdec, logget, msp-bench,
                           paramgen, replay, sizecheck (placeholder), ci/kapilar.sh
    boards/                board definition TOMLs (GEPRC F405, Crazyflie 2.1, example)
    mcu/                   MCU capability tables
    docs/                  developer guide (book/), ADRs (adr/), plan, roadmap,
                           work packages

The ground control station, **OxiDeck**, lives in its own repository and
talks to the autopilot only over MAVLink 2 (ADR-0011).

## Binding rules

These are gates, not suggestions (ADR-0002, ADR-0003). The gates run
locally with `bash tools/ci/kapilar.sh`; GitHub Actions is turned off for
this repository.

1. Core crates cannot see the HAL.
2. Time is an argument, not a call: no `now()` in the core.
3. No global mutable state; two autopilot instances can run side by side.
4. No dynamic allocation after init; no `f64`; no panics in the core.
5. A PR that exceeds the F405 size budget is rejected.

## Development

    cargo test                                        # host tests
    cargo clippy --all-targets -- -D warnings         # lint
    bash tools/ci/kapilar.sh                          # every gate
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
