<p align="center"><img src="docs/assets/logo.svg" width="160" alt="Oxipilot logo: an orange rounded diamond around a white ring crossed by a bar"></p>

<h1 align="center">Oxipilot</h1>

<p align="center">An autopilot for air, land and sea vehicles, written in <code>no_std</code> Rust.</p>

Oxipilot is one control core for multirotors, fixed wings, rovers and boats.
The core is a plain Rust library with no allocation, no global state and no
clock of its own: `Autopilot::step(t, &Inputs) -> Outputs` takes time as an
argument, so the same code runs on a flight controller, in the simulator and
in the log replay tool. Underneath it runs bare metal on
[Embassy](https://embassy.dev) rather than on an RTOS, and the hardware is
described in tables, not code: a board file and an MCU capability table are
checked at build time and turned into a board image the firmware reads at
boot. The flight behaviour and the meaning of the parameters follow PX4's,
so its tuning knowledge applies; the code, the names and the platform
underneath are the project's own.

> **Status: nothing has flown a real flight yet.** The firmware runs on one
> bench board with the propellers off; flight modes are exercised in
> simulation only.

## Where it stands

| | What | Where it was seen |
|---|---|---|
| **On the bench** | 1 kHz control step, IMU, barometer, ExpressLRS receiver with arm and mode switches, DShot motor order and direction, on-board log and its download, parameters in flash, accelerometer and gyro calibration, pre-arm report, battery voltage, arming from RC | GEPRC F405, propellers off |
| **In simulation** | Stabilize, altitude hold, position hold, Return, Land, the failsafe chain, geofence, dead reckoning without GNSS, MAVLink 2 to a ground station, bit-exact log replay | built-in physics and JSBSim |
| **Code only** | GNSS, compass and its calibration, learned hover thrust, battery levels on a real discharge, bidirectional DShot | not verified on hardware |
| **Building** | A new 24-state estimator, replacing today's invariant EKF ([ADR-0041](docs/adr/0041-estimator-follows-ekf2.md)) | in progress |
| **Links, not run** | STM32H743 firmware (Cube Orange) | builds and links; never written to a board |
| **Planned** | OxiBoot, the project's own bootloader ([ADR-0042](docs/adr/0042-own-bootloader.md)); vehicle classes chosen per board ([DL71](docs/decision-log.md)); first flight | designed, not built |

Dates and details: [`docs/roadmap.md`](docs/roadmap.md) ("Where we are").

## What is new in it

- **A `no_std` Rust core** that is a pure function of time and inputs: no
  allocation after init, no `f64`, no panics, two instances side by side.
- **Embassy instead of an RTOS** for I/O; the control step itself runs in a
  timer interrupt, not in async code ([ADR-0002](docs/adr/0002-kontrol-dongusu-executor-disinda.md)).
- **One firmware across boards, from tables.** A new flight controller is a
  TOML file under `boards/`, checked by `boardlint` against the MCU table
  and the driver and task manifests.
- **A typed message bus resolved at compile time:** a topic is a struct
  field, with no registry and no lookup by name at run time.
- **Replayable logs:** an input-complete log re-runs through the core and
  must reproduce the outputs exactly.

## How it fits together

![Layers and the dependency rule: the ground station talks MAVLink 2 only;
firmware, sim-runner and host tools run the core; the core never depends
on the HAL](docs/book/src/diagrams/layers.svg)

The core (`crates/core-*`) never sees the hardware layer ([ADR-0003](docs/adr/0003-cekirdek-rtos-bagimsizligi.md)). The
firmware, the simulator and the replay tool are the only callers of
`Autopilot::step`. The ground station,
[OxiDeck](https://github.com/abcmakine/oxideck), is a separate project
that talks to the vehicle over MAVLink 2 only.

## Boards

| Board | MCU | State |
|---|---|---|
| GEPRC GEP-F405-HD v1 | STM32F405 | runs on the bench (propellers off) |
| CubePilot Cube Orange | STM32H743 | board file done; firmware links, not yet run |
| CubePilot Cube Orange+ | STM32H757 | board file only |

Adding a board: [book, "Add a board"](docs/book/src/guides/add-board.md).

## Build and run

The toolchain is pinned in `rust-toolchain.toml`.

```sh
cargo test                                                   # host tests
cargo run --release -p sim-runner -- --alt 10 --duration 3   # a short simulated flight
cargo run --release -p sim-runner -- --scenario scenarios    # the TOML scenarios
cargo run --release -p sim-runner -- --mavlink 127.0.0.1:14550   # simulator + ground station
cd crates/firmware && cargo build --release                  # F405 firmware
```

The firmware is outside the main workspace; flashing a board is described
in the book's [getting started](docs/book/src/getting-started/board.md).

## Documentation

The developer book is in [`docs/book`](docs/book/src/SUMMARY.md)
(`mdbook serve docs/book`); its
[Start here](docs/book/src/introduction.md#start-here) path gives the whole
system in five pages. Design decisions are ADRs in [`docs/adr`](docs/adr/),
indexed in the book's [decisions page](docs/book/src/contributing/decisions.md).

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). In short: English everywhere, the
gates run locally with `bash tools/ci/kapilar.sh`, code from other
autopilots is never copied, and every decision is written down.

## Licence

BSD-3-Clause for the whole repository ([LICENSE](LICENSE),
[ADR-0040](docs/adr/0040-bsd-3-clause.md)).
