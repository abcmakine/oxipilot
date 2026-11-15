# Crates

| Crate | Path | License | Role |
|---|---|---|---|
| `core-types` | `crates/core-types` | GPL-3.0-or-later | Shared types: time, units, `Inputs` / `Outputs`, events, reset cause |
| `core-math` | `crates/core-math` | GPL-3.0-or-later | SO(3) / SE₂(3), quaternions, fixed-size matrices |
| `core-estimator` | `crates/core-estimator` | GPL-3.0-or-later | InEKF and measurement models |
| `core-control` | `crates/core-control` | GPL-3.0-or-later | INDI, cascaded control |
| `core-allocation` | `crates/core-allocation` | GPL-3.0-or-later | Control allocation for any balanced multirotor frame, saturation order |
| `core-vehicle` | `crates/core-vehicle` | GPL-3.0-or-later | Vehicle plug-ins: `Vehicle` enum, multirotor frames and their geometry (`Frame`), motor model |
| `core-mission` | `crates/core-mission` | GPL-3.0-or-later | Mission storage and validation |
| `core-failsafe` | `crates/core-failsafe` | GPL-3.0-or-later | Failsafe state machine |
| `core-compliance` | `crates/core-compliance` | GPL-3.0-or-later | Geofence, Remote ID, traffic management; depends on `core-types` only |
| `core-autopilot` | `crates/core-autopilot` | GPL-3.0-or-later | `Autopilot::step`, the parameter table |
| `oxi-bus` | `crates/bus` | GPL-3.0-or-later | Static topics between tasks and interrupts (platform side) |
| `oxi-params` | `crates/params` | GPL-3.0-or-later | Parameter table and storage format |
| `oxi-log` | `crates/log` | GPL-3.0-or-later | Input-complete log schema and encoder |
| `oxi-drivers` | `crates/drivers` | GPL-3.0-or-later | Sensor and actuator drivers over HAL traits |
| `oxi-hal` | `crates/hal` | Apache-2.0 | HAL surface: traits only (ADR-0010) |
| `oxi-board` | `crates/board` | Apache-2.0 | Board definition, lint, board image, firmware stamp |
| `oxi-mavlink` | `crates/mavlink` | Apache-2.0 | MAVLink 2 framing and messages |
| `platform-embassy` | `crates/platform-embassy` | GPL-3.0-or-later | STM32F4 platform (outside the workspace) |
| `platform-host`, `platform-hil` | `crates/platform-*` | GPL-3.0-or-later | Host and HIL platforms |
| `firmware` | `crates/firmware` | GPL-3.0-or-later | The binary (outside the workspace) |
| `sim-physics`, `sim-sensors`, `sim-vehicles` | `sim/*` | Apache-2.0 | Physics, sensor and vehicle models |
| `oxi-simlink` | `sim/simlink` | Apache-2.0 | External simulator bridge protocol |
| `sim-runner` | `sim/runner` | GPL-3.0-or-later | SITL runner, MAVLink link, scenarios |
| `boardlint`, `fwstamp` | `tools/*` | Apache-2.0 | Board lint and image, firmware stamp |
| `logdec`, `sizecheck` | `tools/*` | Apache-2.0 | Log decoder and size tool: **placeholders, not implemented yet** (the size gate is in `tools/ci/kapilar.sh`) |
| `replay`, `paramgen`, `msp-bench` | `tools/*` | GPL-3.0-or-later | Log replay, parameter reference, Betaflight bench |
