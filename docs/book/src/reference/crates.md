# Crates

| Crate | Path | License | Role |
|---|---|---|---|
| `core-types` | `crates/core-types` | BSD-3-Clause | Shared types: time, units, `Inputs` / `Outputs`, events, reset cause |
| `core-math` | `crates/core-math` | BSD-3-Clause | SO(3) / SE₂(3), quaternions, fixed-size matrices |
| `core-estimator` | `crates/core-estimator` | BSD-3-Clause | InEKF and measurement models |
| `core-control` | `crates/core-control` | BSD-3-Clause | Rate PID (PX4's), cascaded control |
| `core-allocation` | `crates/core-allocation` | BSD-3-Clause | Control allocation: pseudo-inverse of the effectiveness matrix at boot, sequential desaturation, airmode |
| `core-vehicle` | `crates/core-vehicle` | BSD-3-Clause | Vehicle plug-ins: `Vehicle` enum, multirotor frames and their geometry (`Frame`), motor model; the plane's airframe table (`airframe`; `Vehicle::Plane` with the `plane` feature, ADR-0052) |
| `core-mission` | `crates/core-mission` | BSD-3-Clause | Mission storage and validation |
| `core-failsafe` | `crates/core-failsafe` | BSD-3-Clause | **Empty placeholder**: the failsafe is in `core-autopilot` (`supervise`) |
| `core-compliance` | `crates/core-compliance` | BSD-3-Clause | Geofence, Remote ID, traffic management; depends on `core-types` only |
| `core-autopilot` | `crates/core-autopilot` | BSD-3-Clause | `Autopilot::step` (modes, arming, failsafe, landing, hover thrust, gyro calibration), the parameter table (`params.rs`), the accelerometer calibration (`accel_cal.rs`) |
| `oxi-bus` | `crates/bus` | BSD-3-Clause | Static topics between tasks and interrupts (platform side); lanes `Local` and `Smp` (ADR-0031) |
| `oxi-plain`, `oxi-plain-derive` | `crates/plain`, `crates/plain-derive` | BSD-3-Clause | Safe field-wise conversion of a message to 32-bit words (`Plain`) and its derive, for the bus's `Smp` lane (ADR-0031) |
| `oxi-params` | `crates/params` | BSD-3-Clause | Parameter table and storage format |
| `oxi-log` | `crates/log` | BSD-3-Clause | Input-complete log schema and encoder |
| `oxi-drivers` | `crates/drivers` | BSD-3-Clause | Sensor and actuator drivers over HAL traits |
| `oxi-hal` | `crates/hal` | BSD-3-Clause | HAL surface: traits only (ADR-0010) |
| `oxi-board` | `crates/board` | BSD-3-Clause | Board definition, lint, board image, firmware stamp, loop load window |
| `oxi-mavlink` | `crates/mavlink` | BSD-3-Clause | MAVLink 2 framing and messages |
| `oxi-esc` | `crates/esc` | BSD-3-Clause | ESC bootloader link, read-only (ADR-0018): frames, CRC-16/ARC, sans-I/O client, ESC identification, simulated bootloader |
| `oxi-report` | `crates/report` | BSD-3-Clause | What the vehicle reports about itself in MAVLink, shared by the firmware and the SITL: `SYS_STATUS` bits (`sys_status`), the refusal words (`reason_text`), the `prearm:` and boot lines, the height message (`local_position`) |
| `oxi-osd` | `crates/osd` | BSD-3-Clause | Analog OSD, platform side (ADR-0027): the OSD settings table (MAVLink component 157, its own flash record), glyph rules, the layout from published data into a character screen |
| `oxi-crtp` | `crates/crtp` | BSD-3-Clause | Crazyflie syslink framing and CRTP packets (ADR-0024): parser, commander setpoint, battery and RSSI reports, the syslink session state machine (`link`), MAVLink 2 in 18-byte CRTP pieces (`tunnel`) |
| `platform-embassy` | `crates/platform-embassy` | BSD-3-Clause | Platform layer, one family per build and one folder per family (`stm32f4`, files in `src/f4/`; `stm32h7` from ADR-0033 BC7d, files in `src/h7/`; `k3` from ADR-0059, files in `src/k3/`; the root only what families share, DL476), outside the workspace |
| `platform-embassy-k3` | `crates/platform-embassy-k3` | BSD-3-Clause | Manifest only: builds `platform-embassy`'s sources as the library `platform_embassy` with the feature `k3` and the `embassy-k3` git dependency, with its own lock file (ADR-0059 Decision 5), outside the workspace |
| `platform-host`, `platform-hil` | `crates/platform-*` | BSD-3-Clause | Host and HIL platforms: **empty placeholders** today |
| `firmware` | `crates/firmware` | BSD-3-Clause | The binary (outside the workspace) |
| `firmware-k3` | `crates/firmware-k3` | BSD-3-Clause | Manifest, `build.rs` and `.cargo/config.toml` only: builds the firmware for the K3 family from `crates/firmware/src/main_k3.rs` (ADR-0059 Decision 5), outside the workspace |
| `oxiboot` | `crates/oxiboot` | BSD-3-Clause | The project's own bootloader (ADR-0042; its own workspace, outside the main one; its logic is host-tested, gate `oxiboot`); see [OxiBoot](../subsystems/oxiboot.md) |
| `sim-physics`, `sim-sensors`, `sim-vehicles` | `sim/*` | BSD-3-Clause | Physics, sensor and vehicle models (and the battery pack, `sim_vehicles::battery`) |
| `oxi-simlink` | `sim/simlink` | BSD-3-Clause | External simulator bridge protocol |
| `sim-runner` | `sim/runner` | BSD-3-Clause | SITL runner, MAVLink link, scenarios |
| `boardlint`, `fwstamp`, `hotpath` | `tools/*` | BSD-3-Clause | Board lint and image, firmware stamp, control-step machine-code gate (ADR-0026) |
| `logget` | `tools/logget` | BSD-3-Clause | Lists and downloads the board's flight logs over MAVLink |
| `logdec` | `tools/logdec` | BSD-3-Clause | Log decoder: CSV per record kind, summary, gyro spectrum; flight analyses: step responses, vibration and `GYRO_LPF_HZ` advice, oscillation, motor outputs (links the GPL log crate) |
| `sizecheck` | `tools/sizecheck` | BSD-3-Clause | Size tool (ADR-0049): an ELF's flash and static RAM against the FLASH and RAM regions of its `memory.x`, or a `[boot_layout]` region of its MCU table; the gates `size` and `oxiboot` use it. `tools/fw-build.sh <board>` builds the firmware for one board file and prints the ELF and `memory.x` paths |
| `replay`, `paramgen`, `msp-bench` | `tools/*` | BSD-3-Clause | Log replay, parameter reference, Betaflight bench |
| `magtable` | `tools/magtable` | BSD-3-Clause | Generates the core's world magnetic model table from the public WMM coefficient file; run by hand (see [Estimator](../subsystems/estimator.md)) |

## Directories that are not crates

Every top-level directory of the repository, and what in it is not a
crate:

| Path | License | What it holds |
|---|---|---|
| `.github/workflows/ci.yml` | BSD-3-Clause | GitHub Actions workflow; each step only calls `tools/ci/gates.sh <gate>`. Actions is turned off for the repository (since 2026-11-20): the gates are run locally |
| `boards/` | BSD-3-Clause | Board definitions (TOML, ADR-0008): `geprc-f405-hd.toml` (the bench board), `crazyflie-2-1.toml` (the Crazyflie 2.1+, the first-flight vehicle, ADR-0024), `example-f405.toml` (an invented example board that exercises the format), `example-wing.toml` (an invented F405 plane board, `classes = ["plane"]`, with the GEPRC F405's parts: the gates' plane image), `cube-orange.toml` (the Cube Orange, STM32H743, the H7 bench board) `cube-orange-plus.toml` (the Cube Orange+, STM32H757, kept for the dual-core work) and `gemstone-o1.toml` (the T3 Gemstone O1, TI AM67A, ADR-0059: its image builds, not run): data only, complete under schema S1 (ADR-0033 BC7b); the firmware builds and links for the Cube Orange (`mcu-stm32h743`, BC7d) but has not run on it, and has no feature for the Orange+ yet. The `boardlint` gate lints every file here and builds its board image into `target/boards` |
| `mcu/` | BSD-3-Clause | MCU capability tables for boardlint level 2: `stm32f405.toml` (per pin only the alternate functions the boards here use, timer options of motor pins, DMA request map). Written from the author's knowledge of ST's DS8626 / RM0090 and not yet compared with them line by line, so entries carry `verified = false` and boardlint warns about a board that uses them; `family/stm32h7.toml` (ADR-0033 BC7b: what the STM32H743 and H757 share, read first through `[mcu] extends`: the Cubes' pins, the DMAMUX pool and request numbers, memory regions, peripheral bases and reset flags, from `stm32-metapac`'s chip metadata, all `verified = false`), `stm32h743.toml` (one M7 core, LDO supply) and `stm32h757.toml` (the M7 and M4 cores, the default placement on the M7, the shared SRAM4 region, the SMPS supplies) |
| `scenarios/` | BSD-3-Clause | TOML scenarios for `sim-runner --scenario` (A7): `regression/` (IMU dropout, IMU corruption, GNSS off, 10 m free fall), `battery/` (charged and empty pack, no battery sensor), `gcs/` (commanded take-off, thrust hops, ground-station link loss). The `scenarios` gate runs them all |
| `sim/jsbsim/` | BSD-3-Clause | Not a crate: `oxi_jsbsim.py` (Python adaptor that speaks the `oxi-simlink` UDP protocol, lockstep at 1 ms, rotor model and noisy sensors), `aircraft/oxiquad/oxiquad.xml` (the JSBSim quad), `README.md`. JSBSim itself (LGPL-2.1) runs as a separate process from a venv in `target/simvenv`; the `jsbsim` gate flies the profile and replays the log with tolerance 0 |
| `tools/blprobe/` | BSD-3-Clause | Not a crate: `blprobe.py`, a read-only question to a board's shipped bootloader over its serial port (see [Running on a board](../getting-started/board.md)) |
| `tools/ci/gates.sh` | BSD-3-Clause | Not a crate: every CI gate as one bash script (`bash tools/ci/gates.sh [gate...]`); see [CI gates](gates.md) |
| `docs/` | - | This guide (`docs/book`), ADRs (`docs/adr`), the plan (`docs/plan`), work packages (`docs/work-packages.md`), licensing and clean-room policy, ideas backlog |

Inside crates, besides `src/`: `crates/drivers/manifest.toml` and
`crates/drivers/build/gen.rs` (the driver manifest and the `build.rs`
generator, see [Drivers](../subsystems/drivers.md)),
`crates/drivers/tests/traces` (recorded bus traces the driver tests play
back), `tools/boardlint/tests` (board and MCU fixtures for the boardlint
tests). The firmware's `link/memory.x`, `build.rs` and `.cargo/config.toml` are
described in [Firmware boot](../subsystems/firmware-boot.md).
