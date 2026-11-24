# Crates

| Crate | Path | License | Role |
|---|---|---|---|
| `core-types` | `crates/core-types` | GPL-3.0-or-later | Shared types: time, units, `Inputs` / `Outputs`, events, reset cause |
| `core-math` | `crates/core-math` | GPL-3.0-or-later | SO(3) / SE₂(3), quaternions, fixed-size matrices |
| `core-estimator` | `crates/core-estimator` | GPL-3.0-or-later | InEKF and measurement models |
| `core-control` | `crates/core-control` | GPL-3.0-or-later | Rate PID (PX4's), cascaded control |
| `core-allocation` | `crates/core-allocation` | GPL-3.0-or-later | Control allocation: pseudo-inverse of the effectiveness matrix at boot, sequential desaturation, airmode |
| `core-vehicle` | `crates/core-vehicle` | GPL-3.0-or-later | Vehicle plug-ins: `Vehicle` enum, multirotor frames and their geometry (`Frame`), motor model |
| `core-mission` | `crates/core-mission` | GPL-3.0-or-later | Mission storage and validation |
| `core-failsafe` | `crates/core-failsafe` | GPL-3.0-or-later | **Empty placeholder**: the failsafe is in `core-autopilot` (`supervise`) |
| `core-compliance` | `crates/core-compliance` | GPL-3.0-or-later | Geofence, Remote ID, traffic management; depends on `core-types` only |
| `core-autopilot` | `crates/core-autopilot` | GPL-3.0-or-later | `Autopilot::step` (modes, arming, failsafe, landing, hover thrust, gyro calibration), the parameter table (`params.rs`), the accelerometer calibration (`accel_cal.rs`) |
| `oxi-bus` | `crates/bus` | GPL-3.0-or-later | Static topics between tasks and interrupts (platform side); lanes `Local` and `Smp` (ADR-0031) |
| `oxi-plain`, `oxi-plain-derive` | `crates/plain`, `crates/plain-derive` | Apache-2.0 | Safe field-wise conversion of a message to 32-bit words (`Plain`) and its derive, for the bus's `Smp` lane (ADR-0031) |
| `oxi-params` | `crates/params` | GPL-3.0-or-later | Parameter table and storage format |
| `oxi-log` | `crates/log` | GPL-3.0-or-later | Input-complete log schema and encoder |
| `oxi-drivers` | `crates/drivers` | GPL-3.0-or-later | Sensor and actuator drivers over HAL traits |
| `oxi-hal` | `crates/hal` | Apache-2.0 | HAL surface: traits only (ADR-0010) |
| `oxi-board` | `crates/board` | Apache-2.0 | Board definition, lint, board image, firmware stamp, loop load window |
| `oxi-mavlink` | `crates/mavlink` | Apache-2.0 | MAVLink 2 framing and messages |
| `oxi-esc` | `crates/esc` | Apache-2.0 | ESC bootloader link, read-only (ADR-0018): frames, CRC-16/ARC, sans-I/O client, ESC identification, simulated bootloader |
| `oxi-report` | `crates/report` | GPL-3.0-or-later | What the vehicle reports about itself in MAVLink, shared by the firmware and the SITL: `SYS_STATUS` bits (`sys_status`), the refusal words (`reason_text`), the `prearm:` and boot lines, the height message (`local_position`) |
| `oxi-osd` | `crates/osd` | GPL-3.0-or-later | Analog OSD, platform side (ADR-0027): the OSD settings table (MAVLink component 157, its own flash record), glyph rules, the layout from published data into a character screen |
| `oxi-crtp` | `crates/crtp` | Apache-2.0 | Crazyflie syslink framing and CRTP packets (ADR-0024): parser, commander setpoint, battery and RSSI reports, the syslink session state machine (`link`), MAVLink 2 in 18-byte CRTP pieces (`tunnel`) |
| `platform-embassy` | `crates/platform-embassy` | GPL-3.0-or-later | STM32F4 platform (outside the workspace) |
| `platform-host`, `platform-hil` | `crates/platform-*` | GPL-3.0-or-later | Host and HIL platforms: **empty placeholders** today |
| `firmware` | `crates/firmware` | GPL-3.0-or-later | The binary (outside the workspace) |
| `sim-physics`, `sim-sensors`, `sim-vehicles` | `sim/*` | Apache-2.0 | Physics, sensor and vehicle models (and the battery pack, `sim_vehicles::battery`) |
| `oxi-simlink` | `sim/simlink` | Apache-2.0 | External simulator bridge protocol |
| `sim-runner` | `sim/runner` | GPL-3.0-or-later | SITL runner, MAVLink link, scenarios |
| `boardlint`, `fwstamp`, `hotpath` | `tools/*` | Apache-2.0 | Board lint and image, firmware stamp, control-step machine-code gate (ADR-0026) |
| `logget` | `tools/logget` | Apache-2.0 | Lists and downloads the board's flight logs over MAVLink |
| `logdec` | `tools/logdec` | GPL-3.0-or-later | Log decoder: CSV per record kind, summary, gyro spectrum; flight analyses: step responses, vibration and `GYRO_LPF_HZ` advice, oscillation, motor outputs (links the GPL log crate) |
| `sizecheck` | `tools/sizecheck` | Apache-2.0 | Size tool: **placeholder, not implemented yet** (the size gate is in `tools/ci/kapilar.sh`) |
| `replay`, `paramgen`, `msp-bench` | `tools/*` | GPL-3.0-or-later | Log replay, parameter reference, Betaflight bench |

## Directories that are not crates

Every top-level directory of the repository, and what in it is not a
crate:

| Path | License | What it holds |
|---|---|---|
| `.github/workflows/ci.yml` | Apache-2.0 | GitHub Actions workflow; each step only calls `tools/ci/kapilar.sh <gate>`. Actions is turned off for the repository (since 2026-11-20): the gates are run locally |
| `boards/` | Apache-2.0 | Board definitions (TOML, ADR-0008): `geprc-f405-hd.toml` (the bench board), `crazyflie-2-1.toml` (the Crazyflie 2.1+, the first-flight vehicle, ADR-0024), `ornek-f405.toml` (an invented example board that exercises the format), `cube-orange.toml` (the Cube Orange, STM32H743, the H7 bench board) and `cube-orange-plus.toml` (the Cube Orange+, STM32H757, kept for the dual-core work): data only, complete under schema S1 (ADR-0033 BC7b), no firmware built for them yet. The `boardlint` gate lints every file here and builds its board image into `target/boards` |
| `mcu/` | Apache-2.0 | MCU capability tables for boardlint level 2: `stm32f405.toml` (per pin only the alternate functions the boards here use, timer options of motor pins, DMA request map). Written from the author's knowledge of ST's DS8626 / RM0090 and not yet compared with them line by line, so entries carry `verified = false` and boardlint warns about a board that uses them; `family/stm32h7.toml` (ADR-0033 BC7b: what the STM32H743 and H757 share, read first through `[mcu] extends`: the Cubes' pins, the DMAMUX pool and request numbers, memory regions, peripheral bases and reset flags, from `stm32-metapac`'s chip metadata, all `verified = false`), `stm32h743.toml` (one M7 core, LDO supply) and `stm32h757.toml` (the M7 and M4 cores, the default placement on the M7, the shared SRAM4 region, the SMPS supplies) |
| `scenarios/` | Apache-2.0 | TOML scenarios for `sim-runner --scenario` (A7): `regression/` (IMU dropout, IMU corruption, GNSS off, 10 m free fall), `battery/` (charged and empty pack, no battery sensor), `gcs/` (commanded take-off, thrust hops, ground-station link loss). The `senaryo` gate runs them all |
| `sim/jsbsim/` | Apache-2.0 | Not a crate: `oxi_jsbsim.py` (Python adaptor that speaks the `oxi-simlink` UDP protocol, lockstep at 1 ms, rotor model and noisy sensors), `aircraft/oxiquad/oxiquad.xml` (the JSBSim quad), `README.md`. JSBSim itself (LGPL-2.1) runs as a separate process from a venv in `target/simvenv`; the `jsbsim` gate flies the profile and replays the log with tolerance 0 |
| `tools/ci/kapilar.sh` | Apache-2.0 | Not a crate: every CI gate as one bash script (`bash tools/ci/kapilar.sh [gate...]`); see [CI gates](gates.md) |
| `extras/` | Apache-2.0 | Optional host tools, each its own workspace outside the main one and outside the gates (ADR-0038). `extras/stick-bridge`: a radio as a USB game controller becomes the vehicle's sticks; see [Sticks from a radio on USB](../guides/stick-bridge.md) |
| `docs/` | - | This guide (`docs/book`), ADRs (`docs/adr`), the plan (`docs/plan`), work packages (`docs/work-packages.md`), licensing and clean-room policy, ideas backlog |

Inside crates, besides `src/`: `crates/drivers/manifest.toml` and
`crates/drivers/build/gen.rs` (the driver manifest and the `build.rs`
generator, see [Drivers](../subsystems/drivers.md)),
`crates/drivers/tests/traces` (recorded bus traces the driver tests play
back), `tools/boardlint/tests` (board and MCU fixtures for the boardlint
tests). The firmware's `link/memory.x`, `build.rs` and `.cargo/config.toml` are
described in [Firmware boot](../subsystems/firmware-boot.md).
