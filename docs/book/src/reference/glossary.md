# Glossary

Terms and abbreviations as this project uses them. Where a term names
code, the code is given.

## Frames and units

| Term | Meaning |
|---|---|
| **NED** | North-east-down: the world frame of the core (`_ned` fields). Height is `-z`; `State::altitude_m` gives it with the sign turned. |
| **FRD** | Forward-right-down: the body frame (`_body` fields). The IMU is turned into it by `platform_embassy::board::rotate` on the board and by the simulator's sensor model in SITL. |
| **Specific force** | What an accelerometer measures: acceleration minus gravity. Level and still it reads `(0, 0, -9.81)` m/s^2 in FRD. |
| **Unit suffix** | The unit is the last part of a field name: `_rps` rad/s, `_mps` m/s, `_mps2` m/s^2, `_pa` Pa, `_m`, `_mm`, `_us`, `_1e7` (degrees times 10^7, latitude and longitude as integers). No newtypes. |
| **`Timestamp`** | Microseconds since the platform's start, given to `step` as an argument; the core has no clock. The HAL uses plain `u64` microseconds instead (ADR-0010). Its arithmetic never overflows, so a corrupt time cannot panic the core: `duration_since` is signed (negative for an out-of-order sample) and saturates at the `i64` range keeping its sign; adding a `Duration` saturates at 0 and `u64::MAX`, `checked_add` gives `None` there. |

## Core

| Term | Meaning |
|---|---|
| **Core** | The `core-*` crates. `no_std`, no HAL, no clock, no global state, no allocation, no `f64`, no panics ([Binding rules](../contributing/rules.md)). |
| **Step** | One call of `Autopilot::step(t, &Inputs) -> Outputs`, 1 kHz on the board ([Life of a control step](../architecture/control-step.md)). |
| **`Inputs` / `Outputs`** | Everything a step gets and gives (`crates/core-types/src/io.rs`). An empty `Inputs` is valid. |
| **`Config`** | What is fixed for a run: loop rate, seed, vehicle, compliance profile, start-up parameters, reset cause, board motor outputs, platform fault. Written in the log header. |
| **Event** | `core_types::Event`: what the core reports from a step (a refusal, a mode change, a sensor rejected...). At most 8 per step; drops are counted. |
| **Reject reason** | `core_types::RejectReason`: why an arm (`ArmRejected`) or a command (`CommandRejected`) was refused. |
| **Flight mode / control mode** | `FlightMode` is what the operator selects (wire codes 0..8, the heartbeat's `custom_mode`); `ControlMode` is the layer actually controlled (rate, attitude, velocity, position). |
| **SafetyOverride** | The failsafe mode: level and descend, or rate damping, depending on what the estimate offers. Shown as "Failsafe" in notices. |
| **InEKF** | Invariant extended Kalman filter: the estimator (`core-estimator`), right-invariant on SE₂(3) with gyro and accelerometer biases, 15 error states ([Estimator](../subsystems/estimator.md)). |
| **SE₂(3)** | The group of attitude, velocity and position together (`core-math`). |
| **Pseudo-measurement** | A measurement the filter makes up when nothing real aids it: zero velocity on the ground, a loose fixed position in the air, a drag model. |
| **Rate split** | ADR-0012: state propagation every IMU sample, covariance every fourth, never in the same step as a fusion. |
| **INDI** | Incremental nonlinear dynamic inversion: the rate law of ADR-0020, removed by ADR-0030 (PX4's rate PID replaced it). Kept here for old logs, ADRs and work-package history. |
| **Allocation** | Torque and collective thrust to motor commands through the inverse of the effectiveness matrix, with saturation order roll/pitch, collective, yaw (`core_allocation::Mixer`, ADR-0019). |
| **Airmode** | How far the collective thrust may move to make room for the torques when motors saturate (`AIRMODE`, PX4 `MC_AIRMODE`). |
| **Effectiveness matrix** | B: what one unit of each actuator does to each control axis (torque roll/pitch/yaw, force x/y/z); built from the frame preset (`core_vehicle::Effectiveness`). |
| **Hover thrust** | The motor command that holds the vehicle in a hover (`THR_HOVER`), learned in flight by PX4's estimator (`learn_hover`, ADR-0030); the reason no vehicle mass or motor parameters exist. It replaced the "thrust gain" of ADR-0020. |
| **Reference vehicle** | The 2 kg quad of the simulator (`MultirotorParams::quad_x_2kg`), put on the chosen frame by `reference_on`; the firmware and SITL both run the core on it. |
| **Touchdown ramp** | With an automatic throttle, the thrust is ramped to zero over 0.7 s before a suspected landing is believed ([landing detection](../subsystems/modes-and-failsafe.md#landing-detection)). |
| **Manual throttle** | Stabilize and Manual: the stick is the thrust; landing detection, the touchdown ramp and gain learning behave differently. |
| **Home** | Position and height at arming (or the first valid position on the ground). Return flies to it; the geofence is centred on it. |

## Compliance

| Term | Meaning |
|---|---|
| **Compliance** | Geofence, Remote ID and traffic management in `core-compliance`, which depends on `core-types` only so it can be analysed on its own. |
| **SHT-İHA** | Turkey's drone regulation; it asks for a geofence that actually prevents, Remote ID and traffic management integration. |
| **İHATTYS** | Turkey's drone traffic management system; modelled as a link state only. |
| **Remote ID** | Broadcast identification; required by the regulated profile before arming. |
| **Bench profile** | `BENCH_PROFILE`: arming on the desk without Remote ID, motors squeezed to at most 50 % (30 % until 2026-11-19) and a 60 s arm limit; next boot only, in the log header ([compliance](../subsystems/compliance.md#bench-profile)). |
| **Regulated / SITL / bench profile** | `ComplianceConfig::regulated()` (firmware default), `without_remote_id()` (`RID_REQUIRED` false, ADR-0039), `sitl()`, `bench()`. |

## Platform and board

| Term | Meaning |
|---|---|
| **HAL** | `oxi-hal`: the narrow trait surface (SPI, I2C, serial, clock, storage, PWM, watchdog...), never seen by the core (ADR-0010). |
| **Platform** | The crate that implements the HAL for an MCU (`platform-embassy` for STM32F4) and the firmware that joins it to the core. |
| **Board file** | `boards/*.toml`: a board described as data (buses, UARTs, sensors, outputs, LED). |
| **MCU table** | `mcu/*.toml`: what each pin of an MCU can do; boardlint checks board files against it. |
| **Board image** | The binary form of a board file (`OXB1`, CRC-32), built by `boardlint` and flashed to the layout's board image region (F405: sector 2); `.oxb` is its file extension. |
| **Schema S1** | The board and MCU table fields an STM32H7 board needs (ADR-0033 BC7b): supply, power switches, idle chip selects, storage, heater, sensor alternatives, memory, peripheral bases, DMAMUX. Carried in the image's separate `OXS1` block, read by `BoardSetup::decode`. |
| **Family file** | `mcu/family/<family>.toml`: what the members of an MCU family share, read before a chip table that names it in `[mcu] extends`. |
| **DMAMUX** | The STM32H7's DMA request multiplexer: any stream of DMA1/DMA2 takes any request by number (`[dma_mux]` pool, `[dma.<request>] request`), where the F4 has fixed (stream, channel) slots. |
| **Idle chip select** | A select of a part on an SPI bus that no listed sensor drives (`idle_cs`); held high so the part stays off the bus. |
| **Driver manifest** | `crates/drivers/manifest.toml`: the drivers that exist; `build.rs` generates the driver enums from it (ADR-0007). |
| **Rotation** | A sensor's mounting in the board file, with Betaflight's names (`cw0` .. `cw270_flip`). |
| **Firmware stamp** | Length and CRC-32 written into the binary by `fwstamp` and checked at boot; "unstamped" is a development build, a mismatch a platform fault. |
| **Platform fault** | `Config::platform_fault`: the firmware CRC did not match, the board setup is incomplete, or the parameter store did not give the last saved table. Every arm is refused with `PlatformFault` for the whole run. |
| **Unexpected reset** | A watchdog or brown-out reset; arming is refused (`UnexpectedReset`) until a deliberate restart. |
| **Topic** | `oxi_bus::Topic`: a fixed ring buffer between tasks and the control interrupt; publishing never waits. |
| **I/O executor** | The Embassy executor on the `UART4` interrupt (priority 0x70; the first `swi` of the MCU file's core) that runs every I/O task; which tasks it holds is generated from `crates/firmware/tasks.toml` and the placement (ADR-0031). |
| **Notice** | A STATUSTEXT the firmware sends at once for an arm refusal, a refused command, a mode change or a calibration event (`notices.rs`). |
| **DShot** | Digital ESC protocol; here DShot600 by CPU-timed GPIO in the control interrupt. |
| **CRSF / ELRS** | Crossfire serial protocol, spoken by ExpressLRS receivers; the RC link on the reference board. |

## Validation

| Term | Meaning |
|---|---|
| **SITL** | Software in the loop: `sim-runner` steps the real core in lockstep with a physics model, faster than real time. |
| **SIH** | Simulation in hardware: physics on the MCU itself. Not built yet. |
| **HIL** | Hardware in the loop: real MCU, physics on the host over a link (`platform-hil`). Crate exists, not used yet. |
| **External simulator** | A simulator outside the project (JSBSim) connected over `oxi-simlink`; `sim-runner --external`. |
| **Scenario** | A TOML file in `scenarios/` with timed fault injections and checks, run by `sim-runner --scenario`. |
| **Input-complete log** | A log that holds `Config` and every `Inputs` of every step, so the core can be run again from it (ADR-0006); `LOG_MODE` 2 on the board, always in SITL. `.oxl` is the file extension. |
| **Normal log** | `LOG_MODE` 1: thinned inputs, outputs at 25 Hz; not replayable. |
| **Replay** | `tools/replay`: rebuilds the core from a log header and compares its outputs with the logged ones (default tolerance 1e-5, 0 in the JSBSim gate). |
| **msp-bench** | Host tool: a board still running Betaflight streams its sensors over MSP, the core runs on the host. |
| **Work packages** | `docs/work-packages.md`: what is being done, measurements, size history. |

## CI gates (`tools/ci/gates.sh`)

| Gate | Checks |
|---|---|
| `fmt` | `cargo fmt --all --check` |
| `lint` | clippy on the workspace, all targets, warnings are errors |
| `test` | `cargo test --workspace` |
| `nostd` | core and interface crates build for `thumbv7em-none-eabihf` |
| `deps` | dependency direction (no HAL under the core, `core-compliance` on `core-types` only) |
| `licence` | third-party licenses are permissive |
| `forbidden` | no `f64`, `static mut`, clock reads or `alloc` in `crates/core-*` |
| `unsafe` | the per-file `unsafe` inventory equals its baseline, and every use has a `SAFETY` note (ADR-0032) |
| `size` | the firmware builds and fits the F405 flash and RAM budget |
| `scenarios` | every TOML scenario passes |
| `boardlint` | every board file lints and builds an image |
| `docs` | the parameter page matches the code and the book builds |
| `jsbsim` | a flight in JSBSim meets the hover criteria and replays with tolerance 0 |
| `oxiboot` | OxiBoot's host tests pass and it builds for each chip family within its flash region |

Details: [CI gates](gates.md).
