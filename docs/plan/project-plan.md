# Multi-Domain Open-Source Autopilot Project — Comprehensive Plan

*Prepared: 10 September 2026*

> **Deviations from this plan (as of 2026-11-21).** The body below is the
> plan as written and is not edited. Where the project went another way:
>
> - **§3.2, §4.3, §5.1, §5.5, §5.6 (INDI):** replaced by PX4's rate PID, take-off handling and hover thrust estimate ([ADR-0030](../adr/0030-px4-rate-loop.md), supersedes [ADR-0020](../adr/0020-indi-control-effectiveness.md)). "No tuning round for a new vehicle" no longer holds: the gains depend on the vehicle class.
> - **§5.6 (`Vehicle::effectiveness`):** a frame table, an effectiveness matrix and a pseudo-inverse mixer, normalised as PX4 does ([ADR-0016](../adr/0016-frame-types-one-firmware.md), [ADR-0019](../adr/0019-effectiveness-matrix-allocation.md), [ADR-0030](../adr/0030-px4-rate-loop.md)).
> - **§5.5 (control row of the tiers):** "INDI" reads "PX4's rate PID" ([ADR-0009](../adr/0009-tier-profilleri.md) note, ADR-0030).
> - **§5.2 (HAL surface):** standard `embedded-hal` traits reused, time is `u64` µs ([ADR-0010](../adr/0010-hal-yuzeyi.md)).
> - **§6 (math):** `nalgebra` not used; `core-math::Mat` is our own (work-packages A11, no ADR).
> - **§6 (logging):** no `defmt`; one input-complete binary log, destinations stated by the board file ([ADR-0006](../adr/0006-determinizm-ve-replay.md), [ADR-0013](../adr/0013-kart-ustu-log.md), [ADR-0028](../adr/0028-log-destinations.md)).
> - **§6 (ground station), §8.2:** the GCS (OxiDeck) started in Phase 1, in its own repository, and is GPL plus commercial, not Apache-2.0 ([ADR-0011](../adr/0011-yer-istasyonu-ayri-depo.md), updated 2026-11-14).
> - **§6 (hardware), §7 Phase 1:** the first-flight vehicle is a Crazyflie 2.1+ (brushed, STM32F405) beside the GEPRC F405 ([ADR-0024](../adr/0024-crazyflie-first-flight-vehicle.md)).
> - **§6.5 (CI):** the gates are one script run locally (`bash tools/ci/kapilar.sh`); GitHub Actions is turned off for both repositories since 2026-11-20.
> - **§8.1 (PX4 only as reference):** PX4's algorithms are flown, written in our own code; behaviour and numbers only, never code, each read in the clean-room log ([ADR-0030](../adr/0030-px4-rate-loop.md)).
> - **Added 2026-11-26, §8 (licence layers, the commercial licence):** the whole repository is BSD-3-Clause, one licence, no copyleft core and so no commercial-licence lever ([ADR-0040](../adr/0040-bsd-3-clause.md), 2026-11-24, supersedes [ADR-0004](../adr/0004-lisans-katmanlari.md)).
> - **Added 2026-11-26, §3.1 (InEKF):** the estimator is being replaced by one that follows PX4's EKF2 ([ADR-0041](../adr/0041-estimator-follows-ekf2.md), 2026-11-24); the InEKF is still the one in use until that ADR's last package.
> - **Added 2026-11-26, not in the plan:** the project writes its own bootloader, OxiBoot ([ADR-0042](../adr/0042-own-bootloader.md), 2026-11-24).

---

## 0. Executive Summary — The Thesis

The open-source autopilot world is split in two, and a large gap sits in the middle:

- **Betaflight/INAV** work very well on cheap hardware but have no autonomy and no multi-vehicle support.
- **ArduPilot** does everything, but its GPLv3 copyright is scattered, its codebase carries 18 years of technical debt, and it struggles on cheap hardware.
- **PX4** is modern but its architecture is heavy; it does not run on F405-class chips, and its certification path (PX4 Pro / DO-178) is de facto controlled by a single commercial player.
- **DJI and closed commercial autopilots** (MicroPilot, UAV Navigation, Embention) are certified but expensive and closed.

**The gap:** there is no autopilot that runs from a single codebase on both a $5 F405 board and a certification-candidate H7/Cortex-A board, offers one common core for air, land and sea, has its copyright held in one hand, and is dual-licensed GPLv3 + commercial.

**Timing:** Turkey has made **software certification, geofence, remote identification and İHATTYS integration** mandatory for all registered UAVs by 31 July 2027. A market of 90,000+ registered vehicles and roughly 2 million pilots must move to compliant software within 11 months. This is a market entry window that is hard to find anywhere else in the world for an autopilot with domestic origin and auditable source code.

---

## 1. Market Analysis

### 1.1 Size and growth

Because of differences in definitions, the figures vary over a wide range; three distinct layers need to be told apart:

| Layer | 2025/26 | Projection | CAGR |
|---|---|---|---|
| UAV autopilot (hardware + firmware definition) | ~$2.33 bn (2025) | ~$4.75 bn | ~9–12% |
| Drone flight controller system (broad definition) | ~$9.12 bn (2026) | ~$14.7 bn (2030) | ~12.7% |
| Autonomous USV (maritime) | ~$0.87–1.83 bn (2026) | $2.3–6.9 bn (2034/35) | ~13–16% |

Critical structural data point: **open platforms made up about 28% of new R&D adoptions** in 2024–25. In other words, open source is not marginal in this market; it is the default starting point.

### 1.2 Segments and the real need of each

**A. Hobby / FPV (large volume, small money)**
- Need: cheap hardware, easy setup, good flight feel, quick flashing.
- This segment is not a revenue source but a **distribution and test source**. Thousands of users = free field testing and a community.
- Competitors: Betaflight (11.2k stars), INAV. New: NexusFlight (written in Rust, 29 boards / 5 MCU families, zero heap) — the direct predecessor and rival of this project, to be watched closely.

**B. Commercial/industrial (this is where the money is)**
- Agricultural spraying, mapping, infrastructure inspection, cargo.
- Need: reliability, logs/audit trail, regulatory compliance, support.
- In Turkey this segment depends overwhelmingly on DJI. The new SHT-İHA and the global NDAA-style decoupling make this dependence problematic.

**C. Defense and public sector**
- Highest margin, highest barrier to entry, highest political risk.
- GPLv3 is a direct problem here: the obligation to release source. **The primary customer of the commercial license is exactly this segment.**
- Reference: Auterion raised $130 M in September 2025; the US DIU accepted PX4+MAVLink as the standard for Blue sUAS in 2020.

**D. Land (rover, agricultural robot, AGV)**
- ArduPilot Rover is practically the only serious open option and is treated as a leftover of the air side.
- Opportunity: be the only project offering first-class support for land vehicles (Ackermann, differential, tracked, multi-axle).

**E. Maritime (USV/ASV)**
- The fastest growing segment (13–16% CAGR) and the area with the least open-source competition.
- Scientific advantage: the InEKF literature has matured for marine vehicles as well (ASV estimation with partial orientation measurement under waves). The same estimation core can be used for both air and sea.

### 1.3 Competition map and weak points

| Player | Strength | Exploitable weakness |
|---|---|---|
| ArduPilot | Feature richness, maturity, GPLv3 community | Scattered copyright → dual licensing impossible; stuck on F4; per-board builds; architectural debt |
| PX4 | Modern, ROS2/DDS integrated, BSD | Does not run on F405; uORB+POSIX is heavy; certification path tied to one company |
| Betaflight/INAV | Cheap hardware, unified target | No autonomy, single domain (air) |
| DJI | Product quality, vertical integration | Closed, geopolitical risk, cannot be customized |
| Auterion | Capital, defense access | Dependent on PX4, no defense because of BSD |
| MicroPilot / UAV Navigation / Embention | Certified | Expensive, closed, no hobby/academic base |

**Nobody does this all at once:** cheap hardware + multiple domains + a single copyright holder + certification-ready architecture.

---

## 2. Regulatory Window (The Timing Axis of the Plan)

### 2.1 Turkey — SHT-İHA (in force, July 2026)

This is the most critical input to the plan. The new instruction:

- Replaced weight-based classification (İHA0–3) with **risk-based M0–M3** classes.
- Tied flight authorization to the pilot license level: **P0 (amateur), P1 (commercial), P2 (advanced)**.
- **Made mandatory:** geographic restriction (geofence — not merely warning but actually preventing), remote identification (Remote ID), **software certification**, **compliance software module**, **İHATTYS integration**.
- All UAVs subject to the registration obligation are in principle required to pass the software certification tests set by the Directorate General.
- **UAV corridors** were defined for long-range and autonomous flight.
- **Transition period: 31 July 2027.**

**What this means strategically:**

1. Every commercial UAV operator in Turkey must move to certified software within 11 months.
2. On closed-source foreign autopilots, **operators cannot implement** geofence and İHATTYS integration themselves. Open source + domestic origin is a structural advantage here.
3. Once the certification test is passed, it forms a barrier that is hard to imitate.
4. Architectural requirement: **the compliance module (geofence + Remote ID + İHATTYS) must be an isolated, deterministic, separately verifiable component.** Checks sprinkled through the control loop are a disaster in the certification process.

### 2.2 USA — FAA Part 108

- The NPRM was published in August 2025, and more than 3,100 comments were received.
- On 10 July 2026 the final rule went to OIRA; as of September 2026 it is still unpublished. The realistic window is late 2026 – early 2027, followed by a 6–12 month transition.
- What they bring: detect-and-avoid, Remote ID, continuous position tracking, UTM integration, and **the manufacturer demonstrating airworthiness itself** (instead of a type certificate).
- Meaning: the "manufacturer declaration" model makes it possible for small teams to enter certification — but producing traceable requirement/test evidence becomes mandatory.

### 2.3 Export control

The Wassenaar General Software Note and EU Regulation 2021/821 exclude **publicly published software** from control. This creates an important asymmetry for the plan's license architecture:

- **Open GPLv3 core:** because it is published, it is likely to fall outside control → free global distribution.
- **Closed commercial version and military integrations:** may fall within control → separate process, separate legal counsel.

Note: "Catch-all" clauses (EU Article 4) can also cover unlisted items when a military end use is known. When moving to a military customer, an export control specialist must be brought in.

---

## 3. Scientific Foundation — Four Pillars That Will Carry the Differentiation

This project must not be "yet another PID autopilot". In the literature of the last 5 years there are four mature techniques that are exactly what this project needs:

### 3.1 InEKF (Invariant Extended Kalman Filter) — the mathematical basis of multi-domain operation

Estimation formulated on Lie groups. Its difference from the classical EKF: the error dynamics are **not dependent on the current state**. Consequences:

- Guaranteed convergence even from a wrong initial state.
- Because the Jacobians do not depend on the trajectory, consistency is preserved.
- Up to 50% improvement in RMS accuracy has been reported in VIO applications.
- **Most importantly:** the same framework has been proven for fixed-wing UAVs, multicopters, legged robots, underwater vehicles (DVL+depth) and surface vessels (partial orientation measurement).

**Why it is critical for this project:** With InEKF, the idea of an air-land-sea common core stops being a "marketing claim" and becomes a mathematically defensible architectural decision. When the vehicle type changes, the estimator does not change; only measurement models are added/removed.

### 3.2 INDI (Incremental Nonlinear Dynamic Inversion) — model independence

A sensor-based control approach. It does not need a detailed model of the vehicle; only the **control effectiveness matrix** and an angular acceleration estimate are enough.

- Significantly better gust rejection than PID has been shown in wind tunnels and outdoors.
- Serious improvement over PID in aggressive trajectory tracking up to 15 m/s.
- Solutions for actuator delay and changing control effectiveness exist in the literature.
- Versions exist that are tolerant even in failure scenarios such as the complete loss of two opposing rotors.

**Why it is critical:** When a user attaches a new vehicle, a long tuning round is not needed. This is the direct technical counterpart of the "easy adoptability" goal. Its generalization to land and sea vehicles is also much cleaner than PID cascades.

### 3.3 TinyMPC — model predictive control on a cheap MCU

ICRA 2024 Best Paper. An ADMM-based embedded solver that exploits the structure of the MPC problem.

- **MIT licensed** → integrates into a GPLv3 project without trouble and causes no copyright problem.
- ~10x speed over OSQP; 10.6x–142.7x speedup over ECOS and an order of magnitude less memory.
- **Proven in hardware on the 27-gram Crazyflie** — so MPC really does run on an STM32F405-class chip.
- Conic-TinyMPC (ICRA 2026) brings second-order cone constraints: landing cone, safety envelope, speed constraints.

**Why it is critical:** This is the one concrete piece of evidence that breaks the assumption "cheap hardware = limited features". An autopilot that can run MPC on an F405 is a product with a story in the market.

### 3.4 Learning-based control — a phase 3 option

- Swift (Nature 2023): an RL policy that beat human world champions using only onboard sensors.
- At the 2025 A2RL x DCL championship, an end-to-end neural controller beat human champions.
- SkyDreamer (2025): interpretable end-to-end visual control with model-based RL.

**Positioning:** Do not put this in the core. Put the **policy execution infrastructure** (fixed-size, heap-free neural network inference + safety filter) in the core, and let the policy itself be a plug-in. Certification narrative: a learned policy never goes directly to the actuator; it passes through a TinyMPC-based **predictive safety filter**.

### 3.5 Ferrocene — certifiable Rust

- The first qualified Rust toolchain, approved by TÜV SÜD.
- ISO 26262 ASIL D, IEC 61508 SIL 3, IEC 62304 Class C qualification; supports customer certification work for **DO-178C DAL C**.
- A subset of the Rust `core` library is certified to IEC 61508 SIL 2 and ISO 26262 ASIL B (26.02.0, February 2026).
- **Bare-metal Armv7E-M target is supported** → Cortex-M4/M7, i.e. STM32F4/F7/H7 are directly in scope.
- Source code is MIT/Apache-2.0, certification documents included and open.

**Conclusion:** In 2023, "certification with Rust" was a risk item. In 2026 it is a concrete path. This removes the biggest objection to the language choice.

---

## 4. Positioning — Five Differentiation Pillars

1. **Single binary, board support by configuration.** Carrying the Betaflight unified target model over to an autonomous autopilot. A new board = a few lines of definition file, no build.
2. **Tiered capability, single codebase.** The same source from F405 up to Cortex-A; scales through compile-time feature selection.
3. **Domain-independent core.** InEKF estimator + INDI/MPC controller; the vehicle type lives only in the "vehicle plug-in" layer.
4. **Born regulation-compliant.** Geofence, Remote ID, the compliance module and traffic management integration are first-class, isolated, separately verifiable components.
5. **Single copyright holder + GPLv3 + commercial license.** Hobby and academia use it free; industry that cannot release source pays.

---

## 5. Technical Architecture

### 5.1 Layers and dependency direction

```
┌──────────────────────────────────────────────────┐
│  Mission / Nav. (3D air, abstract 2D land/sea)   │
├──────────────────────────────────────────────────┤
│  Control: INDI  |  TinyMPC  |  Safety filter     │
├──────────────────────────────────────────────────┤
│  Allocation + Vehicle Plug-in ★                  │  ← the ONLY vehicle-specific place
├──────────────────────────────────────────────────┤
│  Estimation: InEKF core + measurement models     │
├──────────────────────────────────────────────────┤
│  Compliance: geofence · Remote ID · İHATTYS ★    │  ← isolated, verified separately
├──────────────────────────────────────────────────┤
│  Static Message Bus (resolved at compile time)   │
├──────────────────────────────────────────────────┤
│  Drivers (IMU, GNSS, baro, mag, ESC, RC, telem)  │
├──────────────────────────────────────────────────┤
│  HAL — NARROW SURFACE (listed below)             │
├──────────────────────────────────────────────────┤
│  MCU / Board definition (runtime configuration)  │
└──────────────────────────────────────────────────┘
```

Dependencies go **downward only**. An upper layer does not know the concrete types of the layer below.

### 5.2 HAL surface — deliberately narrow

The cost of porting a new MCU is directly proportional to the length of this list. Target: **at most 8 traits, about 40 functions in total.**

| Trait | Scope |
|---|---|
| `Clock` | system clock setup, monotonic time (µs resolution) |
| `Gpio` | in/out/alternate, pull, speed |
| `SerialPort` | UART + DMA rx/tx, baud change |
| `SpiBus` | transfer, DMA, CS management |
| `I2cBus` | write/read/write_read, DMA |
| `PwmOut` | frequency, duty, synchronized output group (including DShot) |
| `Storage` | parameter area + log area (internal flash / external QSPI / SD) |
| `Rng` + `UniqueId` | for crypto and Remote ID |

Everything outside this (CAN, USB, ADC) is defined as an **optional trait**; on an MCU that does not support it, that feature is not compiled.

On the Rust side, most of this surface is already standard through the `embedded-hal` traits; Embassy supports both F4 and H7, and `svd2rust` automatically generates the register layer from the vendor SVD file. **A new MCU port = SVD → PAC → a thin clock+DMA layer.** Realistic target: 2–4 weeks.

### 5.3 Board definition format (unified target)

A single binary; board-specific behavior comes from a definition loaded at runtime:

```toml
[board]
name = "SpeedyBee F405 V4"
mcu  = "stm32f405rg"
uid  = "sbf405v4"

[bus.spi1]
sck = "PA5"; miso = "PA6"; mosi = "PA7"

[sensor.imu0]
type = "icm42688p"; bus = "spi1"; cs = "PA4"; int = "PC4"
rotation = "yaw270"

[sensor.baro0]
type = "bmp280"; bus = "i2c1"; addr = 0x76

[out.motor]
pins = ["PB0","PB1","PA3","PA2"]; protocol = "dshot600"

[uart.telem1]
tx = "PA9"; rx = "PA10"; default = "mavlink2"
```

**Rule:** A new-board PR contains only this file. A board that requires a code change means either a new sensor driver or a new MCU — in that case it is handled as a separate work item.

### 5.4 Resource discipline — the rules for fitting on the F405

These must be enforced not as documents but as **build and CI failures**:

1. **No dynamic memory after init.** No global allocator is defined in the linker; a crate that uses `alloc` does not compile.
2. **Static message bus.** Publisher/subscriber relationships are resolved at compile time, fixed-size ring buffers. No runtime topic discovery.
3. **defmt-style binary logging.** Format strings do not enter the binary, they are decoded on the host side. Saves 20–40 KB on its own.
4. **Few threads, a single scheduler.** Rate-monotonic; 4–6 priorities are enough. Not every module gets a thread.
5. **Compile-time feature selection.** With Cargo features: in the `tier0` profile, a 15-state reduced estimator is compiled instead of the 21-state InEKF.
6. **Size budget CI gate.** The F405 build is measured on every PR; if the flash or RAM threshold is exceeded, **the PR is rejected automatically.** This single mechanism cuts the "we'll make it fit later" trap at the root.

### 5.5 Tiered capability profiles

| | **Tier 0** | **Tier 1** | **Tier 2** |
|---|---|---|---|
| Target | F405/F411 (1 MB / 192 KB) | F7/H7 (2 MB / 1 MB) | Linux / Cortex-A |
| Estimation | Reduced InEKF (15 states) | Full InEKF + multi-sensor | VIO / SLAM fusion |
| Control | INDI + cascade | INDI + TinyMPC | + learned policy |
| Log | Binary, external flash | High rate, SD | Full telemetry |
| Redundancy | Single IMU | Multiple IMUs + voting | Dual channel |
| Compliance module | ✔ full | ✔ full | ✔ full |

**Critical principle:** Tier 0 is a first-class citizen, not a "cut-down version". The compliance module is complete at all three levels — regulatory compliance is not a premium feature.

### 5.6 Vehicle plug-in interface

Adding a new vehicle type requires defining the following three things and touches nothing else:

```rust
trait Vehicle {
    /// Control effectiveness matrix (for INDI) — the B matrix
    fn effectiveness(&self, state: &State) -> Matrix<CTRL_DIM, ACT_DIM>;

    /// Requested generalized force → actuator commands
    fn allocate(&self, wrench: Wrench, sat: &mut SatFlags) -> Actuators;

    /// Degrees of freedom and constraints (2D/3D, holonomic?)
    fn dof() -> DofSpec;

    /// Safe state (failsafe) behavior
    fn safe_state(&self) -> Actuators;
}
```

In the first release: `Quadrotor`, `Hexarotor`, `FixedWing`, `AckermannRover`, `DifferentialRover`, `SurfaceVessel`.

### 5.7 Communication

- **MAVLink 2** is the primary protocol. Do not write your own protocol — breaking away from the QGroundControl, Mission Planner, MAVSDK ecosystem is deadly for adoption.
- For Tier 1+, a **uXRCE-DDS bridge** (ROS 2 integration). PX4 v1.16 standardized it; being on the same path lowers cost for integrators.
- **DroneCAN/Cyphal** for peripherals (GNSS, ESC telemetry, air data).
- **İHATTYS** integration as a separate adapter inside the compliance module — when the protocol is published, only that adapter changes.

---

## 6. Technology, Codebase and Extensibility Decisions

| Decision | Choice | Rationale | Risk / countermeasure |
|---|---|---|---|
| Language | **Rust** | Memory safety; DO-178C DAL C path open with Ferrocene; MCU port is cheap with `svd2rust`; `embedded-hal` standard surface | Embedded Rust developer pool is narrow → offset with academic collaboration and good documentation |
| Runtime | **Embassy** (async, no-std) — for I/O only | Static task allocation (`pool_size` at compile time), F4–H7 support, no RTOS overhead | Pre-1.0 → pin to a git revision, commit `Cargo.lock`, planned upgrades |
| Control loop | **Outside the executor, interrupt-driven** | A deterministic path is needed for WCET analysis and jitter control | See 6.1 |
| RTOS | **None (bare-metal)**, but the core is RTOS-independent | Tier 0 budget; also preserves the portability of the core | See 6.2 |
| Certification chain | **Ferrocene** | TÜV SÜD qualification, Armv7E-M bare metal, open certification documents | Commercial license cost → deferred to Phase 3. **Rust version compatibility is verified in Phase 0** |
| Math | **nalgebra** (`no_std` + `libm`), fixed-size | Heap-free matrices with const generics; SO(3)/SE₂(3) operations are your own code | F405 FPU is single precision → `f32` discipline, `f64` leaks are caught in CI |
| Message bus | **Own static implementation** (~300–500 lines) | Compile-time resolved pub/sub, fixed ring buffers; this is exactly where uORB bloats | — |
| Logging | **defmt** (debug/trace) + a separate binary flight log | Format strings do not enter the binary; 20–40 KB gain on its own | The flight log has its own schema — it is not the defmt analysis format |
| MPC solver | **TinyMPC (MIT)** | Proven on the Crazyflie, license compatible, code generation available | Try via FFI in Phase 2; **port the ADMM core to Rust before Phase 3** (mixed language is an extra evidence burden in certification) |
| Estimation | **InEKF, own implementation** | Must be written from scratch for copyright ownership; literature is open | Validation against reference implementations (validation only, not copying) |
| Simulation | **Gazebo/Ignition + own fast SITL** | Gazebo for integration; the own lightweight simulator for thousands of runs in CI | — |
| Ground station | **QGroundControl compatibility**; own GCS with Tauri+Rust in Phase 2 | MAVLink code is shared with the firmware; reasonable size compared with Electron | Work on an own GCS does not start before Phase 2 |
| Hardware | **Do not design your own board for the first 2 years** | Capital and time; run on Pixhawk FMUv6 + common F405 boards | Reference board in Phase 3 |

### 6.1 Separation of the control loop and I/O — a binding rule

Embassy's async executor was chosen for development speed, but **because task scheduling is embedded in the state machine generated by the compiler, WCET analysis is hard.** Therefore:

- **Deterministic path:** The timer interrupt directly calls the chain `estimator.update()` → `controller.step()` → `allocator.write()`. This chain is not `async`, contains no `await`, and does not touch the heap. Fixed period, measurable WCET.
- **Async path:** Only telemetry, flight log writing, GNSS parsing, configuration, USB, İHATTYS communication.

This boundary cannot be drawn afterward. Once someone says "let me make this control step async", the deterministic path is irreversibly polluted.

RTIC enforces this separation at the language level (static priority, analyzable timing). The same result can be reached with Embassy + strict discipline; if the WCET measurements are not satisfactory at the end of Phase 1, **switching to RTIC is kept open as a fallback plan.**

### 6.2 The Zephyr decision — corrected rationale

In the earlier draft, the reason given for eliminating Zephyr was "not owning the HAL abstraction makes dual licensing harder". **That was wrong and has been retracted.** Zephyr is Apache-2.0; the copyright of the code written on top of it remains entirely yours, and it does not in any way prevent GPLv3 + commercial dual licensing.

The real rationale is a consequence of the language choice:

- Rust support in Zephyr arrived with 4.1.0 (March 2025), is still an **optional module**, and supports only a limited number of targets (`modules/lang/rust/etc/platforms.txt`).
- The support is **at the application level**: the kernel, drivers and devicetree layer remain C, and Rust writes the application on top.
- So once Rust is chosen, Zephyr's main attraction (a wide pool of ready-made drivers and boards) falls behind FFI.
- A mixed-language problem arises in certification: Ferrocene solves the Rust side, while Zephyr's C kernel needs separate evidence.

**The mixed path (Rust application on top of Zephyr) is not recommended because it takes on the costs of both sides while giving half the benefits.**

### 6.3 Core RTOS-independence — a design that prevents lock-in

The only real lock-in point is the language; the RTOS does not have to be locked in. Therefore:

- The **core** (estimation + control + allocation + compliance module) touches no Embassy type. Pure computation: state in, command out. The project's own `Timestamp` type is used instead of `embassy_time::Instant`; the conversion is done in the platform layer.
- The **platform layer** is a thin adapter. Its first implementation is Embassy; if needed, a Zephyr or RTIC implementation is written without touching the core.

Two gains: (1) if Zephyr is needed at Tier 1/2, the switching cost stays limited to the platform layer, (2) the core can be tested on the host with pure unit tests — this alone pays for the extra work.

---

### 6.4 Codebase structure — boundaries that prevent rot

In autopilot projects, rot always starts from the same place: over time the control code acquires three hidden dependencies — on **real time**, on **real hardware**, on **global state**. When these leak in, SITL and flight behavior diverge; the moment they diverge, trust in the tests ends, when trust ends tests are not written, and the project turns into something "tested only by flying".

These dependencies are prevented not by recommendations but by **making them impossible**. Three binding rules:

1. **Core crates cannot see the HAL.** `hal`, `platform-*` or `embassy-*` cannot appear in the dependencies of the `core-*` crates. Enforced by a dependency graph check in CI; a violation breaks the build.
2. **Time is an argument, not a call.** `now()`, `Instant::now()`, `millis()` are forbidden in core code. Time enters the `step()` function as a parameter. This is the one rule that makes accelerated SITL runs and replay possible.
3. **No global mutable state.** No `static mut`, singleton, lazy_static. Two autopilot instances must be able to run side by side in the same process (needed for swarm simulation and parallel CI).

**The central contract:**

```rust
pub struct Autopilot { /* all state is here */ }

impl Autopilot {
    pub fn step(&mut self, t: Timestamp, input: &Inputs) -> Outputs;
}
```

`Inputs`: sensor samples, RC channels, incoming commands, parameter changes.
`Outputs`: actuator commands, outgoing telemetry, log records, compliance module decisions.

No side effects, no I/O, no sleep, no allocation. As long as this contract holds, SITL, HIL and real flight run **the same code**; only who calls `step` and who fills `Inputs` changes.

**Sensor abstraction is at the measurement level.** Drivers are generic over the bus, but the core consumes `ImuSample`, not `SpiBus`:

```
Real flight:  SPI → ICM42688 driver → ImuSample → core
SITL:         physics engine        → ImuSample → core
HIL:          UART (from host)      → ImuSample → core (on the real MCU)
```

If the abstraction stays at the bus level, a fake SPI device has to be simulated for HIL — a known trap to be avoided.

**Workspace layout:**

```
crates/
  core-types/        # Timestamp, State, Inputs, Outputs, units — zero dependencies
  core-math/         # SO(3), SE₂(3), quaternion, filters
  core-estimator/    # InEKF
  core-control/      # INDI, cascade, MPC wrapper
  core-allocation/   # mixer, saturation handling
  core-vehicle/      # Vehicle trait + implementations
  core-mission/      # waypoint, navigation
  core-failsafe/     # state machine
  core-compliance/   # geofence, Remote ID, İHATTYS — depends only on core-types
  ─────────────────────────────────  no_std, NO HAL dependency, tested on the host
  bus/  params/  log/  board/
  hal/               # traits only
  drivers/           # generic over the hal traits
  platform-embassy/  platform-host/  platform-hil/
  firmware/          # binary — the only place that wires everything together
sim/
  physics/           # no_std — runs on both host and SIH
  vehicles/  sensors/  runner/
scenarios/
  regression/  stress/  golden/
tools/
  logdec/  replay/  paramgen/  sizecheck/  boardlint/
boards/              # board definition TOMLs
mcu/                 # MCU capability tables
docs/adr/            # architecture decision records
```

`core-compliance` must **not** depend on the other core crates — so that it can be analyzed independently in SHGM certification.

`docs/adr/`: every architectural decision is written as a short numbered file (why Embassy, why the control loop is outside the executor, why Zephyr was eliminated). It is used directly as the answer to the "why did we do it this way" question six months later and as the requirement rationale in certification.

### 6.5 Verification infrastructure — SITL, SIH, HIL, replay

**Four run points, one code:**

| Mode | Physics | Core | What it tests |
|---|---|---|---|
| Unit / property | none | host | Math, edge cases |
| **SITL** | host | host | Control, mission, failsafe logic |
| **SIH** (sim-in-hardware) | MCU | MCU | Timing, budget, real-time behavior |
| **HIL** | host | MCU | Drivers, interrupt load, real ESC signals |
| Flight | real | MCU | Everything |

SIH must not be skipped: it is the only layer that catches the "code is correct but does not keep up with the loop" error in the F405 budget. If `sim/physics` is written `no_std`, it comes for free.

**Record/replay — the single highest-return decision.**

Requirement: the log schema must contain enough **inputs** to re-run the core. Most projects log only outputs (estimated state, motor commands) and cannot do replay. All of `Inputs` is logged: raw sensor samples, timestamps, RC, commands, parameter changes.

Gain: every real flight becomes a CI regression test; when the estimator changes, the effect is measured over 200 flight logs; in accident analysis, the question "what was it thinking at that moment" is answered precisely.

**Golden log set:** versioned flight logs + expected output summaries under `scenarios/golden/`; runs on every PR.

**Determinism traps** (replay and golden logs work only if deterministic):
- RNG is always seeded, the seed is written to the log.
- Ordered structures instead of HashMap — iteration order must not affect behavior.
- `f32` is deterministic if the same operations are done in the same order, but FMA fusion and optimization level can change the result → the golden comparison is made **with a tolerance band**, bit-for-bit equality is not expected.
- No parallelism in the core.

**Scenarios are data, not code.** Written as TOML/RON files:

```toml
[scenario]
name = "gnss_loss_during_rtl"
vehicle = "quad_x_2kg"
wind = { mean = 8.0, gust = 4.0 }

[[events]]
t = 45.0
kind = "sensor_fault"
target = "gnss0"
mode = "dropout"

[[assert]]
within = 3.0
condition = "mode == AltHold"
[[assert]]
condition = "max_tilt_deg < 35"
```

This way scenarios are counted automatically in CI, contributors can add scenarios without knowing Rust, and **fault injection becomes first-class from day one.** Fault injection added later is never comprehensive enough.

**CI gates:**

| Gate | When | If it breaks |
|---|---|---|
| `cargo test` (host) | Every PR | Reject |
| Dependency graph (no core → HAL) | Every PR | Reject |
| F405 size budget | Every PR | Reject |
| No-alloc verification | Every PR | Reject |
| `boardlint` (all board definitions) | Every PR | Reject |
| Regression scenarios | Every PR | Reject |
| Golden log replay | Every PR | Reject |
| Stress scenarios (thousands of runs, random seeds) | Nightly | Warning |
| SIH timing test | Nightly | Warning |
| HIL bench | Before release | Block |

### 6.6 Extensibility — three axes, three costs

| Axis | Target cost | Output |
|---|---|---|
| New FCU (existing MCU + existing sensor) | **Hours**, no code, no build | A single TOML file |
| New sensor | **1–3 days** | Driver module + manifest line |
| New MCU family | **2–4 weeks** | Platform crate + passing the conformance test |

If these targets are not met, the mechanism is wrong.

**Dispatch strategy: enum, not vtable.**

The way to reconcile runtime configuration with no-alloc is enum dispatch. `Box<dyn Imu>` requires a heap (eliminated); `&'static mut dyn Imu` makes an indirect call through a vtable and complicates WCET analysis. All drivers that enter the build become variants of one enum: no allocation, no vtable, calls are resolved statically, can be shown to an auditor.

The enum is not written by hand; `build.rs` generates it from a manifest file:

```toml
# drivers/manifest.toml
[[imu]]
id     = "icm42688p"
module = "drivers::imu::icm42688p"
bus    = "spi"
tier   = 0            # goes into the default F405 bundle
```

From this, `build.rs` generates the `ImuDevice` enum, the `create()` factory and the `impl Imu for ImuDevice` match blocks. Adding a driver = writing the module + three lines in the manifest.

**Adding a new FCU — three levels of validation**

The only output is a TOML, but without validation this system collects garbage:

1. **Schema (CI, offline):** are the fields valid, are the pin names defined, does the referenced bus exist, does the sensor `id` exist in the manifest.
2. **Resource conflicts (CI, offline):** this is the real pain on STM32. Is the same pin used in two places, which timer/channel do the motor outputs land on, do two peripherals want the same DMA stream, does the chosen SPI exist as an alternate function on those pins. This requires a per-MCU **capability table**:

```toml
# mcu/stm32f405.toml   (extracted once from the datasheet)
[pin.PA5]
af = { spi1_sck = 5, tim2_ch1 = 1 }
[dma.spi1_rx]
options = [ { stream = 0, channel = 3 }, { stream = 2, channel = 3 } ]
```

`tools/boardlint` checks the board TOML against this table, and **all board definitions are linted on every PR** — when an MCU table is corrected, old boards that break become visible immediately.

3. **Validation at startup:** at boot the firmware checks whether the required driver is compiled into this binary and the sensor's WHO_AM_I response. It does not fail silently; it produces a readable error message in the GCS.

**Acceptance rule:** a board PR contains only the TOML + a "tested on this board" declaration. A board that requires a code change means either a new sensor or a new MCU; it is split into a separate work item. This rule must be kept strict — most leaks happen here.

**Adding a new sensor**

```rust
pub trait Imu {
    fn init(&mut self, bus: &mut impl SpiBus) -> Result<(), DriverError>;
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, ImuError>;
    fn caps(&self) -> ImuCaps;   // sample rate, range, built-in filter
}
```

**Hardware-free testing — the critical piece.** The driver is tested with a bus transaction trace:

```
tests/traces/icm42688p_init.trace
  > W 0x76 0x00          # bank select
  > R 0x75 -> 0x47       # WHO_AM_I
```

A fake `SpiBus` replays this trace; if the driver performs an unexpected transaction, the test fails. Traces are recorded once from real hardware (logic analyzer or an instrumented bus layer), then become a permanent regression test.

Alongside it comes a **sensor behavior model** (`sim/sensors/`): noise, bias drift, scale error, quantization, delay, dropout.

**Acceptance criterion:** trace test + behavior model + manifest line + use in at least one board definition. If one is missing, it is not merged.

**Adding a new MCU family — the conformance test suite**

The question "is the port done?" is answered by measurement, not by feel. `hal-conformance` is a separate firmware binary, runs on the target and produces a report:

| Test | What it measures |
|---|---|
| Monotonic clock | Drift, resolution, overflow behavior |
| Interrupt latency | Min / avg / max, jitter |
| SPI DMA | Throughput, completion notification, error path |
| I2C | Clock stretching, NACK, bus recovery |
| UART DMA | Lossless high-speed rx, idle-line detection |
| PWM / DShot | Timing accuracy |
| Flash write | Duration, interrupt lockout time |
| Critical section | Max time interrupts stay disabled |

A port counts as "supported" only if it passes this suite at the defined thresholds. A port that does not pass can be merged with the `experimental` label, but board definitions cannot be bound to it.

**Port checklist:** (1) PAC generation with `svd2rust` — automatic, (2) clock tree setup — the most laborious part, (3) HAL trait implementation — 8 traits / ~40 functions, (4) linker script + memory map + vector table, (5) bootloader/DFU, (6) `mcu/<name>.toml` capability table, (7) passing the conformance suite, (8) at least one real board + flight.

**The bundle problem at Tier 0**

40 drivers do not fit on the F405; enum dispatch puts every driver that enters the build into the binary. A two-tier solution:

- **Default bundles:** drivers marked `tier = 0` (the most common 6–8 IMUs, 4 baros, 3 mags, 2 GNSS protocols) go into the standard F405 binary. Most users download this, load their board TOML, and are done.
- **Custom build:** the required drivers are read from the board TOML and only those are compiled. Initially local (`cargo make firmware --board X`), a cloud build service in Phase 2.

The `tier` field in the manifest drives this selection with data; the code does not change.

### 6.7 Support levels and maintenance governance

The moment the contribution system opens, the maintenance load explodes. Levels are defined up front, and every board / driver / port file carries `support` and `maintainer` fields:

| Level | Condition | Promise |
|---|---|---|
| **Core** | Tested by the team, present on the HIL bench | Regression guarantee, blocks the release |
| **Community** | Passes conformance / trace tests, has a maintainer | Built in CI, the maintainer is notified if it breaks |
| **Experimental** | Compiles, tests missing | Distributed with a warning, does not block the release |
| **Deprecated** | 12 months unmaintained | One release of warning, then removed |

Without this, three years later you are left with dozens of board definitions nobody owns — which is exactly the source of the problem ArduPilot has today.

---

## 7. Roadmap

### Phase 0 — Foundation (0–3 months)

**Goal:** Before the first real algorithm is written, build the infrastructure that will test and replay it.

**The order is binding.** When reversed, the infrastructure is never written afterward:

1. Repository structure, license headers, SPDX policy (see Section 8).
2. CLA infrastructure and the TÜRKPATENT trademark application.
3. `core-types`: `Timestamp`, `Inputs`, `Outputs`, units.
4. The `Autopilot::step()` contract — empty skeleton.
5. Platform layer boundary; definition of the HAL traits (not code, an **interface contract**).
6. `sim/physics` + `sim/runner` — lockstep, accelerated time, `no_std`.
7. Log schema (input-complete) + `tools/logdec` + `tools/replay`.
8. Scenario format and runner; first fault injection scenarios.
9. Board definition format + `mcu/stm32f405.toml` capability table + `tools/boardlint`.
10. Driver manifest and `build.rs` enum generator skeleton.
11. All CI gates (see the table in 6.5).
12. **Only after this** is InEKF started — first on the host side, with `std`.

**Gate:** An empty firmware that builds on the F405, measured baseline flash/RAM consumption, a working size budget gate, InEKF validated in SITL, the first linted board definition.

### Phase 1 — First flight (3–9 months)

- HAL: STM32F4 port.
- Drivers: ICM-42688P, BMP280/DPS310, u-blox GNSS, SBUS/CRSF, DShot.
- InEKF core (reduced) — first in SITL, then validation with log replay.
- INDI attitude controller.
- Quadrotor vehicle plug-in.
- MAVLink 2 + QGroundControl compatibility.
- Compliance module v1: geofence (actually preventing), basic Remote ID.
- Binary logging + host-side decoder.

**Gate:** Stabilized + position hold flight on an F405 board; 20 hours of cumulative flight; under the flash budget.

### Phase 2 — Multi-vehicle and community (9–18 months)

- Rover plug-in (Ackermann + differential) — **the real test of the abstraction is here.**
- USV plug-in; wave/water current measurement model for InEKF.
- Fixed wing + VTOL transition.
- H7 port → Tier 1 profile; full InEKF; TinyMPC integration.
- Growth of board definitions through community contributions (target: 20+ boards, 3 MCU families).
- Own configurator (desktop, Tauri/Rust).
- Mission/waypoint system, failsafe matrix.
- Academic publication: "Air-land-sea autonomy with a single estimation core" — with a university collaboration.

**Gate:** Proven flight/driving/sailing in all three domains; 100+ active users; at least 5 boards added through external contributions.

### Phase 3 — Certification and commercialization (18–36 months)

- Application for and passing of the SHGM software certification tests.
- Completion of the İHATTYS integration.
- Move to Ferrocene; requirements traceability infrastructure; DO-178C DAL C "ready" level.
- Structural coverage analysis (MC/DC), static analysis, HIL test bench.
- Launch of the commercial license program.
- Reference hardware board (optional, if there is demand).

**Gate:** The first paying commercial license customer; SHGM certification.

---

## 8. License and Intellectual Property Architecture

This section is the most critical part for achieving your goal ("the license will be mine"). Technical mistakes can be fixed; license mistakes cannot.

### 8.1 Clean-start requirement

- **Not a single line can be taken from ArduPilot code.** A GPLv3 derivative leaves the copyright with them and makes dual licensing impossible.
- **Code from PX4 (BSD-3) can be taken but should not be.** If taken, the copyright of those parts is not yours and the BSD attribution obligation is carried permanently.
- Both should be read **only as reference architecture.** Write a written "clean room" policy for the team: who read which source, what they wrote — keep records.
- In third-party dependencies, accept only **MIT / Apache-2.0 / BSD**. Put an SPDX scanner in CI; if a GPL/LGPL/AGPL dependency comes in, the build should break.

### 8.2 Repositories and license layers

| Repository | License | Rationale |
|---|---|---|
| `core-firmware` | **GPLv3 + commercial** (dual license) | The main value; the subject of the commercial license |
| `hal-traits`, `mavlink-types`, `board-defs` | **Apache-2.0** | Interface layer; so that plug-in and GCS authors have no copyleft fear |
| `configurator` (GCS) | **Apache-2.0** | Priority on wide adoption |
| `sitl` / test tools | **Apache-2.0** | Ease of academic use |
| `board-configs` | **CC0 / Apache-2.0** | Making it frictionless for manufacturers to add boards |

**Why this split:** Linking a plug-in to a GPLv3 core counts as a derivative work. Keeping the interface layer permissive makes a plug-in ecosystem possible. To make this clear, add an explicit **linking exception** text to the core — ambiguity drives away the commercial customer.

### 8.3 CLA — specific to Turkish law

The load-bearing wall of dual licensing is copyright consolidation. A project without a CLA has **given every contributor a veto right.**

Things to watch for under FSEK (the Turkish Law on Intellectual and Artistic Works) in Turkey:

- **Economic rights can be transferred by written contract**; the transferred rights must be enumerated one by one (adaptation, reproduction, distribution, performance, communication to the public).
- **Moral rights cannot be transferred** — but the authority to use them can be. The CLA text must be constructed correctly on this.
- For this reason, instead of "copyright assignment", a model of **a broad, irrevocable, sublicensable, worldwide, perpetual transfer of usage rights** (similar to the Apache ICLA, plus the authority to relicense) is sounder for Turkey.
- Definitely have an intellectual property lawyer draft it. Do not copy a template.

**Implementation:** Signing is mandatory on every PR through a CLA-assistant-type bot. **From the very first PR.** Collecting retroactively is practically impossible.

### 8.4 Trademark

In practice, **the name protects you** more than your code.

- TÜRKPATENT: Class 9 (software) + Class 42 (software services).
- Then EUIPO and USPTO (via the Madrid Protocol).
- Publish a **trademark usage policy**: forks may use the code but may not use your name. This is the standard approach that ArduPilot and Betaflight also apply.

### 8.5 The anti-tivoization trap of GPLv3 — and why it is a feature

Section 6 of GPLv3 requires that **installation information** (Installation Information) be provided for software distributed with a "User Product" (consumer product): the user must be able to install modified firmware on the device.

- No problem for hobby boards — they can be flashed anyway.
- A serious burden for a closed drone sold to consumers.
- Whether industrial/B2B products count as a "User Product" is debatable — the ambiguity itself scares legal departments.

**This is not a flaw, it is the engine of the business model.** The commercial license buys exactly this ambiguity.

### 8.6 Managing contributor perception

The known cost of dual licensing: contributors feel "the owner can use the second license, I cannot, I am second class". Countermeasures:

- Transparent governance: technical roadmap decisions are open, commercial decisions are separate.
- Contributor recognition: a CONTRIBUTORS file, names in release notes.
- A commitment to channel part of the commercial revenue into a community fund (ArduPilot's proposal-based fund model is a good example).
- Whatever happens, **never change the license.** If GPLv3 was promised, it stays GPLv3.

---

## 9. Business Model

### 9.1 Revenue streams (in order of priority)

**1. Commercial license (core)**
- Customer: integrators who cannot release source, defense contractors, consumer product manufacturers.
- Pricing: annual license per product or one-time + maintenance. Typical range: $5–50 per device (by volume) or $25–150 k per project.
- This is the direct product of GPLv3.

**2. SHGM certification compliance (Turkey-specific, time-bound)**
- A mandatory need with a deadline of 31 July 2027.
- A "certified software + integration + documentation support" package.
- Retrofit need of existing fleets (agricultural spraying companies, mapping firms).

**3. Engineering services**
- Custom vehicle type integration, new MCU port, sensor driver.
- It will be the main source of cash flow in the early period. Be prepared for this.

**4. Certification package**
- DO-178C / SHGM artifacts: requirements traceability matrix, test evidence, structural coverage reports.
- A high-margin, repeatable product.

**5. Reference hardware (optional, late)**
- Low margin, high capital need. Only if demand is proven.

### 9.2 What you should not do

- **Do not start with SaaS/cloud fleet management.** It means founding a different company; it splits focus.
- **Do not enter hardware manufacturing early.** The supply chain will eat you.
- **Do not enter the defense market early.** Export control, security investigations and procurement cycles swamp a small team. Not before Phase 3.

---

## 10. Team and Resources

### Minimum core (Phase 1)

| Role | Criticality | Note |
|---|---|---|
| Embedded systems engineer (Rust) | Mandatory | HAL, drivers, timing |
| Control/estimation engineer | Mandatory | InEKF, INDI, system identification |
| Test/infrastructure engineer | High | SITL, CI, HIL — if this role is skipped, the project collapses |
| Flight test pilot | Medium | Can be part-time |

You can start with two people but **the test infrastructure role must not be skipped.** The most frequent mistake in this project is leaving test infrastructure for "later".

### Budget order of magnitude (Phase 0–2, 18 months, Turkey)

A rough estimate; not exact figures:

- Human resources: 3 people × 18 months → the dominant cost item.
- Hardware: $15–25 k (various boards, sensors, 3–4 test vehicles, HIL bench, crash spares).
- Cloud/CI: $2–5 k per year.
- Legal (CLA, trademark, license texts): $10–20 k.
- Ferrocene commercial license: in Phase 3, a separate item.

Financing options: TÜBİTAK 1507/1501, KOSGEB R&D support, TEKNOFEST-linked programs, technopark exemptions. In the early stage, financing yourself with engineering services (bootstrapping) is the most realistic path.

---

## 11. Risks and Countermeasures

| Risk | Probability | Impact | Countermeasure |
|---|---|---|---|
| Scope explosion (three domains at once) | High | Critical | Strict phase gates; Phase 2 is not started before Phase 1 ends |
| Exceeding the F405 budget | High | High | CI size gate from day one; violation = PR rejection |
| Not finding Rust developers | Medium | High | University collaboration; excellent documentation; a small pool of "good first issues" |
| Being perceived as no different from ArduPilot/PX4 | Medium | High | InEKF + MPC on the F405 + unified target — a demo that can show all three at once |
| Copyright contamination (code leakage) | Low | Critical | Clean room policy + SPDX CI scan + contributor declaration |
| CLA being set up late | Medium | Critical | In Phase 0, before the first PR |
| SHGM certification criteria being heavier than expected | Medium | High | Early contact with SHGM; commenting on the draft process; keeping the compliance module isolated |
| A NexusFlight-like rival getting ahead | Medium | Medium | They are hobby/FPV focused; differentiate on autonomy + multiple domains + certification |
| Community reaction to dual licensing | Medium | Medium | Transparent governance, permissive interface layer, revenue sharing commitment |
| Accident / loss of life or property | Low | Critical | Insurance, controlled test site, conservative failsafe defaults |
| Embassy breaking release change (pre-1.0) | High | Medium | Pin to a git revision + commit `Cargo.lock`; upgrade is a planned work item, never automatic |
| Async executor preventing WCET analysis | Medium | High | Control loop outside the executor (6.1); switch to RTIC if measurement is insufficient at the end of Phase 1 |
| TinyMPC's C origin creating an extra evidence burden in certification | Medium | Medium | Porting the ADMM core to Rust before Phase 3 is a planned work item |
| Time/hardware/global-state dependency leaking into the core | High | Critical | The three rules in 6.4 are enforced in CI; not a recommendation, a build gate |
| SITL and flight behavior diverging | Medium | Critical | Single `step()` contract; input-complete log + golden replay |
| Board definitions leaking into code changes | High | Medium | `boardlint` on every PR; a board requiring code is split into a separate work item |
| Accumulation of unmaintained boards/drivers | High | Medium | Support levels + `maintainer` field + 12-month deprecation rule |
| Driver bloat in the Tier 0 binary | Medium | High | Default bundle through the `tier` field; custom build path via cloud build in Phase 2 |

---

## 12. The First 90 Days — A Concrete Action List

**Week 1–2**
- [ ] Meeting with an intellectual property lawyer: CLA model (FSEK-compliant), dual license structure, commercial license template.
- [ ] Choosing the trademark name and a preliminary TÜRKPATENT search.
- [ ] Writing the clean room policy and having the team sign it.

**Week 3–4**
- [ ] Setting up the repository structure, license headers, SPDX policy.
- [ ] Putting the CLA bot into operation.
- [ ] Writing the `hal-traits` interface contract (not code, signatures and documentation).
- [ ] **Defining the platform layer boundary:** the `Timestamp`, `Scheduler`, `Bus` types the core will use — independent of Embassy types.
- [ ] **Ferrocene ↔ Embassy compatibility check:** are the language features Embassy needs available in the qualified Ferrocene release? (Not in Phase 3, now.)

**Week 5–8**
- [ ] Writing `core-types` and the `Autopilot::step()` contract (empty skeleton).
- [ ] `sim/physics` + `sim/runner`: rigid body + IMU/GNSS/baro models, lockstep, accelerated time.
- [ ] **Input-complete log schema** + `tools/logdec` + `tools/replay`.
- [ ] Scenario format and runner; first fault injection scenarios.
- [ ] Writing the static message bus and testing it on the host.

**Week 9–10 (extra)**
- [ ] Board definition format, `mcu/stm32f405.toml` capability table, `tools/boardlint`.
- [ ] Driver manifest and `build.rs` enum generator skeleton.
- [ ] Writing InEKF **first on the host side** (with std) and validating it in SITL — the core's RTOS-independence is tested here.

**Week 9–12**
- [ ] Start of the STM32F405 HAL port (clock, GPIO, UART, SPI, timer).
- [ ] CI: matrix build + F405 size budget gate + no-alloc verification.
- [ ] Running the empty firmware on the F405 and measuring baseline consumption.
- [ ] First contact with SHGM: a request for information on the scope of the software certification tests.

**Day 90 gate:** A skeleton running on the F405, a measured budget, a validated InEKF (in simulation), a signed CLA infrastructure, a filed trademark.

---

## 13. Sources

**Market**
- Research and Markets — Drone Flight Controller System Market Report 2026
- Drone Intelligence — Drone Autopilot Market 2026 Forecast
- Straits Research / Business Research Insights — USV Market 2026–2035

**Regulation**
- SHGM — Unmanned Aircraft Systems Instruction (SHT-İHA), July 2026
  `https://web.shgm.gov.tr/tr/genel-duyurular/7645-insansiz-hava-araci-sistemleri-talimati-sht-iha-yayimlanmistir`
- FAA Docket FAA-2025-1908 — Part 108 NPRM
- EU Regulation 2021/821 — Dual-use, General Software Note

**Scientific**
- Barrau & Bonnabel — Invariant Extended Kalman Filter (basic theory)
- "Semi-Aerodynamic Model Aided Invariant Kalman Filtering for UAV Full-State Estimation", arXiv:2310.01844
- "Invariant Extended Kalman Filter for Autonomous Surface Vessels with Partial Orientation Measurements", arXiv:2506.10850
- Smeur, Chu, de Croon — Adaptive INDI for Attitude Control of MAVs, JGCD
- "Cascaded INDI Control for MAV Disturbance Rejection", arXiv:1701.07254
- Chinese Journal of Aeronautics, November 2025 — INDI Survey Part I & II
- Nguyen, Schoedel, Manchester et al. — TinyMPC, arXiv:2310.16985 (ICRA 2024 Best Paper)
- Mahajan et al. — Conic-TinyMPC, ICRA 2026
- Kaufmann et al. — Champion-level drone racing using deep RL, Nature 2023
- SkyDreamer, arXiv:2510.14783

**Tools**
- Ferrocene — `https://ferrocene.dev/` (TÜV SÜD qualified Rust, DO-178C DAL C support)
- TinyMPC — `https://tinympc.org/` (MIT)
- Betaflight Unified Targets — `https://github.com/betaflight/unified-targets`
