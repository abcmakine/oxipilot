# Layers and the core contract

![Layers and the dependency rule](../diagrams/layers.svg)

The picture shows who may depend on whom, as the `Cargo.toml` files have
it today. The core crates (`core-*`, with `oxi-params`) sit in the middle
and depend on nothing outside themselves; `core-autopilot` joins them
behind `Autopilot::step`. Three things run the core: the firmware, which
is the only place where the core meets the platform; `sim-runner`; and
the host tools. The platform side (`platform-embassy`, `oxi-drivers`,
`oxi-bus`, `oxi-log`, `oxi-report`, `oxi-osd`) uses `core-types` and the
interfaces below it. One direction is forbidden and checked by the
`deps` gate: a core crate reaching `oxi-hal`, a `platform-*` crate
or Embassy (ADR-0003). Until ADR-0040 a licence rule also kept the
interface crates off the core; that is why the HAL counts time in `u64`
microseconds instead of the core's `Timestamp` (ADR-0010). The ground
station is another repository and speaks MAVLink 2 only (ADR-0011).

*Text version:* OxiDeck -> MAVLink 2 -> {firmware, sim-runner}.
{firmware, sim-runner, replay/logdec/msp-bench/paramgen} -> core.
firmware -> platform side -> {core-types, oxi-hal, oxi-board, oxi-mavlink,
...}. sim-runner -> sim-physics, sim-sensors, sim-vehicles, oxi-simlink.
Forbidden: core -> oxi-hal, platform-*, embassy-*.

## Layers (plan §5.1)

The plan's layer picture, with the crate that holds each layer today:

```text
+--------------------------------------------------------+
|  Mission / navigation (3D air, 2D land/sea abstract)   |  core-mission
+--------------------------------------------------------+
|  Control: attitude P + rate PID (TinyMPC, safety        |  core-control
|  filter: planned)                                       |
+--------------------------------------------------------+
|  Allocation + vehicle plug-in  (the ONLY vehicle-       |  core-allocation,
|  specific place)                                        |  core-vehicle
+--------------------------------------------------------+
|  Estimation: InEKF core + measurement models            |  core-estimator
+--------------------------------------------------------+
|  Compliance: geofence, Remote ID, traffic management    |  core-compliance
|  (isolated, verified on its own)                        |
+--------------------------------------------------------+
|  Static message bus (resolved at compile time)          |  oxi-bus
+--------------------------------------------------------+
|  Drivers (IMU, GNSS, baro, mag, ESC, RC, telemetry)     |  oxi-drivers
+--------------------------------------------------------+
|  HAL - narrow surface, traits only                      |  oxi-hal
+--------------------------------------------------------+
|  MCU / board definition (runtime configuration)         |  oxi-board, platform-*
+--------------------------------------------------------+
```

Dependencies point **downwards only**; an upper layer never knows the
concrete type of a lower one. `core-autopilot` joins the core layers
behind one entry point; `crates/firmware` is the only place that joins
the core to a platform.

## The core contract (plan §6.4)

```rust
impl Autopilot {
    pub fn new(config: Config) -> Self;
    pub fn step(&mut self, t: Timestamp, input: &Inputs) -> Outputs;
}
```

- `Inputs`: sensor samples (IMU, magnetometer, baro, GNSS, airspeed,
  range, battery, ESC rpm), RC, commands, parameter changes, mission
  upload, Remote ID transmitter health, and three platform flags (motor
  outputs held, system overloaded, a ground-station heartbeat in this
  step).
- `Outputs`: actuator commands, estimated state, mode, compliance
  decision, events.
- `Config`: what is fixed for one run - loop rate, RNG seed, vehicle,
  compliance configuration, start-up parameters, reset cause, board motor
  outputs, platform fault. It is
  written in the log header, so a replay rebuilds the same core.

No side effects, no I/O, no sleeping, no allocation. SITL, HIL and real
flight run **the same code**; only who calls `step` and who fills
`Inputs` changes.

**Sensors are abstracted at measurement level.** Drivers are generic over
the bus, but the core consumes `ImuSample`, never an SPI bus:

```text
Flight: SPI -> ICM-42688-P driver -> ImuSample -> core
SITL:   physics model             -> ImuSample -> core
HIL:    UART from the host        -> ImuSample -> core (on the real MCU)
```

## The three rules that keep it this way

They are made impossible to break, not recommended (enforced by CI, see
[Binding rules](../contributing/rules.md)):

1. **The core cannot see the HAL** - no `oxi-hal`, `platform-*` or
   `embassy-*` in any `core-*` dependency tree (ADR-0003).
2. **Time is an argument** - no clock reads in the core.
3. **No global mutable state** - two autopilots can run side by side in
   one process.

## Workspace layout

```text
crates/   core-* (no_std, no HAL)  params
          bus log drivers report osd                    (platform side)
          hal board mavlink plain plain-derive crtp esc (interfaces)
          platform-embassy platform-host platform-hil  firmware (+ tasks.toml)
sim/      physics vehicles sensors simlink  runner jsbsim/
tools/    boardlint fwstamp hotpath logdec logget msp-bench paramgen replay sizecheck ci/
boards/   geprc-f405-hd crazyflie-2-1 example-f405     mcu/  stm32f405
scenarios/regression battery gcs  docs/  adr/ plan/ book/ roadmap work-packages
```

Every crate and its license: [Crates](../reference/crates.md).

Inside `core-autopilot` the `Autopilot` methods are split by topic
(DL-new): the vehicle-independent part (modes and their dispatch,
arming, RC, failsafe, mission, commands) at the crate root, the
multirotor-only part (flight paths on a thrust vector, landed
detection, take-off and the thrust hop, the guards, the hover
estimate) in `src/multirotor/`. A new vehicle class (ADR-0046) gets its
own folder beside `multirotor/`; `lib.rs` keeps the types and `step`.
