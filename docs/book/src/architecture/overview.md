# Layers and the core contract

## Layers (plan §5.1)

```text
+--------------------------------------------------------+
|  Mission / navigation (3D air, 2D land/sea abstract)   |  core-mission
+--------------------------------------------------------+
|  Control: INDI | TinyMPC | safety filter                |  core-control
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

- `Inputs`: sensor samples (IMU, baro, GNSS, mag), RC, commands,
  parameter changes, mission upload, Remote ID transmitter health.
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
crates/   core-* (no_std, no HAL)  bus params log board hal drivers mavlink
          platform-embassy platform-host platform-hil  firmware
sim/      physics vehicles sensors (Apache)  runner simlink
tools/    boardlint fwstamp hotpath logdec logget msp-bench paramgen replay sizecheck ci/
boards/   board TOML files        mcu/  MCU capability tables
scenarios/regression              docs/  adr/ plan/ book/
```

Every crate and its license: [Crates](../reference/crates.md).
