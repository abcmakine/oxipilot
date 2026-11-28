# ADR-0010: HAL surface — standard traits are reused, time is `u64` µs

**Status:** Accepted. Note (2026-11-26): the licence direction named in the context as the second constraint (ADR-0004) went with ADR-0040 (the whole repository is BSD-3-Clause, 2026-11-24). The decision stands without it: the HAL does not depend on `core-types`, and time in the HAL is `u64` µs.
**Date:** 2026-09-25

## Context
The cost of porting a new MCU is directly proportional to the width of the
HAL surface; the plan's target is at most 8 traits / ~40 functions (plan
§5.2). In the Rust embedded ecosystem, most of this surface is standardized
by `embedded-hal` 1.0 and `embedded-io`, and the STM32 HALs already
implement these traits.

The second constraint is license direction: `oxi-hal` is Apache-2.0
(ADR-0004), while the core types (`core-types`) are GPL. If the Apache layer
depended on a GPL crate, the interface layer would in effect be bound to
copyleft.

## Decision
1. **Where a standard equivalent exists, the `embedded-hal` 1.0 /
   `embedded-io` 0.6 traits are re-exported as they are:** GPIO, SPI
   (`SpiDevice`), I2C, serial byte stream. We do not write our own
   equivalents.
2. **Only the surface with no standard equivalent is defined in this
   crate:** `Clock`, `SerialConfig`, `PwmOut` (including DShot), `Storage`
   (regioned, NOR semantics), `Rng`, `UniqueId`.
3. **`oxi-hal` cannot depend on a GPL crate.** Time is given as `u64`
   microseconds instead of `core-types::Timestamp`; the conversion to
   `Timestamp` is done in the platform layer.
4. The plan's "SpiBus" name corresponds to `embedded-hal`'s `SpiDevice`
   (including CS management). `embedded-hal::SpiBus` (the raw bus without CS)
   is used only in the platform layer that manages the shared bus.
5. ADC and CAN are optional features (`adc`, `can`). USB is left to Phase 2.
   `embedded-can` was evaluated, but its `nb`-based API does not match
   DroneCAN stacks; the CAN surface will be revisited when a DroneCAN stack
   is chosen.

## Consequences
- The mandatory surface is ~25 functions (~36 with defaults); below the
  target.
- A ready-made STM32 HAL provides GPIO/SPI/I2C/UART for free; the port work
  comes down to the clock, motor output, storage and identity.
- **Safety rule in the trait contract:** DShot 1..=47 are ESC commands
  (including rotation direction) and `PwmOut::write_raw` must reject them; a
  write that contains an invalid value changes no channel. The shared
  validation lives in one place, `pwm::validate_raw`.
- **Cost:** two external dependencies (`embedded-hal`, `embedded-io`; both
  MIT/Apache-2.0). `embedded-io` is pre-1.0; it is pinned with `Cargo.lock`,
  and upgrading is a planned work item.
- CI (A10) enforces this direction: no `core-*` → `oxi-hal` dependency; no
  `oxi-hal` → GPL dependency.

## Update (2026-11-21, HL1): a sensor's limits travel with its sample

The core sees measurements, not buses (`core-types::sensor`), so a
property of the sensor that changes what a sample means is carried in the
sample, set by the driver, not configured into the core:

- `ImuSample::gyro_clipped`: at least one gyro axis read its full scale.
  Each 16-bit IMU driver sets it from the raw count (99.9 % of the
  converter's limit or beyond, `oxi_drivers::imu::clipped`; PX4's
  driver library flags clipping per sample the same way, from the range
  its driver set). The driver is the only place that knows the range it
  configured. A clipped axis reads the full scale and never more (a
  ±2000 °/s part tops out at 1999.94 °/s), so a threshold on the converted
  value, which the estimator used before (35 rad/s), cannot see it, and a
  threshold that would see it has to assume the range.
- Why per sample and not a range in `EstimatorConfig` filled at boot from
  `ImuCaps`: the flag is exact (the raw count, not a converted value
  compared with a nominal range), survives the board rotation applied
  after the driver (it is "any axis"), reaches the log and so the replay
  without another header field, and needs no platform code to copy a
  driver property into the core. `ImuCaps::gyro_range_rps` stays for the
  platform's own use.
- Cost: one byte per IMU sample in the log (schema 25); every place that
  builds an `ImuSample` names the field. The simulator's IMU has no range
  and never clips; `msp-bench` gets Betaflight's converted values and
  sets it false.
- What remains in the core is a plausibility bound beyond any gyro's range
  (`GYRO_PLAUSIBLE_RPS`, ±4000 °/s): a bus or scale error, not a clip.
- HL2 (ADR-0036): `ImuSample::accel_clipped`, the same for the
  accelerometer, by the same rule (the driver function is
  `oxi_drivers::imu::clipped` for both since). Log schema 26: a second
  byte in a `STEP` record's IMU sample, and one flags byte in a `BLOCK`
  record's IMU item, which until 25 carried neither flag.

## Alternatives and why they were rejected
- **Defining the whole surface ourselves:** gives full control, but every
  port would have to write adapters to wrap a ready-made HAL; this raises the
  port cost.
- **Using `embassy-*` traits directly:** binds the HAL to a single runtime;
  contradicts ADR-0003's core/platform separation and the RTIC fallback plan.
