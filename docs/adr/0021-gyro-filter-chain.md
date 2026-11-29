<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0021: The gyro filter chain

**Status:** Accepted (2026-11-18); stage 1 implemented. Amended by ADR-0030 (2026-11-19): decision 2 (the chain also on INDI's torque branch) has gone with INDI; the rate loop's D term has its own low-pass `GYRO_DLPF_HZ` (PX4 `IMU_DGYRO_CUTOFF`, 30 Hz).

## Context

The attitude loop had one fixed filter: a second-order low-pass at 30 Hz
on the gyro, and the same filter on the torque estimate that INDI's
increment is compared with (`core_control::AttitudeController`). 30 Hz
was chosen for the 2 kg reference vehicle and never justified for another
airframe. A 5-inch quad has its motor and frame noise at 100 Hz and
above and wants its control bandwidth higher; a fixed wing wants a lower
cutoff and has no motor-speed noise line worth chasing.

How others do it, at the same 1 kHz class of loop:

- **INAV:** an anti-alias low-pass (hardware, then `gyro_anti_aliasing_lpf_hz`),
  a main low-pass (`gyro_main_lpf_hz`, default 60 Hz on multirotors, 25 Hz
  class values on planes), a dynamic notch that follows the strongest
  peaks of a gyro spectrum, and an RPM filter (notches at the motor
  speeds reported by bidirectional DShot).
- **Betaflight:** the same stages with higher cutoffs (8 kHz loop).
- **PX4:** `IMU_GYRO_CUTOFF` (default 40 Hz), optional dynamic notches
  from ESC RPM or an FFT.
- **INDI (Smeur 2016):** whatever filters the gyro must also filter the
  actuator signal the increment is compared with, or the two are of
  different age and the increment is wrong.

The owner chose INAV's chain (2026-11-17), one chain for every vehicle
with per-vehicle defaults.

## Decision

1. **One chain, in this order:** anti-alias (the sensor's own filter,
   set by the driver) → main low-pass → dynamic notch → RPM notches.
   Stages that are off cost nothing.
2. **Every stage in the chain also runs on INDI's torque-estimate
   branch**, with the same coefficients, so the increment always compares
   signals of the same age.
3. **Defaults per vehicle class, values as parameters.** Multirotor: main
   low-pass 60 Hz (useful range 60..110). Fixed wing: 20..25 Hz, notch
   and RPM stages off. The cutoff is not derived from `VEH_PROP_IN`.
4. **Stages:**
   - **Stage 1 (done):** the main low-pass cutoff is the parameter
     `GYRO_LPF_HZ` (10..200 Hz, default 60, read at boot; PX4's 40 since
     2026-11-24, DL69).
   - **Stage 2:** dynamic notch from a gyro spectrum computed outside the
     control interrupt; needs flight logs to tune and judge (roadmap C8).
   - **Stage 3 (done, DL-new):** RPM notches; needs bidirectional DShot
     (roadmap B11), which also gives INDI its actuator feedback (ADR-0020
     stage d). `GYRO_RPM_EN` (default 0), `GYRO_RPM_HMC`, `GYRO_RPM_MIN`;
     `core_control::rpm_notch`. Not yet on INDI's branch (there is no
     INDI yet).

## What stage 1 was measured against

Simulation only (`sim/runner/src/tests_airframe.rs`, `airframe_table`):
with the matched model and the rotor term of ADR-0020, the 5-inch and
the 2 kg reference hover calmly and step cleanly at every cutoff from 20
to 110 Hz (rate rms 0.11..0.17 deg/s, yaw step 77..88 ms to 63 %,
overshoot under 1 %). The simulated sensors have white noise only, no
motor or frame vibration, so the simulation shows that 60 Hz is safe for
the loop, not that it is the best cutoff. That needs gyro spectra from
the board (`logdec --gyro-spectrum`) and a flight.

## Alternatives

- **Keep 30 Hz fixed:** simplest, but 30 Hz of second-order lag is most
  of the phase the rate loop loses on a small quad, and other vehicles
  cannot change it.
- **Derive the cutoff from the propeller size** (Betaflight's preset
  idea): one parameter fewer, but the right cutoff depends on the frame
  and the motors too; a default plus a parameter is what INAV and PX4 do.
- **PX4's 40 Hz default:** between the two; the owner chose INAV's.

## Consequences

- One more parameter (69). A cutoff that is too high passes motor noise
  into the motors (heat); too low costs phase. The book says so.
- The cutoff is read at boot: the filter state is not rebuilt in flight.
