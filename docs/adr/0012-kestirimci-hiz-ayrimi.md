<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0012: Estimator rate split - fast state, slower covariance and fusion

**Status:** Proposed (2026-11-12)

## Context
The InEKF propagates its 15x15 covariance on every IMU sample (1 kHz). On
the GEPRC F405 a control step takes 403 us typical, 789 us worst with the
IMU alone, after a block-sparse rewrite of the covariance prediction (was
632/869 us). Barometer, GNSS, magnetometer and RC still have to fit.

Other autopilots do not run the full filter at the IMU rate: PX4's EKF2
runs at about 100 Hz on accumulated delta angles/velocities; ArduPilot's
main loop on F405 runs at 400 Hz. Fast rate control uses the gyro directly.

## Decision (proposed)
1. **1 kHz (every IMU sample):** nominal state propagation (`nav::propagate`)
   and the control chain (attitude P, INDI, allocation) - cheap and needed
   for rate control.
2. **Every k samples (k = 4 or 5, i.e. 200-250 Hz):** covariance prediction
   with the transition over the accumulated interval, process noise for
   that interval, and measurement fusion (baro, GNSS, mag, pseudo).
3. `k` is a start-up configuration value (logged in the header), so replay
   stays bit-exact.

## Consequences
- Roughly halves the step's typical cost and its worst case; leaves room for
  sensors on Tier 0.
- Covariance is first-order accurate over the longer interval; tests must
  show the SITL flights and the Jacobian checks unchanged within tolerance.
- Fusion latency up to k ms; acceptable for baro/GNSS (tens of ms delayed).

## Alternatives
- Keep 1 kHz everywhere and optimise further: margins stay thin.
- Lower the whole loop to 500 Hz: INDI loses bandwidth.
