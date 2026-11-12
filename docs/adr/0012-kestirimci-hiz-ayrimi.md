<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0012: Estimator rate split - fast state, slower covariance and fusion

**Status:** Accepted (2026-11-13), implemented in F15e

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
2. **Every k samples (`EstimatorConfig::cov_every_n_imu`, k = 4, 250 Hz):**
   covariance prediction with the transition over the accumulated interval,
   linearised at the state at its start (the right-invariant transition
   depends on the state, not on the IMU readings), and process noise for
   that interval.
3. **Fusion is not delayed:** before any measurement (mag, baro, GNSS,
   pseudo) or a gyro-saturation inflation the pending covariance interval
   is predicted first, so a fusion always sees an up-to-date covariance.
4. `k` is a constant of the build's estimator configuration, so replay
   with the same build stays bit-exact.

## Consequences
Measured on the GEPRC F405 (IMU only, 1 kHz): typical step 405 -> 181 us;
steps with a covariance prediction stay ~408 us; the worst case is
unchanged at ~790 us. Host: estimator update 4.9 -> 1.3 us.
- The typical budget is freed for sensors; the **worst case is set by the
  100 ms pseudo-measurement fusion** (numeric Jacobians) plus a covariance
  prediction, not by the prediction alone. Next lever: analytic rows for
  the pseudo updates, or spreading them off prediction steps.
- Covariance diagonal within 5 % of the per-sample filter after a 10 s
  accelerating turn (test `covariance_every_fourth_sample_matches_every_sample`);
  all SITL flights unchanged.

## Alternatives
- Keep 1 kHz everywhere and optimise further: margins stay thin.
- Lower the whole loop to 500 Hz: INDI loses bandwidth.
