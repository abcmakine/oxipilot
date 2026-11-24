<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0012: Estimator rate split - fast state, slower covariance and fusion

**Status:** Accepted (2026-11-13), implemented in F15e
**See also:** ADR-0041 (Accepted 2026-11-24, DL78) replaces this split with EKF2's: the filter at 100 Hz on a delayed horizon, an output predictor every IMU sample, still inside the step.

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
3. **Fusion is not delayed, and never shares a step with a prediction**
   (revised 2026-11-13 after on-board measurement): a fusion uses the
   covariance as last predicted, at most k samples old (Phi is close to I
   over 4 ms, Q tiny); a step that fuses postpones the pending prediction
   to the next step (bounded at 2k samples). First version predicted
   before every fusion, which made every baro step pay ~225 us extra.
4. **One fusion source a step** (added 2026-11-16 after the first battery
   session overran): measurements wait in the estimator and are fused
   round-robin, one source (at most three scalars) per step: GNSS
   position, GNSS velocity, barometer, magnetometer, pseudo-measurements,
   pseudo fixed position. A newer sample replaces a waiting one. When the
   prediction has waited 2k samples it goes first and the sources wait a
   step. A fusion is therefore a few milliseconds late at most; at 30 m/s
   that is a decimetre, well under every measurement's noise. The list is
   open: airspeed, sideslip or optical flow for other vehicle classes are
   further entries, and the worst step stays the cost of one source.
5. `k` is a constant of the build's estimator configuration, so replay
   with the same build stays bit-exact.

## Consequences
Measured on the GEPRC F405 (IMU only, 1 kHz): typical step 405 -> 181 us;
steps with a covariance prediction stay ~408 us; the worst case is
unchanged at ~790 us. Host: estimator update 4.9 -> 1.3 us.
- On-board bench at boot (`crates/firmware/src/bench.rs`, DWT): estimator
  IMU-only 104 us average / 428 us max, with baro 371 / 536 us; the cost
  of a baro step was the forced prediction, not the scalar fusion.
- After the revision (60 s on the board, IMU + 32 Hz baro): worst step
  with baro 837 -> 697 us, without baro 800 -> 584 us, 0 overruns.
- 2026-11-16, with a battery, RC, VTX and armed: 7 overruns, worst step
  1080 us. Measured on the board: one scalar fusion cost ~125 us, the
  covariance prediction 226 us; a barometer sample and the 100 ms
  pseudo-measurements (3 scalars on the ground, 4 in the air) can share a
  step. The flash accelerator was off (embassy-stm32 sets only the wait
  states); with it on a scalar costs ~90 us, the prediction 155 us and the
  worst step on the desk fell from 804 to 558 us. With one source a step
  (point 4) it is 483 us, with or without a barometer sample; the cost
  left is three scalars (zero velocity, ~265 us) plus the rest of the
  step. All SITL scenarios and the JSBSim flight pass unchanged.
- 2026-11-17: the accelerator was off for a day, because with it on the
  ESCs rejected the bit-banged DShot frames. The cause was the DShot duty
  ratio, not the accelerator (`docs/work-packages.md`); with Betaflight's
  7/20 and 14/20 it is on again. Armed with a battery and motors
  spinning, one source a step: worst step 603 us, typical ~205 us, 0
  overruns (with the accelerator off it was 840 us).
- How others do it (read 2026-11-16, logged in the clean-room file):
  PX4 runs EKF2 at 100 Hz in its own work queue below the rate
  controller's, so the filter is interrupted, not scheduled; ArduPilot's
  EKF3 targets 12 ms, and at fast loop rates delays the other fusions by
  a frame when the magnetometer was fused; INAV and Betaflight carry no
  covariance. Point 4 is ArduPilot's way. PX4's way (the filter outside
  the control interrupt) stays the alternative if the margin is not
  enough; it would touch ADR-0002 and bit-exact replay.
- Covariance diagonal within 5 % of the per-sample filter after a 10 s
  accelerating turn (test `covariance_every_fourth_sample_matches_every_sample`);
  all SITL flights unchanged.

## Alternatives
- Keep 1 kHz everywhere and optimise further: margins stay thin.
- Lower the whole loop to 500 Hz: INDI loses bandwidth.
