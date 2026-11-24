<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0029: Level take-off: how established flight controllers do it

**Status:** Accepted (2026-11-19) as a study. Its first design (a bounded
INDI disturbance share released by the motors' share of the weight) was
withdrawn the same day when the owner moved the rate loop to PX4's
(ADR-0030); the findings below and the simulation error plant stay.

## Context

The Crazyflie's first hops (work-packages, "Bench notes (2026-11-19)")
lifted between 60 and 65 % of the motor range, leaned and slid forward,
and turned about 30 degrees in yaw at 0.3..0.5 rad/s every hop. All the
usual error sources were present at once: motors a few percent apart, a
centre of gravity off the middle, a floor not level, feet that stick or
slide, an attitude estimate with an offset (uncalibrated accelerometer,
0.3 degrees), heavy vibration (accelerometer standard deviation up to
18 m/s², gyro up to 4 rad/s at 500 Hz), slow brushed motors, and no
knowledge of the moment the vehicle leaves the ground (the barometer reads
a metre low under the propellers). The hop flew INDI's proportional part
only (ADR-0024 6.7), because INDI winds up against the ground.

## What each project does at take-off

Read 2026-11-19 (clean-room log); behaviour and numbers only.

| Project | Integrators on the ground and at take-off | "Landed" / "taking off" | Ramp, idle, airmode | Yaw | Trim and small vehicles |
|---|---|---|---|---|---|
| **PX4** | Rate integrator frozen (not reset) while landed or maybe landed, reset at disarm; limit 0.3 of the torque range (`MC_*_INT_LIM`); gain reduced for large errors (`1 − (e/400°/s)²`); anti-windup on the allocator's saturation sign | Land detector: ground contact (low thrust, no vertical motion), maybe landed (thrust at most 10 % of the way from minimum to hover; manual: `MPC_MANTHR_MIN` + 0.01), landed (maybe landed held); so "not landed" as soon as the thrust rises above that | Take-off: spool-up (`COM_SPOOLUP_TIME` 1 s), then a 3 s ramp (`MPC_TKO_RAMP_T`) of the climb set point from `−g/K_vp` (no thrust) to the take-off speed; the vertical integrator reset before the ramp; airmode `MC_AIRMODE` 0 by default | Heading set point reset while landed / thrust low | Hover thrust learned by a one-state EKF in the air (above 1 m), within ±0.2 of `MPC_THR_HOVER`; the Crazyflie airframe (4901) sets rate P 0.07, D 0.002, gyro cut-off 100 Hz, D cut-off 70 Hz, airmode 1, hover 0.7 |
| **ArduPilot** | Rate I-terms relaxed to zero while landed (time constant 0.16 s: 5 % in 0.5 s) and reset every step of an auto take-off until the vehicle is flying; landed gain reduction (`ATC_LAND_*_MULT`) | Auto take-off counts as flying once the throttle reaches min(`TKOFF_THR_MAX`, 0.9), the climb acceleration half its limit, or the climb 10 % of the maximum climb speed; landed needs the motors at their lower limit for 1 s ("maybe landed" after 0.2 s) | Throttle slews up over `TKOFF_SLEW_TIME` 2 s; spool-up `MOT_SPOOL_TIME` 0.5 s; while landed the mixer gives throttle priority over attitude (`ATC_THR_MIX_MIN` 0.1) | Yaw target and rate reset while landed or idling; a yaw-imbalance warning watches the yaw I-term in flight | Trim saved from a hover (`AHRS_TRIM_*`); `MOT_THST_EXPO` 0.65 thrust linearisation |
| **Betaflight** | I-term reset at low throttle; with airmode PID and I-term off after arming until the throttle has once passed 25 % (`airmode_start_throttle_percent`, latched); I limit 80 % of the PID sum limit (500 roll/pitch, 400 yaw of 1000); launch control resets I at its trigger; iterm relax (setpoint-based, 15 Hz) | None: throttle is the evidence | Brushed idle 7 % of the range; dynamic idle and `thrust_linear` for small quads | Yaw I-term has its own limit | In-flight accelerometer trim |
| **INAV** | Error accumulators reset while the throttle is low and airmode not active (threshold 1150 µs); I-term limited to 33 % of the PID range (its setting's text names "saturation before take-off") | Landing detector from vertical speed and a g-bump | Altitude hold starts its take-off from the lowest climb rate with the throttle integrator preset | — | — |

Common to all: **no integrator acts while the vehicle is known to be
standing**; the release comes from thrust or throttle evidence; the
integrator stays bounded (0.3..0.8 of the authority) afterwards. None of
them has a model of the vehicle in the rate loop (Paparazzi's INDI does,
ADR-0020).

## What Oxipilot had (before this ADR)

- Stabilize and AltHold gave **no moment** while landed (`hold_idle` reset
  INDI every step), then full INDI the moment `landed` turned false (at 90 %
  of the model's hover thrust with a manual throttle, at once in an AltHold
  take-off).
- The hop ran INDI's proportional part only, all the way.
- The allocation mixed in thrust (newtons) with the model's motor curve;
  airmode 1 (thrust moves for roll and pitch).

## Findings in simulation (the error plant of this ADR)

`sim/runner/src/tests_takeoff.rs` puts the bench's errors into the nano
plant: motors 1.03 / 0.97 / 0.98 / 1.02, the centre of gravity 2 mm back
and 1 mm left, the floor 1.0 / −0.7 degrees, an accelerometer offset
0.05 / −0.04 m/s², gyro noise 0.2 rad/s and accelerometer noise 5 m/s² per
sample after arming, a yaw moment of 5e-4 m per newton of thrust, motors at
50 ms against the model's 30, and a floor with viscous yaw friction (2e-4
N·m·s). New plant hooks: `QuadParams::cg_offset_m`,
`yaw_torque_per_thrust_m`, `spin_reversed`; `SimConfig::floor_tilt_rad`;
`ImuConfig::accel_offset_mps2`; the scenario table `[scenario.plant]` and
the checks `max_drift_m`, `max_yaw_change_deg`.

**What the plant cannot show:** its ground is rigid. A vehicle on the
ground does not turn in roll or pitch, does not pivot on a foot and does
not slide; it is free the step its thrust exceeds its weight, so a centre
of gravity offset arrives as a step at lift-off instead of a growing lean.
Sensor noise is white (no vibration rectification, no frame resonance),
motors are first-order with a quadratic thrust curve (not a brushed
motor's), and there is no ground effect.

Each error alone, the INDI hop (ceiling 0.72, 0.5 s hold), first second
in the air:

| Error | Tilt | Slide | Yaw |
|---|---|---|---|
| centre of gravity 2.2 mm | 13.7 deg | 0.80 m | 0.7 deg |
| motor mismatch | 5.1 deg | 0.36 m | 0.1 deg |
| floor tilt | 1.4 deg | 0.09 m | 0 |
| accelerometer offset | 0.3 deg | 0.01 m | 0 |
| noise | 1.3 deg | 0.05 m | 0.3 deg |
| yaw moment, floor turns | 0.6 deg | 0.02 m | 29.6 deg |
| slow motors | 0.3 deg | 0.01 m | 0 |

So the forward slide and the lean come from the **steady moment** (centre
of gravity, motor mismatch) against a law without integral action; the
30-degree yaw from a steady yaw moment the proportional yaw loop does not
cancel. The attitude offset and the motor lag hardly matter.

## Decision

Superseded the same day by ADR-0030: the rate loop is PX4's, and so is
the take-off handling (the integrator frozen while maybe landed, PX4's
take-off ramp, PX4's hover thrust estimator). The numbers it gives on the
same error plant are in ADR-0030.

The withdrawn first design, for the record: INDI with its disturbance
share (`τ_INDI − τ_P`) bounded per axis by `share × 0.3 × hover
authority`, the share released by the motors' share of the weight (none at
or below 90 % of hover for roll and pitch, from 50 % for yaw), falling
only on evidence of the ground (landed, or the accelerometer saying the
ground carries more than 30 % of the weight). In the error plant it gave
the hop 4.7 degrees and 0.07 m (from 18 and 0.75) and 3.4 degrees of yaw
(from 28). It depended on the vehicle model's weight, which is why it went
with INDI.

## Consequences

- The error plant and its scenarios stay as regression tests
  (`scenarios/gcs/thrust_hop_bench_errors.toml`,
  `commanded_takeoff_bench_errors.toml`).
- A pivot-and-slide ground model would show the light phase the bench
  sees (the vehicle tipping on its feet before it leaves); not built.
