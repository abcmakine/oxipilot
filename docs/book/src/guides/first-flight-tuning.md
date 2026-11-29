# First flight and tuning

Oxipilot flies PX4's multicopter control (ADR-0030) with PX4's base
values. They fly a 450..500 mm, 2 kg class quad as they come; a vehicle of
another class may need a few parameters changed. This page is organised by
what you see. Nothing here asks for the vehicle's mass, arm or motors.

## Order for a new vehicle

1. **Board file and frame.** `FRAME_TYPE`; a vehicle built as a product
   (the Crazyflie) has its motor order and spin in its board file
   ([Board definition](../subsystems/board-image.md)); otherwise check
   `OUTn_FUNC` and the spin with the motor test.
2. **First flight in Stabilize**, a few seconds of hover **above 1 m**:
   the hover thrust is learned there (PX4's estimator runs from 1 m up)
   and written to `THR_HOVER` at disarm (save it, or set
   `THR_HOVER_SAVE` 1). A thrust hop does not learn it.
3. **Then AltHold and the commanded take-off** (`NAV_TAKEOFF`): both stand
   on `THR_HOVER`.
4. Read the log after each flight (`logdec`, [Reading a flight
   log](../subsystems/log-and-replay.md)): the oscillation and vibration
   reports name the axis and the frequency.

## Symptom, parameter, direction

| Symptom | Parameter | Direction, typical values |
|---|---|---|
| Fast wobble or buzz on roll/pitch (10..30 Hz), motors hot | `RATE_RP_P`, `RATE_RP_D` | lower: half the base (0.075 / 0.0015) on a 5-inch; PX4's Crazyflie airframe flies 0.07 / 0.002 |
| Same, and the log shows the line passing the filter | `GYRO_LPF_HZ`, `GYRO_DLPF_HZ` | a small, stiff quad wants a higher cut-off (less lag): 80..100 / 50..70 Hz (Crazyflie airframe: 100 / 70); a large or flexible frame lower |
| Slow, mushy response, overshoot after a stick release | `RATE_RP_P`, `RATE_RP_I` | higher, in steps of 20 % |
| Leans after lift-off and slides (centre of gravity off, a weak motor) | `RATE_RP_I` | higher (0.2 → 0.3..0.4); balance the battery first |
| Turns slowly in yaw, heading drifts | `RATE_Y_I`, `RATE_Y_P` | higher (I 0.1 → 0.2..0.3) |
| Yaw oscillates | `RATE_Y_P` | lower |
| AltHold or a commanded take-off sits on the ground, then jumps | `THR_HOVER` | set it near the hover motor command (Crazyflie 0.7); or fly step 2 first |
| AltHold climbs hard after take-off | `THR_HOVER` | lower (a strong 5-inch hovers near 0.4) |
| Roll authority gone at low throttle | `AIRMODE` | 1 lets the thrust rise for roll and pitch, 2 (the default) for yaw too; 0 is PX4's default |
| No GNSS, drifts and the estimated tilt lags in manoeuvres | `EKF_DRAG` | 0 (off, default) or the vehicle's drag over mass: about 0.05 for 5..10-inch, 0.2 for a 30 g nano; a wrong value is worse than none |
| Motors rise on the ground before take-off, the vehicle tips on a foot | (none) | known behaviour of PX4's rule: the rate integrator runs once the thrust is above idle; take off briskly, do not hold near hover on the ground |

## Known values

| Vehicle | Values (our names) | Source |
|---|---|---|
| 2 kg, 10-inch class | the defaults | PX4's base values; simulated reference plant |
| 5-inch freestyle | `RATE_RP_P` 0.075, `RATE_RP_I` 0.1, `RATE_RP_D` 0.0015, `RATE_Y_P` 0.1, `RATE_Y_I` 0.05; `THR_HOVER` 0.4; or `GYRO_LPF_HZ` 80 with the base gains | simulated 5-inch plant (ADR-0030); not flown |
| Crazyflie 2.1 (brushed, 30 g) | `RATE_RP_P` 0.07, `RATE_RP_D` 0.002, `GYRO_LPF_HZ` 100, `GYRO_DLPF_HZ` 70, `THR_HOVER` 0.7, `AIRMODE` 1 (`RATE_RP_I`, yaw gains at the base) | PX4's Crazyflie 2.1 airframe (4901) mapped to our names |

PX4's autotune (identify the axis from injected steps, design the gains)
is the next package (ADR-0030); until then these are set by hand.
