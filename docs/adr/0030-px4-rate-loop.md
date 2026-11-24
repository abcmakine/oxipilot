<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0030: PX4's rate loop and take-off handling instead of INDI

**Status:** Accepted (2026-11-19). Supersedes ADR-0020. Amends ADR-0019
(normalised mixer), ADR-0021 (decision 2), ADR-0022 (what is learned and
stored), ADR-0024 (6.7 and section 9).

## Context

INDI (ADR-0020) needs the vehicle's numbers: inertia, arm, motor thrust,
motor time constant, rotor inertia, scaled from `VEH_PROP_IN`. Every new
vehicle cost bench time because of them (the Crazyflie flew with
`VEH_PROP_IN` 5 for a day), and the take-off design of ADR-0029 depended on
the model's weight too. The owner decided (2026-11-19): fly PX4's
multicopter control, the settled system most vehicles of this kind fly;
Oxipilot's own contribution is bringing it to the hobby side, not
redesigning multicopter control. The price is accepted plainly: **no
vehicle numbers are needed, the gains depend on the vehicle class**, and a
vehicle whose class the base values do not fit needs its parameters set
(the tuning page), until the gains are identified in flight (next package).

Licence: PX4 is BSD-3-Clause. The clean-room policy allows taking
behaviour, structure of ideas and numbers from any project, never code;
every PX4 file read is in the clean-room log with what was taken.

## Decision

1. **Rate loop: PX4's** (`mc_rate_control`, `lib/rate_control`).
   `τ = K (P e + ∫ I e − D dω_f/dt + FF ω_sp)` per axis on a normalised
   torque; K 1 and FF 0 as PX4's defaults (not parameters here); D on the
   filtered gyro (not on the error), its own low-pass (`GYRO_DLPF_HZ`, PX4
   `IMU_DGYRO_CUTOFF` 30 Hz); the main gyro low-pass stays ADR-0021's
   `GYRO_LPF_HZ` (60 Hz, INAV's choice; PX4's `IMU_GYRO_CUTOFF` is 40).
   Integrator: limit 0.3 (`MC_*_INT_LIM`), gain factor `1 − (e/400°/s)²`,
   no growth towards the side the mixer left unallocated, frozen while
   maybe landed, reset at disarm. Defaults are PX4's: roll and pitch P
   0.15, I 0.2, D 0.003; yaw P 0.2, I 0.1, D 0 — parameters `RATE_RP_P`,
   `RATE_RP_I`, `RATE_RP_D`, `RATE_Y_P`, `RATE_Y_I` (roll and pitch share
   one value, as PX4's default and Crazyflie airframes do).
2. **Attitude loop:** our quaternion-error P (unchanged form) with PX4's
   gains, 6.5 / 6.5 / 2.8 (`MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P`) and rate
   limits 220 / 220 / 200 deg/s. Not taken: PX4's split of the attitude
   error into a reduced (tilt) part and a yaw part weighted by
   `MC_YAW_WEIGHT`.
3. **Mixer: PX4's normalisation** (`ControlAllocationPseudoInverse`). The
   effectiveness comes from the frame table alone (unit lever, unit
   thrust, the rotors' yaw sign); the pseudo-inverse's roll and pitch
   columns are scaled by the larger of `sqrt(Σ m² / (k/2))`, yaw by its
   largest entry, thrust by the motor count; the actuators are the motor
   commands, linear in thrust as PX4's default thrust model
   (`THR_MDL_FAC` 0). The collective is the normalised motor command: a
   manual throttle stick and a hop ceiling are motor commands directly. The
   sequential desaturation and airmode stay ADR-0019's (`ALLOC_AIRMODE`
   default 1, PX4's `MC_AIRMODE` default 0: kept, see Deviations).
4. **Maybe landed** (PX4's land detector, its effect on the rate loop):
   the integrator is frozen while the thrust set point is at most idle +
   0.01 with a manual throttle or in a thrust hop (PX4:
   `MPC_MANTHR_MIN` + 0.01), or at most idle + 10 % of the way to the hover
   thrust with an automatic one. Oxipilot's own land detector (ADR-0024,
   the touchdown thrust ramp) stays for landing and disarm.
5. **Take-off ramp: PX4's** (`TakeoffHandling`): after a take-off command
   the upward climb set point ramps over 3 s (`MPC_TKO_RAMP_T`) from
   `−g / k_p` (no thrust) to what AltHold asks for. Deviation: the climb
   integrator is held at zero through the ramp (PX4 resets it only before),
   because our ramp ends at the small climb a 0.3 m take-off asks (0.4 m/s),
   not at PX4's 1.5 m/s take-off speed.
6. **Hover thrust: PX4's estimator** (`mc_hover_thrust_estimator`, one-state
   zero-order EKF): measurement `a_up = g T / h − g`, 3-sigma gate, variance
   bump on a persistent one-sided innovation, acceleration noise learned
   from the residuals, process noise 0.0036, initial standard deviation
   0.1, the estimate within `THR_HOVER` ± 0.2, run only once in the air
   **and 1 m above where it stood** (PX4's rule: "not landed" is no proof
   the feet are off). `THR_HOVER` default 0.5 (`MPC_THR_HOVER`), 0.1..0.8.
   Hobby side, kept from ADR-0022: the converged estimate (2 s below the
   variance threshold) is written to `THR_HOVER` at disarm, so the second
   flight starts right; `THR_HOVER_SAVE` says whether the board saves it
   by itself.
7. **Drag fusion off unless set: PX4's** (`EKF2_DRAG_CTRL` 0,
   `EKF2_MCOEF`). The estimator's GNSS-less drag fusion took its
   coefficient from the vehicle model; now from `EKF_DRAG` (drag over mass,
   1/s, default 0 off). A wrong value is worse than none: with the 5-inch
   class's 0.054 on the nano (true 0.23) a failsafe landing of the nano
   never disarmed in simulation (the vertical estimate ran off), and a roll
   step's estimated tilt lagged 3 degrees.
8. **INDI is removed** from the build (one law, ADR-0026's step cost), with
   its motor model in the control path, the rotor term and the take-off
   share of ADR-0029. The vehicle stays in the log header for its layout;
   the control path takes its frame and the sign of its yaw coefficient
   (the rotors' spin, ADR-0024 / the board file) only.

## Parameters

Removed: `VEH_PROP_IN`, `INDI_YAW_G2`. Renamed: `THR_GAIN` → `THR_HOVER`,
`THR_GAIN_SAVE` → `THR_HOVER_SAVE` (event `ThrustGainLearned` →
`HoverThrustLearned`, same wire tag). Added: `RATE_RP_P`, `RATE_RP_I`,
`RATE_RP_D`, `RATE_Y_P`, `RATE_Y_I`, `GYRO_DLPF_HZ`, `EKF_DRAG`. 90 → 95.
The log header with them is 2052 B: `oxi_log::MAX_FIRMWARE_FRAME` grows
from 2048 to 3072 B (the firmware's frame buffers grow by 1 KB each), log
schema 23 → 24 (the parameter table and the header's new
`board_positions`); logs of schema 23 do not replay. The flash store holds
95 × 21 + 10 = 2005 of 2048 B: two more parameters fit.

Not added, and what they would cost: separate pitch gains and PX4's
`K`/`FF` (7 parameters: 147 B of the flash store, which then needs its
2048 B grown to 4096, one more flash sector; about 150 B of header, inside
the 3072 B frame); the hover estimator's noise and gate (`HTE_*`, 6).

## Deviations from PX4, and the hobby side

- **Hobby side, on purpose:** the learned hover thrust is stored for the
  next flight (PX4 keeps it in RAM); a board file states its motor order
  and spin (ADR-0024; PX4: an airframe file); a thrust hop (our own
  command) is flown with the same rate loop and PX4's maybe-landed rule
  (idle + 0.01); Stabilize keeps `STAB_YAW_HOLD` (heading hold or rate
  only; removed 2026-11-24, DL70: the yaw is a rate only); no companion computer, no GNSS on the first vehicle.
- `ALLOC_AIRMODE` stays 1 (ADR-0019 kept the old mixer's behaviour); PX4's
  default 0, its Crazyflie airframe 1.
- `GYRO_LPF_HZ` 60 (INAV) against PX4's 40: at 40 Hz the 5-inch plant
  diverges on the base gains (below).
- Amended 2026-11-24 (DL69): `ALLOC_AIRMODE` 0, `GYRO_LPF_HZ` 40 and
  `GYRO_DLPF_HZ` 20 are PX4's defaults now; a vehicle that needs other
  values sets them (the Crazyflie: PX4's airframe values 1, 100 Hz, 70 Hz,
  `docs/vehicles/crazyflie-2-1.md`; the 5-inch: half the base gains or a
  higher cutoff, as below).
- The attitude loop's yaw weight and PX4's take-off spool-up time are not
  taken; our climb controller (P 3, I 1) is not PX4's velocity controller.

## Known behaviour of the base values (measured, not mitigated)

SITL, defaults only told to the core:

- **Held on the ground at 90 % of hover thrust** (a hop whose ceiling is
  that thrust, on the bench error plant): the rate integrator runs (PX4
  integrates above idle + 0.01) and winds to its limit against the floor's
  tilt: motor spread 0.44 → 0.92 in 4 s, and in one of two seeds the
  vehicle tips off its feet. Without errors the spread stays 0.01..0.03.
- **5-inch on the base gains:** a roll limit cycle at 24 Hz (10..19 deg/s
  rms) at our 60 Hz gyro cut-off, divergent at PX4's 40 Hz, clean at
  80 Hz or at half the gains; the open-loop hop then climbs far (the cycle
  saturates the mixer and airmode raises the thrust).
- **THR_HOVER 0.5 on a vehicle that hovers at 0.7** (the nano, the 2 kg
  reference at 0.64): the commanded take-off does not leave the ground in
  8 s (the climb integrator's 4 m/s² barely covers it), and the hover
  estimate cannot learn it below 1 m. A weak vehicle whose hover is outside
  0.3..0.7 cannot be learned from 0.5 at all.
- The yaw holds less firmly than INDI's: 10..14 degrees of heading change in
  the hop and 25 in the commanded take-off with the bench's yaw moment
  (INDI: 1..3 in the commanded take-off; the INDI hop had none, 28).

## Take-off with the errors present (nano, bench error plant, SITL)

| Case | INDI before (hop: proportional only) | PX4 logic, defaults only |
|---|---|---|
| Hop to hover + 0.02, first second: tilt / slide / yaw | 18.0..18.2 deg / 0.75 m / 27..28 deg | 3.0..5.2 deg / 0.21..0.29 m / 10.5 deg |
| Hop to hover + 0.05 | 19.0..19.5 deg / 1.1 m / 28 deg | 3.0..5.0 deg / 0.22..0.36 m / 10.3 deg |
| Commanded 0.3 m | 3.3..5.4 deg / 0.03..0.11 m / 1 deg | lifts after 4.9 s in one seed, not in 8 s in the other (`THR_HOVER` 0.5) |
| Commanded 0.3 m, `THR_HOVER` 0.7 (scenario) | — | 4.3 deg over the flight, yaw 25 deg |
| Pilot in Stabilize (3 points over hover) | 6..11 deg / 0.07..0.53 m / 2..21 deg | 1.0..2.4 deg / 0.04..0.14 m / 11 deg |
| Held at 90 % of hover, 4 s | spread 0.08 → 0.09 (no integrator) | spread 0.44 → 0.92, tips in 1 of 2 |

Without errors all three take-offs stay under 0.5 degrees on the nano and
the 2 kg reference, and under 2.3 degrees on the 5-inch (on the base
gains, in its limit cycle).

## The next package: gains identified in flight

PX4's autotune (`mc_autotune_attitude_control`, read 2026-11-19): on the
pilot's request in flight, per axis in turn (roll, pitch, yaw), a square
wave of alternating steps (amplitude `MC_AT_SYSID_AMP` 0.7 of the torque,
the steps shortening) is added to the torque set point; a second-order
ARX model from the torque set point to the body rate is fitted by
recursive least squares; the PID gains follow by a generalised minimum
variance design for a rise time (`MC_AT_RISE_TIME` 0.14 s, yaw 0.2 s,
damping 0.7), the attitude P from the rate gain (clamped 2..6.5); the
gains are applied after landing (`MC_AT_APPLY`). The pattern of ADR-0022
(learn in flight, store at disarm, `THR_HOVER_SAVE`) can carry its result;
hover alone gives too little excitation, so the injected steps are
needed. Until then a vehicle the base values do not fit gets its gains
from the tuning page (`docs/book/src/guides/first-flight-tuning.md`).

## Consequences

- The rate setpoint, the demanded wrench and the motor outputs in the log
  are normalised now (the wire form is unchanged).
- `tests_airframe` measures the classes on PX4's gains (the INDI model
  tests went with INDI); `tests_takeoff` holds the error plant and the
  table above; the SITL boots a core without a table of its own with the
  plant's hover command as `THR_HOVER` and its drag as `EKF_DRAG`, as an
  airframe file would.
- Size and step cost: see work-packages (ADR-0030 notes).
