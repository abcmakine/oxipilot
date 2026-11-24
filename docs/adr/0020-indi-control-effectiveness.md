<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0020: Where the INDI control effectiveness comes from

**Status:** Superseded by ADR-0030 (2026-11-19): the rate loop is PX4's PID, INDI and its vehicle model are removed; `VEH_PROP_IN` and `INDI_YAW_G2` are gone. Accepted 2026-11-17.

## Context

The inner loop is INDI (`core_control::AttitudeController::update_rate`):
`τ = τ_f + J (α_des − α_f)`, where `τ_f` is the torque the motors are
believed to produce now (the commands through `core_vehicle::MotorModel`
and the 30 Hz filter) and `α_f` the derivative of the equally filtered
gyro. The allocation turns `τ` into thrusts with the effectiveness matrix
B (ADR-0019) and the thrusts into commands with the motor curve. The
product "J, B, motor curve" is INDI's **control effectiveness** G1: how
much angular acceleration one unit of command makes. Every vehicle so far
used one G1, that of the 2 kg reference quad (`MultirotorParams::
quad_x_2kg`, J = (0.02, 0.02, 0.04) kg·m², arm 0.25 m), whatever it flew
on; only the thrust gain is learned in flight (it scales the motor curve,
F-package "vehicle model without asking the user").

On 2026-11-17 the GEPRC F405 5-inch quad (props off, Stabilize) showed a
yaw limit cycle of about 35..45 Hz that the 8 Hz motor telemetry aliased
into a steady 100..150 us diagonal difference (E18 notes). A host
reproduction put the cause in the effectiveness: with props off the only
yaw torque is the rotors' spin-up reaction, the controller believes in a
yaw inertia about 13 times the airframe's, and with the motor lag, a few
ms of output delay and the filter the increment loop has a gain above 1.
In flight the same mismatch remains (a 5-inch-like plant under the
reference controller cycles at 30 Hz with drag torque alone and 80 Hz
with rotor reaction in a reduced model). SITL could not show it: the
simulated vehicle was the controller's reference and had no rotor
reaction.

### What the literature and other autopilots do

- **Smeur, Chu, de Croon, "Adaptive incremental nonlinear dynamic
  inversion for attitude control of micro air vehicles" (JGCD 2016).**
  INDI needs only the control effectiveness, the actuator state and the
  angular acceleration. Without RPM feedback the actuator state is the
  command through a first-order model of the motor; it and the gyro go
  through the **same** low-pass filter so that the increment compares
  signals of the same age (filter matching). Yaw on a small quad is
  dominated by the reaction to rotor *acceleration*, not the drag torque,
  so the yaw model is `α_r = G1 u + G2 u̇`; the inversion divides by
  `G1 + G2` and feeds the previous increment back through G2. G1 and G2
  are estimated online by least mean squares on second-differenced,
  filtered signals (so constant disturbances drop out), in flight only.
  Their analysis shows the loop tolerates an effectiveness that is
  *overestimated* (smaller increments: slower, still stable) much better
  than one that is *underestimated* (larger increments): with actuator
  lag and delay the loop gain `r = G_true / G_model` must stay below a
  limit of the order of 1.5..2 or the increment loop oscillates near the
  frequency where filter, actuator and delay together lag 180 degrees.
- **Smeur, de Croon, Chu, "Cascaded incremental nonlinear dynamic
  inversion for MAV disturbance rejection" (CEP 2018).** The same scheme
  one level up (acceleration to attitude and thrust), with the same
  filter matching and a thrust effectiveness that scales with the
  vehicle; it relies on the inner INDI having the right G1.
- **Paparazzi** (`stabilization_indi_simple.c`, `stabilization_indi.c`,
  behaviour read 2026-11-17): G1 per axis and G2 on yaw only; a
  first-order actuator model set by a corner frequency per axis; gyro
  and actuator estimate through matched second-order Butterworth filters;
  **on the ground with low thrust the accumulated input is cleared and
  the command is the proportional increment alone**, so nothing builds up
  before take-off; the LMS adaptation runs only off that branch (in
  flight), each estimate floored at a small positive value so the sign
  can never flip; the accumulated input is clamped per axis, yaw tighter
  at high pitch.
- **PX4** (`mc_rate_control`, `control_allocation`): a PID rate loop
  whose output is a normalised torque; the allocation matrix is built
  from rotor positions, a thrust coefficient and a moment ratio and then
  normalised per axis, so the rate gains are "fraction of authority per
  rad/s" and are tuned per airframe (airframe files, autotune). The hover
  thrust is learned (`mc_hover_thrust_estimator`) and used for the
  collective, not for the rate loop.
- **ArduPilot** (`AC_AttitudeControl*`): a normalised rate PID tuned per
  vehicle (defaults for a ~10-inch class, autotune); the hover throttle
  is learned; the ground station's initial-parameter helper asks for the
  propeller size and battery cells and derives filters and acceleration
  limits from them. On the ground the rate integrators are relaxed
  (`land_detector.cpp`, `mode_stabilize.cpp`).
- **Betaflight / INAV**: no vehicle model at all; normalised PID outputs
  in motor units with defaults tuned for a 5-inch quad (Betaflight) and
  limits per axis (yaw tighter); integrators are held or reset on the
  ground below an arming throttle (`pid.c`, `core.c`).

Every one of them either has a per-vehicle model (Paparazzi: G1/G2 per
airframe or adapted) or per-vehicle gains (PX4, ArduPilot, Betaflight
defaults that fit one class). None flies one fixed model on vehicles a
factor of three apart in size.

## Decision

The effectiveness is obtained in four stages. **(a) and (b) are decided
and done now (shown in simulation only); (c) and (d) are decided in
direction and deferred.**

**(a) Now: a per-vehicle model from one size the user knows.** The
platform builds the vehicle from `FRAME_TYPE` and a new boot parameter
`VEH_PROP_IN` (propeller diameter, inches; default 5, the GEPRC):
`MultirotorParams::for_prop(frame, inches)` scales mass, inertia, arm,
motor thrust, motor time constant, yaw moment per thrust and drag by
power laws through two anchors, the 5-inch class and the 2 kg reference,
which is the 10-inch class (`for_prop(f, 10)` returns it). The thrust
gain is still learned in flight on top of it. Why a size and not raw
gains: after the thrust gain is learned, the roll/pitch mismatch scales
like the ratio of the arm lengths and the yaw mismatch like the ratio of
the sizes too (inertia ∝ mass · arm², torque ∝ thrust · arm or · prop
diameter), so one length carries almost all of it; the propeller size is
what every builder knows (ArduPilot's initial-parameter helper asks the
same). Why default 5 and not 10: a model *smaller* than the vehicle
overestimates the effectiveness, which INDI tolerates (slower, stable);
a model larger than the vehicle underestimates it, which oscillates (the
bench finding). The safe error is the small default. The parameter is
the temporary kind the owner allows (the vehicle should learn, not ask):
stage (c) turns it into an initial value only.

**(b) A rotor-acceleration yaw term (G2), now.** The simulation showed
that the right G1 alone does not hold a 5-inch yaw in flight: its rotors'
spin-up reaction is far larger than their drag torque at high frequency,
and plain INDI with the matched inertia cycles at about 50 Hz. The yaw
increment therefore follows Paparazzi's form in our torque units:
`Δτ_z = (J_z Δα_z + g2 · Δτ_z,prev) / (1 + g2)`, the same increment once
steady, a step spread over about `1 + g2` steps. `g2 = G2 / G1` comes
from the model: the rotor's angular momentum at full command
(`MultirotorParams::rotor_momentum_nms`, the same size law, read back
from the arm length so the vehicle in the log header needs no new field)
over one step, against the drag share `k · 2 T_max · speed` at the mean
estimated motor speed. It is scaled by `INDI_YAW_G2` (default 0.5) and
capped at 0.25 s of spreading. Why half: the 5-inch plant is stable from
0.2 of its modelled share up, and a model share above the real one makes
a slow, overshooting yaw (a plant with *no* rotor inertia cycles at 2..4
Hz with any share); 0.5 keeps the 5-inch stable for real rotor inertias
from a sixth to twice the assumed one. The cap bounds the memory on the
ground, where the drag share is small.

**(c) Online estimation in flight (adaptive INDI).** Deferred. G1 per
axis (and G2 when (b) exists) are estimated in flight by LMS on
second-differenced, filtered actuator and gyro signals, as Smeur 2016 and
Paparazzi do; only in flight, floored above zero, bounded around the (a)
value, and stored at disarm with the thrust gain (roadmap B5). Why later:
it needs flight logs to tune the adaptation rate and to see the real
noise, it interacts with the filters (the INAV-style filter package comes
first), and a wrong adaptation is worse than a fixed, slightly wrong G1.

**(d) Motor speed feedback from bidirectional DShot.** Deferred, moved
earlier on the roadmap. The measured rotor speed replaces the motor
model's guess of the actuator state (the largest unknown of INDI on a
board: the time constant and delay of each motor), gives G2 its rotor
acceleration directly, and feeds an RPM notch filter. It needs the DShot
output to read the ESC's reply (roadmap B10 and the new row).

**Evaluated and not adopted now:**

- *Paparazzi's ground rule in the bench profile* (no accumulated base on
  the ground, the increment alone). In the simulated props-off bench it
  does not remove the limit cycle (still 5..10 deg/s rms at about 56 Hz
  with the reference model): the cycle is the gain of the increment loop,
  not accumulation. (a) and (b) remove it. Outside the bench profile the
  landed vehicle already gets no torque.
- *A per-axis limit on the INDI torque or increment, yaw tighter*
  (Betaflight, INAV and Paparazzi limit yaw harder). It would only bound
  the amplitude of a cycle whose cause is the gain; the allocation already
  gives yaw the lowest priority (ADR-0019, `ALLOC_AIRMODE` 1 never raises
  thrust for yaw). Revisit with flight logs.

## Consequences

- A user flying anything other than a 5-inch class sets `VEH_PROP_IN`
  once (next boot). With the default a larger vehicle gets a
  smaller-than-real model: in simulation the 2 kg reference with
  `VEH_PROP_IN` 5 still hovers calmly, but a yaw step overshoots 18 % and
  a roll step leaves a 3.6 deg/s rate wobble; a smaller one (3-inch and
  below) gets a larger model (more aggressive; set it).
- SITL keeps flying the reference controller on the reference plant by
  default; `SimConfig::controller_prop_in` runs the autopilot built as
  the board builds it against any plant. The plants now have rotor
  reaction torque (the reference: a 10-inch rotor, 5.5e-5 kg·m² at 1000
  rad/s, also in the JSBSim bridge), optionally an output delay, and a
  props-off bench mode with the frame free in yaw on a table
  (`sim_vehicles`, `sim_physics::Environment::ground_yaw_friction_nms`).
- Replay: the vehicle is in the log header, so a log replays with the
  vehicle it was recorded with, and the log schema does not change. The
  G2 term is a behaviour change of the core: a log recorded before it
  replays with different yaw outputs (as any control change does).
- The numbers of the 5-inch anchor are assumptions from typical parts
  (stated in `core_vehicle` and `sim_vehicles`), not measurements of the
  GEPRC; the board result is unverified until the bench and the first
  restrained test (roadmap C1) show it.
- Simulation results (frequencies, amplitudes, step responses, the
  rotor-inertia margin) are recorded in `docs/work-packages.md` (E19
  notes) and kept as regression tests (`sim/runner/src/tests_airframe.rs`).
