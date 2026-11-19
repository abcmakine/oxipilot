# Control and allocation

Crates: `core-control`, `core-allocation`, `core-vehicle`. Plan §3.2, §5.6.

## Chain

```text
setpoint (sticks / hold / mission) -> attitude P -> angular rate INDI -> torque + thrust
                                                                          |
                                         vehicle plug-in + allocation  <--+
                                                                          |
                                                                  motor commands [0, 1]
```

- **INDI** (incremental nonlinear dynamic inversion) commands the change
  of torque from the measured angular acceleration, so it needs little
  model knowledge and rejects disturbances.
- **Outer loops** for AltHold and PositionHold set the attitude and the
  collective thrust.
- **Yaw as a rate only** (`AttitudeController::update_yaw_rate`): roll
  and pitch rates from the attitude error, the yaw rate target is the
  stick's feed-forward alone, so no heading error reaches the yaw torque.
  Stabilize and AltHold use it with `STAB_YAW_HOLD` 0, the default
  ([Heading in Stabilize and AltHold](modes-and-failsafe.md#heading-in-stabilize-and-althold)).
- **Allocation** maps torque and thrust to the motors of the frame
  through the inverse of an effectiveness matrix, with saturation
  handling: roll/pitch first, then collective, then yaw; saturation is
  reported as flags, an event and an unallocated wrench
  ([Allocation](#allocation-adr-0019)).

INDI and the allocation turn torques and thrust into motor commands with
a vehicle model. The user is not asked for mass, arm or motor thrust
(PX4 and ArduPilot do not ask either); the core corrects the
thrust-to-weight ratio in flight (below). The parameters `VEH_MASS`,
`VEH_ARM` and `VEH_THRUST_MAX` existed briefly and were removed for this
reason. One size is asked, the propeller diameter, because INDI's control
effectiveness has to match the airframe (next section).

### Gyro filter (ADR-0021)

The gyro passes a second-order low-pass before the rate loop, and the
torque estimate INDI compares its increment with passes the **same**
filter, so the two are of the same age. The cutoff is `GYRO_LPF_HZ`
(default 60 Hz, 10..200, read at boot; INAV's `gyro_main_lpf_hz`). It
was a fixed 30 Hz before. Too high passes motor noise into the motors
(they run hot), too low costs phase and the vehicle gets sluggish or
wobbles; multirotors use 60 to 110 Hz, large or flexible frames less.
In simulation the loop is calm from 20 to 110 Hz, but the simulated
gyro has no motor vibration: the right value for an airframe comes from
its gyro spectrum (`logdec --gyro-spectrum`). The dynamic notch and the
RPM filter of ADR-0021 are not implemented yet.

### Control effectiveness: the model from the propeller size (ADR-0020)

INDI's increment `J (α_des − α_f)` is only right when the model's
inertia, arm, yaw moment and motor curve match the airframe; a model
**larger** than the vehicle makes the increments too big, and with the
motor lag, the output delay and the gyro filter the increment loop then
oscillates. This is what the GEPRC 5-inch showed on the bench
(2026-11-17, a yaw limit cycle of about 35..45 Hz) while the firmware flew
the 2 kg reference model (13 times the 5-inch's yaw inertia). A model
smaller than the vehicle only makes it slower.

- **`VEH_PROP_IN`** (inches, default 5, next boot): the platform builds
  the vehicle with `core_autopilot::params::vehicle`, i.e.
  `MultirotorParams::for_prop(frame, inches)`. Every quantity (mass,
  inertia, arm, motor thrust, motor time constant, yaw moment per
  thrust, drag) follows a power law of the size through two anchors:
  `MultirotorParams::quad_x_5inch` (0.65 kg, inertia 0.0016 / 0.0018 /
  0.0030 kg·m², arm 0.1125 m, 10 N per motor, 0.009 m, 20 ms) and the 2 kg
  reference at 10 inches. The 5-inch numbers are typical parts, **not
  measured** on the GEPRC. The thrust gain is still learned on top.
  Default 5 is the GEPRC; any other vehicle sets it once. It is
  temporary: in-flight estimation of the effectiveness (ADR-0020 stage c)
  will make it an initial value only.
- **Nano class below 2 inches** (ADR-0024 D3). A brushed quad with
  coreless motors is not a small brushless quad: the 5 -> 10 inch law
  extrapolated to 2 inches gives it 13 times its roll effectiveness and
  50 times its thrust. Below `NANO_CLASS_BELOW_IN` (2 inches; the
  parameter now goes down to 1) `for_prop` runs the same power law
  between a third anchor, `MultirotorParams::quad_x_nano` at
  `NANO_PROP_IN` 1.77 inches (45 mm), and the 5-inch anchor: 30 g, arm
  46 mm, inertia 1.66e-5 / 1.66e-5 / 2.93e-5 kg·m², 0.15 N per motor,
  0.006 m, 30 ms, drag 0.007 N/(m/s) (published numbers for the class,
  ADR-0024 section 9, **not measured**). Its roll effectiveness
  (thrust · arm / Ixx) is about 400 rad/s². The class is chosen by the
  parameter, not by the board. From 2 inches up every number is as
  before (the boundary is a step: 2.0 is the brushless law, 1.95 the nano
  class); `rotor_momentum_nms` reads a model under 0.1 kg as the nano
  class (6e-8 kg·m² at 2600 rad/s, assumed) because its arm overlaps the
  brushless law's extrapolated arms.
- **Rotor-acceleration yaw term** (`AttitudeController::set_yaw_g2`,
  Paparazzi's G2). A rotor that speeds up pushes the frame the other way;
  on a 5-inch that reaction is far larger than the drag torque at high
  frequency, so the yaw increment is spread:
  `Δτ_z = (J_z Δα_z + g2 · Δτ_z,prev) / (1 + g2)`. Once steady it is the
  plain increment. `g2` is the rotor momentum of the model
  (`MultirotorParams::rotor_momentum_nms`: 6e-6 kg·m² at 3300 rad/s for 5
  inches, 5.5e-5 at 1000 rad/s for 10, assumed) over one step, against
  the drag share `k · 2 T_max · speed` at the mean estimated motor speed,
  times **`INDI_YAW_G2`** (default 0.5, 0 off), capped so that a step is
  spread over at most 0.25 s (`YAW_G2_MAX_S`).

What the simulation shows (`sim/runner/src/tests_airframe.rs`; the
5-inch plant `sim_vehicles::QuadParams::quad_5inch` has rotor reaction and
2 ms output delay; simulation only, nothing flown):

| Plant, autopilot | Hover yaw rate | Yaw step (to 46 deg/s) |
|---|---|---|
| 5-inch, reference model, no G2 (the firmware before) | 47.5 deg/s rms | 228 % overshoot |
| 5-inch, `VEH_PROP_IN` 5, no G2 | 52 Hz, 63 deg/s rms | 224 % overshoot |
| 5-inch, `VEH_PROP_IN` 5, G2 0.5 (default) | 0.04 deg/s rms | 81 ms to 63 %, 0.5 % overshoot |
| 2 kg reference, reference model, G2 0.5 | 0.03 deg/s rms | 84 ms, 0.8 % |
| 2 kg reference with 2 ms delay, `VEH_PROP_IN` 5 (not set) | 0.02 deg/s rms | 130 ms, 18 % |
| 5-inch props off on a table, reference model, no G2 | 56 Hz, 5..10 deg/s rms | - |
| 5-inch props off, `VEH_PROP_IN` 5, G2 0.5 | below 0.01 deg/s rms | - |

Roll and pitch stay calm in a hover with either model (below 0.4 deg/s
rms); a 12 deg roll step reaches 63 % in 133..158 ms. With the default
term the 5-inch stays calm for rotor inertias from 1e-6 to 1.2e-5 kg·m²
(assumed 6e-6); it cycles at 0.2 of the share and at four times the
inertia, and a plant without any rotor inertia (not physical) is slow and
overshooting with any share.

On the nano plant (`sim_vehicles::QuadParams::quad_nano`, the anchor's
vehicle with rotor reaction and 2 ms output delay) at a 500 Hz loop, with
barometer-only height and 0.2 m/s gusts (`sim/runner/src/tests_nano.rs`,
simulation only): a half roll stick reaches 13.8 deg (15 commanded; the
estimate's tilt without GNSS under the sideways acceleration) with
0.05 deg overshoot, 0.8 deg left 0.5 s after release. The same plant on
the 2-inch brushless model does not leave the ground in 3 s of 70 %
stick (motor command at most 0.40: the learned gain, bounded 0.3..5,
cannot bridge a thrust model 50 times too strong).

### Values to set on a nano vehicle

A ~30 g brushed quad with 45 mm propellers (the Crazyflie 2.1+ class,
ADR-0024) flies the defaults except for these parameters; the simulation
sets exactly these (`nano_params` in `sim/runner/src/tests_nano.rs`):

| Parameter | Value | Why |
|---|---|---|
| `VEH_PROP_IN` | 1.77 | the nano class model (45 mm propellers); next boot |
| `FS_HOLD_T` | 0 | on a link loss land at once: no hold over a small indoor area (ADR-0024 bench procedure) |
| `RC_NEED` | 0 | only for commanded flight without a transmitter (ADR-0024 D2 option B): the ground station's heartbeat supervises the flight; leave 1 when flying with a transmitter or virtual sticks only ([Modes](modes-and-failsafe.md#without-an-rc-transmitter-rc_need-0)) |
| `TKO_ALT_MAX` | 2 (default) | the take-off command's ceiling; the first hop asks for 0.3 m |

Not a parameter: the loop rate comes from the board file (`loop_hz =
500`), the barometer is the only height source (ADR-0024 D5, no range
input yet). Everything else keeps its default until the desk and the
first hops measure otherwise (ADR-0024 CF7..CF10): the thrust gain is
learned in flight, the battery thresholds are still the defaults (1S
values are for the battery branch), and the geofence ceiling of the
bench procedure is set with the fence parameters.

### Thrust gain: the model corrected in flight

`Autopilot::learn_thrust_gain` (`crates/core-autopilot/src/lib.rs`)
compares what the motors did with what the model expected:

```text
gain = -accel_z_body * mass / thrust_the_model_expected
```

The accelerometer's body z axis sees the thrust alone, whatever the tilt
(gravity is not a specific force). The gain is filtered with a 1 s time
constant, bounded to 0.3 .. 5, and scales the model's motor thrust at the
top of `control()`, so the height loop, INDI and the allocation all work
in real newtons. It is not learned on the ground or during a suspected
touchdown (the ground carries the vehicle then and the accelerometer
reads 1 g for any thrust), nor from an impact (above 3 g), nor under the
bench profile (props off), nor while disarmed. It is exposed as
`Autopilot::thrust_gain()`. PX4 and ArduPilot learn a hover throttle for
the same reason.

**Stored across a restart (B5, ADR-0022).** Every arm starts from the
parameter `THR_GAIN` (default 1; a value that is not finite or outside
0.3 .. 5 counts as 1). At disarm, a flight that learned the gain for at
least 3 s (`THRUST_GAIN_STORE_MIN_S`, three time constants) writes it to
`THR_GAIN` and raises `Event::ThrustGainLearned { gain }`; a hop shorter
than that, an arm that never left the ground and the bench profile write
nothing. The board then saves the table by itself (see
[Parameters](parameters.md#parameters-the-core-writes)); in SITL a restart
is an autopilot built from `Autopilot::params()` (`SimConfig::params`).
Setting `THR_GAIN` to 1 while disarmed makes the next flight learn again
from the model. Tests: `crates/core-autopilot/src/tests.rs` (stored gain
section) and `the_learned_thrust_gain_survives_a_restart` in
`sim/runner/src/tests_flight.rs` (a thrust-to-weight 4.9 vehicle learns
about 2, a new autopilot from the saved table starts from it).

Measured in the simulator with the core told only the propeller size
(`sim/runner/src/tests_flight.rs`,
`vehicles_the_model_does_not_describe_fly_and_land_in_althold`): vehicles
from 0.25 kg to 4 kg and thrust-to-weight 1.6 to 6.5 take off in AltHold,
hold height within 0.1 m and land. Before the plants had rotor reaction
the reference model flew the 3- and 5-inch ones as well; with it, it
cycles in yaw.

### Frames (ADR-0016)

One firmware flies every multirotor frame; `FRAME_TYPE` picks it at boot:

| Code | Frame | Motor order (`OUTn_FUNC` position n) |
|---|---|---|
| 0 | Quad X | front right, rear left, front left, rear right (the core's original order) |
| 1 | Quad + | rear, right, left, front |
| 2 | Hexa X | rear right, front right, rear left, front left, right, left |
| 3 | Hexa + | rear right, front right, rear left, front left, front, rear |
| 4 | Octo X | mid-front left, front right, mid-rear right, rear left, front left, mid-front right, rear right, mid-rear left |
| 5 | Octo + | front left, front right, rear right, rear left, front, right, rear, left |

The geometry (unit-arm positions and spin) lives in
`core_vehicle::Frame::geometry`; every frame except quad X follows
Betaflight's motor order and spins, so `OUTn_FUNC = -1` means "output n
drives motor n" for them (quad X keeps the Betaflight printed numbering
mapping of ADR-0015). The allocation builds its effectiveness matrix
from these tables ([Allocation](#allocation-adr-0019)); the simulator
flies the same tables
(`sim_vehicles::frames`, checked equal by a test) and
`every_frame_takes_off_holds_height_and_lands` flies each frame in SITL.
A new frame: [Add a frame type](../guides/add-frame.md).

## Allocation (ADR-0019)

`core_vehicle::Effectiveness` is the matrix B: six rows (torque roll,
pitch, yaw in N·m; force x, y, z in N; body FRD) and one column per
actuator (`MAX_ALLOC_ACTUATORS`, 8 today). For a multirotor a column is
what one newton of that motor's thrust does:
`(-right·arm, forward·arm, spin·k, 0, 0, -1)`, from the frame preset,
`arm_m` and `yaw_moment_per_thrust_m`. B is geometry only; the learned
thrust gain moves the motor limits, not B.

`core_allocation::Mixer::new` inverts B once, in `Autopilot::new`:
`M = Bᵀ (B Bᵀ)⁻¹` over the axes B can produce (Gauss-Jordan with
pivoting, f32). Rows go in PX4's priority order (thrust z, roll, pitch,
thrust x, thrust y, yaw); a dependent row is dropped (a multirotor has no
x/y force rows; a frame with all propellers spinning one way would lose
yaw). An error (NaN entry, dead motor column, a required axis missing,
singular) refuses every arm with `MotorOutputs`; the presets always
invert. M stays in physical units (no PX4 column normalisation).

Every step `allocate_multirotor` calls `Mixer::allocate` with the motor
limits idle thrust .. full thrust (the thrust gain included):

1. roll/pitch contributions (`M · torque`): if their spread does not fit
   in the motor range, they are scaled down together (direction kept),
   flags `roll`/`pitch`;
2. collective: shifted along its column to bring the motors inside,
   PX4's two-pass gain; raised is `thrust_lower`, lowered `thrust_upper`;
3. yaw: added last and scaled into the room left (flag `yaw`).

`ALLOC_AIRMODE` picks how far step 2 may go: 0 only down (roll/pitch
gives way at low thrust instead, no authority at zero throttle), **1 up
or down for roll/pitch, yaw never raises thrust (default, the old
mixer's behaviour)**, 2 the collective moves for yaw too (yaw is scaled
to fit the spread first). Every mode keeps the limits and roll/pitch
before yaw. PX4's 15 % yaw margin above full thrust is not used.

The result carries the motor thrusts and commands
(`cmd = sqrt(thrust / max)`), the saturation flags (the climb PI freezes
on the thrust flags, `ActuatorSaturated` on a torque flag), the achieved
wrench `B · thrust` and `unallocated`, the signed wrench that saturation
left out. The old mixer, `allocate_quad_x`, survives as a test oracle:
20 000 seeded demands per frame give the same thrusts within 6e-6 N and
the same flags (`the_default_airmode_gives_the_old_mixers_motors`).

The vehicle type lives **only** here (vehicle plug-in and allocation):
the estimator and the rest of the core are vehicle-independent. TinyMPC
and the safety filter of plan §5.1 are not implemented yet.

## Output guarantees

Actuator outputs are sanitised unconditionally (no `NaN` reaches an ESC);
disarm writes zero to every motor channel; a clock fault holds the last
command for that step instead of cutting the motors.
