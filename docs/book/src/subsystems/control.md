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
- **Allocation** maps torque and thrust to the motors of the frame with
  saturation handling: roll/pitch first, then collective, then yaw;
  saturation is reported as an event.

INDI and the allocation turn torques and thrust into motor commands with
a vehicle model. The user is not asked for mass, arm or motor thrust
(PX4 and ArduPilot do not ask either): the firmware runs on the 2 kg
reference vehicle of the simulator (`MultirotorParams::quad_x_2kg`, put on
the chosen frame by `MultirotorParams::reference_on`), and the core
corrects the one number that turned out to matter, the thrust-to-weight
ratio, in flight. The parameters `VEH_MASS`, `VEH_ARM` and
`VEH_THRUST_MAX` existed briefly and were removed for this reason.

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
reads 1 g for any thrust), nor from an impact (above 3 g). It starts at 1
on every boot and is exposed as `Autopilot::thrust_gain()`. PX4 and
ArduPilot learn a hover throttle for the same reason.

Measured in the simulator with the core on its reference model
(`sim/runner/src/tests_flight.rs`,
`vehicles_the_model_does_not_describe_fly_and_land_in_althold`): vehicles
from 0.25 kg to 4 kg and thrust-to-weight 1.6 to 6.5 take off in AltHold,
hold height within 0.1 m and land.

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
mapping of ADR-0015). `allocate_quad_x` (the name is historical) inverts
the frame's roll/pitch effectiveness by least squares and shares yaw
equally by spin; the simulator flies the same tables
(`sim_vehicles::frames`, checked equal by a test) and
`every_frame_takes_off_holds_height_and_lands` flies each frame in SITL.
A new frame: add its table on both sides, a code in `Frame`, the wire
enum in `oxi-log`, and the picture in OxiDeck.

The vehicle type lives **only** here (vehicle plug-in and allocation):
the estimator and the rest of the core are vehicle-independent. TinyMPC
and the safety filter of plan §5.1 are not implemented yet.

## Output guarantees

Actuator outputs are sanitised unconditionally (no `NaN` reaches an ESC);
disarm writes zero to every motor channel; a clock fault holds the last
command for that step instead of cutting the motors.
