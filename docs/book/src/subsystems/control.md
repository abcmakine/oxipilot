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
- **Allocation** maps torque and thrust to motors (X-quad today) with
  saturation handling: torque is kept before thrust, saturation is
  reported as an event.

The firmware builds the vehicle from the parameters `VEH_MASS`,
`VEH_ARM` and `VEH_THRUST_MAX` at boot (`core_autopilot::params::vehicle`).
INDI turns torques into motor commands with the mass, lever and thrust of
the model, so these must describe the real airframe before the first
arm; the defaults are the 2 kg reference vehicle of the simulator. The
moments of inertia are scaled from the reference with `mass * arm^2`.

These three parameters are interim and the user is not to be asked for
them. Only the thrust-to-weight ratio turned out to matter, and the core
learns it in flight.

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

The vehicle type lives **only** here (vehicle plug-in and allocation):
the estimator and the rest of the core are vehicle-independent. TinyMPC
and the safety filter of plan §5.1 are not implemented yet.

## Output guarantees

Actuator outputs are sanitised unconditionally (no `NaN` reaches an ESC);
disarm writes zero to every motor channel; a clock fault holds the last
command for that step instead of cutting the motors.
