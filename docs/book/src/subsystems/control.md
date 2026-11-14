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

The vehicle type lives **only** here (vehicle plug-in and allocation):
the estimator and the rest of the core are vehicle-independent. TinyMPC
and the safety filter of plan §5.1 are not implemented yet.

## Output guarantees

Actuator outputs are sanitised unconditionally (no `NaN` reaches an ESC);
disarm writes zero to every motor channel; a clock fault holds the last
command for that step instead of cutting the motors.
