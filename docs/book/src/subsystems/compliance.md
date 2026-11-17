# Compliance: geofence, Remote ID, bench profile

Crate: `core-compliance`, which depends on `core-types` only, so it can be
analysed on its own for certification (plan §2, §6.4). Turkey's SHT-İHA
makes an actually-preventing geofence, Remote ID and traffic management
integration mandatory.

Evaluated every step after the estimator and before commands, so arming
sees the current decision. Configuration: `ComplianceConfig`, written in
the log header.

## Geofence

A cylinder (radius, ceiling, margin) around home. Near the boundary the
climb rate and the outward speed are limited in AltHold, PositionHold,
Return and Mission (`Compliance::limit_climb`, `limit_velocity_ne`); a
breach in the air forces the configured action (`FenceAction::Return`
when home and position are known, otherwise, and for
`FenceAction::Land`, the SafetyOverride descent; `FenceAction::Warn`
only raises the event) and the operator cannot switch to an operator
mode, Manual included, while outside (`supervise_fence`). On the ground
a breach only raises `GeofenceBreach`. **An unknown position is
not a permission:** the verdict is `Unknown`, autonomous modes are not
entered.

## Remote ID

When `remote_id_required` is set (the regulated profile, the firmware
default), arming waits for a healthy report from the Remote ID
transmitter (`Inputs::remote_id`); silence or an error report fails it.

## Traffic management (İHATTYS)

Modelled as a link state only; the protocol is not published yet. Its
adapter will live inside `core-compliance`.

## Profiles

| Profile | Geofence | Remote ID | Limits | Use |
|---|---|---|---|---|
| `ComplianceConfig::regulated()` | on | required | - | Firmware default, flight |
| `ComplianceConfig::sitl()` | on | not required | - | Simulation |
| `ComplianceConfig::bench()` | on | not required | motors scaled to <= 30 %, disarm after 60 s | Props-off desk tests |

### Bench profile

Without a Remote ID transmitter the board can never arm on the desk.
The bench profile makes that possible **without** creating a way around
Remote ID in flight:

- Chosen with the parameter `BENCH_PROFILE` (disarmed only, takes effect
  at the next boot, stored in flash).
- Recorded in the log header (`bench_profile`).
- The core squeezes every motor command between idle and full into idle
  .. `BENCH_MOTOR_MAX` (30 %): the highest output is 30 %, and the
  differences the controller asks for stay visible on the desk (cutting
  at 30 % made every motor sit at the limit at mid throttle, so roll,
  pitch and yaw showed nothing; measured on the GEPRC F405, 2026-11-16).
  In SITL the vehicle cannot take off with it. The core disarms after
  `BENCH_ARM_LIMIT` (60 s).
- Two control rules change, because the propellers are off (2026-11-17,
  E17 notes): the thrust gain is not learned (the accelerometer's 1 g says
  nothing about the motors; the squeezed commands made the gain climb
  towards 5 and the roll difference shrink), and **landed does not cut the
  torque** in the stick modes, so roll, pitch and yaw move the motors at
  any throttle on the desk. Landing detection, the idle disarm and the
  other limits are unchanged. Off the bench both rules are as before.
- The firmware sends a WARNING STATUSTEXT every other second while on.
