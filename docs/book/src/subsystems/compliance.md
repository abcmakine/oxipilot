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
climb rate and the outward speed are limited in the assisted modes; a
breach forces the configured action (Return, else Land) and the operator
cannot switch to a manual mode while outside. **An unknown position is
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
| `ComplianceConfig::bench()` | on | not required | motors <= 30 %, disarm after 60 s | Props-off desk tests |

### Bench profile

Without a Remote ID transmitter the board can never arm on the desk.
The bench profile makes that possible **without** creating a way around
Remote ID in flight:

- Chosen with the parameter `BENCH_PROFILE` (disarmed only, takes effect
  at the next boot, stored in flash).
- Recorded in the log header (`bench_profile`).
- The core caps every motor at `BENCH_MOTOR_MAX` (30 %) - in SITL a full
  throttle does not lift off - and disarms after `BENCH_ARM_LIMIT` (60 s).
- The firmware sends a WARNING STATUSTEXT every other second while on.
