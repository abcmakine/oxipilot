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
climb rate is limited in AltHold, PositionHold, Return and Mission
(`Compliance::limit_climb`) and the outward speed in PositionHold,
Return and Mission (`limit_velocity_ne`); AltHold, Stabilize and Manual
have no horizontal speed to limit, so they can fly through it. A
breach in the air forces the configured action (`FenceAction::Return`
when home and position are known, otherwise, and for
`FenceAction::Land`, the SafetyOverride descent, which brakes and lands
outside where the vehicle stopped, without the limiter pulling it back;
`FenceAction::Warn` only raises the event) and no mode change overrides
it while outside,
Manual and Return included (`supervise_fence`, ADR-0035). On the ground
a breach only raises `GeofenceBreach`. **An unknown position is
not a permission:** the verdict is `Unknown`, autonomous modes are not
entered.

The action and the cylinder are a boot configuration
(`ComplianceConfig`), not parameters yet: the firmware flies the
profile's 300 m / 120 m cylinder with Return (parameters: roadmap D12). Scenarios set their own
(`geofence = { ... }`, see [Testing](../contributing/testing.md)); the
D7 proof in SITL is `scenarios/position/geofence_*.toml`.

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
| `ComplianceConfig::bench()` | on | not required | motors scaled to <= 50 %, disarm after 60 s | Props-off desk tests, tethered first hops |

### Bench profile

Without a Remote ID transmitter the board can never arm on the desk.
The bench profile makes that possible **without** creating a way around
Remote ID in flight:

- Chosen with the parameter `BENCH_PROFILE` (disarmed only, takes effect
  at the next boot, stored in flash).
- Recorded in the log header (`bench_profile`).
- The core squeezes every motor command between idle and full into idle
  .. `BENCH_MOTOR_MAX` (50 %): the highest output is 50 %, and the
  differences the controller asks for stay visible on the desk (cutting
  at the cap made every motor sit at the limit at mid throttle, so roll,
  pitch and yaw showed nothing; measured on the GEPRC F405 at the old
  30 %, 2026-11-16). The cap was 30 % until 2026-11-19; the owner raised
  it to 50 % because 30 % did not lift the Crazyflie, so a tethered first
  flight under the profile was not possible (ADR-0024 note of that day).
  `BENCH_MOTOR_MAX` in `core-autopilot` is the only place it is defined:
  the board's status line (`BENCH PROFILE: no Remote ID, motors 50%, 60
  s`) is written from it, and a test keeps the parameter's description in
  step. In SITL the 2 kg vehicle cannot take off with it. The core
  disarms after `BENCH_ARM_LIMIT` (60 s).
- A **thrust hop** under the profile (see
  [Modes](modes-and-failsafe.md#thrust-hop)) is allocated within the cap
  and handed to the squeeze through its exact inverse, so its ceiling is
  the output (at most the cap, clamped to it) and its roll and pitch
  authority is not squeezed; every other mode is squeezed as before.
- Two control rules change, because the propellers are off (2026-11-17,
  E17 notes): the hover thrust is not learned (the accelerometer's 1 g says
  nothing about the motors; the squeezed commands made the gain climb
  towards 5 and the roll difference shrink), and **landed does not cut the
  torque** in the stick modes, so roll, pitch and yaw move the motors at
  any throttle on the desk. Landing detection, the idle disarm and the
  other limits are unchanged. Off the bench both rules are as before.
- The firmware sends a WARNING STATUSTEXT every other second while on.
