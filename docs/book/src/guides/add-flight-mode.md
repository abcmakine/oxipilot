# Add a flight mode

A flight mode is what the operator selects; the control layer below it
(`ControlMode`) is what the core actually runs. Background:
[Modes, arming and failsafe](../subsystems/modes-and-failsafe.md) and
phase 7 of [Life of a control step](../architecture/control-step.md#7-control-and-allocation).

`FlightMode::Land` is the most recent worked example: it had a number
everywhere (log, MAVLink, scenarios, notices) long before it had an arm
in `handle_command` (`Command::Land | Command::SetMode(FlightMode::Land)`
-> `enter_land`) and a branch in `control` (it shares SafetyOverride's
landing instead of writing a second one). Until then every request fell
into a catch-all and was refused with `ModeUnsupportedForVehicle`; those
catch-alls are gone (every mode is named), so today a new mode does not
compile until each match decides it.

## Steps

1. **Type.** `FlightMode` in `crates/core-types/src/mode.rs`; also answer
   `is_autonomous`, `is_operator`, `has_manual_throttle`,
   `is_yaw_rate_only`, `is_selectable` and `required_control` for it.
2. **Entering it.** `Autopilot::handle_command`
   (`crates/core-autopilot/src/commands.rs`): an arm `Command::SetMode(YourMode)`
   that checks, in this order as the existing modes do, attitude
   (`EstimatorNotReady`), armed (`NotArmed`), already in it
   (`AlreadyInState`), RC if the pilot flies it (`RcMissing`), the sensors
   it needs (`MissingSensorForMode`), then sets its setpoints and calls
   `set_mode`. **Without this arm the match does not compile** (the last
   arm names `SafetyOverride` only). If it is an operator mode the
   geofence may override, add it to the `fence_forced` arm above
   (`ComplianceDenied`) and answer `FlightMode::is_operator` for it.
3. **Flying it.** `Autopilot::control`: a branch in the `match self.mode`
   that returns `(collective, torque, ControlMode)` and calls
   `update_landed` and `update_idle_disarm`. The disarmed safe output is
   `Disarmed`'s branch only, so a mode without a branch does not compile.
   Decide whether the pilot's stick is the thrust
   (`FlightMode::has_manual_throttle`): it changes landing detection, the
   touchdown ramp and thrust-gain learning. Decide too whether it is a
   landing descent (`landing_descent`) and whether its point follows an
   estimator reset (`follow_estimator_reset`): both name every mode.
4. **Leaving it.** `supervise`: what happens when RC, attitude, height or
   position is lost in this mode (`enter_failsafe`, or a fall back as
   PositionHold -> AltHold -> Stabilize does). RC switches: `rc_switches`
   leaves the mode switch alone in SafetyOverride and while Return is held.
5. **Log.** `wire_enum!(FlightMode { ... })` in `crates/log/src/wire/tags.rs`:
   next free number (0..=8 are taken), never reused; raise
   `SCHEMA_VERSION`.
6. **MAVLink number.** The variant's discriminant in `FlightMode`
   (`crates/core-types/src/mode.rs`, next free number) and its place in
   `FlightMode::ALL`; the same number in `custom_mode` in
   `crates/mavlink/src/enums.rs` (the SITL test
   `mode_codes_are_the_mavlink_contract` holds the two equal), and the
   table in [MAVLink contract](../reference/mavlink.md). The board and the
   SITL report and decode through `FlightMode::code` and `from_code`.
7. **Selectable.** `DO_SET_MODE` (board and SITL) and `RC_MODEn` accept
   what `FlightMode::from_set_mode` / `from_selected_code` return: the
   modes `FlightMode::is_selectable` lists. To put it on the
   transmitter's mode switch, add it there and raise `max` of
   `RC_MODE1` .. `RC_MODE6` in `DEFS` (then regenerate the parameter page,
   see [Add a parameter](add-parameter.md)).
8. **Notices.** `crates/firmware/src/notices.rs`, `mode`: add it to `ALL`
   (raise the array size) and give it a short name. The board's
   `COMMAND_ACK` for a mode request compares the heartbeat's mode with the
   one asked for (`Done` in the firmware's `commands.rs`): nothing to add there.
9. **Scenarios.** `ModeName` in `sim/runner/src/scenario_assert.rs`,
   `ModeName::of` and `ModeName::mode` (no wildcard: does not compile
   until named; `set_mode` events select it by that name).
10. **OxiDeck** has its own mode mapping (`mode_from_custom` in
    `src-tauri/src/mavlink_link.rs` of that repository).
11. **Tests**: entering and refusing (the mode's own
    `crates/core-autopilot/src/tests/<mode>.rs`, as `tests/land.rs`),
    flying it in SITL (`sim/runner/src/tests_flight.rs` and the files it mounts), losing each
    sensor it needs, and a scenario if it has a failure path.
12. **Document** it in the modes table, with what it needs.

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Log, notices, scenario, `FlightMode::is_selectable` | build (exhaustive matches): `test`, `lint`, `size` for the firmware |
| `FlightMode::ALL` or `custom_mode` out of step with the discriminants | `test` (`every_code_decodes_to_its_mode`, `mode_codes_are_the_mavlink_contract`) |
| No `handle_command` arm or no `control` branch, or a safety decision that does not name it (landing descent, estimator reset, mission) | build: those `match`es list every mode, and `core-autopilot` warns on a `_` arm over an enum (`clippy::wildcard_enum_match_arm`, so `lint` fails) |
| Notices `ALL` without the mode | nothing: the notice prints `?` |
| `SCHEMA_VERSION` | nothing: review it |
