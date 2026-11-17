# ADR-0023: Battery monitoring and its place in the failsafe chain

**Status:** Accepted
**Date:** 2026-11-18

## Context

Roadmap B1 and B2: the vehicle must know its pack voltage, refuse to arm
on a low pack, warn, and land on a critical one. Nothing about the battery
existed. The failsafe chain the core already has (F7, F10, F13; book
"Modes, arming and failsafe") is: RC loss holds for `FS_HOLD_T`, then
Return when home and position are known, else the SafetyOverride descent;
estimate loss goes to the descent at once; a geofence breach forces Return
(else the descent) and locks the operator modes out while outside. There
was no ADR for that chain itself; PX4's failsafe order (the more severe
action wins: Hold < Return < Land < Descend < Terminate) was the model.

How others decide (read for behaviour, reading log 2026-11-18): INAV
counts cells from the voltage when `bat_cells` is 0 (one more than the
voltage over 4.25 V, 7/9/11 rounded up), filters at about 1 Hz, has
warning and minimum levels per cell with a 0.1 V hysteresis and no action
by default. PX4 needs `BAT1_N_CELLS` (0 is "not configured"), filters the
voltage, and acts by `COM_LOW_BAT_ACT` (warn, Land, Return then Land).
ArduPilot works on whole-pack voltages and wants a level held for
`BATT_LOW_TIMER` (10 s) before it acts; `BATT_ARM_VOLT` refuses arming.

## Decision

1. **Input.** `Inputs::battery: &[BatterySample]` (pack volts, current
   optional), like the other sensor inputs; logged (schema 16), simulated
   (`sim_vehicles::battery`). **No sample is no battery**: a board without
   the sensor, a pack-less divider on USB power (under 2.5 V) and a silent
   sensor (1 s) never refuse an arm and never trigger anything.
2. **Cells** from `BAT_CELLS`, 0 counted from the voltage as INAV does,
   0.5 s after the pack appears. Levels per cell: `BAT_WARN_V` (3.5) and
   `BAT_CRIT_V` (3.3).
3. **Sag.** The levels use the voltage through a 1 s low-pass and must hold
   for 2 s (ArduPilot's timer idea, shorter: a small vehicle cannot wait
   10 s at 3.3 V a cell). A throttle punch of half a second does not
   trigger either level (SITL: the pack at 3.0 V a cell for 0.5 s).
4. **Arming** is refused under the warning level (`BatteryLow`, "battery
   low (BAT_WARN_V)"), on the filtered voltage without the 2 s
   confirmation: on the ground there is no sag.
5. **Warning** raises `BatteryWarning` once per pack; nothing else.
6. **Critical** raises `BatteryCritical` once per pack, and in the air acts
   by `BAT_CRIT_ACT` (PX4 `COM_LOW_BAT_ACT`): 0 warn only, **1 Land where it
   is (default)**, 2 Return, Land when Return is not possible. Without a
   height estimate Land is the failsafe descent. It uses the existing
   machinery (`enter_land`, `enter_return`, `enter_failsafe`); there is no
   second landing mode.
7. **Place in the chain (most severe wins, PX4's order).**
   - A landing already under way (Land, the SafetyOverride descent) is
     kept: the battery adds nothing more severe.
   - The RC-loss Hold, a Return (operator, RC loss, geofence) and every
     operator mode are replaced by the battery action.
   - After it: RC loss does not change it (Land and Return are not operator
     modes); a geofence breach does not replace it (the operator modes stay
     locked out while outside, as before).
   - The pilot can take over with a mode change (switch or ground
     station), as PX4 and ArduPilot allow; the action is taken once a
     flight, at the transition.
8. **Telemetry.** `SYS_STATUS` with the pack voltage (`MAV_SYS_STATUS_SENSOR_BATTERY`
   present), current -1, remaining -1: a remaining estimate from the
   voltage alone under load is not justified (capacity and current are
   not known).
9. **Board (B1).** `[adc] battery`, `current` in the board file, ADC
   channels in the MCU table, board image version 4; ADC1 read in an I/O
   task at 10 Hz (eight conversions averaged), `BAT_V_SCALE` (default 11)
   applied by the platform. The current input is in the image but not read.

## Consequences

- A pack plugged in deeply discharged is counted one cell short (a 4S
  under about 3.19 V a cell reads as a full 3S); `BAT_CELLS` is the cure,
  and the book says so.
- The critical action is a voltage rule only: it lands a vehicle whose
  pack sags under load for more than 2 s at 3.3 V a cell. A pack with a
  high resistance lands earlier than its charge would require.
- A new board image format: a board flashed with a version 3 image must be
  given the version 4 image with this firmware.
- Nothing of the board side is verified without the board; the testing
  page has the multimeter check.

## Alternatives and why they were rejected

- **No cell detection (PX4).** Asks the user something the vehicle can
  find for the usual case; kept as `BAT_CELLS` for the unusual one.
- **Return by default.** Return flies a climb and a leg home on a pack at
  its critical level; Land is the conservative default (PX4's default is
  warn only, which leaves the pilot alone with a dying pack).
- **A remaining-charge estimate.** Needs current integration and a
  capacity; left until a current sensor is read.
- **Act on the warning level.** Only a warning: the pilot decides.
