<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0015: Motor outputs, motor test, and RC arm and mode switches

**Status:** Accepted (2026-11-14). Extended by ADR-0048 (2026-11-27): `OUTn_FUNC` covers 16 outputs with motor codes 1..12 and per-group protocols (AO2, AO3); see book `subsystems/outputs.md`.

## Context
The core numbers the quad-X motors by position and spin (index 0 front
right CCW, 1 rear left CCW, 2 front left CW, 3 rear right CW; ArduPilot's
order). The board file lists the motor pins in the board maker's order,
which follows Betaflight's numbering (M1 rear right, M2 front right, M3
rear left, M4 front left). Today output k simply drives core motor k, so
on the GEPRC F405 every motor gets another motor's command; the
pre-flight review left this open. Nothing lets the user say where each
motor is or which way it spins, and nothing can spin a single motor to
find out. RC reaches the vehicle, but the core takes arm and mode only
from the ground station.

The owner asked for this setup to be as easy as in Betaflight
Configurator and QGroundControl, without questions the vehicle can answer
itself (the "without asking the user" principle, `docs/work-packages.md`).

## Decision

### Outputs
1. **The core's positions are fixed per frame** and shown to the user by
   name and picture (front right, ...), never by number, so Betaflight
   and ArduPilot numbering cannot be confused.
2. **The board file lists outputs in silkscreen order** (M1, M2, ...), as
   today.
3. **The user's choice is a role per output**, `OUTn_FUNC` (n = output,
   1..8): -1 board default, 0 none, 1..8 the motor at that position of
   the frame (quad X today: 1 front right, 2 rear left, 3 front left,
   4 rear right). Other frames (quad +, hexa, octo, Y6) only bring their
   own position table and picture; the codes stay "motor position n of
   the frame", so no output setting changes meaning. Codes above the
   motors add servos (aileron, elevator, ...) and rover throttle and
   steering, so the same table serves planes and ground vehicles
   (ArduPilot's `SERVOn_FUNCTION` idea, ADR-0014's style).
   The default maps Betaflight's quad-X numbering onto the core: M1 rear
   right, M2 front right, M3 rear left, M4 front left. Read at boot;
   arming is refused, with the reason in STATUSTEXT, when a core position
   has no output or two.
4. **Spin direction lives in the flight controller**: `MOT_REV`, a bit per
   output. While disarmed, each ESC gets the DShot "spin normal" or "spin
   reversed" command (20 or 21, ten frames as the protocol requires)
   every 2 s: the ESCs are often powered after the flight controller (USB
   first, battery later) and would miss a command sent only at boot.
   Nothing is written into the ESC, so a replaced ESC gets the same
   setting (ArduPilot sends the same commands from the controller). With Betaflight's default
   props-in layout and the default mapping no bit is needed.
5. **Motor test**, `MAV_CMD_DO_MOTOR_TEST`: spins one output so the user
   can see which motor it is and which way it turns. This is the one
   exception to "a motor turns only while armed", with these limits:
   - only while disarmed, and never in the first 10 s after boot;
   - one output at a time, at most 3 s per command; a new command
     replaces the old one;
   - the throttle is the user's choice (no fixed cap: a motor may need
     more to start under load); the ground station starts at 5 %;
   - the ground station repeats the command every 250 ms with a 0.5 s
     timeout while its button is held, so a lost link stops the motor
     within 0.5 s; the USB link going away stops it at once; arming and
     the RC throttle stick above the bottom (with a receiver connected)
     stop it too;
   - the ground station shows a warning and asks the user to confirm
     with a safety switch ("propellers removed") before the first test,
     as QGroundControl does; the switch resets when the section is left.

### RC arm and modes (core)
6. **Channel order** `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_THR`,
   `RC_MAP_YAW` (default AETR, 1..4: ExpressLRS and CRSF default). The
   ground station can find them with a "move this stick" step; no one
   types them.
7. **Arm switch** `RC_ARM_CH` (default 5, AUX1): arms when it goes from
   low to high with the throttle at the bottom and every arming check
   passing; a switch already high at boot or after a refusal must be
   cycled. Low disarms on the ground; in the air low disarms only below
   idle throttle (Betaflight's "disarm only with throttle low" guard
   against a bumped switch is the safer default). RC loss never disarms
   in the air; the failsafe handles it.
8. **Mode switch** `RC_MODE_CH` (default 6, AUX2) with six positions,
   `RC_MODE1` .. `RC_MODE6` the flight mode for each (ArduPilot's
   `FLTMODEn` idea). The defaults make a 3-position switch work at once:
   low Stabilize, middle AltHold, high PositionHold. The switch acts on a
   change of position, so a mode chosen in the ground station stays until
   the switch moves; a mode the estimator cannot support is refused with
   the reason and the old mode stays. The failsafe overrides both.

### Ground station
9. VEHICLE → **Motors**: frame picture, the safety switch, one row per
   output with "spin", a choice of position and a "reverse" toggle; the
   expected direction is drawn on the picture. Save and reboot.
10. VEHICLE → **Radio** gets a **Modes** card: live switch position, the
    mode for each position, the arm channel, and a "move this stick"
    channel-order step.

## Consequences
- The motor order on the GEPRC F405 becomes right by default; a user who
  wired differently fixes it in a minute without a soldering iron or a
  board file.
- A new kind of command can spin a motor while disarmed; it is limited as
  above and logged as an event in the ground station and on the vehicle.
- New parameters: `OUT1_FUNC` .. `OUT8_FUNC`, `MOT_REV`, `RC_MAP_*`,
  `RC_ARM_CH`, `RC_MODE_CH`, `RC_MODE1` .. `RC_MODE6`.
- Planes and rovers reuse `OUTn_FUNC` with new codes; no second output
  scheme.

## Alternatives
- Writing the direction into the ESC (Betaflight, BLHeli configurator):
  lost when an ESC is replaced and invisible to the flight controller.
- A frame "props out" parameter: covered by reversing all four outputs.
- Remapping in the board file: breaks "a board is one shared file"
  (ADR-0008).
- A fixed throttle cap for the motor test: the owner chose the user's
  throttle plus the other limits instead.
