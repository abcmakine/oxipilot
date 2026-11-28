<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0014: Serial ports - the board states what each port can do, the user chooses

**Status:** Accepted (2026-11-14); point 3 amended the same day (roles, see "Amendment"). Note (2026-11-26, ADR-0045): `MAG_ROT` -1 means the compass is fixed to the board and follows the board's mounting (`BRD_ROT`, `BRD_*_OFF`); ADR-0045 is Proposed, its parameters are built.

## Context
ADR-0008 and plan §5.3 give every UART of a board a `default` function in
the board file, and plan §6.6 assumes most users load the board file and
are done. Nothing let a user say where *they* plugged their receiver, GPS
or video transmitter. On the GEPRC F405 the assignment came from the
owner's Betaflight backup; another user may have wired it differently.

Not every port can carry every function: an STM32F4 UART cannot invert,
so SBUS needs a pad with a hardware inverter (and that pad then breaks
normal signals); some ports bring only TX to a pad (enough for SmartAudio
only). Betaflight lets the user pick a function per port (Ports tab);
ArduPilot has `SERIALn_PROTOCOL`; PX4 picks a port per function
(`GPS_1_CONFIG`, ...) from board-named ports and leaves RC on a dedicated
input. None of them filters the choice by what the port physically is.

## Decision
1. **The board file describes each UART physically**: its pins (TX/RX
   present or not), `rx_inverted` (hardware inverter on the RX pad) and
   its silkscreen `label`. The MCU table says whether the MCU's UART can
   invert (`uart_invert`). `default` stays the board maker's suggestion.
2. **One rule decides what fits** (`oxi_board::ports::check`): MAVLink 2
   and UBX need TX and RX with a normal RX; CRSF needs a normal RX (TX for
   telemetry is optional); SBUS needs an inverted RX (inverter pad or an
   MCU that inverts); SmartAudio needs TX only. It is used in three places:
   `boardlint` rejects a board whose default does not fit; the firmware
   checks the user's choice at boot and leaves an unfit port off with the
   reason in STATUSTEXT; the ground station offers only what fits.
3. **The user's choice is a role per UART**, `SERn_FUNC` (n = UART
   instance; -1 = board default, 0 none, 1 telemetry, 2 RC receiver, 3 GPS,
   4 VTX; the numbers never change). The protocol is a setting of the
   device, not of the port: `RC_PROTO` (0 board default, 1 CRSF, 2 SBUS)
   for the receiver; telemetry is MAVLink 2, GPS is UBX and VTX is
   SmartAudio until a second protocol exists, and each then gets its own
   `*_PROTO`. Disarmed only, stored in flash, applied at the next boot
   (tasks start at boot). A role claimed by two ports runs on the first
   one; the other is reported.
4. **The firmware tells the ground station what each port can do** with
   read-only `SERn_ALLOW` parameters (bit per protocol code: 1 MAVLink 2,
   2 CRSF, 3 SBUS, 4 UBX, 5 SmartAudio; 0 = no such port on this board), served after the core's parameters; the ground
   station needs no copy of the board file or the rule.
5. **The ground station has a Ports step**: one row per existing port, a
   choice of the roles that fit (a role fits when one of its protocols
   does); the receiver protocol is chosen in the radio step, from the
   protocols the RC port allows, and "save and reboot" (PARAM_SET,
   then `MAV_CMD_PREFLIGHT_STORAGE`). It is the first step of a setup flow
   (ports, receiver check, motor order and direction, sensor calibration,
   failsafe), as in QGroundControl and Betaflight Configurator.

## Consequences
- A user can wire the board their way without editing a board file, and
  cannot choose an assignment the hardware cannot do.
- Board image version 2 (a flags byte per UART); old images are refused
  with a readable boot error, and `boardlint` writes the new one.
- New core parameters `SER1_FUNC` .. `SER6_FUNC` and `RC_PROTO`; the core
  does not use them (one table, as in ArduPilot and PX4).
- Later: detecting a function on a port by its traffic (CRSF and UBX have
  clear signatures), offered as a suggestion only.

## Amendment (2026-11-14): roles, not protocols
The first version put protocols in `SERn_FUNC` (CRSF, SBUS, UBX, ...). That
mixed two questions - what is plugged into the port, and which language
that device speaks - and made the port list grow with every protocol.
Betaflight and INAV ask the first on the Ports tab ("Serial RX") and the
second on the Receiver tab; ArduPilot has `SERIALn_PROTOCOL = RCIN` plus
`RC_PROTOCOLS`. Point 3 now does the same. The board file and the rule
(points 1, 2) are unchanged: a board maker still names the device
(`default = "crsf"`), and the firmware checks the resolved protocol against
the port, so SBUS on a port without an inverter is refused as before. The
`SERn_FUNC` numbers changed once here, before any release.

## Alternatives
- Function-first parameters (PX4 style): fine for boards with
  purpose-labelled ports, awkward for small boards with numbered UARTs.
- Editing the board file per user: breaks "a board is one shared file"
  (ADR-0008).
