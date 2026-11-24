<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0017: Transmitter switches as in PX4; video transmitter control for any transmitter

**Status:** Accepted (2026-11-16)

## Context
Two setup areas worked only for the owner's own hardware or were awkward:

- **Switches.** ADR-0015 gave an arm switch and a six-position mode switch,
  set by typing channel numbers. The owner asked for PX4's model: the user
  assigns functions to the transmitter's switches by moving them.
- **Video transmitter.** Only SmartAudio, only its 2.1 power control, only
  the standard five bands. The owner asked for as many transmitters as
  possible, VTX tables included.

## Decision

### Switches
1. Every switch function has its own channel parameter, 0 = not used:
   `RC_ARM_CH`, `RC_MODE_CH` (ADR-0015), and new `RC_RTL_CH`, `RC_KILL_CH`.
   - **Return:** high asks for Return (the core's usual checks apply); low
     hands the mode back to the mode switch's slot.
   - **Kill:** high stops the motors at once, wherever the vehicle is (an
     emergency stop from the RC source), and arming is refused while it is
     high (`KillSwitch`). It is off by default: a kill switch is a choice.
2. Two functions may not share a channel (`RcChannels`, ADR-0015 audit).
3. The channels are read every step, so a change takes effect at once;
   the ground station finds a channel by watching which one moves
   ("Detect"), as QGroundControl does. Nobody types a channel number.

### Video transmitter
4. **Two protocols**, chosen by `VTX_PROTO` (0 board default, 1 SmartAudio,
   2 IRC Tramp) on the port with the VTX role (ADR-0014; `tramp` is a UART
   protocol like `smartaudio`, bit 6 of `SERn_ALLOW`).
5. **One model for every transmitter** (`oxi_drivers::vtx`): a frequency,
   a power level out of the levels the transmitter has (`Levels`: mW and
   wire value), pit mode. The firmware never names a transmitter:
   - SmartAudio 2.1 lists its levels (dBm); SmartAudio 1 and 2 have the
     four classic ones, selected by a table value (v1) or an index (v2);
     Tramp takes mW, capped by the limit it reports.
   - `VTX_LEVEL` picks the nth level; 0 falls back to `VTX_POWER` (mW,
     rounded down to a level). `VTX_LOW_DISARM` and `VTX_PIT` decide the
     disarmed state; pit mode works on SmartAudio 2.1 (0 dBm, which does
     not make it the power-up state) and Tramp.
   - `VTX_FREQ` (MHz) sets any frequency; `VTX_BAND`/`VTX_CHANNEL` select
     the standard table. SmartAudio is told the table channel when there
     is one (works with locked user frequencies), the frequency otherwise.
6. **The VTX table lives in the ground station**, not in the vehicle
   (Betaflight keeps it in the flight controller): bands, frequencies and
   power labels are names for the user; the vehicle needs a frequency and
   a level number. OxiDeck ships the standard five bands and imports
   Betaflight VTX table files, which exist for nearly every transmitter.
7. The vehicle reports what the transmitter says in two status lines
   (`vtx <proto> [A1] <f>MHz <p>mW Ln/N [pit]`, `vtx levels ... mW`), so
   the ground station lists the real levels.

## Consequences
- New parameters: `RC_RTL_CH`, `RC_KILL_CH`, `VTX_PROTO`, `VTX_FREQ`,
  `VTX_LEVEL`, `VTX_PIT` (54 core parameters).
- A transmitter not seen before works if it speaks either protocol; its
  band table is an import, not a firmware change.
- Verified by host tests only: Tramp, SmartAudio 1/2 power, frequency and
  pit commands. The owner's transmitter is SmartAudio 2.1.
- Not included: MSP VTX (HD systems configure themselves), SmartAudio
  "unlock" for user frequencies, pit mode on SmartAudio 1/2 (it is a
  power-up setting there).

## Alternatives
- VTX table in the vehicle (Betaflight): ~100 parameters or a file system
  for names the vehicle never uses.
- Mode ranges per function (Betaflight's AUX ranges): most flexible, but
  overlapping ranges become the user's problem; PX4's slots were chosen.
