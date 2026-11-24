<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0039: Whether arming needs Remote ID is a parameter

**Status:** Accepted (2026-11-21, owner: "make this a full-throttle test
now", then "yes, start with the ADR" to the proposal below). Built and
tested on the host; on the Crazyflie 2.1 since 2026-11-21 (DL55), not
flown.

## Context

- The firmware knows two compliance profiles (ADR-0005, book
  `subsystems/compliance.md`): **regulated** (Remote ID confirmed before
  arming; the firmware default) and **bench** (`BENCH_PROFILE`: no Remote
  ID, motors squeezed to at most 50 %, disarmed after 60 s, arming
  allowed on USB power). A third, `ComplianceConfig::sitl()`, is the
  regulated one without the Remote ID requirement and is used by the
  simulator only.
- A vehicle without a Remote ID transmitter therefore cannot fly at all:
  regulated refuses to arm, bench cannot fly (it is built so that it
  cannot stand in for a flight). The Crazyflie 2.1 has no transmitter;
  its hops so far used the thrust hop, which the bench cap exempts. The
  owner now flies it from a radio (ADR-0038) and wants the whole throttle.
- Project position DL22: Oxipilot sits between hobby and industry. A
  safety or compliance rule must not ground a pilot who only wants to
  arm, fly and land; the strict behaviour is there, chosen by parameter.
- Where Remote ID is not required by law (indoors, small vehicles below
  the regulation's threshold, test ranges), requiring the transmitter
  protects nobody.

What the references do (reading log 2026-11-21):

- **PX4:** `COM_ARM_ODID` (commander parameters): 0 disabled, 1 warning
  only, 2 error (arming refused), 3 to 5 also an action in flight. The
  default is 0.
- **ArduPilot:** `DID_ENABLE` of `AP_OpenDroneID`: 0 disabled, 1 enabled.
  The default is 0, and the library is compiled only into builds made
  for it.

Both make it the operator's setting and both default to off.

## Decision

1. **A parameter, `RID_REQUIRED`** (bool, default **true**, changed while
   disarmed, read at boot like `BENCH_PROFILE`, stored in flash). True is
   today's behaviour: arming is refused until a Remote ID broadcast is
   confirmed. False: arming does not look at Remote ID.
2. **The default stays strict**, unlike the two references: the firmware
   is written for a regulation that asks for Remote ID (plan, SHT-İHA),
   so not broadcasting has to be somebody's deliberate act. Turning it
   off is the operator's declaration that the flight needs none.
3. **Nothing else changes with it.** The geofence, every arming check and
   every failsafe are as in the regulated profile; there is no motor cap
   and no time limit, and the hold on USB power or charging stays (the
   bench profile's waiver is the bench profile's alone). In the core this
   is the configuration the simulator already runs
   (`remote_id_required: false`), under a name of its own:
   `ComplianceConfig::without_remote_id()`.
4. **`BENCH_PROFILE` wins.** With both set the vehicle runs the bench
   profile, as before.
5. **It is visible.** The log header already records
   `remote_id_required`; the firmware sends a WARNING status text every
   other second while the requirement is off (`REMOTE ID NOT REQUIRED
   (RID_REQUIRED 0)`), in the place where the bench profile announces
   itself.

## Alternatives not chosen

- **Raising the bench profile's limits** (motors to 100 %, no time
  limit). The bench profile exists so that a desk setting cannot become a
  flight setting; its two control rules (no hover-thrust learning, torque
  not cut on the ground) and its USB-power waiver are wrong in flight.
- **PX4's and ArduPilot's default (off).** See decision 2.
- **A build feature** instead of a parameter. A hobby pilot does not
  build firmware (DL22), and the choice would not be in the log.
- **PX4's levels** (warning only, actions in flight). No transmitter
  driver exists yet (the broadcast is a link state fed by the platform);
  levels belong with it.

## Consequences

- A vehicle without a transmitter can fly with every limit of normal
  flight in force. On the Crazyflie this is the first time the stick
  modes run off the bench profile: hover-thrust learning, the landed
  rule that cuts torque on the ground, and the touchdown handling
  (ADR-0036) have been seen there only in hops. That flight is still to
  be made.
- The responsibility for flying without Remote ID where the law asks for
  it is the operator's; the parameter's description says so.
- One more parameter (97). Stored tables of older firmware load as
  before: the new entry takes its default.
