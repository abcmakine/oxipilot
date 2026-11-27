# Sticks from a ground station (`MANUAL_CONTROL`)

## Where the stick bridge went

`extras/stick-bridge` (ADR-0038) was a host program that turned a radio
plugged into the computer as a USB game controller into `MANUAL_CONTROL`
for a vehicle with no receiver, such as the Crazyflie. On 2026-11-26 the
owner took it out of this repository (DL248): its dependencies carried
licences outside the accepted list (embedded fonts under OFL-1.1 and the
Ubuntu font licence, BSL-1.0 crates; `docs/lisanslama.md`).
It is to come back later as a separate structure. Until then the tree
with the tool, its build instructions and its bench notes is kept on the
branch `archive/stick-bridge`.

What ADR-0038 says about the bridge's behaviour on the link (the stream,
the switches, the Bluetooth ordering) stays valid for whoever rebuilds it.

## What the vehicle expects

The firmware's side does not depend on any one sender: a ground station
or any MAVLink program can provide the sticks.

- **The message.** A board that runs no receiver port takes
  `MANUAL_CONTROL` as its RC input, on USB or the radio tunnel, with the
  same AETR mapping as a receiver
  ([MAVLink contract](../reference/mavlink.md),
  [Ground command](../architecture/ground-command.md)). A board with a
  receiver port ignores it.
- **The rate.** The input counts as healthy (`SYS_STATUS`, RC receiver)
  while frames arrive within 500 ms; the bridge sent 25 Hz. Frames that
  stop for `RC_TIMEOUT_T` run the RC-loss chain (ADR-0024 D2): an armed
  vehicle goes to its failsafe. A sender that stops sends nothing else;
  the vehicle's RC-loss rule acts.
- **Arming.** The four virtual channels carry no arm switch (`RC_ARM_CH`
  is channel 5). Arming is by command, `COMPONENT_ARM_DISARM`; whether
  the vehicle arms is its own checks' decision. The forced disarm
  (param2 21196) is honoured in the air.
- **Mode.** `MANUAL_CONTROL` sets no mode: the vehicle flies the mode it
  arms in.
- **The link.** A Crazyflie accepts one Bluetooth connection; a sender
  that holds it has to forward the other frames to a ground station
  itself if both are to run.
