# Sticks from a radio on USB (extras)

`extras/` holds optional host tools (ADR-0038). Each is its own cargo
workspace with its own lock file, listed in the root `exclude`: the gates,
`cargo test` and the F405 image do not see them, and their dependencies
stay out of the main tree. They may use the Apache-2.0 interface crates
(`oxi-mavlink`, `oxi-crtp`) by path and nothing of the core. They are not
part of a release and may lag behind main.

The first one is `extras/stick-bridge`: a radio plugged into the computer
as a USB game controller flies a vehicle that has no receiver, such as the
Crazyflie.

## What is built today

Stages SB1 to SB4 (2026-11-21, last built against main c92f008). Checked
on the host, against the simulator and on the Crazyflie over USB and
over Bluetooth (not armed).

```
cargo build --release --manifest-path extras/stick-bridge/Cargo.toml
stick-bridge map [--out FILE] [--link LINK]
stick-bridge run --map FILE --link LINK [--gcs ADDR] [--max-throttle PCT] [--ping]
stick-bridge monitor [--seconds N]
```

**`map`** opens a window that writes the radio's mapping file. It asks for
one movement at a time, with a picture of it, and recognises the movement
by itself: a stick end held for about half a second, a switch flipped on
and back. Nobody presses "next". Under the instruction the window shows
what the vehicle would get (two sticks and the two switches), so a wrong
direction is seen before the file is saved. The controller is read raw
(`gilrs-core`), not through a gamepad layout: a radio's channels 5 and 6
are axes, not an Xbox pad's triggers. `maps/radiomaster-boxer.toml` is a
file written this way.

**`run`** is the bridge. It reads the mapping, opens the vehicle link
(`serial:COM7`, `ble` for a Crazyflie over Bluetooth, or `udp:ADDR:PORT`
to listen for `sim-runner --mavlink`),
sends `MANUAL_CONTROL` at 25 Hz and a ground-station heartbeat at 1 Hz,
and forwards every frame from the vehicle to a ground station on UDP
(default `127.0.0.1:14550`, where OxiDeck's MAVLink source listens) and
every datagram from there to the vehicle. A line a second says whether
the sticks are sent, what the radio and the vehicle report, and how many
frames went each way, and what the last switch edge led to; when the
vehicle sends no RC channels (the radio
link) it says whether the vehicle reports a healthy RC input, that is,
whether the sticks arrive. `--ping` times a parameter read every 2 s.
Arming is by command from the arm switch (below); the firmware gives
the four virtual channels no arm switch of their own (`RC_ARM_CH` is
channel 5). It sends no mode: the vehicle flies the mode it arms in.

**`monitor`** prints the controller's raw axes and buttons as text.

Measured against the simulator (`sim-runner --mavlink`, a stand-in ground
station on UDP): 567 frames forwarded in 7 s, each as one whole datagram;
a parameter list request sent through the bridge was answered (96
parameters); the stream was held back as long as the radio's throttle was
not at the bottom.

On the Crazyflie 2.1 over USB (2026-11-21, battery out, main 39da08d on
the board, a RadioMaster Boxer): before the stream started the board
reported no RC channels; with the throttle pulled to the bottom the
stream started and `RC_CHANNELS` read 1501 1500 1000 1500; roll right
gave channel 1 at 2000, pitch back channel 2 below 1500, yaw right
channel 4 at 2000, throttle up channel 3 rising; 1155 stick frames in
about 46 s (25 Hz). Through the bridge at the same time: 102 of 102
parameters answered, the log stream and all telemetry forwarded as whole
datagrams. The vehicle stayed Disarmed throughout. Not checked: OxiDeck
itself on the UDP side (a stand-in listener was used), and what the
stream's delay is.

A known limit: Windows reports an axis only after it has moved, so until
then a throttle or a switch reads as centred. A throttle that has not
reported yet is therefore sent as zero, and the bridge says so in a line
of its own. **The stick may be anywhere at that moment:** arming is
allowed, and the first movement of the stick sends its real position.

The window opens with the mapping already in its file, if there is one:
nothing is asked again, and "Ask again" goes back a step.

**The Connect button.** Under the save button the window has a field
for the vehicle link (`ble` by default, or what `--link` gave) and a
Connect button. It starts the bridge with the saved mapping as a second
process (`run --map FILE --link LINK`) and shows its last lines;
Disconnect, or closing the window, ends it. Ending it sends nothing: a
vehicle still armed is left to its RC-loss rule. A ground station opened
beside it connects on UDP 127.0.0.1:14550 as before.

## Over Bluetooth (SB3)

`--link ble` (or `ble:ADDRESS`) opens a Crazyflie's Bluetooth link from
the bridge itself; OxiDeck must not hold it. The framing is the one
OxiDeck's profile measured on the device: a value of at most 20 bytes
every 45 ms, written without a response, MAVLink in CRTP port 10 in
pieces of 18 bytes (`oxi-crtp`'s tunnel), a null packet as a poll when
nothing waits. That is about 22 values, 400 bytes, a second each way, for
everything, so the uplink is ordered (`tunnel.rs`):

- only the newest stick frame is kept; one that has not gone up when a
  newer arrives is replaced, never queued;
- stick frames and other frames (heartbeat, the ground station's
  requests) take turns frame by frame;
- a resting yaw (within 40 of 1000 of the centre) is sent as zero. MAVLink
  drops trailing zero bytes and yaw is the last field that is ever
  non-zero, so the stick frame is then 18 bytes, one value; with yaw it
  is 20 bytes and costs a second value.

When the connection is lost, or nothing comes down for 2 s, the bridge
stops with an error. It does not reconnect: the vehicle's RC-loss rule
has acted by then.

On the Crazyflie 2.1 (2026-11-21, cable out, battery in, not armed, main
39da08d, a Windows PC's own adapter):

| What | Result |
|---|---|
| Connection | found by address, held for 75 s and for 35 s; no downlink value lost |
| Stick frames written, yaw centred | 17 to 20 a second |
| Stick frames written, yaw moving | 9 to 14 a second |
| The vehicle's RC input (`SYS_STATUS`, RC receiver healthy) | healthy for the 33 s the stream ran; not healthy while the stream was held back |
| Round trip of a parameter read (`--ping`, 32 answers) | 152 ms at best, median 491 ms, 1488 ms at worst; 4 of 36 unanswered |
| A parameter list asked through the bridge | 54 of 102 arrived in 75 s |
| Frames from the vehicle | 9 to 10 a second |

What this says, and what it does not:

- The stick stream reaches the vehicle over Bluetooth: the RC input stays
  healthy, which needs a frame every 500 ms at least. How many of the
  written frames arrive, and how old a stick is when it does, is **not
  measured**: values are written without a response, and the firmware
  sends no RC channels on the radio and has nothing that answers a stick
  frame. From the pacing alone a stick waits 45 to 135 ms before it is on
  the air.
- The downlink is the narrow side. The vehicle's own telemetry fills it,
  and an answer waits behind it: the half second of the parameter round
  trip is that queue, not the uplink. A ground station on the UDP side
  will see a slow vehicle; a parameter list does not complete while the
  sticks run.
- OxiDeck's plan asks for a round trip under 50 ms at the 95th percentile
  before a human flies through Bluetooth. This link does not meet it by
  the only round trip that can be measured today. Whether it is good
  enough to fly is the owner's decision for SB4, on these numbers.

## How it works

```
radio (USB game controller) -> stick-bridge -> serial or Bluetooth -> vehicle
                                    |
                               UDP, loopback <-> OxiDeck or any MAVLink program
```

- The vehicle side exists already: a board that runs no receiver port
  takes `MANUAL_CONTROL` as its RC input, and 0.5 s without it is RC loss
  (see [Ground command](../architecture/ground-command.md) and the
  [MAVLink contract](../reference/mavlink.md)). The firmware does not
  change.
- The bridge owns the vehicle link, adds its stick stream and forwards
  every other frame both ways to a UDP port, so a ground station still
  sees telemetry and can command. A Crazyflie accepts one Bluetooth
  connection; the bridge is that one.
- The radio's mapping (which axis is roll, which switch arms) is a TOML
  file next to the tool.

## Rules of the stick stream and the switches

Decided in ADR-0038 and built (`stream.rs`, `switches.rs`, each with its
tests):

- The stream starts as soon as the link and the controller are there,
  whatever the sticks and switches say. (Until DL53 it waited for the
  throttle at the bottom with both switches off.) A switch left on
  still does not arm: arming is an edge.
- **The arm switch arms the vehicle.** Off to on asks the vehicle to arm
  (`COMPONENT_ARM_DISARM`), only while the stream runs, the throttle is
  at the bottom and the stop switch is off; an edge that does not meet
  this is dropped and the switch has to be cycled. The request is
  repeated up to five times, 400 ms apart, until the vehicle reports
  armed, and never again after that: a vehicle that disarmed itself is
  not armed again by a switch left on. Whether it arms is the vehicle's
  decision (its own checks).
- **Off is off.** The arm switch going off, and the stop switch being on,
  send the forced disarm (param2 21196, honoured in the air), every
  250 ms until the vehicle reports disarmed. This is what an RC arm
  switch does on a board with a receiver.
- `--max-throttle` cuts the top of the stick off (not rescaled). The
  default is 100, no limit (65 until DL53).
- The stream stops when the controller disappears; no command is sent
  then, the vehicle's RC-loss rule lands it, and the arm switch has to be
  seen off again before it can arm.
- On a serial link the arm switch only disarms (no motor runs with the
  cable in), unless `--arm-on-cable` says the propellers are off.
- Over Bluetooth a command goes up before sticks and other frames, after
  the frame in progress only, and is never refused by a full queue.

On the Crazyflie 2.1 over Bluetooth (2026-11-21, cable out, battery in,
the vehicle weighted down, `--max-throttle 0`, so the motors only idled):

| Step | Seen in the bridge's log |
|---|---|
| Arm switch on | two or three arm requests, then the vehicle reports Stabilize, armed, about 1 s after the switch |
| Left armed at idle | the vehicle disarms itself after 5 s (`DISARM_IDLE_T`); the switch still on does not arm it again |
| Arm switch off after 2 s | five forced disarms, 250 ms apart, until the heartbeat says disarmed |
| Stop switch on after 2 s | four forced disarms until the heartbeat says disarmed |
| Arm switch cycled with the stop switch on | no arm request |

The owner saw the motors start and stop on the switches. How long a motor
runs on after the switch is not measured: the bridge sees the disarm only
in the next heartbeat (one a second, through the slow downlink), which is
why it repeats the command for about a second. In one of the 60 status
lines of that run the vehicle reported its RC input not healthy, between
two switch tests: at least once the sticks did not arrive for 500 ms.
With the vehicle armed that is its RC-loss failsafe. Cause not known.

A fault found in this run and fixed: with `--max-throttle 0` the limited
throttle (always zero) was what the arm rule saw, so "throttle at the
bottom" did not look at the stick. Only the frame that is sent is limited
now.

With `--max-throttle 30` on the same weighted vehicle the same day the
owner judged the response to the sticks good; arms ran 9 s and 5 s
cleanly, and an arm with the throttle up was refused. Once, in the first
arm with the stick at the top, the vehicle went to SafetyOverride and
reported no sticks arriving, then disarmed, while the bridge was writing
18 to 19 stick frames a second. Cause not known; the vehicle's status
text was not captured then (the bridge prints it since). A later run
meant for a free flight did not arm: the throttle had not been moved, so
the start rule of that time held the stream back. That run showed the
board announcing its bench profile (`BENCH_PROFILE`: motors capped at
50 %, armed for 60 s at most); whether to fly under it is the owner's
decision.

Changed after these runs on the owner's word (DL53): no start rule, no
throttle limit by default, and a Connect button in the mapping window.
None of the three has been tried on the vehicle yet.

## Stages

| Stage | What | Checked by |
|---|---|---|
| SB1 | workspace, monitor, mapping window | done: the owner's Boxer mapped with the window |
| SB2 | serial link, UDP router, stick stream, mapping file | done: on the Crazyflie over USB, battery out, `RC_CHANNELS` follow the sticks |
| SB3 | Bluetooth link, round trip measured | done: sticks arrive; a parameter round trip is 0.5 s (median), see above |
| SB4 | arm and forced-disarm switches, throttle limit | built; arming and both ways of disarming seen on the weighted vehicle at idle (2026-11-21). Throttle from the radio at 30 % on the weighted vehicle: response good, one unexplained SafetyOverride (DL52). Free flight: not yet |

SB4 was built on the owner's word after SB3's numbers (DL50): try it with the
vehicle weighted down, and learn from that.
