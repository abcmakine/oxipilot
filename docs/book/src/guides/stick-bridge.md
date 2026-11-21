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

Stages SB1 and SB2 (2026-11-21, last built against main c92f008). Checked
on the host, against the simulator and on the Crazyflie over USB (no
battery, not armed).

```
cargo build --release --manifest-path extras/stick-bridge/Cargo.toml
stick-bridge map [--out FILE]
stick-bridge run --map FILE --link serial:PORT[:BAUD] [--gcs ADDR]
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
(`serial:COM7`, or `udp:ADDR:PORT` to listen for `sim-runner --mavlink`),
sends `MANUAL_CONTROL` at 25 Hz and a ground-station heartbeat at 1 Hz,
and forwards every frame from the vehicle to a ground station on UDP
(default `127.0.0.1:14550`, where OxiDeck's MAVLink source listens) and
every datagram from there to the vehicle. A line a second says whether
the sticks are sent, what the radio and the vehicle report, and how many
frames went each way. **It sends sticks only:** no arm, no disarm, no
mode. The firmware gives the four virtual channels no arm switch
(`RC_ARM_CH` is channel 5), so sticks alone cannot arm.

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
then a throttle or a switch reads as centred. The stream's start rule
(throttle seen at the bottom) is safe against it; the arm switch of stage
SB4 will have to be seen moving before it is trusted.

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
  connection; the bridge will be that one (SB3; today the link is a
  serial port or the simulator's UDP).
- The radio's mapping (which axis is roll, which switch arms) is a TOML
  file next to the tool.

## Rules of the stick stream

Decided in ADR-0038. The first and the third are built (`stream.rs`); the
switches are shown but not acted on until SB4:

- nothing is sent before the throttle was seen at the bottom and the arm
  switch off;
- arming and disarming are commands sent on the arm switch's edges; a
  second switch is the forced disarm;
- the stream stops when the controller disappears or its samples are
  older than 100 ms, and the vehicle's RC-loss rule lands it;
- on a serial link the bridge refuses to arm unless started with an
  explicit flag (no motor runs with the cable in).

## Stages

| Stage | What | Checked by |
|---|---|---|
| SB1 | workspace, monitor, mapping window | done: the owner's Boxer mapped with the window |
| SB2 | serial link, UDP router, stick stream, mapping file | done: on the Crazyflie over USB, battery out, `RC_CHANNELS` follow the sticks |
| SB3 | Bluetooth link, round trip measured | cable out, not armed |
| SB4 | arm and forced-disarm switches | a hop from the radio |

The Bluetooth delay with a human on the sticks is not measured; SB4 does
not start before SB3 has measured it.
