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

Stage SB1 (2026-11-21, last built against main c92f008): the monitor. It
opens no link and sends nothing.

```
cargo build --release --manifest-path extras/stick-bridge/Cargo.toml
extras/stick-bridge/target/release/stick-bridge monitor [--seconds N]
```

It lists the controllers the operating system reports and prints a line
when an axis or a button changes: `controller:code=value`, axes on
`MANUAL_CONTROL`'s scale (-1000..1000), raw, with no dead band. The codes
are what the radio's mapping file will name. Not yet checked with a radio.

## How it will work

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

## Rules of the stick stream

Decided in ADR-0038, built in the later stages:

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
| SB1 | workspace, monitor | the radio listed, its axes and switches printed |
| SB2 | serial link, UDP router, stick stream, mapping file | cable in, battery out: `RC_CHANNELS` follow the sticks |
| SB3 | Bluetooth link, round trip measured | cable out, not armed |
| SB4 | arm and forced-disarm switches | a hop from the radio |

The Bluetooth delay with a human on the sticks is not measured; SB4 does
not start before SB3 has measured it.
