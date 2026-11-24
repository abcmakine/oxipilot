<!-- SPDX-License-Identifier: BSD-3-Clause -->
# stick-bridge

A radio plugged into the computer as a USB game controller becomes the
vehicle's sticks over MAVLink (`MANUAL_CONTROL`). An optional tool
(ADR-0038): its own workspace, not built by the gates, not part of a
release.

**State (2026-11-21): stages SB1 to SB4.** Mapping window, monitor, and
the bridge over a serial port, over Bluetooth to a Crazyflie, or to the
simulator.

Sticks go out as soon as the link is up. **The arm switch arms the
vehicle** (off to on, throttle at the bottom); the arm switch off, or
the stop switch on, is the forced disarm. Over a serial port the switch
only disarms unless `--arm-on-cable` is given. `--max-throttle` cuts the
top of the throttle off (default 100: no limit). The mapping window has
a Connect button that starts the bridge with the saved mapping. Tried on
a weighted Crazyflie over Bluetooth up to 30 % throttle; not flown.

```
cargo build --release --manifest-path extras/stick-bridge/Cargo.toml
```

1. Set the radio to its USB joystick mode (EdgeTX: plug the cable in and
   choose "USB Joystick (HID)").
2. `stick-bridge map --out maps/my-radio.toml`: a window asks for each
   stick and switch in turn and writes the mapping file.
3. `stick-bridge run --map maps/my-radio.toml --link serial:COM7`: the
   sticks go to the vehicle; a ground station connects on UDP
   `127.0.0.1:14550` and sees everything the vehicle sends.

`--link ble` (or `ble:ADDRESS`) reaches a Crazyflie over Bluetooth
instead; close any other program that holds its Bluetooth link first.
`--ping` times a parameter read every 2 s.

`stick-bridge monitor` prints the controller's raw axes and buttons.
`--link udp:127.0.0.1:14560` listens for `sim-runner --mavlink
127.0.0.1:14560` instead of a board.

Dependencies and their licenses: `gilrs-core` (Apache-2.0 OR MIT), `eframe`
and `egui` (Apache-2.0 OR MIT), `serial2` (BSD-2-Clause OR Apache-2.0), `btleplug` (MIT / Apache-2.0 /
BSD-3-Clause), `tokio` (MIT), `futures-util` and `uuid` (MIT OR
Apache-2.0), `oxi-crtp` and
`oxi-mavlink` (this repository, BSD-3-Clause), and what they pull in.

The plan, the safety rules of the stick stream and the stages are in
`docs/adr/0038-stick-bridge-and-extras.md` and in the book page
`guides/stick-bridge.md`.
