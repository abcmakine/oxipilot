<!-- SPDX-License-Identifier: Apache-2.0 -->
# stick-bridge

A radio plugged into the computer as a USB game controller becomes the
vehicle's sticks over MAVLink (`MANUAL_CONTROL`). An optional tool
(ADR-0038): its own workspace, not built by the gates, not part of a
release.

**State (2026-11-21): stages SB1 and SB2.** Mapping window, monitor, and
the bridge over a serial port or to the simulator. The bridge sends
sticks only: no arm, no disarm, no mode. Bluetooth (SB3) and the arm and
stop switches (SB4) are not built.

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

`stick-bridge monitor` prints the controller's raw axes and buttons.
`--link udp:127.0.0.1:14560` listens for `sim-runner --mavlink
127.0.0.1:14560` instead of a board.

Dependencies and their licenses: `gilrs-core` (Apache-2.0 OR MIT), `eframe`
and `egui` (Apache-2.0 OR MIT), `serial2` (BSD-2-Clause OR Apache-2.0),
`oxi-mavlink` (this repository, Apache-2.0), and what they pull in.

The plan, the safety rules of the stick stream and the stages are in
`docs/adr/0038-stick-bridge-and-extras.md` and in the book page
`guides/stick-bridge.md`.
