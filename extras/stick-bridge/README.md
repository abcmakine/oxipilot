<!-- SPDX-License-Identifier: Apache-2.0 -->
# stick-bridge

A radio plugged into the computer as a USB game controller becomes the
vehicle's sticks over MAVLink (`MANUAL_CONTROL`). An optional tool
(ADR-0038): its own workspace, not built by the gates, not part of a
release.

**State (2026-11-21): stage SB1.** Only the monitor exists. It opens no
link and sends nothing to a vehicle.

```
cargo build --release --manifest-path extras/stick-bridge/Cargo.toml
extras/stick-bridge/target/release/stick-bridge monitor
```

Set the radio to its USB joystick mode first (EdgeTX: plug the cable in
and choose "USB Joystick (HID)"). The monitor lists the controllers and
prints a line whenever an axis or a button changes, each value as
`controller:code=value` (axes -1000..1000). Move one stick or switch at a
time and note its code: that is what the radio's mapping file will name.

Dependencies: `gilrs` (Apache-2.0 OR MIT) and what it pulls in.

The plan, the safety rules of the stick stream and the stages SB2 to SB4
are in `docs/adr/0038-stick-bridge-and-extras.md` and in the book page
`guides/stick-bridge.md`.
