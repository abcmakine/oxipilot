<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0038: Optional host tools live in `extras/`; the first is a stick bridge that owns the vehicle link

> **Status note (2026-11-26).** The tool was taken out of this repository
> by the owner's decision because of the licences of its dependencies
> (embedded fonts under OFL-1.1 and the Ubuntu font licence, BSL-1.0
> crates; DL248). It is kept on the branch `archive/stick-bridge` and is
> to return as a separate structure; `extras/` no longer exists. What this
> ADR says about the bridge's protocol behaviour (the stick stream, the
> switches, the Bluetooth ordering) stays valid for whoever rebuilds it.
> The decision below is left as it was taken.

**Status:** Accepted (2026-11-21). The owner asked for a way to fly the
Crazyflie from a radio (a RadioMaster Boxer) plugged into the computer,
"without dirtying the main code", in a folder of tools "built by those who
need them and by people doing R&D". Asked whether the tool or OxiDeck
should own the link, the owner left it to the assistant: "whichever is
more functional and does not hold back later development" (DL46). Stages
SB1 to SB3 are built and checked on the Crazyflie, over USB and over
Bluetooth (DL47 to DL49); SB4 is built (DL50) and has armed and disarmed the weighted vehicle at
idle over Bluetooth (DL51) and run it weighted at 30 % throttle (DL52).
It has not flown. DL53 removes the start rule and the default throttle
limit and adds a Connect button to the mapping window.

## Context

- The vehicle side exists (ADR-0024 D2): a board that runs no receiver
  port takes MAVLink `MANUAL_CONTROL` as its RC input
  (`ManualControl::sticks`, AETR), on USB or the radio tunnel; 0.5 s
  without a frame is RC loss and the failsafe lands. No firmware change is
  needed for a human on the sticks.
- OxiDeck streams `MANUAL_CONTROL` itself on a Bluetooth source (zeros,
  or the scripted thrust hop). A gamepad inside OxiDeck is its plan's
  optional Stage 5 and is not built.
- A Crazyflie accepts one Bluetooth connection. Whoever opens it is the
  only program that talks to the vehicle.
- Owner's rule: no motor runs while the USB cable is in. A flight
  therefore needs the Bluetooth link; USB serves only checks without
  motors.
- A radio in EdgeTX's "USB Joystick" mode is a HID game controller. Its
  axis and button numbers are the radio's and the model's, not known
  before it is plugged in.

## Decision

1. **`extras/` holds optional host tools.** Each is its own cargo
   workspace with its own lock file, listed in the root `exclude` like
   the firmware. `cargo test`, the gates and the F405 size do not see
   them; their dependencies (game controller, Bluetooth, an async runtime
   on the host) never enter the main tree. They may depend on the
   repository's Apache-2.0 interface crates (`oxi-mavlink`, `oxi-crtp`)
   by path and on nothing of the core. `tools/` stays what it is: tools
   the gates or the build need.
2. **What `extras/` promises.** It builds with the pinned toolchain
   (`cargo build --release --manifest-path extras/<tool>/Cargo.toml`);
   it has an SPDX header, a README and a page in the book. It is not
   part of a release, is not built by the gates, and may lag behind main;
   its page says against which commit it was last built.
3. **The stick bridge owns the link and routes it.** `extras/stick-bridge`
   opens the vehicle link itself (a serial port, or Bluetooth through
   the CRTP tunnel of `oxi-crtp`), adds its own `MANUAL_CONTROL` stream,
   and forwards every other MAVLink frame both ways to a UDP port on the
   loopback address. OxiDeck, or any other MAVLink program, connects
   there as it would to a simulator. Neither OxiDeck nor the firmware
   changes.
4. **Why not through OxiDeck.** OxiDeck would need an input for outside
   sticks, the tool would work with OxiDeck only, and a second consumer
   of the link (a script, a recorder, another ground station) would need
   the same again. A router serves all of them and stays useful when
   OxiDeck grows its own gamepad page; the two do not exclude each other.
5. **The radio's mapping is data.** Which axis is roll, which switch
   arms: a TOML file per radio next to the tool, not code. The tool has a
   monitor mode that prints what the controller reports, from which that
   file is written. Since DL47 that file is written by a window
   (`stick-bridge map`) that asks for one movement at a time and
   recognises it by itself; the controller is read raw, without a
   gamepad layout.
6. **Safety rules of the stream** (built; the book page has them as
   built, with two additions of DL50: the arm switch going off is the
   forced disarm, as an RC arm switch, and the throttle sent is
   limited, 65 % by default; and two withdrawals of DL53 on the owner's
   word: the first rule below is gone, the stream starts with the link,
   and the throttle limit is off unless asked for):
   - nothing is sent before the throttle has been seen at the bottom and
     the arm switch off;
   - arm and disarm are `COMMAND_LONG`s sent on the arm switch's edges;
     a second switch sends the forced disarm;
   - the stream stops when the controller disappears or its samples are
     older than 100 ms: the vehicle's own RC-loss rule then lands it;
   - on a serial link the tool sends sticks but refuses to arm (the
     cable rule), unless started with an explicit flag for a board
     without propellers.
7. **Stages.** Each ends on something that can be checked.

   | Stage | What | Checked by |
   |---|---|---|
   | SB1 | the workspace, the monitor mode | the owner's radio listed, axes and switches printed |
   | SB2 | serial link, UDP router, the stick stream; the mapping file | cable in, battery out: `RC_CHANNELS` follow the sticks, OxiDeck on UDP shows telemetry |
   | SB3 | Bluetooth link; round trip measured | cable out, not armed: the same, and the measured delay |
   | SB4 | arm and forced-disarm switches | a hop from the radio, each step asked from the owner |

## Consequences

- OxiDeck on UDP does not stream its own virtual sticks, so the two
  never fight over the RC input. Its thrust-hop panel (which drives
  those sticks) is not usable through the bridge; the radio replaces it.
- The Bluetooth code exists twice (OxiDeck's `ble_link.rs` and the
  bridge). The tunnel itself is shared (`oxi-crtp::tunnel`).
- A human flies through a Bluetooth link whose delay is not measured.
  OxiDeck's plan sets 50 ms at the 95th percentile as the bar for manual
  flight; SB3 measures it before SB4 is started.
- The `lisans`, `bagimlilik` and `unsafe` gates do not cover `extras/`.
  Dependencies are still chosen from permissive licenses and named in
  the tool's README.

## Alternatives not taken

- **A gamepad page in OxiDeck (its Stage 5).** Fewer lines, but in the
  ground station's main code, which the owner asked to keep clean; not
  excluded for later.
- **The tool feeds OxiDeck over MCP.** Works only while OxiDeck runs
  with its command server on; 25 Hz of HTTP calls for a flight control
  input.
- **A workspace member under `tools/`.** Its dependencies would enter
  the main lock file and the license and dependency gates.
