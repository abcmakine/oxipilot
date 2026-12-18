# Add a MAVLink message or command

The vehicle speaks only the MAVLink 2 messages it needs, written from the
specification in `crates/mavlink` (`oxi-mavlink`, `no_std`).
Read [Life of a ground-station command](../architecture/ground-command.md)
first; the contract the ground station relies on is the
[MAVLink contract](../reference/mavlink.md).

## A new message

1. **Definition.** In the file of its area under `crates/mavlink/src/messages/` add a `msg!` block:
   name, `id`, `crc` (the `CRC_EXTRA` byte), `len` (payload bytes without
   extensions) and the fields **in wire order**: sorted by type size,
   largest first, as the MAVLink serialization rules order them;
   extension fields are left out. The macro writes and reads the fields
   in exactly the declared order, little-endian.
2. **CRC extra.** Compute it, do not copy it: add the message to the test
   in `crates/mavlink/src/tests/crc.rs` that calls `crc_extra(name, fields)`
   with the `common.xml` C types and names in wire order, and compares it
   with the constant. (`RC_CHANNELS` and `SERVO_OUTPUT_RAW` are not in
   that test yet.)
3. **Receive it.** Add the message to `known_crc_extra`. The `Parser`
   drops every frame whose id is not listed there (its CRC cannot be
   checked), so a message you only send does not need it, but listing it
   costs nothing and keeps loopback tests possible.
4. **Board.** In `crates/firmware/src/link.rs`, `mavlink_link`:
   - sending: build it in the telemetry loop (the `frames` array has one
     slot per message kind and the loop runs every ~40 ms; pace it with
     `tick` as `RC_CHANNELS` and `SERVO_OUTPUT_RAW` are);
   - receiving: `handle_frame` (`link/frame.rs`) dispatches a received
     frame; frames that are not `COMMAND_LONG` go to `handle_params`
     (`link/parameters.rs`); add a `parse::<YourMessage>()` branch there
     or next to it.
   Never touch the control state from the I/O executor: hand data to the
   control loop through a `Topic` (as `COMMANDS` and `params::CHANGES`)
   and read its results from `OUTPUTS` or `params::TABLE`.
5. **SITL.** Mirror it in `sim/runner/src/mavlink_link.rs`
   (`MavlinkBridge::handle` for incoming, `after_step` for outgoing), so
   the ground station sees one behaviour on both, and add a test in
   `sim/runner/src/mavlink_link/tests_<topic>.rs`.
6. **Contract.** Add the message to the "Messages by side" table in
   [MAVLink contract](../reference/mavlink.md).
7. **OxiDeck** uses the `mavlink` crate's common dialect, so a common
   message decodes there already; showing it is a change in that
   repository.

## A new `COMMAND_LONG` command

1. **Number.** Use the `MAV_CMD` of `common.xml` when one has the same
   meaning; add it to `pub mod cmd` in `crates/mavlink/src/enums.rs`. A
   project-only command uses a `MAV_CMD_USER_*` number and a named constant
   in the firmware (as `CMD_ESC_BEEP`, 31010).
2. **Decide where it runs.**
   - **The core decides** (it changes flight state, or must be in the log
     and replay): add a `Command` variant (see
     [Add an event or a reject reason](add-event-or-reason.md) for the log
     side: `Command` has its own wire tag in `crates/log/src/wire/command.rs`,
     next free number, never reused, and `SCHEMA_VERSION` goes up), handle
     it in `Autopilot::handle_command`, and map the MAVLink fields to it
     in `core_command` (`crates/firmware/src/commands.rs`). Check exact values
     (`param1 == 1.0`), as every existing mapping does: a ground station
     that sends 0.5 must get DENIED, not a guess. Over many steps: see
     [this guide](multi-step-command.md).
   - **The platform decides** (flash, reboot, ESC commands, motor test):
     handle it in `handle_command` before `core_command`, refuse it while
     armed, and re-check the armed flag right before anything
     irreversible (as Save and the bootloader reboot do 50 ms after the
     ACK).
3. **Answer.** Exactly one `COMMAND_ACK` per command (plus a second
   DENIED when a re-check cancels it). For a core command ACCEPTED means
   "handed to the core"; make the verdict visible: an event that
   `notices::scan` turns into a STATUSTEXT, or a change in the heartbeat.
   Unknown commands are UNSUPPORTED.
4. **SITL** mapping in `MavlinkBridge::handle`; its ACK follows the step's
   rejections.
5. **Contract:** a row in the Commands table of
   [MAVLink contract](../reference/mavlink.md).

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Wrong `CRC_EXTRA` | `test`, if the message is in the CRC test; otherwise only a ground station that drops the frame |
| Field order or type wrong | nothing reliable: the round trips in `crates/mavlink/src/tests/round_trip.rs` pass for any order that encodes and decodes alike; check the declared order against `common.xml` by hand, and a ground station on the desk |
| New `Command` without a log tag | build (the wire `match` is exhaustive) |
| Scenario or SITL behaviour | `test`, `scenarios` |
| Board handling | nothing automatic: firmware is checked on the desk ([Testing](../contributing/testing.md#on-the-board)) |
