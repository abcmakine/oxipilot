# Add an event or a reject reason

Every decision the core does not carry out leaves an event: a refusal is
never silent, and "why did it not arm" is answered by the log. Events and
reasons are part of three contracts at once: the core types, the log wire
format and the firmware's notices.

## A new event

1. **Type.** Add the variant to `Event` in
   `crates/core-types/src/event.rs` with a doc comment, and give it a
   severity in `Event::severity` (Info, Warning or Critical; the `match`
   there has no wildcard, so the build asks for it).
2. **Raise it** in the core with `events.push(t, Event::...)`. A step holds
   at most `MAX_EVENTS_PER_STEP` (8); beyond that the queue counts drops
   instead of overwriting, so do not raise an event every step while a
   condition holds: raise it on the transition.
3. **Log wire code.** In `crates/log/src/wire/events.rs`, `impl Wire for Event`,
   give it the **next free tag** in both `put` and `get` (today 0..=30 are
   taken). A tag is never reused, also not after a variant is removed:
   an old log would decode into the wrong event.
4. **Schema version.** Raise `oxi_log::SCHEMA_VERSION`
   (`crates/log/src/lib.rs`, now 22): a reader of the old version refuses
   the new log instead of misreading it.
5. **Scenarios.** Add the name to `EventName` in
   `sim/runner/src/scenario_assert.rs` and to `EventName::of` (no wildcard: a
   new `Event` variant does not compile until it is named there), so a
   scenario can assert on it (`check = "events"`, `event = "..."`).
6. **Pilot visible?** If the pilot must see it at once, add a kind to
   `crates/firmware/src/notices.rs`: a constant, an arm in `scan` that
   packs it into `LATEST`, and the text in `take` (at most 50 characters;
   STATUSTEXT has no more). The SITL link (`sim/runner/src/mavlink_link.rs`)
   sends no STATUSTEXT today; it reacts to events only in `after_step`
   (command ACKs, mission ACKs, `MISSION_CURRENT`).
7. **Document** it on the subsystem page and, if a ground station reacts
   to it, in [MAVLink contract](../reference/mavlink.md).

## A new reject reason

1. **Type.** Add the variant to `RejectReason` (same file). It is used in
   `ArmRejected` and `CommandRejected`.
2. **Use it** in `arm_reject_reason` or `handle_command`
   (`crates/core-autopilot/src/arming.rs`, `commands.rs`). For arming, place the check in
   the order that gives the most useful first answer: `arm_reject_reason`
   stops at the first failing check.
3. **Log wire code.** `wire_enum!(RejectReason { ... })` in
   `crates/log/src/wire/tags.rs`: next free number (0..=27 are taken), never
   reused. Raise `SCHEMA_VERSION`.
4. **Text.** `crates/report/src/lib.rs` (`oxi_report`, shared by the
   board's notices and the SITL's `prearm:` line): the array
   `REASONS: [RejectReason; N]` lists every variant, so **raise its size**
   and add the variant, then add the text arm in `reason_text`. `REASONS`
   maps the number in the notice back to the variant; the `match` on
   `Option<RejectReason>` has no wildcard, so a missing text does not
   compile. The text follows `arm refused: ` or `refused: ` in a
   50-character STATUSTEXT: keep it under 37 characters.
5. **Tests**: a behaviour test in the topic's
   `crates/core-autopilot/src/tests/<topic>.rs` (an arm refusal in
   `tests/arming.rs`) that the condition refuses with this reason and that removing the
   condition lets it through.
6. **Document** it in the arming table of
   [Modes, arming and failsafe](../subsystems/modes-and-failsafe.md#arming)
   (reason, condition, STATUSTEXT, test), roadmap B8.

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Severity, log `put`, scenario name, notice text | build (exhaustive matches): `test`, `lint` |
| Log `get` arm missing or tag reused | `test` (the log round-trip tests in `crates/log/src/tests/step.rs`) when a test logs that event; otherwise nothing |
| `SCHEMA_VERSION` not raised | nothing: review it |
| `REASONS` array too small | build (`test`): the array length is the type |
| Variant in the type but not in `REASONS` | nothing: the notice prints `?` |
