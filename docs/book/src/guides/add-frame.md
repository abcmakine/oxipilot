# Add a frame type

One firmware flies every multirotor frame; `FRAME_TYPE` picks the frame
at boot (ADR-0016). A frame is a table of motor positions and spins,
kept identical in the core and in the simulator. Background:
[Control and allocation](../subsystems/control.md#frames-adr-0016).

## Steps

1. **Geometry, core.** In `crates/core-vehicle/src/frame.rs`: a `Frame`
   variant with the next code (codes are stored in `FRAME_TYPE` and in
   logs: never renumber), a `const` table of `(forward, right, yaw sign)`
   per motor on a unit arm, the arm in `Frame::geometry`, and the variant
   in `Frame::ALL`. The yaw sign is the reaction torque of the motor's
   spin: +1 for a propeller turning counter-clockwise seen from above.
   List the motors in Betaflight's order for that frame, so a board wired
   for Betaflight works with the default output map. At most
   `MAX_FRAME_MOTORS` (8) motors: one DShot driver drives at most 8
   outputs (`platform_embassy::dshot::MAX_MOTORS`). `OUTn_FUNC` exists for
   16 outputs and its motor codes go to 12 (ADR-0048 AO2; see
   [Outputs](../subsystems/outputs.md)), but a frame table still has 8
   motors at most.
2. **Allocation.** Nothing to write: `MultirotorParams::effectiveness`
   builds the frame's effectiveness matrix from the table and
   `core_allocation::Mixer` inverts it at boot (ADR-0019). The tests in
   `crates/core-allocation/src/tests.rs` loop over `Frame::ALL`: B against
   `torque_from_thrusts`, `B · M = I`, an equal collective share per motor
   (the roll/pitch fitting step assumes it; a frame that breaks it needs
   allocation work first). A frame
   that cannot give roll, pitch, yaw and thrust gets no mixer and does not
   arm.
3. **Geometry, simulator.** The same table in `sim/vehicles/src/lib.rs`,
   `pub mod frames`, and its code in `frames::geometry` (an unknown code
   falls back to quad X there, so a missing arm flies the wrong frame
   silently). A test in `sim/runner/src/tests_stabilize.rs` compares both
   sides for every frame in `Frame::ALL`.
4. **Log.** `wire_enum!(Frame { ... })` in `crates/log/src/wire/tags.rs` (the
   frame is in the logged vehicle): next free number, and raise
   `oxi_log::SCHEMA_VERSION`.
5. **Parameter.** Raise `max` of `FRAME_TYPE` in
   `crates/core-autopilot/src/params/platform.rs` (`OutputParams`) and add the frame to its
   description; regenerate the parameter page
   (`cargo run -p paramgen -- --write docs/book/src/reference/parameters.md`).
   The default output map needs no change: for every frame except quad X,
   `OUTn_FUNC = -1` means "output n drives motor n" (`default_out`).
6. **Fly it in SITL.** The test that takes every frame through take-off,
   height hold and landing iterates `Frame::ALL`, so the new frame is in
   it; check that it passes and add a frame-specific test if the frame
   has a weakness (fewer motors, coaxial pairs).
7. **Document** the motor order in the frames table of
   [Control and allocation](../subsystems/control.md#frames-adr-0016).
8. **OxiDeck** draws the frame and its motor numbers for the motor test
   (`ui/js/vehicle.js` in that repository); add the picture there.
9. **On the desk** with props off: motor test per output, order and
   direction against the picture ([Add a board](add-board.md), step 8).

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Core and simulator tables differ | `test` (the comparison in `tests_stabilize.rs`) |
| Log wire enum missing | build (`test`, `lint`) |
| `FRAME_TYPE` range not raised | nothing automatic (SITL picks the frame from its own configuration, not from the parameter): the board refuses the value, check it on the desk |
| Parameter page | `docs` |
| Frame does not fly | `test` (SITL flight over `Frame::ALL`) |
| Motor order on the real vehicle | only the desk |
