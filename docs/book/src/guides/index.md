# How-to guides

Each guide is a numbered list of every file to touch for one kind of
change, and ends with a table of the [CI gates](../reference/gates.md)
that catch a missed step and the misses that no gate catches. Read
[Life of a control step](../architecture/control-step.md) first; the
[Code map](../reference/code-map.md) finds the function you need.

| Change | Guide |
|---|---|
| A user setting stored across resets | [Add a parameter](add-parameter.md) |
| A message or `COMMAND_LONG` command for the ground station | [Add a MAVLink message or command](add-mavlink.md) |
| A new thing the core reports, or a new reason it refuses | [Add an event or a reject reason](add-event-or-reason.md) |
| A new operator or autonomous mode | [Add a flight mode](add-flight-mode.md) |
| A new chip, or a new kind of sensor | [Add a sensor driver](add-sensor-driver.md) |
| A new flight controller board | [Add a board](add-board.md) |
| Firmware files per board, with and without the bootloader, and their local web pages | [Release files and board pages](release-files.md) |
| A new multirotor layout | [Add a frame type](add-frame.md) |
| A command that takes many steps (calibrations) | [Add a core command that runs over many steps](multi-step-command.md) |
| Connect your own network to the loop through the bus, bounded by ports (planned, ADR-0054) | [Connect a neural network](add-neural-network.md) |

Three rules apply to every guide:

1. **Wire numbers are forever.** A tag in the log (`crates/log/src/wire.rs`),
   a parameter index, a `custom_mode`, a `FRAME_TYPE` code: append, never
   renumber, never reuse. A change to the log's encoding raises
   `oxi_log::SCHEMA_VERSION`.
2. **The core stays pure.** Anything new in the core gets its input from
   `Inputs` or `Config`, keeps its state in `Autopilot`, and reports with
   an event ([Binding rules](../contributing/rules.md)).
3. **The book moves with the code.** The subsystem page, the
   [MAVLink contract](../reference/mavlink.md) and the generated
   parameter page change in the same pull request
   ([Keeping this guide true](../contributing/docs.md)).
