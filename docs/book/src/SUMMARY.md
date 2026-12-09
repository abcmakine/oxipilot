# Summary

[Introduction](introduction.md)

# Getting started

- [Build and test](getting-started/build.md)
- [Simulation (SITL) and replay](getting-started/sitl.md)
- [Running on a board](getting-started/board.md)

# Architecture

- [Life of a control step](architecture/control-step.md)
- [Life of a ground-station command](architecture/ground-command.md)
- [Layers and the core contract](architecture/overview.md)
- [Timing: control loop and I/O](architecture/timing.md)
- [Validation: SITL, replay, HIL](architecture/validation.md)
- [Licensing](architecture/licensing.md)

# Subsystems

- [Estimator (InEKF)](subsystems/estimator.md)
- [Control and allocation](subsystems/control.md)
- [Modes, arming and failsafe](subsystems/modes-and-failsafe.md)
- [The plane (fixed wing)](subsystems/plane.md)
- [Vehicle classes: today and later](subsystems/vehicle-classes.md)
- [Battery monitoring](subsystems/battery.md)
- [Compliance: geofence, Remote ID, bench profile](subsystems/compliance.md)
- [Missions](subsystems/missions.md)
- [Navigation](subsystems/navigation.md)
- [Parameters and storage](subsystems/parameters.md)
- [Input-complete log and replay](subsystems/log-and-replay.md)
- [Board definition and board image](subsystems/board-image.md)
- [Two cores: the Cube Orange+](subsystems/dual-core.md)
- [Drivers](subsystems/drivers.md)
- [Analog OSD](subsystems/osd.md)
- [ESC link and identification](subsystems/esc-link.md)
- [Outputs](subsystems/outputs.md)
- [Firmware boot and watchdog](subsystems/firmware-boot.md)
- [OxiBoot, the bootloader](subsystems/oxiboot.md)

# How-to guides

- [Overview](guides/index.md)
  - [Add a parameter](guides/add-parameter.md)
  - [Add a MAVLink message or command](guides/add-mavlink.md)
  - [Add an event or a reject reason](guides/add-event-or-reason.md)
  - [Add a flight mode](guides/add-flight-mode.md)
  - [Add a sensor driver](guides/add-sensor-driver.md)
  - [Add a board](guides/add-board.md)
  - [Release files and board pages](guides/release-files.md)
  - [Add a frame type](guides/add-frame.md)
  - [Add a multi-step core command](guides/multi-step-command.md)
  - [Connect a neural network](guides/add-neural-network.md)
  - [First flight and tuning](guides/first-flight-tuning.md)
  - [Sticks from a ground station (MANUAL_CONTROL)](guides/stick-bridge.md)
  - [The K3 MAVLink bridge (Gemstone O1)](guides/k3-bridge.md)

# Reference

- [Code map](reference/code-map.md)
- [Glossary](reference/glossary.md)
- [Parameters](reference/parameters.md)
- [MAVLink contract](reference/mavlink.md)
- [Crates](reference/crates.md)
- [CI gates](reference/gates.md)
- [Boot layout and image format](reference/boot-layout.md)

# Contributing

- [Binding rules](contributing/rules.md)
- [Code style and language](contributing/style.md)
- [Clean-room policy](contributing/clean-room.md)
- [Decisions (ADRs)](contributing/decisions.md)
- [Testing and measuring](contributing/testing.md)
- [Support levels](contributing/support-levels.md)
- [Keeping this guide true](contributing/docs.md)
