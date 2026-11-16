# ADR-0008: Board support is one binary + a runtime board definition

**Status:** Accepted
**Date:** 2026-09-10

## Context
ArduPilot and PX4 need a separate build per board; this grows the
maintenance cost linearly as the number of boards grows. Betaflight's
unified target model solved this problem on the hobby side; the same model
can be carried over to an autonomous autopilot.

## Decision
Board-specific behavior comes from a TOML definition loaded at runtime. A new
board PR contains **only** this file and a "tested on this board" statement.

Validation has three levels:

1. **Schema (CI, offline):** fields, pin names, the referenced bus, and that
   the sensor id exists in the manifest.
2. **Resource conflicts (CI, offline):** tools/boardlint cross-checks the
   board TOML against the capability table in mcu/<name>.toml. Is the same
   pin used in two places, which timer and channel do the motor outputs map
   to, do two peripherals want the same DMA stream, does the selected
   alternate function exist on that pin.
3. **Validation at boot:** at boot the firmware checks whether the driver is
   compiled into this binary and checks the sensor's WHO_AM_I reply; it does
   not fail silently, it produces a readable error in the GCS.

## Consequences
- Adding a new FCU takes hours and needs no code or build.
- **All board definitions are linted on every PR;** when an MCU table is
  fixed, the older boards that break show up immediately.
- **The acceptance rule must be kept strict:** a board that needs a code
  change means either a new sensor or a new MCU; it is split into a separate
  work item. This is where most leaks happen.
