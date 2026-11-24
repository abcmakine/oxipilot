# ADR-0004: Two license layers: GPLv3 core, Apache-2.0 interface

**Status:** Superseded by [ADR-0040](0040-bsd-3-clause.md) on 2026-11-24 (the whole repository is BSD-3-Clause); accepted 2026-09-10. The text below is kept as it was.
**Date:** 2026-09-10

## Context
The business model rests on GPLv3 + commercial dual licensing. This is
possible only if the copyright is held in one hand (see docs/lisanslama.md
and the CLA). At the same time, contributions of plugins, ground station and
board definitions must not be blocked by fear of copyleft.

## Decision
The repository has two license layers:

| Scope | License |
|---|---|
| crates/core-*, bus, params, log, drivers, platform-*, firmware, sim/runner, tools/replay | GPL-3.0-or-later (+ commercial) |
| crates/hal, crates/board, sim/physics, sim/sensors, sim/vehicles, other tools/*, boards/*, mcu/* | Apache-2.0 |

Every source file carries an SPDX header; every Cargo.toml fills in the
license field. For third-party dependencies, only MIT / Apache-2.0 / BSD are
accepted; if a GPL/LGPL/AGPL dependency comes in, CI breaks the build.

## Consequences
- Because the interface layer is permissive, a plugin and GCS ecosystem is
  possible.
- Because the core stays GPLv3, the commercial license has something to sell.
- CC0 is not used separately for board definitions: managing a single
  permissive license is simpler, and the CLA already covers data
  contributions.
- GPLv3 section 6 (anti-tivoization) creates an obligation to provide
  installation information in consumer products. **This is not a flaw; it is
  the engine of the business model.** The commercial license buys exactly
  this uncertainty.
- **The license is never changed.** If GPLv3 was promised, it stays GPLv3.

## Update — 2026-09-25: tools that run the core are GPL

The first version counted sim/* and tools/* wholesale as Apache-2.0. However,
sim/runner (the SITL runner) and tools/replay (the log replayer) must link
the GPL core (core-autopilot). A binary linked to the core carries the GPL
obligation and cannot be distributed as Apache.

Decision: these two crates are GPL-3.0-or-later. sim/physics, sim/sensors
and sim/vehicles, which do not link to the core, stay Apache-2.0; academic
users can use the physics and sensor models without copyleft. The price:
because Apache crates cannot use the GPL core-types, the simulation carries
its own small vector/quaternion types; the conversion from sim types to
core-types is done inside the GPL sim/runner.

General rule: **an Apache-2.0 crate cannot depend on a GPL crate.** If a tool
needs to run the core, that tool is GPL.
