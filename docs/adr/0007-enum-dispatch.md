# ADR-0007: Driver dispatch uses an enum, not a vtable

**Status:** Accepted. Note (2026-11-27, ADR-0047): the manifest `tier` named below is gone (DM2, DL333); the board file chooses the drivers an image compiles. The enum dispatch stands.
**Date:** 2026-09-10

## Context
Board support comes from runtime configuration (ADR-0008), but dynamic memory
allocation after init is forbidden. These two have to be reconciled.

## Decision
All drivers that go into the build become variants of one enum. The enum is
not written by hand; build.rs generates it from the drivers/manifest.toml
file.

## Consequences
- No allocation, no vtable, calls are resolved statically, and it can be
  shown to an auditor.
- Adding a driver = writing the module + three lines in the manifest.
- Cost: every driver that goes into the build goes into the binary. In Tier 0
  the manifest tier field limits this to a default set (the 6-8 most common
  IMUs, 4 baros, 3 mags, 2 GNSS protocols); a custom build path with
  --board X is open.

## Alternatives and why they were rejected
- Box<dyn Imu>: needs the heap, rejected.
- A 'static mut dyn Imu reference: makes an indirect call through a vtable
  and makes WCET analysis harder.
