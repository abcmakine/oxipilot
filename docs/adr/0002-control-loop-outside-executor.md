# ADR-0002: The control loop lives outside the async executor

**Status:** Accepted (binding rule)
**Date:** 2026-09-10

## Context
Embassy was chosen for development speed and static task allocation
(ADR-0003). However, async task scheduling is embedded in the state machine
the compiler generates, so WCET (worst-case execution time) analysis is hard.
In the flight control loop, jitter and WCET must be measurable.

## Decision
Two separate paths are defined, and they are not mixed:

- **Deterministic path:** a timer interrupt calls this chain directly:

      estimator.update() -> controller.step() -> allocator.write()

  This chain is not async, contains no await, and does not touch the heap.
  Fixed period, measurable WCET.

- **Async path:** telemetry, flight log writing, GNSS parsing, configuration,
  USB and İHATTYS communication only.

## Consequences
- The WCET of the control path stays measurable; the SIH timing test becomes
  meaningful.
- **This boundary cannot be drawn later.** Once someone says "let me make
  this control step async", the deterministic path is polluted irreversibly.
  For this reason the rule is binding, not a recommendation.
- Fallback plan: if WCET measurements are not satisfactory at the end of
  Phase 1, switching to RTIC stays open. RTIC enforces this separation at the
  language level.
