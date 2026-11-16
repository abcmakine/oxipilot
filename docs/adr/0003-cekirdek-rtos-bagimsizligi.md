# ADR-0003: The core is independent of the RTOS and the hardware

**Status:** Accepted (binding rule)
**Date:** 2026-09-10

## Context
In autopilot projects, decay always starts in the same place: over time the
control code acquires three hidden dependencies: on real time, on real
hardware and on global state. When these leak in, flight behavior and SITL
diverge. Once they diverge, trust in the tests ends. When trust ends, nobody
writes tests, and the project turns into something that is "tested only by
flying".

These dependencies are prevented not by recommendations but by making them
impossible.

## Decision
Three rules are enforced as CI gates:

1. **Core crates cannot see the HAL.** oxi-hal, platform-* or embassy-*
   cannot appear in the dependency tree of the core-* crates.
2. **Time is an argument, not a call.** now(), Instant::now() and millis()
   are forbidden in core code. Time enters the step() function as a
   parameter.
3. **No global mutable state.** No static mut, no singletons, no lazy_static.
   Two autopilot instances must be able to run side by side in the same
   process (needed for swarm simulation and parallel CI).

The central contract:

      impl Autopilot {
          pub fn step(&mut self, t: Timestamp, input: &Inputs) -> Outputs;
      }

No side effects, no I/O, no sleeping, no allocation.

## Consequences
- SITL, SIH, HIL and real flight run **the same code**; only who calls
  step() and who fills Inputs changes.
- The core can be tested on the host with pure unit tests.
- If an RTOS change is needed in Tier 1/2, the cost stays limited to the
  platform layer.
- Cost: extra adapter code and Timestamp conversion in the platform layer.
