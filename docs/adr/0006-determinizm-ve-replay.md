# ADR-0006: Input-complete log and deterministic replay

**Status:** Accepted
**Date:** 2026-09-10

## Context
Most autopilot projects log only **outputs** (estimated state, motor
commands), and so they cannot replay. When replay is impossible, every real
flight stays a single-use data point.

## Decision
The log schema holds enough **inputs** to re-run the core: the whole of
Inputs is logged. That is raw sensor samples, timestamps, RC channels,
incoming commands, parameter changes and the RNG seed.

Determinism rules:

- The RNG is always seeded; the seed is written to the log.
- Ordered structures instead of HashMap; iteration order must not affect
  behavior.
- No parallelism in the core.
- f32 is deterministic if the same operations are done in the same order, but
  FMA fusion and the optimization level can change the result. For this
  reason the golden comparison is made **with a tolerance band**; bit-for-bit
  equality is not expected.

## Consequences
- Every real flight becomes a CI regression test.
- When the estimator changes, its effect can be measured on existing flight
  logs.
- In accident analysis, the question "what was it thinking at that moment" is
  answered exactly.
- Cost: log bandwidth grows; Tier 0 may need external flash.
