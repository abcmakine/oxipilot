# ADR-0005: Zephyr is not used (bare metal + thin platform layer)

**Status:** Accepted
**Date:** 2026-09-10

## Context
Zephyr offers a wide pool of ready-made drivers and boards. An early draft
gave "not owning the HAL abstraction makes dual licensing harder" as the
reason for rejecting it. **That reason was wrong and has been withdrawn:**
Zephyr is Apache-2.0, the copyright of the code written on top of it stays
entirely with the project, and it does not block GPLv3 + commercial dual
licensing in any way.

## Decision
Zephyr is not used. The real reason follows from the language choice
(ADR-0001):

- Rust support in Zephyr arrived with 4.1.0 (March 2025), is still an
  optional module, and supports only a limited number of targets.
- The support is at the application level: the kernel, the drivers and the
  devicetree layer stay C, and Rust writes the application on top.
- So once Rust is chosen, Zephyr's main attraction (the ready-made driver
  pool) ends up behind FFI.
- Certification gets a mixed-language problem: Ferrocene solves the Rust
  side, but Zephyr's C kernel needs separate evidence.

The mixed path takes on the costs of both sides and gives half the benefits.

## Consequences
- We write the drivers ourselves; this cost is accepted.
- Because the core stays RTOS-independent (ADR-0003), this decision can be
  reversed: if needed, a Zephyr or RTIC platform layer is written and the
  core is not touched.
