# ADR-0001: Implementation language is Rust

**Status:** Accepted
**Date:** 2026-09-10

## Context
The autopilot software must run on F405-class hardware (1 MB flash / 192 KB
RAM). It must also be able to enter a certification path that targets
DO-178C DAL C later. C/C++ is the dominant language in this field, but memory
safety bugs in flight control software are a direct risk to life and property.

In 2023, "certification with Rust" was a risk item. In 2026 the situation has
changed: Ferrocene, the first Rust toolchain qualified by TÜV SÜD, covers
ISO 26262 ASIL D, IEC 61508 SIL 3 and IEC 62304 Class C, and supports
customer certification work for DO-178C DAL C. The bare-metal Armv7E-M
target is supported, so STM32F4/F7/H7 are directly in scope.

## Decision
All core, driver and platform code is written in Rust. Use of unsafe is
limited to the platform layer, and every block must be justified
(clippy::undocumented_unsafe_blocks is enabled as a warning).

## Consequences
- Memory safety bugs are eliminated at compile time.
- svd2rust makes a new MCU port cheap: the PAC is generated automatically
  from the SVD.
- The embedded-hal standard trait surface gives a ready-made ecosystem.
- Cost: the pool of embedded Rust developers is narrower than for C.
  Countermeasure: academic collaboration, good documentation, a small pool
  of "good first issue" tasks.
- The language is the project's only deliberate lock-in point. Lock-in to an
  RTOS has been rejected separately (see ADR-0003).

## Alternatives and why they were rejected
- C/C++: the ecosystem is broad, but there is no memory safety. The technical
  debt of ArduPilot and PX4 largely comes from here.
- Ada/SPARK: strong for certification, but its driver ecosystem and
  contributor pool are too narrow for this project.
