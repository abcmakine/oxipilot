# ADR-0009: Tiered capability profiles (Tier 0/1/2)

**Status:** Accepted. Note (2026-11-19, ADR-0030): the control row's "INDI" is now PX4's rate PID in the cascade; the tier split itself stands. Note (2026-11-27, ADR-0047): the driver tiers (`tier`, `tier0`/`tier1` features) are gone since DM2 (DL333); the board file chooses the drivers.
**Date:** 2026-09-10

## Context
The same code base must scale from the F405 with 1 MB flash / 192 KB RAM up
to Cortex-A class Linux boards.

## Decision
Three profiles are defined with compile-time feature selection (cargo
feature):

| | Tier 0 | Tier 1 | Tier 2 |
|---|---|---|---|
| Target | F405/F411 | F7/H7 | Linux / Cortex-A |
| Estimation | Reduced InEKF (15 states) | Full InEKF + multi-sensor | VIO / SLAM fusion |
| Control | INDI + cascade | INDI + TinyMPC | + learned policy |
| Redundancy | Single IMU | Multiple IMUs + voting | Dual channel |
| Compliance module | full | full | full |

**Critical principle:** Tier 0 is a first-class citizen, not a "cut-down
version". The compliance module is complete at all three levels; regulatory
compliance is not a premium feature.

## Consequences
- The F405 size budget CI gate is measured on every PR; if the threshold is
  exceeded, the PR is rejected. This single mechanism cuts the "we will fit
  it in later" trap at the root.
- A learned policy is not put in the core: only a fixed-size, heap-free
  inference infrastructure and a safety filter go into the core; the policy
  is a plugin. Certification narrative: a learned policy never goes directly
  to the actuator, it passes through a predictive safety filter.
