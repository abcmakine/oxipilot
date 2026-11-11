<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0011: Ground station (OxiDeck) lives in its own repository; the contract is MAVLink 2

**Status:** Accepted (acceptance of MPL-2.0 is pending the project owner)
**Date:** 2026-11-10

## Context
The Tauri v2 GCS prototype was written on the `gcs/tauri-prototip` branch,
in this repository's `gcs/` subdirectory (workspace `exclude`). Tauri's
transitive dependencies include MPL-2.0 crates (`option-ext` at runtime;
`selectors`, `cssparser`, `cssparser-macros`, `dtoa-short` at build time).
`docs/lisanslama.md` §3 rejects MPL in this repository and the `lisans` gate
enforces that. Keeping the GCS here would either break the rule or leave the
gate blind to the GCS.

The GCS also has a different release cycle, CI (desktop, WebView2) and
audience than the autopilot.

## Decision
1. **The GCS moves to its own repository:** `abcmakine/oxideck` (private,
   Apache-2.0), product name **OxiDeck**. History is preserved with
   `git subtree split --prefix=gcs`. The `gcs/tauri-prototip` branch is
   **not** merged into this repository.
2. **The only contract between autopilot and GCS is MAVLink 2** (a network
   protocol; `custom_mode` ordering in `oxi_mavlink::custom_mode`). OxiDeck
   must not depend on GPL crates (`core-*`, `oxi-log`, `sim-runner`).
3. OxiDeck may use the Apache-2.0 `oxi-mavlink` crate (license direction is
   compatible). How it is pulled in (git dependency with CI access, or
   publishing the crate separately) is decided on the OxiDeck side.
4. This repository's license policy (§3, MPL rejected) is unchanged.
   OxiDeck's policy accepts MPL-2.0 only as an **unmodified dependency**;
   that acceptance is pending the project owner's approval.

## Consequences
- The `lisans` gate has no blind spot; there is no Tauri tree here.
- When mode numbers or the message set change, both repositories must be
  updated together. Proposal: a compatibility test in OxiDeck's CI running
  against `sim-runner --mavlink` (next work package).
- OxiDeck has no `.oxl` log viewer (`oxi-log` is GPL); if needed it will be
  solved with a separate converter tool.
