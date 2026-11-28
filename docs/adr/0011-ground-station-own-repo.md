<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0011: Ground station (OxiDeck) lives in its own repository; the contract is MAVLink 2

**Status:** Accepted; licensing updated 2026-11-14 (see the end)
**Date:** 2026-11-10

## Context
The Tauri v2 GCS prototype was written on the `gcs/tauri-prototip` branch,
in this repository's `gcs/` subdirectory (workspace `exclude`). Tauri's
transitive dependencies include MPL-2.0 crates (`option-ext` at runtime;
`selectors`, `cssparser`, `cssparser-macros`, `dtoa-short` at build time).
`docs/licensing.md` §3 rejects MPL in this repository and the `licence` gate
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
- The `licence` gate has no blind spot; there is no Tauri tree here.
- When mode numbers or the message set change, both repositories must be
  updated together. Proposal: a compatibility test in OxiDeck's CI running
  against `sim-runner --mavlink` (next work package).
- OxiDeck has no `.oxl` log viewer (`oxi-log` is GPL); if needed it will be
  solved with a separate converter tool.

## Update 2026-11-14: OxiDeck relicensed (owner's decision)
OxiDeck moved from Apache-2.0 to **GPL-3.0-or-later plus a commercial
licence**, the same model as this repository's core (`docs/licensing.md`
§8), merged as `abcmakine/oxideck#1`. The open MPL-2.0 question is
settled there: the only MPL crate in the shipped binary (`option-ext`) is
replaced by a clean-room crate of OxiDeck's own, and MPL-2.0 remains only
in four named build-time crates that never reach the executable;
OxiDeck's own licence gate (`tools/licence-kapisi.sh`) checks it.
Contributions to OxiDeck need a CLA. The decisions above stand: separate
repository, MAVLink 2 as the contract, and this repository's licence policy
unchanged. OxiDeck can still use the Apache-2.0 `oxi-mavlink`.
