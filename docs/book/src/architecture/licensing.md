# Licensing

Full policy: `docs/lisanslama.md` and ADR-0040. In short:

- **Everything in the repository is BSD-3-Clause**: the core, the platform
  side, the firmware, the interfaces, the protocols, the simulation, the
  tools, the board data and the documents. The text is the root `LICENSE`.
- Every source file starts with the SPDX header
  `SPDX-License-Identifier: BSD-3-Clause`, and every manifest says
  `license = "BSD-3-Clause"`. The `lisans` gate checks both.
- Third-party dependencies: MIT, Apache-2.0, BSD, Unicode, Zlib and ISC are
  accepted; GPL, LGPL, AGPL, MPL and commercially restricted licences are
  not. The `lisans` gate scans the dependency trees.
- The ground station OxiDeck is another repository with its own licence
  (ADR-0011).

## What changed with ADR-0040

Until 2026-11-24 there were two layers (ADR-0004): the core, the platform
side, the firmware and the tools that link the core were GPL-3.0-or-later
with a commercial licence next to it, and the interfaces, protocols,
simulation models and board data were Apache-2.0. An Apache crate could not
depend on a GPL crate.

That licence direction is gone, and so is its check in the `bagimlilik`
gate. Its traces in the code are not: the HAL uses `u64` microseconds
instead of the core's `Timestamp` and has its own `ResetCause` that the
firmware maps to the core's (ADR-0010), and the simulation models carry
their own small vector types. The architectural rule is unchanged: the core
cannot see the HAL, the platform or Embassy (ADR-0003).

Two things BSD-3-Clause does not give: copyleft (a closed product may use
the core, so a commercial licence has no lever) and an explicit patent
grant (Apache-2.0 had one).
