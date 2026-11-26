<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0040: The whole of Oxipilot is BSD-3-Clause

**Status:** Accepted (2026-11-24, owner; decision-log row DL56).
Supersedes [ADR-0004](0004-lisans-katmanlari.md). Carried out in one
change: SPDX headers, manifests, the licence text, the policy, the gates.

## Context

- Since ADR-0004 the repository had two licence layers: the core, the
  platform side, the firmware and every tool that links the core were
  `GPL-3.0-or-later` with a commercial licence offered next to it; the
  interfaces (`oxi-hal`, `oxi-board`), the protocol crates, the
  simulation models, the other tools and the board data were
  `Apache-2.0`.
- The split had a price in the code and in the gates. An Apache-2.0 crate
  could not depend on a GPL crate, so the HAL counts time in `u64`
  microseconds and has its own `ResetCause` (ADR-0010), the simulation
  models carry their own vector types, and every tool that touches the
  core or the log schema had to be GPL (`logdec` was an open licence
  question on the roadmap, G7). The `bagimlilik` gate checked the
  direction.
- A plugin linked to a GPLv3 core is a derivative work; the policy listed
  a linking exception, to be written by a lawyer, as an open item. GPLv3
  section 6 (installation information) was a known burden for a closed
  product, and the commercial licence was built on it.
- The project has one owner who holds all rights; nothing was taken from
  another project's code (clean-room policy). The owner can therefore
  relicense the whole of it.
- Before deciding, the owner was told the two things given up (they are
  repeated under Consequences): the lever of the commercial licence and
  the explicit patent grant.

## Decision

1. **Every file of this repository is `BSD-3-Clause`**: the core, the
   platform side, the firmware, the interfaces, the protocols, the
   simulation, the tools, the board and MCU data, the scenarios, the
   documents and `extras/`. There are no layers. (2026-11-26: `extras/`
   no longer exists; its one tool left the repository, DL248.)
2. **One licence text**, `LICENSE` at the root. `LICENSE-APACHE` and the
   GPL text are removed.
3. **Every source file's first line is
   `SPDX-License-Identifier: BSD-3-Clause`**, and every manifest says
   `license = "BSD-3-Clause"`. The `lisans` gate checks both, and that
   the root `LICENSE` is the only licence text.
4. **All rights stay with the project**, as before. Contributions still
   need the CLA (`CONTRIBUTING.md`). The copyright line of `LICENSE` is
   `Copyright (c) 2026, abcmakine`: the holder is the project owner,
   under the name of the GitHub account that owns the repository. If a
   legal entity takes over the rights, the line is changed in that one
   place; source files carry only the SPDX header, no copyright line.
5. **OxiDeck is not part of this decision.** The ground station is
   another repository with its own licence (ADR-0011).
6. **The third-party dependency policy is unchanged**
   (`docs/lisanslama.md` §3): the accepted and the rejected licences are
   the same, and the `lisans` gate scans them as before.
7. **The clean-room policy is unchanged** (`docs/temiz-oda-politikasi.md`).

## Alternatives not chosen

- **BSD-2-Clause.** The same without the third clause, which forbids
  using the project's or its contributors' names to endorse or promote a
  derived product without written permission. The owner wants that
  clause: a name protects more than the code does, and the trademark is
  not registered yet.
- **BSD only for the parts that were Apache-2.0, the core staying GPL.**
  It keeps the commercial lever but also keeps the two layers, the
  direction rule and its gate, the linking exception and the `logdec`
  question; and it gives up the patent grant of the Apache-2.0 parts for
  nothing in return.

## Consequences

- **No copyleft any more, so the commercial licence has no lever.**
  Anyone may use the core, modified or not, in a closed product, and
  owes only the copyright notice, the licence text and the disclaimer. A
  commercial licence can still be offered, but nobody needs one to keep
  their changes closed. Roadmap step G6 stands on other ground now
  (support, certification evidence, the name).
- **No explicit patent grant.** Apache-2.0 had one, with a termination
  clause against patent suits; BSD-3-Clause is silent on patents. The
  interface, protocol and tool crates lose that grant for versions
  published from now on.
- **What was published earlier stays under the licence it was published
  with.** Earlier commits remain GPL-3.0-or-later and Apache-2.0 for
  whoever received them; this decision covers what is published from
  this change on.
- **The rule "an Apache-2.0 crate cannot depend on a GPL crate" is
  gone**, and so is its check in the `bagimlilik` gate. **The
  architectural rule stays**: the core cannot see the HAL, the platform
  or Embassy (ADR-0003), checked by the same gate. The code that the
  licence rule shaped is not changed by this ADR: the HAL keeps `u64`
  microseconds and its own `ResetCause` (ADR-0010), the simulation
  models keep their own vector types. Whether an interface crate may now
  use `core-types` is a separate decision; until one is taken, they stay
  as they are.
- **GPLv3 section 6 and the linking exception no longer apply.** A
  plugin or a closed product needs no exception text; that open item of
  the policy is closed. The `logdec` licence question (roadmap G7) is
  closed too.
- **BSD-3-Clause code can be taken into the project legally now** (PX4
  is BSD-3-Clause), but the clean-room policy still says it is not:
  copied code would bring another holder's copyright notice into the
  tree, and "all rights stay with the project" would stop being true.
  GPL code can still not be taken at all.
- **OxiDeck is unchanged**: GPL-3.0-or-later plus a commercial licence
  (ADR-0011, its 2026-11-14 update). It may now use any crate of this
  repository, not only the former Apache-2.0 ones; BSD-3-Clause is
  compatible with the GPL in that direction.
- **Older ADRs are not rewritten.** ADR-0004 is marked superseded; the
  licence remarks in ADR-0005, 0010, 0011, 0013, 0018, 0024, 0027, 0031
  and 0038, in `docs/work-packages.md` and in `docs/plan/` describe the
  state of their day.
- **Not legal advice.** The CLA text, the trademark and the patent
  question remain with the owner and a lawyer (roadmap G1, G2).
