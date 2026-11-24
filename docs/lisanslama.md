# Licensing and intellectual property policy

Technical mistakes can be fixed; license mistakes cannot. This file is binding
policy. Rationale for the decision: [ADR-0040](adr/0040-bsd-3-clause.md),
which supersedes [ADR-0004](adr/0004-lisans-katmanlari.md) (two layers:
a GPL core with a commercial licence, Apache-2.0 interfaces).

## 1. One licence

The whole repository is **BSD-3-Clause**: the core, the platform side, the
firmware, the interfaces, the protocols, the simulation, the tools, the board
and MCU data, the scenarios, the documents and `extras/`. The text is the
root `LICENSE` file; there is no other licence text in the repository.

All rights stay with the project. Contributions need the CLA
(`CONTRIBUTING.md`).

The copyright line is in `LICENSE` and nowhere else:
`Copyright (c) 2026, abcmakine`. The holder is the project owner, under the
name of the GitHub account that owns the repository. If a legal entity takes
over the rights, the line is changed in that one place.

The first line of every source file is an SPDX identifier (in the comment
syntax of the file's language):

```
// SPDX-License-Identifier: BSD-3-Clause
```

Every manifest says `license = "BSD-3-Clause"`. The `lisans` gate checks the
headers, the manifests and the licence file.

There is no licence direction between crates any more. The dependency rule
that remains is architectural: the core cannot see the HAL, the platform or
Embassy (ADR-0003, gate `bagimlilik`).

The ground station OxiDeck is another repository with its own licence
(ADR-0011); this policy does not cover it.

## 2. Clean start: sources that code cannot be taken from

- **Not a single line can be taken from ArduPilot, Betaflight or INAV
  code.** They are GPL; GPL code cannot be published under BSD-3-Clause.
- **Code from PX4 (BSD-3) can be taken, but is not.** If it were, the
  copyright of those parts would not be with the project, and another
  holder's notice would be carried permanently.
- All are read **only as reference architecture**. See the
  [clean-room policy](temiz-oda-politikasi.md).

## 3. Third-party dependencies

Accepted: MIT, Apache-2.0, BSD-2/3, Unicode, Zlib, ISC.
Rejected: GPL, LGPL, AGPL, MPL and all commercially restricted licenses.

This rule is scanned by the `lisans` gate. If a GPL/LGPL dependency comes in,
the build breaks; an exception requires writing an ADR.

Deliberate choices:

- **TinyMPC (MIT):** integrates into the core without problems. It is
  tried via FFI in Phase 2, and the ADMM core is ported to Rust before
  Phase 3, because mixed language adds an extra evidence burden in
  certification.
- **InEKF:** the reference implementation is not copied; it is written from
  scratch. The literature is open; references are used only for validation.

### Third-party data

A data file that is not the project's own work is kept byte for byte in a
folder of its own, with a `README.md` beside it that gives the exact URL,
the date fetched, the SHA-256, the version and validity, and the
publisher's own statement of its terms with that statement's URL. It is
listed here and gets a decision-log row. Accepted: public domain and the
dependency licences above; data under terms that restrict redistribution
or use is not committed. The `lisans` gate does not scan data files; the
generated Rust source derived from them carries the project's SPDX header
and names the data's origin in its header comment.

| Data | Folder | Publisher, version | Terms (publisher's statement) | Recorded |
|---|---|---|---|---|
| World Magnetic Model coefficients and test values | `tools/magtable/data/` | NOAA NCEI with the British Geological Survey; WMM2025, epoch 2025.0, expires 2029-12-31; fetched 2026-11-24 from <https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip>, `WMM.COF` SHA-256 `dfa85978...b075582f` | "The information and software may be used freely by the public" (public domain, not under copyright; 17 U.S.C. 403 notice given), <https://www.ncei.noaa.gov/products/world-magnetic-model> | `tools/magtable/data/README.md`, DL95 |

## 4. What BSD-3-Clause does not give

Stated plainly, because the earlier policy was built on them (ADR-0040,
Consequences):

- **No copyleft.** Anyone may use the code, modified or not, in a closed
  product; they owe the copyright notice, the licence text and the
  disclaimer. A commercial licence therefore has no lever. GPLv3 section 6
  (installation information) and the planned linking exception no longer
  apply.
- **No explicit patent grant.** Apache-2.0 had one; BSD-3-Clause is silent
  on patents.
- **Earlier publications keep their licence.** What was published as
  GPL-3.0-or-later or Apache-2.0 before this change stays so for whoever
  received it.

## 5. Trademark

In practice, a name protects more than the code does. The third clause of the
licence forbids using the project's or its contributors' names to endorse or
promote a derived product without written permission; a registered trademark
goes further.

- TÜRKPATENT: Class 9 (software) + Class 42 (software services).
- Then EUIPO and USPTO (Madrid Protocol).
- A trademark usage policy is published: forks may use the code but not the
  name. This is the standard approach ArduPilot and Betaflight apply.

**OPEN ITEM (project owner):** Trademark application.

## 6. Export control

The Wassenaar General Software Note and EU 2021/821 exclude publicly
available published software from control.

- The published open-source code: because it is published, it is likely to
  fall outside control; free global distribution.
- Closed versions and military integrations: may fall in scope; separate
  process.

The EU Article 4 "catch-all" provisions can also cover unlisted items when a
military end use is known. When moving to a military customer, an export
control specialist must be brought in.

## 7. License immutability

What has been published under an open licence cannot be withdrawn: the
versions published as BSD-3-Clause stay BSD-3-Clause. A change of licence for
later versions is the owner's decision and needs an ADR, as this one did.
