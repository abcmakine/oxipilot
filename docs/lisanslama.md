# Licensing and intellectual property policy

Technical mistakes can be fixed; license mistakes cannot. This file is binding
policy. Rationale for the decision: [ADR-0004](adr/0004-lisans-katmanlari.md).

## 1. Layers

| Scope | License | Rationale |
|---|---|---|
| `crates/core-*`, `bus`, `params`, `log`, `report`, `drivers`, `platform-*`, `firmware` | GPL-3.0-or-later + commercial | The main value; the subject of the commercial license |
| `sim/runner`, `tools/replay`, `tools/paramgen`, `tools/msp-bench` | GPL-3.0-or-later | They link the core; a binary linked to the core carries the GPL obligation |
| `crates/hal`, `crates/board` | Apache-2.0 | Interface layer; plugin authors should not fear copyleft |
| `crates/mavlink`, `crates/esc` | Apache-2.0 | Protocols (MAVLink 2, the ESC bootloader link): ground stations and tools can use them without copyleft |
| `sim/physics`, `sim/sensors`, `sim/vehicles`, `sim/simlink`, other `tools/*` | Apache-2.0 | Academic use and ease of testing |
| `boards/*`, `mcu/*` | Apache-2.0 | Make it frictionless for manufacturers to add boards |

**Rule:** an Apache-2.0 crate cannot depend on a GPL crate. If a tool needs to
run the core, that tool is GPL (ADR-0004 update).

The first line of every source file is an SPDX identifier:

```
// SPDX-License-Identifier: GPL-3.0-or-later
```

## 2. Clean start: sources that code cannot be taken from

- **Not a single line can be taken from ArduPilot code.** The copyright of a
  GPLv3 derivative work stays with them, and it would make dual licensing
  impossible.
- **Code from PX4 (BSD-3) can be taken, but is not.** If it were, the
  copyright of those parts would not be with the project, and the BSD
  attribution obligation would be carried permanently.
- Both are read **only as reference architecture**. See the
  [clean-room policy](temiz-oda-politikasi.md).

## 3. Third-party dependencies

Accepted: MIT, Apache-2.0, BSD-2/3, Unicode, Zlib, ISC.
Rejected: GPL, LGPL, AGPL, MPL and all commercially restricted licenses.

This rule is scanned in CI. If a GPL/LGPL dependency comes in, the build
breaks; an exception requires writing an ADR.

Deliberate choices:

- **TinyMPC (MIT):** integrates into the GPLv3 core without problems. It is
  tried via FFI in Phase 2, and the ADMM core is ported to Rust before
  Phase 3, because mixed language adds an extra evidence burden in
  certification.
- **InEKF:** the reference implementation is not copied; it is written from
  scratch. The literature is open; references are used only for validation.

## 4. GPLv3 section 6 (anti-tivoization)

For software distributed with a consumer product, providing installation
information is mandatory: the user must be able to load modified firmware onto
the device.

- No problem for hobby boards, since they can already be flashed.
- A serious burden for a closed drone sold to consumers.
- Whether industrial/B2B products count as a "User Product" is debatable; the
  uncertainty itself scares legal departments.

**This is not a flaw; it is the engine of the business model.** The commercial
license buys exactly this uncertainty.

## 5. Linking exception

Linking a plugin to a GPLv3 core counts as a derivative work. To make a plugin
ecosystem possible, an explicit linking exception text will be added to the
core. Uncertainty drives away commercial customers.

**OPEN ITEM (project owner):** The exception text must be written by an
intellectual property lawyer. A template will not be copied.

## 6. Trademark

In practice, a name protects more than the code does.

- TÜRKPATENT: Class 9 (software) + Class 42 (software services).
- Then EUIPO and USPTO (Madrid Protocol).
- A trademark usage policy is published: forks may use the code but not the
  name. This is the standard approach ArduPilot and Betaflight apply.

**OPEN ITEM (project owner):** Trademark application.

## 7. Export control

The Wassenaar General Software Note and EU 2021/821 exclude publicly
available published software from control.

- Open GPLv3 core: because it is published, it is likely to fall outside
  control; free global distribution.
- Closed commercial version and military integrations: may fall in scope;
  separate process.

The EU Article 4 "catch-all" provisions can also cover unlisted items when a
military end use is known. When moving to a military customer, an export
control specialist must be brought in.

## 8. License immutability

GPLv3 has been promised to the project. **The open license of the core is
never changed or withdrawn under any condition.** The commercial license is
sold alongside the open license, not in place of it.
