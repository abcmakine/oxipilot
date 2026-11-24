<!-- SPDX-License-Identifier: BSD-3-Clause -->
# World Magnetic Model data (third party)

The files in this folder are not the project's own work. They are kept
byte for byte as the publisher distributes them (`.gitattributes` here
turns off line-ending conversion), and `tools/magtable` reads them to
generate `crates/core-estimator/src/magmodel/table.rs`. Nothing in this
folder is built or run.

| File | What it is | SHA-256 |
|---|---|---|
| `WMM.COF` | WMM2025 coefficients (header `2025.0 WMM-2025 11/13/2024`, degree and order 1..12) | `dfa8597825af4e0b87ff4198a5b4fb661b3c49f4cd090cd0164e0259b075582f` |
| `WMM2025_TEST_VALUES.txt` | The publisher's 12 test points (2025.0 and 2027.5, height 0 and 100 km) | `ae289c94e2200e4deeae2dfdedf543a8a0e93096512b30d6a754199731f570d0` |
| `WMM2025_TestValues_100.txt` | The 100 test points of the coefficient package (file `WMM2025_TestValues.txt` there, renamed so that it does not clash with the one above on a case-insensitive file system) | `e6975b093dddeb6153e0b23cc418425c438167e7c5b1dd795da379cb654f5819` |

**Source.** NOAA National Centers for Environmental Information (NCEI),
the model's official publisher; the model is produced by NCEI with the
British Geological Survey. Fetched on 2026-11-24 from:

- <https://www.ncei.noaa.gov/sites/default/files/2024-12/WMM2025COF.zip>
  (SHA-256 of the zip `2e76569370d081f2cd7919490218bd094ca9afde347b198eff5621e0af460d03`;
  `WMM.COF` and the 100-point file were taken from it, its
  `WMM2025.COF` is identical to `WMM.COF`), linked from
  <https://www.ncei.noaa.gov/products/world-magnetic-model/wmm-coefficients>;
- <https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025_TEST_VALUES.txt>,
  linked from <https://www.ncei.noaa.gov/products/world-magnetic-model>.

**Model and validity.** WMM2025, epoch 2025.0, released on
2024-12-17; the publisher states that it expires on 2029-12-31. The next
model (WMM2030) is expected at the end of 2029; the table is regenerated
then (developer book, estimator page, "World magnetic model").

**Terms.** On <https://www.ncei.noaa.gov/products/world-magnetic-model>
the publisher states: "The WMM source code is in the public domain and not
licensed or under copyright. The information and software may be used
freely by the public." The same note asks, under 17 U.S.C. 403, that a
copyrighted work consisting predominantly of U.S. Government material
identify that material and state that it is not subject to copyright
protection. This repository is not predominantly such material; the notice
is given anyway, here and in the header of the generated table: the
coefficient and test-value files in this folder, and the values in
`magmodel/table.rs` derived from them, are U.S. Government material from
the World Magnetic Model and are not subject to copyright protection. The
project's BSD-3-Clause licence covers the project's own work (the tool and
the lookup code), not these files.
