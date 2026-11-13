# CI gates

`bash tools/ci/kapilar.sh [gate...]` runs them (all by default); CI runs
each as one step. Gate names are still Turkish (`kapilar` = gates); they
are migrated gradually.

| Gate | Checks |
|---|---|
| `bicim` | `cargo fmt --all --check` |
| `lint` | `cargo clippy --workspace --all-targets -D warnings` |
| `test` | `cargo test --workspace` |
| `nostd` | Core, bus, HAL, drivers and physics build for `thumbv7em-none-eabihf` |
| `bagimlilik` | Dependency direction: no HAL/platform/Embassy under `core-*`; no Apache crate depending on GPL (ADR-0003, ADR-0004) |
| `lisans` | Third-party dependencies have permissive licenses (`docs/lisanslama.md` §3) |
| `yasakli` | No `f64`, no global mutable state, no clock reads, no allocation in the core |
| `boyut` | F405 firmware fits the budget: 1 MB flash, 128 KB RAM |
| `senaryo` | TOML regression scenarios in `scenarios/` |
| `boardlint` | Every board file against the MCU table and driver manifest |
| `jsbsim` | Flight in JSBSim, and its replay identical with zero tolerance |
| `docs` | Parameter reference up to date with the code; the guide builds |
