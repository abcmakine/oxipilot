# Code style and language

- **Everything public-facing is English**: file, directory and script
  names, identifiers, test names, doc and code comments, `docs/`, ADRs,
  README, commit messages, PR text, log and error strings. Older Turkish
  content is migrated gradually: translate what you touch, no bulk passes.
- Every source file starts with an SPDX header, `BSD-3-Clause`
  ([Licensing](../architecture/licensing.md)).
- **Units in the field name suffix:** `_rps`, `_mps2`, `_pa`, `_m`,
  `_mm`, `_1e7`, `_us`. No newtype wrappers (they create friction in
  matrix math).
- **Frame in the field name:** `_ned` (world) or `_body`.
- **Tests describe behaviour, not field assignment:** "division by zero
  does not panic", "an unknown position is not a permission".
- `cargo fmt` and `clippy -D warnings` (pedantic set in the workspace
  lints) must be clean.
- **Files stay small, by topic** (DL-new): a source file over about 800
  lines is split by topic, code moved only. `core-autopilot/src/lib.rs`
  (types, constants, `step`) and `firmware/src/main.rs` (statics, the
  loop interrupt, `main`) are thin roots; a new topic gets its own
  module, a new guard goes into `core-autopilot/src/multirotor/guards.rs` or a
  module beside it.
