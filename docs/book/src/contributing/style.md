# Code style and language

- **Everything public-facing is English**: file, directory and script
  names, identifiers, test names, doc and code comments, `docs/`, ADRs,
  README, commit messages, PR text, log and error strings. Older Turkish
  content is migrated gradually: translate what you touch, no bulk passes.
- Every source file starts with an SPDX header: the core
  `GPL-3.0-or-later`, interfaces, tools and data `Apache-2.0`
  ([Licensing layers](../architecture/licensing.md)).
- **Units in the field name suffix:** `_rps`, `_mps2`, `_pa`, `_m`,
  `_mm`, `_1e7`, `_us`. No newtype wrappers (they create friction in
  matrix math).
- **Frame in the field name:** `_ned` (world) or `_body`.
- **Tests describe behaviour, not field assignment:** "division by zero
  does not panic", "an unknown position is not a permission".
- `cargo fmt` and `clippy -D warnings` (pedantic set in the workspace
  lints) must be clean.
