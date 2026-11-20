# Build and test

Rust is pinned (1.94, `rust-toolchain.toml`); the targets are the host (for
tests and simulation) and `thumbv7em-none-eabihf` (STM32F405).

```sh
cargo test                                   # host tests (workspace)
cargo clippy --all-targets -- -D warnings    # lint gate
cargo check -p <crate> --target thumbv7em-none-eabihf   # no_std check
bash tools/ci/kapilar.sh                     # every gate
bash tools/ci/kapilar.sh lint test           # selected gates
```

`crates/firmware` and `crates/platform-embassy` are **outside** the main
workspace because they build for the MCU only:

```sh
cd crates/firmware && cargo build --release
```

The gates are run locally: GitHub Actions is turned off for the repository
(since 2026-11-20). The workflow `.github/workflows/ci.yml` only calls
`tools/ci/kapilar.sh`, so it would give the same verdict; a new gate is
added to the script and wired into the workflow as one step. See
[CI gates](../reference/gates.md).
