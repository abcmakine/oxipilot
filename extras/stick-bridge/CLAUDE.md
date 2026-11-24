# stick-bridge — notes for a session working here

A host tool in its own workspace (ADR-0038): outside the gates and the
main lock file. Decisions: `docs/decision-log.md` rows DL46 to DL55; the
page is `docs/book/src/guides/stick-bridge.md`.

## Files

| File | What |
|---|---|
| `src/main.rs` | command line (`map`, `run`, `monitor`) |
| `src/input.rs` | raw controller input (`gilrs-core`) |
| `src/mapping.rs`, `src/wizard.rs`, `src/app.rs` | the mapping file, the wizard, the window |
| `src/launch.rs` | the window's Connect: the bridge as a second process, its lines to `stick-bridge.log` |
| `src/stream.rs`, `src/switches.rs` | sticks and the arm and stop switches, as pure logic with tests |
| `src/bridge.rs` | the link, the router, the status line |
| `src/tunnel.rs`, `src/ble.rs` | Bluetooth to a Crazyflie (CRTP port 10, 18-byte pieces, one value per 45 ms) |
| `src/framer.rs` | MAVLink 2 frames cut by length |

## Build and check

```
cargo fmt
cargo clippy --all-targets -- -D warnings     # pedantic is on
cargo test
cargo build --release
```

A running `stick-bridge.exe` locks its own file: when the owner has the
window open, build with `--target-dir target/NAME` and say which path to
run. Each such folder is about 1 GB: delete the ones no longer used.

## Rules

- `unsafe` is forbidden here.
- The arm switch arms the vehicle and the stop switch disarms it: a
  session never runs `run` against a vehicle; that is the coordinator's,
  with the owner's word. `map`, `monitor`, the tests and a `udp:` link
  with no vehicle behind it are free.
- Windows reports an axis only after it has moved: an unmoved throttle is
  sent as zero (`stream.rs`).
