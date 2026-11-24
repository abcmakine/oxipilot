# Firmware — notes for a session working here

Outside the main workspace: build from this folder. `src/main.rs` is 3200
lines; search it, do not read it whole.

## Build

```
cargo build --release                                            # default board (GEPRC F405)
OXI_BOARD=../../boards/crazyflie-2-1.toml cargo build --release  # a named board
```

Then `llvm-objcopy -O binary`, then `cargo run --release -p fwstamp -- FILE`
(book `getting-started/board.md`). The code is board-independent; a board
with `app_offset` only moves the link address (Crazyflie: `0x08004000`,
after Bitcraze's bootloader; the GEPRC image at `0x08000000` would
overwrite it).

## Traps

- **A new `static`** goes into `tasks.toml` (the shared-state inventory),
  and the totals in `tools/boardlint/tests/boards.rs` and
  `crates/board/src/placement/tests.rs` change with it.
- **The control step** (`TIM6_DAC` and what it reaches) is under the
  `hotpath` gate: a change there is accepted with `HOTPATH_WRITE=1` and a
  reason in the PR. The size budget is the `boyut` gate.
- **Status texts** rotate through numbered slots in `main.rs` (search
  `slots =`); the bench profile and `RID_REQUIRED` 0 take every other
  second. A text is at most 50 bytes.
- **Events become texts in `src/notices.rs`.** An event not listed there
  is silent on the link (as of 2026-11-24: `RcLost` and
  `GroundStationLost` are).
- No board name in the code: pins, timers, addresses and rates come from
  `boards/*.toml` only.

## Hardware

Flashing, arming, motor commands and any serial or Bluetooth connection
are the coordinator session's, with the owner's word for each. A worker
session builds and tests on the host only.
