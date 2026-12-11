# Firmware — notes for a session working here

Outside the main workspace: build from this folder. `src/main.rs` (1050
lines: the statics, boot texts, the loop interrupt `TIM6_DAC`, `main`)
and `src/link.rs` (840) are searched, not read whole. The rest of what
was `main.rs` is split by topic (DL354): `setup.rs` (clocks, IMU and
baro set-up, the loop timer), `io.rs` (`io_main`),
`link.rs` (the MAVLink link loop, stream, log, parameters, transport),
`commands.rs` (`COMMAND_LONG` handling), `usb_io.rs` (USB transfers),
`telemetry.rs` (heartbeat, `SYS_STATUS`, status texts), `control.rs`
(the step's body), `boot.rs` (boot codes, loop rate, platform fault),
`install.rs` (image check, control state), `shared.rs` (the statics no
family owns). Family files: `link/transport.rs` / `link/transport_k3.rs`,
`commands/reset.rs` / `commands/reset_k3.rs`, `sensors/imu_i2c.rs` /
`sensors/imu_i2c_k3.rs`. `sensors.rs` (H7 and K3 sensor bring-up) and
`baro.rs` (the baro task) are shared; `log_host_k3.rs` (the log's RPMsg
endpoint) is the K3's only; the K3 root is `main_k3.rs`
(built from `crates/firmware-k3`). They reach
`main.rs`'s items through `use super::*`, and `main.rs` re-exports them
(`use link::*;` ...), so `crate::name` paths are unchanged.

## Build

```
bash tools/fw-build.sh cube-orange    # from the repo root: any board file
cargo build --release                  # here: the default board (GEPRC F405)
```

`tools/fw-build.sh <board>` (ADR-0049) is the build the gates and the
bench script use: the feature `mcu-<mcu>` from the board's `mcu`, the
target from the MCU table, `OXI_BOARD`, and one target directory per
MCU shared by every checkout (`target/fw-cache/<mcu>` under the main
checkout, DL406); it copies the ELF and the generated `memory.x` to
`crates/firmware/target/fw/<board>/` and prints their paths.

The drivers an image carries are its board file's (ADR-0047 DM2: the
`type` and `alternatives` of its sensors, the sets in `[drivers]
external`; without `OXI_BOARD` the GEPRC F405's), so every board has a
step of its own. The MCU is a feature, one per
`mcu/<name>.toml` (`mcu-stm32f405` by default); the H7's link layout, clock and peripheral numbers come from its
table (`[link]`, `[clock]`, `[periph.*]`).

Then `llvm-objcopy -O binary`, then `cargo run --release -p fwstamp --
pack --mcu mcu/stm32f405.toml IN OUT` (book `getting-started/board.md`).
The firmware links in slot A of the MCU table's `[boot_layout]`
(ADR-0042 OB3, `oxi_board::layout::firmware_link`): F405 vector table at
`0x08010200`, after OxiBoot's image header; it starts only under OxiBoot.
A board with `[boot.interim]` (the Cube) links at slot A's start without
a header; a board with `app_offset` (the Crazyflie, `0x08004000`) is not
on a layout and is stamped with the plain `fwstamp FILE`.

**Inside a worktree** the build works because `Cargo.toml` carries its
own `[workspace]` table (DL246). Never remove it: without it cargo walks
up to the main checkout's workspace and refuses the build.

## Traps

- **A new `static`** goes into `tasks.toml` (the shared-state inventory),
  and nothing else changes with it: the tests compute their counts from
  the manifest and the sources, no total is written by hand
  (DL301). A static removed from the sources is removed from
  `tasks.toml` too, or `boardlint --statics` fails.
- **Bench before polish** (DL303): a change that runs on a board is
  reported as soon as the area's gates pass; the coordinator tries it on
  the board (the Cube: `bash tools/bench/cube-flash.sh`) before the PR
  text and the book are polished.
- **The control step** (`TIM6_DAC` and what it reaches) is under the
  `hotpath` gate: a change there is accepted with `HOTPATH_WRITE=1` and a
  reason in the PR. The size budget is the `size` gate: every board's
  image against its MCU's FLASH and RAM regions (for the F405, slot A).
- **Status texts** rotate through numbered slots in `link.rs` (search
  `slots =`); the bench profile and `RID_REQUIRED` 0 take every other
  second. A text is at most 50 bytes.
- **Events become texts in `src/notices.rs`.** An event not listed there
  is silent on the link (as of 2026-11-28: `RcLost` and
  `GroundStationLost` are).
- No board name in the code: pins, timers, addresses and rates come from
  `boards/*.toml` only.
- **Family-dependent lines** in `main.rs`, `setup.rs` and `link.rs` are under
  `cfg(oxi_family = "...")`, set by `build.rs` from the MCU table; never
  branch on a board or chip name. A change to an F4 file must keep the
  F405's control step and function set (DL66).
- **The platform layer has one folder per MCU family** (DL-new-layering):
  `platform-embassy/src/f4/`, `h7/`, `k3/`, picked in `lib.rs` by
  `#[path]` the same way for all three. The root holds only code more than
  one family shares, with no register address and no family branch (an
  STM32 clock enable or timer base goes in the family's `rcc.rs`). A static
  in a family folder is listed in `tasks.toml` as
  `platform_embassy::<folder>::<module>::<NAME>`.
- **The platform layer never depends on the drivers** (DL-new-nodrivers):
  it gives buses, pins, timers and the MCU's own flash; a device on a bus
  is composed here. The H7's FRAM parameter store is `src/param_fram.rs`,
  the firmware's `param_flash` on that family (`main.rs`).
- **A capability the MCU lacks is absent, not a stub.** It is a cfg set by
  `build.rs` from the MCU table, never from a board or chip name:
  `oxi_dshot_capture` (the table's `gpio_dma` is not empty) builds
  `platform_embassy::bdshot`, `Dshot::enable_bidirectional` and the reply
  path of `src/bdshot.rs`; the platform layer's `build.rs` sets the same
  cfg from the same key.

## Hardware

Flashing, arming, motor commands and any serial or Bluetooth connection
are the coordinator session's, with the owner's word for each. A worker
session builds and tests on the host only.
