# Firmware — notes for a session working here

Outside the main workspace: build from this folder. `src/link.rs` (the loop,
about 670 lines) is searched, not read whole.

Layout (DL478): three crate roots build from `src/`, each a list of
the modules its image carries and nothing else: `main.rs`
(`crates/firmware`, the STM32 image), `main_m4.rs` (`crates/firmware-m4`,
the H757's M4), `main_k3.rs` (`crates/firmware-k3`, the K3's R5F). Each
mounts its target's folder as `crate::target`:

- `targets/stm32/`: `mod.rs` (the statics, the boot sequence, the loop
  interrupt `TIM6_DAC`, `main`), `setup.rs` (clocks, the F4's IMU and
  baro set-up and probe, the loop timer), `io.rs` (`io_main`),
  `transport.rs`, `reset.rs`, `usb_io.rs` (USB transfers), `handover.rs`
  (reset entry), `imu_i2c.rs` and `store_h7.rs` (H7), `dual_core.rs`,
  `hal_words.rs`, `remote.rs` (H757), `param_fram.rs` (the H7's FRAM
  parameter store; `crate::target::param_flash`), `bench_rescue.rs`.
- `targets/m4/`: `mod.rs`; it mounts `targets/stm32/hal_words.rs` and
  `remote.rs`.
- `targets/k3/`: `mod.rs` (boot, loop, `main`), `transport.rs` (RPMsg),
  `reset.rs`, `imu_i2c.rs`, `log_host.rs` (the log's RPMsg endpoint).

The shared topics stay at `src/`: `link.rs` (the MAVLink link loop;
its stream, log download, parameters and frame in `link/`), `commands.rs` (`COMMAND_LONG`), `telemetry.rs`
(heartbeat, `SYS_STATUS`, status texts), `control.rs` (the step's body),
`boot.rs` (boot codes, loop rate, platform fault), `install.rs` (image
check, control state), `sensors.rs` (H7 and K3 sensor bring-up),
`baro.rs` (the baro task), `shared.rs` (the statics no target owns),
and the rest one per topic. A shared file calls the target's part as
`crate::target::...` (`crate::target::transport::write`,
`crate::target::reset::reboot`): the same path on every target. Imports
are explicit (`crate::shared::NAME`), no globs and no re-exports from a
root; an import one configuration does not use carries that
configuration's `cfg`. `build.rs` writes its files with
`build/memory.rs` (`memory.x`, the parameter slots) and
`build/placement.rs` (the task placement's generated code).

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
- **Target-only code** goes into its `targets/` folder, not under a
  `cfg` in a shared file. The `cfg`s left in shared files are
  capabilities (`nn`, `shm`, `oxi_traffic`, `oxi_dual_core`, the H7 and
  K3 sensor bring-up the F4 lacks), set by `build.rs` from the MCU table; never
  branch on a board or chip name. A change to an F4 file must keep the
  F405's control step and function set (DL66).
- **The platform layer has one folder per MCU family** (DL476):
  `platform-embassy/src/f4/`, `h7/`, `k3/`, picked in `lib.rs` by
  `#[path]` the same way for all three. The root holds only code more than
  one family shares, with no register address and no family branch (an
  STM32 clock enable or timer base goes in the family's `rcc.rs`). A static
  in a family folder is listed in `tasks.toml` as
  `platform_embassy::<folder>::<module>::<NAME>`.
- **The platform layer never depends on the drivers** (DL477):
  it gives buses, pins, timers and the MCU's own flash; a device on a bus
  is composed here. The H7's FRAM parameter store is
  `src/targets/stm32/param_fram.rs`, the target's `param_flash` on that
  family (`crate::target::param_flash`).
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
