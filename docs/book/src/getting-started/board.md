# Running on a board

The reference board is the **GEPRC GEP-F405-HD v1** (STM32F405, ICM-42688-P,
DPS310). The firmware is one binary for every supported board; the board
is described by a TOML file and flashed as a separate **board image**
(see [Board definition and board image](../subsystems/board-image.md)).

## Flash layout (F405)

| Sectors | Address | Content |
|---|---|---|
| 0-9 | `0x08000000` (768 KB) | Firmware (a board with `app_offset` keeps its bootloader below and the firmware starts after it, for example `0x08004000` on the Crazyflie: [Add a board](../guides/add-board.md)) |
| 10 | `0x080C0000` | Parameters ([storage](../subsystems/parameters.md)) |
| 11 | `0x080E0000` | Board image |

## Build, stamp, flash

```sh
cd crates/firmware && cargo build --release && cd ../..
llvm-objcopy -O binary crates/firmware/target/thumbv7em-none-eabihf/release/firmware target/flash/oxipilot-f405.bin
cargo run --release -p fwstamp -- target/flash/oxipilot-f405.bin     # length + CRC, checked at boot
cargo run --release -p boardlint -- --mcu-dir mcu --image-dir target/boards boards/geprc-f405-hd.toml   # board image (.oxb)
dfu-util -a 0 -s 0x08000000:leave -D target/flash/oxipilot-f405.bin
dfu-util -a 0 -s 0x080E0000 -D target/boards/geprc-f405-hd.oxb      # once per board
```

`llvm-objcopy` and `llvm-size` ship with the toolchain under
`~/.rustup/toolchains/1.94.0-*/lib/rustlib/*/bin/`. An unstamped image
runs but reports "firmware not stamped".

The running firmware enters the ST bootloader (USB DFU) on
`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with `param1 = 3`, so the BOOT button
is not needed after the first flash.

## What the board reports

Over USB (CDC, VID:PID `1209:0001`) the firmware sends MAVLink 2:
heartbeat (1 Hz), attitude (25 Hz) and a rotating STATUSTEXT with the boot
result and reset cause, loop timing, barometer, parameter storage,
firmware CRC, the on-board estimator bench, the worst step times, the
motor outputs and DShot frame count (slot 7) and the ESC identification
result (slot 15, after a session started with command 31011). See
[MAVLink contract](../reference/mavlink.md).

The board does not sense VBUS, so with a battery in it cannot see the USB
cable being pulled. A packet that was waiting for the host then stays in
the USB core and blocks every later write, also after the cable is back.
Two things in `main.rs` keep the link alive: at every bus reset
`UsbResetHook` cancels such packets (`abort_usb_in_transfers`), and every
packet write gives up after 100 ms (`USB_WRITE_TIMEOUT`), cancels the
packet, stops a running motor test and waits for the host again. Status
slot 7 counts the cancelled packets (`ua N`).

## Bench tools

- `msp-bench`: a board still running Betaflight feeds its sensors over MSP
  into the core on the host (`cargo run --release -p msp-bench -- --port COM6`).
- Bench profile: arming on the desk without Remote ID, with motors capped
  and a time limit ([compliance](../subsystems/compliance.md#bench-profile)).
