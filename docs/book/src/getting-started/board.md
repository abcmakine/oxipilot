# Running on a board

Two boards run the firmware today: the **GEPRC GEP-F405-HD v1**
(STM32F405, ICM-42688-P, DPS310; `boards/geprc-f405-hd.toml`), the bench
board, and the **Crazyflie 2.1+** (STM32F405, BMI088, BMP388, brushed
motors, syslink radio; `boards/crazyflie-2-1.toml`), the first-flight
vehicle (ADR-0024). Neither has flown a real flight yet. A third board is
described but has no firmware yet: the **Cube Orange** (STM32H743;
`boards/cube-orange.toml`), the target of the H7 port (ADR-0033); it is
linted and gets an image like the others, and its power switches, idle
chip selects and DMAMUX streams are in the image's S1 block. The firmware is
one binary for every supported board; the board is described by a TOML
file and flashed as a separate **board image**
(see [Board definition and board image](../subsystems/board-image.md)).

![From board file to running board: data files, boardlint and the board
image, the firmware build, stamp, flash layout and the boot
sequence](../diagrams/board-to-boot.svg)

The diagram follows a board from its files to a running vehicle. Four
data files describe it: the board file, the MCU capability table, the
driver manifest and the firmware's task manifest. `boardlint` checks them
together and writes the board image (`.oxb`: magic `OXB1`, records,
CRC-32). The firmware build reads the same files: its `build.rs` links at
the board's `app_offset` (only with `OXI_BOARD=<board file>`) and
generates the executors, spawn lists and topic types from the placement;
the drivers' `build.rs` generates the driver enums from the manifest. The
binary is converted with `llvm-objcopy`, stamped by `fwstamp` with its
length and CRC-32, and flashed; the image goes to its own sector. At boot
the firmware loads the parameters, reads and checks the image (CRC, and
that its `app_offset` and `loop_hz` fit this build), checks its own CRC,
sets up only the hardware the image names, builds the core and starts the
control timer and the tasks. Any boot fault blocks arming
([Firmware boot](../subsystems/firmware-boot.md)).

*Text version:* boards/*.toml + mcu/stm32f405.toml + drivers/manifest.toml
+ firmware/tasks.toml -> boardlint -> board.oxb -> sector 11
(0x080E0000). Same files -> cargo build --release (build.rs: memory.x,
layout.rs, placement.rs, executors.rs, topics.rs) -> ELF -> llvm-objcopy
-> .bin -> fwstamp -> 0x08000000 (0x08004000 on the Crazyflie).
Parameters: sectors 10 and 9 (0x080C0000, 0x080A0000). Boot: VTOR, DFU request, reset cause
-> parameters -> board image -> firmware CRC -> sensors and ports ->
Autopilot::new -> watchdog, TIM6, tasks.

## Flash layout (F405)

| Sectors | Address | Content |
|---|---|---|
| 0-8 | `0x08000000` (640 KB) | Firmware (a board with `app_offset` keeps its bootloader below and the firmware starts after it, for example `0x08004000` on the Crazyflie: [Add a board](../guides/add-board.md)) |
| 9 | `0x080A0000` | Parameters, slot 1 ([storage](../subsystems/parameters.md), ADR-0034) |
| 10 | `0x080C0000` | Parameters, slot 0 (also where the single-slot store of older firmware is read once) |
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

For the Crazyflie the build names the board,
`OXI_BOARD=../../boards/crazyflie-2-1.toml cargo build --release` in
`crates/firmware` (the path is relative to that crate, or absolute; see
[Add a board](../guides/add-board.md)), so the firmware links after
Bitcraze's bootloader and is flashed at `0x08004000`.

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

The receive side has its own task, `usb_rx` (spawned by `mavlink_usb`,
which keeps the send half of the CDC class). It reads the OUT endpoint
whatever the link loop is doing (a write there can wait 100 ms a packet)
and passes the bytes on through a 512-byte pipe (`USB_RX_BYTES`); the
link loop waits on that pipe at most 40 ms (5 ms while a log streams or
downloads), so the 25 Hz pace holds. The USB driver (embassy-usb-synopsys-otg
0.3.3) arms the OUT endpoint again only when it hands a packet over, and
then only by clearing NAK. Every poll of the read (`usb_read_packet`) runs
in a critical section, at least every 2 ms; the driver holds no packet at
that moment, and if the endpoint NAKs, or is disabled right after a
full-size packet or for 200 ms, it is armed the reference stacks' way
(one packet, NAK clear, enabled; the decision is
`oxi_drivers::usb::OutWatch`).

The link's parser drops a frame that started and got no byte for 500 ms
(`STALE_FRAME_MS`): a frame cut off by a host write the host gave up on
would otherwise lend a wrong length to the next frame's start and hold
back everything after it (bench 2026-11-21). Four STATUSTEXT lines
(`usbrx` twice, `usbR`, `usbL`) show the receive counters and the OUT
endpoint's registers, every 15 s and right after a receive event; their
fields are in the [MAVLink contract](../reference/mavlink.md). Not yet
tried on a board.

## Bench tools

- `msp-bench`: a board still running Betaflight feeds its sensors over MSP
  into the core on the host (`cargo run --release -p msp-bench -- --port COM6`).
- Bench profile: arming on the desk without Remote ID, with motors capped
  and a time limit ([compliance](../subsystems/compliance.md#bench-profile)).
