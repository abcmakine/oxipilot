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
CRC-32). The firmware build reads the same files: its `build.rs` links in
slot A of the MCU table's boot layout (ADR-0042; the board's
`app_offset` instead on a board not on a layout, only with
`OXI_BOARD=<board file>`) and generates the executors, spawn lists and
topic types from the placement; the drivers' `build.rs` generates the
driver enums from the manifest. The binary is converted with
`llvm-objcopy`, stamped by `fwstamp` with its length and CRC-32, packed
with the image header (`fwstamp pack`) and written by OxiBoot; the image
goes to its own sector. At boot
the firmware loads the parameters, reads and checks the image (CRC, and
that its `app_offset` and `loop_hz` fit this build), checks its own CRC,
sets up only the hardware the image names, builds the core and starts the
control timer and the tasks. Any boot fault blocks arming
([Firmware boot](../subsystems/firmware-boot.md)).

*Text version:* boards/*.toml + mcu/stm32f405.toml + drivers/manifest.toml
+ firmware/tasks.toml -> boardlint -> board.oxb -> sector 2
(0x08008000). Same files -> cargo build --release (build.rs: memory.x,
layout.rs, placement.rs, executors.rs, topics.rs) -> ELF -> llvm-objcopy
-> .bin -> fwstamp pack -> OxiBoot -> slot A 0x08010000, vector table
0x08010200 (0x08004000 on the Crazyflie, not on a layout).
Parameters: sectors 10 and 9 (0x080C0000, 0x080A0000). Boot: OxiBoot ->
VTOR, ROM loader request, reset cause -> parameters -> board image ->
firmware CRC -> sensors and ports -> Autopilot::new -> watchdog, TIM6,
tasks -> OxiBoot's trial mark cleared.

## Flash layout (F405, layout L1)

| Sectors | Address | Content |
|---|---|---|
| 0-1 | `0x08000000` (32 KB) | OxiBoot ([OxiBoot](../subsystems/oxiboot.md), ADR-0042) |
| 2 | `0x08008000` | Board image |
| 3 | `0x0800C000` | Boot record (unused in L1) |
| 4-8 | `0x08010000` (576 KB) | Firmware, slot A: the 512-byte image header, then the vector table at `0x08010200` |
| 9 | `0x080A0000` | Parameters, slot 1 ([storage](../subsystems/parameters.md), ADR-0034) |
| 10 | `0x080C0000` | Parameters, slot 0 (also where the single-slot store of older firmware is read once) |
| 11 | `0x080E0000` | Spare; OxiBoot's own update is staged here. A board not on a layout (`app_offset`, the Crazyflie) keeps its firmware at `0x08004000` and its board image here, as before |

The whole layout and the image format: [Boot layout and image
format](../reference/boot-layout.md).

## Build, pack, flash

```sh
cd crates/firmware && cargo build --release && cd ../..
llvm-objcopy -O binary crates/firmware/target/thumbv7em-none-eabihf/release/firmware target/flash/oxipilot-f405.bin
FW_VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' crates/firmware/Cargo.toml | head -1)"
cargo run --release -p fwstamp -- pack --mcu mcu/stm32f405.toml --version "$FW_VERSION" target/flash/oxipilot-f405.bin target/flash/oxipilot-f405.img
cargo run --release -p boardlint -- --mcu-dir mcu --image-dir target/boards boards/geprc-f405-hd.toml   # board image (.oxb)
dfu-util -d 1209:0001 -a board    -D target/boards/geprc-f405-hd.oxb   # through OxiBoot, once per board
dfu-util -d 1209:0001 -a firmware -D target/flash/oxipilot-f405.img
```

`--version` writes the firmware crate's Cargo version (the one source of
the number, also in the firmware's `AUTOPILOT_VERSION` and version line)
into the image header, so `fwstamp show` reads `0.1.0+0`, not `0.0.0+0`;
the Cube's bench command passes it to `fwstamp apj --version` for the
`.apj`'s `version`. `fwstamp pack` fills the firmware's own stamp (length and CRC, checked at
boot) and wraps it in the header and TLVs OxiBoot checks (chip, layout,
SHA-256); it refuses a firmware not linked for slot A. OxiBoot starts the
firmware once the download is written.

**A board without OxiBoot yet** (every board before its first install):
a firmware linked for slot A does not start there on its own. OxiBoot
goes first, through the chip's ROM loader (BOOT button held at power-up on
the GEPRC, or param1 97 below from a running firmware): ADR-0042 part 9.1,

```sh
dfu-util -a 0 -s 0x08000000:leave -D crates/oxiboot/target/thumbv7em-none-eabihf/release/oxiboot.bin
```

then the board image and the firmware through OxiBoot as above. Nothing
else in flash is erased by that write (DfuSe erases only the sectors it
writes): the parameters stay. Unplug and plug the board in again after this write: on a board with
no firmware yet the ROM loader's leave request does not bring OxiBoot
up on USB (seen on the GEPRC, 2026-11-26; ADR-0042 "OB4 notes").
`dfu-util` ends a download through OxiBoot with exit code 74 although
the download is complete: OxiBoot restarts before the last status
request is answered.

For the Crazyflie the build names the board,
`OXI_BOARD=../../boards/crazyflie-2-1.toml cargo build --release` in
`crates/firmware` (the path is relative to that crate, or absolute; see
[Add a board](../guides/add-board.md)): it is not on a layout, so the
firmware links after Bitcraze's bootloader, is stamped with the plain
`fwstamp <file>` and is flashed at `0x08004000`, its image at
`0x080E0000`.

**The Cube Orange** (STM32H743, stage 1 of ADR-0042 part 9.2) is loaded
through the bootloader it shipped with, which takes an `.apj` and writes
it at `0x08020000`; nothing of ours touches that bootloader's sector or
the option bytes. `fwstamp apj` stamps the firmware and writes the
`.apj`: the firmware at slot A's start, `0xFF` up to the board image's
sector (6, `0x080C0000`), the board image, under the board id of
`[boot.interim]` (140):

```sh
cd crates/firmware && OXI_BOARD=../../boards/cube-orange.toml cargo build --release \
    --no-default-features --features mcu-stm32h743,class-multirotor --target-dir target/stm32h743-cube-orange && cd ../..
llvm-objcopy -O binary crates/firmware/target/stm32h743-cube-orange/thumbv7em-none-eabihf/release/firmware target/flash/oxipilot-cube-orange.bin
cargo run --release -p boardlint -- --mcu-dir mcu --image-dir target/boards boards/cube-orange.toml
cargo run --release -p fwstamp -- apj --board boards/cube-orange.toml --mcu mcu/stm32h743.toml \
    --image target/boards/cube-orange.oxb target/flash/oxipilot-cube-orange.bin target/flash/oxipilot-cube-orange.apj
python tools/blprobe/blprobe.py COMn      # read-only: the bootloader's board id, then replug
python px4_uploader.py --port COMn target/flash/oxipilot-cube-orange.apj   # writes: start it, then plug in
```

The bootloader waits 5 s at each start while USB is plugged in; the
uploader (PX4's `Tools/px4_uploader.py`, or a ground station's "custom
firmware") catches it there, so a board whose firmware does not start
is reloaded by a replug. `blprobe.py` asks only for the bootloader's
identity (no erase, no write). The parameters are defaults at each boot
(`params: defaults (nothing stored)`) until the FRAM store exists; the
firmware line reads `firmware crc ok; slot A, interim`. The bench steps,
including putting the previous autopilot back, are ADR-0033's "BC7e
notes"; the sensor checks (which IMU answered, its rotation by hand) are
its "BC7f notes". The drivers the image carries come from the board file
named by `OXI_BOARD` (its sensors and its `[drivers] external` sets,
ADR-0047 DM2), not from a feature.

**One bench command** (DL304). `bash tools/bench/cube-flash.sh`
does the steps above and loads the result without a replug:

1. the board image (`boardlint`), the H7 firmware, `llvm-objcopy` (from the
   pinned toolchain's `llvm-tools`, not PATH), `fwstamp apj`;
2. `tools/bench/cube-pack.pl`: the raw image out of the `.apj`, and the
   CRC the bootloader will compute over its whole application area (the
   image padded with `0xFF` to `image_maxsize`), and the board id, beside
   it in `target/flash/oxipilot-cube-orange.*`; the ELF copy and
   `target/h7.dis` too;
3. `tools/bench/cube-load.ps1`: closes OxiDeck (it holds the port), sends
   the running firmware a MAVLink 2 `COMMAND_LONG`
   `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with `param1 = 3` (stay in the
   bootloader; the 45-byte frame is built in the script), and
   `tools/bench/bl-load.ps1` takes the bootloader's new port: board id,
   erase, program, the bootloader's CRC against the expected one, start.
   A CRC mismatch leaves the board in its bootloader. Windows blocks local
   PowerShell scripts by default; the command runs these two with
   `-ExecutionPolicy Bypass` for that one process.

`--pack-only` stops after step 2 and opens no port; `--dry-run` loads
nothing (the bootloader is only asked who it is); `--port COM7` names the
firmware's MAVLink port and `--oxideck <exe>` reopens OxiDeck on it with
MCP commands afterwards. Loading is the coordinator's: a working session
runs `--pack-only` at most.

The firmware first started on the Cube on 2026-11-26 (ADR-0033 "BC7g
notes"): it enumerates about 0.5 s after the bootloader hands over, the
loop runs at 1 kHz without overruns, and a reboot command
(`param1 = 1`) brings it back through the bootloader's ~4.7 s window. The
shipped bootloader does not hand over a reset-like core (thread mode on
its own stack, interrupts masked and its own still enabled, the
sleep-mode clock enables cleared), so the firmware puts that state back
itself ([Firmware boot](../subsystems/firmware-boot.md#boot-sequence-geprc-f405)).
It was read with no debugger and no UART: a bare-metal probe and a bench
recorder wrote the registers to flash, and the bench read them back
through the bootloader's CRC command over a flash range. Sending the
bootloader a sync command does not hold it: it starts the firmware at
the end of its own timeout regardless.

`llvm-objcopy` and `llvm-size` ship with the toolchain under
`~/.rustup/toolchains/1.94.0-*/lib/rustlib/*/bin/`. An unstamped image
runs but reports "firmware not stamped".

The running firmware reboots into its bootloader on
`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` with `param1 = 3`: under OxiBoot it
writes the request word `STAY` and OxiBoot stays on USB; on the Cube
under its shipped bootloader that bootloader's stay value; on a board not
on a layout the ST ROM loader. The ROM loader itself, which can overwrite
OxiBoot, only on `param1 = 97`, and never under a shipped bootloader
(the Cube: refused, the ROM loader could write that bootloader's
sector). Both refused while armed. The rotating
firmware line says where the firmware runs: `firmware crc ok; L1 slot A`.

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
Two things in the firmware's `targets/stm32/usb_io.rs` keep the link alive: at every bus reset
`UsbResetHook` cancels such packets (`abort_usb_in_transfers`), and every
packet write gives up after 100 ms (`USB_WRITE_TIMEOUT`), cancels the
packet, stops a running motor test and waits for the host again. Status
slot 7 counts the cancelled packets (`ua N`). The cancel clears the
endpoint's stale NAK-effective flag before it sets NAK, so it waits for
this NAK and not an earlier one, and counts an endpoint that stays enabled
anyway (`k` in the first `usbrx` line).

When cancelling is not enough the board re-attaches (DL386). On the Cube
Orange (2026-12-01, a compass calibration turned by hand on a moving USB
cable, USB power only) the stream stopped after about 7 s and stayed
stopped, the host opening the port and writing to it again, until a power
cycle; the board had not reset. Whether the board's endpoint or the host's
pipe was wedged could not be seen: the diagnostics travel on the same
link. A re-enumeration resets both, so when the host is there (DTR set,
or a packet from it in the last 3 s) and has taken no packet for 3 s
(`oxi_drivers::usb::InWatch`; a write that succeeds right after a
cancelled one proves nothing), `usb_reattach` drops the pull-up (soft
disconnect) for 250 ms, cancels the IN transfers while no host polls
them, and attaches again. The host enumerates the device anew and the
link waits for the connection as after any reset; re-attaches are at
least 10 s apart and counted (`R` in the first `usbrx` line). An open
port handle does not survive the re-enumeration: the ground station
reopens the port. A closed port (no DTR, nothing sent) is never
re-attached.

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
