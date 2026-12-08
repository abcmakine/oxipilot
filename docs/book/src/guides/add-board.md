# Add a board

A board is data, not code (ADR-0008): one TOML file, linted against the
MCU's capability table and the driver manifest, turned into a board image
that the one firmware binary reads at boot. Background:
[Board definition and board image](../subsystems/board-image.md).

## Steps

1. **Is the MCU supported?** The firmware is built per MCU table, one
   `mcu-<name>` feature each ([Building for an MCU family](../subsystems/firmware-boot.md#building-for-an-mcu-family)):
   the STM32F405 (`mcu/stm32f405.toml`, the flying firmware) and the
   STM32H743 (`mcu/stm32h743.toml` with `mcu/family/stm32h7.toml`; its
   firmware builds and links since ADR-0033 BC7d, but has not run on a
   board). The STM32H757 has a table (`mcu/stm32h757.toml`), so its boards
   are linted and get an image, but no firmware feature yet. The TI AM67A
   (`mcu/am67a.toml`, family `k3`, ADR-0059) builds from its own manifest,
   `crates/firmware-k3`, and names its pins as pads (`MCU_PAD_034`), not
   port pins ([The K3 family](../subsystems/firmware-boot.md#the-k3-family-adr-0059)). A new chip of
   a supported family is a table in `mcu/` and a feature; a new family is
   a port (a platform family directory, its table entries, a firmware
   feature), far more than this guide.
2. **Collect the facts** from the board, its schematic or the maker's
   documentation: MCU, crystal, every SPI/I2C bus and its pins, every
   UART that reaches a pad (with the silkscreen label), the sensors with
   chip select or address, the motor pads in the maker's numbering, the
   status LED. PX4's board configuration for the same board, where PX4
   has one, may be read as a hint for where a part is wired (the
   project's single reference, DL57); every such read goes into the
   reading log of `docs/clean-room-policy.md` ([Clean-room policy](../contributing/clean-room.md)).
   The header comment of `boards/geprc-f405-hd.toml` shows how to record
   the sources.
3. **Write `boards/<uid>.toml`** with the sections:
   - `[board]`: `name`, `mcu` (the file name in `mcu/` without `.toml`),
     `uid` (also the image file name), `hse_mhz` (crystal; missing means
     the internal oscillator and a boot warning), `led`, `led_active_low`;
     only when the board needs them: `app_offset` (the board keeps a
     foreign bootloader below the firmware and its chip has no OxiBoot
     layout, today only the Crazyflie; a chip with a `[boot_layout]`
     takes the firmware's place from slot A instead, ADR-0042 OB3; the
     firmware is then built for it, step 7) and
     `loop_hz` (a loop rate other than 1 kHz: 500 or 1000, the rates the
     firmware runs; any other is a boot fault and a boardlint warning),
     and `classes` (the vehicle classes the board is for, DL71 and
     ADR-0052: `["multirotor"]`, `["plane"]` or both, the first being the
     board's default class; absent means multirotor only).
     `tools/fw-build.sh` builds the firmware with one `class-<name>`
     feature per class, a class without a feature yet stops the build
     with exit status 3 (the plane's comes with ADR-0052 FW2), and the
     image carries the list only when it is not multirotor alone, so a
     multirotor board's image keeps its bytes. boardlint refuses an
     unknown or repeated name and an empty list; it does not check the
     output count against the classes (owner, DL385: limiting by
     outputs can block experimental work). A board that carries several
     classes switches between them by parameter, a board built with one
     needs a new build for another;
   - `[led.<name>]` (`pin`, `active_low`) for further LEDs;
   - `[bus.spiN]` (`sck`, `miso`, `mosi`) and `[bus.i2cN]` (`scl`, `sda`,
     and `external = true` for a bus that leaves the board: a GNSS
     module's compass, an external barometer);
   - `[drivers] external`: the manifest's driver sets the image compiles
     for those buses, `["mag-small"]` on an F405 board, `["mag-common",
     "baro-common"]` on a large-flash board (ADR-0047 §4.1;
     [Drivers](../subsystems/drivers.md#what-an-image-compiles-adr-0047-dm2)).
     An image compiles exactly the chips its sensor entries name and the
     chips of these sets;
   - `[uart.<instance>]` for **every** UART on a pad: `tx`, `rx`, `label`,
     `rx_inverted` for a hardware inverter, and `default` only for the
     maker's suggested use (`crsf`, `sbus`, `ubx`, `mavlink2`,
     `smartaudio`, `tramp`, `syslink`, `traffic`); ADR-0014. See
     [Defaults for what the board carries](#defaults-for-what-the-board-carries). A port hard-wired to a
     co-processor may add `flow` (flow-control input pin, `syslink` needs
     it), `flow_pull_up` and `baud` (a fixed rate);
   - `[sensor.<family><n>]` (`imu0`, `baro0`, `flash0`; the key's family
     picks the driver family): `type` (a manifest id), `bus`, `cs` or
     `addr`, and for an IMU its `rotation` (step 4). When the maker fits
     different chips by batch, `alternatives` lists the others in the
     order to try after `type` (the GEPRC GEP-F405-HD's barometer: `type =
     "dps310"`, `alternatives = ["bmp280"]`); the firmware tries each by
     its identity register at boot and uses the first that answers;
   - `[out.motor]`: `pins` in the maker's motor order (M1, M2, ...) and
     `protocol`: `dshot150` / `dshot300` / `dshot600` for ESCs, or
     `brushed` with `pwm_hz` (the PWM frequency) for brushed motors on
     transistors; the firmware drives these two kinds. An optional
     `labels` list gives each pin its printed name (the Cube's
     `["AUX1", ..., "AUX6"]`, at most 16 ASCII characters, one per pin,
     unique) for the ground station's actuator page; without it the pin
     names are shown. The outputs on one timer share its protocol and
     rate in every `[out.*]` group: boardlint refuses a DShot motor and a
     PWM servo on one timer ([Outputs](../subsystems/outputs.md)).
   A board whose parts need more before they answer (an STM32H7 board
   such as the Cube Orange; schema S1,
   [Board image](../subsystems/board-image.md#schema-s1-what-a-board-needs-before-its-sensors-answer-adr-0033))
   also gives, only when it has them:
   - `[board] supply` (how the core supply is wired; required when the MCU
     table offers more than one, a wrong value can hang the boot);
   - `[[power]]` (`name`, `pin`, `active_low`, `settle_ms`) for every rail
     switch, in the order they are switched on;
   - `idle_cs` on an SPI bus: the chip selects of parts no listed sensor
     drives, held high so they do not answer on the bus;
   - `alternatives` on an IMU whose place may carry another chip (as on
     a barometer above);
   - `[storage.<use>]` (`kind = "fram"`, `bus`, `cs`) and `[heater]`
     (`pin` and `active_low`, or `coprocessor = true`).
   Every board also gives `[boot]`, what the project's bootloader OxiBoot
   needs of it (ADR-0042; fields and image block in
   [Boot layout and image format](../reference/boot-layout.md#board-facts-boot-in-boardstoml)):
   - `rom_entry`: how the chip's ROM loader is reached on this board,
     `button` (a BOOT button held at power-up), `pads` (two pads to
     bridge), `coprocessor` (only through another chip) or `none` (not by
     hand); the guide and the host tool's prompt use it;
   - only when they differ from the defaults: `led` and `led_active_low`
     (default `board.led`), `button` with `button_level` (`low`/`high`, a
     pin held at reset to stay in OxiBoot), `vbus` (USB VBUS sense pin;
     default the chip's OTG pin), `wait_ms` (wait with USB power, default
     5000, at most 60000);
   - `[boot.interim]` only for a board still loaded through the
     bootloader it shipped with (today the Cube Orange): `loader`,
     `board_id`, `stay_register`, `stay_value`, `params`. It is deleted
     when OxiBoot replaces that bootloader.
   The chip's flash layout is not a board fact: it is the MCU table's
   `[boot_layout]`, shared by every board on the chip.
   Unknown fields are rejected, so a typo is an error, not a default.
4. **IMU rotation.** One of `cw0`, `cw90`, `cw180`, `cw270`, `cw0_flip`,
   `cw90_flip`, `cw180_flip`, `cw270_flip`: the chip's placement on the
   board in its own z-up frame, turned clockwise seen from above, `_flip`
   upside down (`oxi_board::image::mount_rotation` defines each). Derive
   it from the chip's pin-1 mark and the arrow on the board (or the
   maker's documentation), then verify it on the desk (step 8) with the
   **bare board flat, top side up, arrow forward**, `BRD_ROT` 0. Never
   verify it in a vehicle where the board sits turned or upside down:
   that mounting is the user's `BRD_ROT` and `BRD_*_OFF`, not the board
   file's ([Board image](../subsystems/board-image.md#board-mounting-and-the-alignment-tool),
   ADR-0045). A value taken from another firmware's board description is
   marked `UNVERIFIED` until that check.
5. **MCU table.** Every pin function the board uses must be in its MCU
   table (`mcu/stm32f405.toml`, or `mcu/family/stm32h7.toml` for the H7
   chips): alternate function numbers, timer options of motor pins, DMA
   requests. The table lists only what boards here use; add an entry for
   a new pin from ST's datasheet and reference manual (DS8626 / RM0090 for
   the F405; the H7 entries so far come from `stm32-metapac`'s chip
   metadata, ADR-0033). New entries stay
   `verified = false` until compared with the documents, and boardlint
   warns about a board that uses them. A new MCU table also says in
   `[mcu] gpio_dma` which DMA controllers can read the GPIO ports and
   lists timer update requests (`tim1_up`): bidirectional DShot's reply
   capture is placed from them (ADR-0025; [Board image](../subsystems/board-image.md#bidirectional-dshot-capture)).
   Without them a DShot board passes with a warning and plain DShot only.
   A new MCU table also lists its cores (`[[core]]`: `id`, `target`,
   `image`, `control`, `swi`, optionally `peripherals`, and `toolchain`
   when the pinned toolchain cannot build the target, e.g. `"esp"` for an
   Xtensa core; the gates read target and toolchain from here, ADR-0049) and the
   `[placement_default]` a board without `[placement]` gets (ADR-0031;
   [Task placement](../subsystems/board-image.md#task-placement-placement)).
   A single-core board leaves `[placement]` out. An MCU with more than
   one image (cores built separately, `image = 1`) also needs `[shared]`
   (`region`, `origin`, `length`): the RAM region all images map, where
   the bus's cross-image topics live. Since schema S1 a table also says
   its `family`, `embassy_chip` and `vector_table_align`, its
   `[[memory]]`, the shared peripherals (`[periph.<name>]`), the reset
   flags and, on a chip with a DMA request multiplexer, `[dma_mux]` with
   `request` numbers in place of fixed `options`; members of one family
   share a file through `[mcu] extends` (`mcu/family/stm32h7.toml`). A
   family whose platform code reads its numbers from the table (the H7,
   ADR-0033 BC7d) also gives `[clock]` (core clock, bus dividers, PLL Q,
   voltage scale), `[link]` (the `[[memory]]` regions of the image, the
   data and the stack: the firmware's `memory.x` is generated from them)
   and, per `[periph.*]` the drivers use, its `enable` bit and kernel
   `clock`.
6. **Lint and build the image:**

   ```sh
   cargo run --release -p boardlint -- --mcu-dir mcu --image-dir target/boards boards/<uid>.toml
   ```

   boardlint checks the schema, pins against the MCU table, pin
   conflicts, alternate functions, motor timer channels, a conflict-free
   DMA assignment, I2C addresses, driver ids and buses against the
   manifest, port functions against what each UART can do
   (`oxi_board::ports::check`), that the log flash is not on the IMU's
   bus, and the task placement (the board's `[placement]` or the MCU
   default) against `crates/firmware/tasks.toml` (`--tasks` names another
   manifest). It writes `target/boards/<uid>.oxb` (`OXB1`, image version 4,
   CRC-32).
7. **Flash** (an F405 board) the image to the layout's board image
   region through OxiBoot (region `board`; L1: sector 2), then the
   firmware (region `firmware`; [Running on a board](../getting-started/board.md)).
   An H743 keeps its image in sector 6. A board not on a layout
   (`app_offset`) keeps it in sector 11 as before:

   ```sh
   dfu-util -d 1209:0001 -a board -D target/boards/<uid>.oxb
   ```

   A board with `app_offset` needs a firmware built for it; the build
   reads the offset from the board file (no code, no feature per board):

   ```sh
   cd crates/firmware
   OXI_BOARD=../../boards/<uid>.toml cargo build --release --target-dir target/<uid>
   ```

   and is flashed at the flash base plus the offset
   (`dfu-util -a 0 -s 0x08004000:leave -D ...` for 0x4000), leaving the
   board's bootloader in place. Flashed on a board whose image says
   another offset, the firmware refuses to arm.

   The full flashing sequence is in [Running on a board](../getting-started/board.md).
8. **Verify on the desk**, props off, before anything else:
   - the boot STATUSTEXT is the ready message (no board image fault, IMU
     answered); the barometer line shows a plausible pressure;
   - level on the desk: roll and pitch near 0 (not 180) and the
     accelerometer near -9.8 m/s^2 on body z;
   - roll the board right: roll goes positive; lift the nose: pitch goes
     positive; turn it clockwise seen from above: yaw rate positive. Any
     one wrong means the rotation is wrong (arming will also refuse with
     `NotLevel` when the estimate is tilted more than 30 degrees);
   - RC: the receiver's ping is answered and channels move
     (`RC_CHANNELS`);
   - motors: with `BENCH_PROFILE` on and props off, the motor test spins
     the motor at each output in the frame's order; fix `OUTn_FUNC` and
     `MOT_REV` until order and direction match the frame picture.
   Record what you verified in `docs/work-packages.md`.
9. **Document** the board: a line in [Support levels](../contributing/support-levels.md)
   (only the GEPRC F405 is run on hardware today) and in the board's file
   header.

## Defaults for what the board carries

Owner's rule (2026-11-27, DL316): whoever writes a board's file also
writes the defaults for the features the board, or its standard carrier,
brings, so the user does not have to set up what comes with the hardware.
A port wired on the board to a known device gets that device's role as
its `default` (the Cube Orange's UART7 is `traffic`, because its standard
ADS-B carrier has a receiver there; the Crazyflie's syslink port is
`syslink`). The file says when a variant may lack the device (another
carrier), and the user overrides the default by parameter (`SERn_FUNC`),
never by editing the file. A default for a device that may be missing
must cost nothing when it is: a silent port gives no warning, no arming
check and no log noise.

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Schema, pins, conflicts, DMA, drivers, ports | `boardlint` (lints every file in `boards/`) |
| Task placement: unknown task or core, a task placed twice or not at all, `needs` a core lacks, a topic written from two cores | `boardlint`, and the firmware build for `OXI_BOARD` |
| Shared state outside the bus: a single-core static touched from two cores, any static touched from two images (`tasks.toml` `[[shared]]`) | `boardlint`, and the firmware build for `OXI_BOARD` |
| Pin function not in the MCU table | `boardlint` (error); unverified table entries: warning |
| A sensor or UART driver that has not run on a board yet (no `verified = true` in `crates/drivers/manifest.toml`) | `boardlint` (warning); run it on the desk, then mark it in the manifest |
| Rotation, motor order, crystal frequency | only the desk (a wrong crystal: USB does not enumerate) |
| Firmware built for another `app_offset`, a `loop_hz` the firmware does not run | boot fault, arming refused |
| `classes`: an unknown or repeated name, an empty list | `boardlint` |
| A firmware built without a class the board file lists | the firmware build (`build.rs`); at boot, an image asking for a class the firmware lacks: boot fault "board image needs <class>", arming refused |
| `[boot]`: an unknown `rom_entry`, a pin not in the MCU table, a button without its level, an interim without the shipped bootloader's offset | `boardlint` |
| `[boot_layout]` of the MCU table: overlap, a hole, a parameter sector inside a slot, slot B too small for a swap | `boardlint` (for every board on the chip) |
