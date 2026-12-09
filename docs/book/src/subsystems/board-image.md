# Board definition and board image

Crate: `oxi-board`, tool `boardlint`. Plan §5.3, ADR-0008.

One firmware binary runs on every supported board. A board is described
once, as data:

1. **Board TOML** (`boards/*.toml`): buses with pins, UARTs and their
   roles, sensors (driver, bus, chip select or address, rotation),
   outputs (timer, channel, protocol, PWM frequency), crystal frequency,
   LEDs, and for a board that keeps its own bootloader the firmware's
   flash offset and the loop rate it is meant to run.
2. **MCU capability table** (`mcu/stm32f405.toml`, `mcu/stm32h743.toml`,
   `mcu/stm32h757.toml`): which pin can do what (alternate functions,
   timers, DMA), from the datasheet or the chip metadata, and since schema
   S1 the memory, the shared peripherals' addresses and the DMAMUX
   ([below](#schema-s1-what-a-board-needs-before-its-sensors-answer-adr-0033)).
   Entries are `verified = false` until compared with the manufacturer's
   documents.
3. **Driver manifest** (`crates/drivers/manifest.toml`): which drivers
   exist, on which bus, in which tier.

`boardlint` checks a board against the MCU table and the manifest
(pin conflicts, a pin that cannot do the function, unknown drivers) and
writes a **board image** (`OXB1`, CRC-32) that is flashed to the
layout's board image region (F405 layout L1: sector 2; H743: sector 6;
sector 11 on a board not on a layout).
At boot the platform layer configures GPIO, SPI, I2C and clocks from the
image; Embassy is used for clocks, time and USB only.

Adding a board is one TOML file, no code change and no rebuild - as long
as its drivers are in the binary. When the driver set outgrows Tier 0
flash, plan Phase 2 foresees custom builds (Betaflight moved to per-board
builds for the same reason).

The reference board file `boards/geprc-f405-hd.toml` documents where its
pin assignments came from. Adding a board step by step: [Add a board](../guides/add-board.md).

## IMU axes and `rotation`

A sensor's `rotation` is the chip's placement **on its board**: with it,
the board lying flat the way its maker intends it mounted (top side up,
arrow forward) reads level and forward. How a user mounts the board in a
vehicle is never written in the board file: that is the user's `BRD_ROT`
and `BRD_*_OFF` ([below](#board-mounting-and-the-alignment-tool),
ADR-0045). The codes use Betaflight's names and
meaning (`sensor_align_e`; Betaflight's `CW180_DEG` is our `cw180`), in
the chip's own frame: right-handed, z out of the package top, so x
forward, y left, z up. For a chip vector `(x, y, z)`
(`oxi_board::image::mount_rotation`, one host test per code against
Betaflight's table):

| `rotation` | code | Betaflight | result |
|---|---|---|---|
| `cw0` (default) | 0 | `CW0_DEG` | `( x,  y,  z)` |
| `cw90` | 1 | `CW90_DEG` | `( y, -x,  z)` |
| `cw180` | 2 | `CW180_DEG` | `(-x, -y,  z)` |
| `cw270` | 3 | `CW270_DEG` | `(-y,  x,  z)` |
| `cw0_flip` | 4 | `CW0_DEG_FLIP` | `(-x,  y, -z)` |
| `cw90_flip` | 5 | `CW90_DEG_FLIP` | `( y,  x, -z)` |
| `cw180_flip` | 6 | `CW180_DEG_FLIP` | `( x, -y, -z)` |
| `cw270_flip` | 7 | `CW270_DEG_FLIP` | `(-y, -x, -z)` |

`_flip` is the chip upside down (180 degrees about y). So the value in a
Betaflight target's `GYRO_1_ALIGN` (or `align_gyro` in its CLI dump)
carries over by name. Before 2026-11-16 the names were `yaw90` .. and
`roll180_yaw270`, and `yaw90`/`yaw270`, `roll180`/`roll180_yaw180` did
not match Betaflight; the old names are now rejected, not reinterpreted.
`oxi_board::mounting::chip_to_board` applies the code and then turns
that frame into the board's body frame (FRD: x forward, y right, z down)
by 180 degrees about x; the board's mounting in the vehicle follows.

How to verify a new board: level on the desk the estimate reads roll and
pitch near 0 (not 180) and the accelerometer about -9.8 m/s^2 on body z;
roll the board right and roll goes positive, lift the nose and pitch goes
positive, turn it clockwise seen from above and yaw rate is positive. If
one of these is wrong, the rotation is wrong; do not fly.
Until 2026-11-16 the last turn was missing and the GEPRC F405
estimate held the vehicle upside down on the desk (roll 179 deg); arming
is now refused when the vehicle is not level (`NotLevel`).

## Battery inputs

`[adc] battery = "PC1"` and `current = "PC0"` name the pins of the
battery monitor's voltage divider and current sensor (roadmap B1). Each
must have an ADC channel in the MCU table (`adc = 11` under `[pin.PC1]`);
boardlint refuses a pin without one, or a pin used twice. Image version
4 carries the pin and channel of each (`BoardImage::battery_adc`,
`current_adc`); a board image of version 3 does not boot with this
firmware. The firmware reads the battery pin only (`battery.rs`); the
current input is not read yet.

## Status LED

`[board] led = "PC14"` (and `led_active_low`, default true) names the
board's status LED; image version 3 carries it. The firmware's `led.rs`
shows the vehicle state on it:

| Pattern | Meaning |
|---|---|
| short flash once a second | disarmed, ready |
| two short flashes a second | disarmed, motor test running or bench profile on |
| on | armed |
| fast blink (5 Hz) | failsafe (SafetyOverride) |
| very fast blink (10 Hz) | boot or firmware check failed: do not fly |

## Serial ports: what a port can do, what the user chose (ADR-0014)

A board file lists **every** UART the board brings out, used on the
maker's reference build or not (the GEPRC F405: USART1, 2, 3, UART4, 5,
USART6); a port without a `default` is simply free. The ground station
shows them all, so a user never wonders whether a pad exists.
`platform-embassy` drives USART1/2/3/6 and UART4/5 (polling transmit,
DMA receive, no UART interrupt).


The board file describes each UART physically - which pins reach a pad,
`rx_inverted` (a hardware inverter on the RX pad, as for SBUS) and the
silkscreen `label` - and the MCU table says whether the MCU's UART can
invert by itself (`uart_invert`; STM32F4 cannot). One rule,
`oxi_board::ports::check`, decides what fits:

| Function | Needs |
|---|---|
| MAVLink 2, UBX | TX and RX, a normal RX |
| CRSF | a normal RX (TX optional, for telemetry) |
| SBUS | an inverted RX: an inverter pad, or an MCU that inverts |
| SmartAudio, Tramp | TX only (one wire) |
| Syslink | TX and RX, a normal RX, and a flow-control pin (`flow`) |
| Traffic (ADS-B receiver, MAVLink in) | a normal RX (TX not needed) |

The board's `default` is only a suggestion. The user answers two separate
questions, as in Betaflight's Ports and Receiver tabs:

- **What is plugged into the port** - a role, `SERn_FUNC` for UART n
  (n = 1..8; UART7 and UART8 exist on the H7): -1 board default, 0 none,
  1 telemetry, 2 RC receiver, 3 GPS, 4 VTX, 6 ADS-B traffic receiver
  (`oxi_board::ports::Role`; 5, syslink, is refused from the parameter,
  `Role::from_user_code`).
- **Which protocol that device speaks** - a setting of the device:
  `RC_PROTO` (0 board default, 1 CRSF, 2 SBUS). Telemetry is MAVLink 2,
  GPS is UBX and VTX is SmartAudio; a role gets its own `*_PROTO` when a
  second protocol arrives (`Role::protocol`).

Both are stored in flash and applied at the next boot. The flow at boot
(`crates/firmware/src/ports.rs`, `assign`):

1. role = `SERn_FUNC`, or the role of the board's default when it is -1;
2. protocol = `Role::protocol` (for a receiver: `RC_PROTO`, else the
   protocol the board file names on its receiver port, else CRSF);
3. `oxi_board::ports::check(protocol, port)`: an unfit choice leaves the
   port off with the reason in STATUSTEXT (for example
   `port 6: sbus needs an inverted RX`);
4. a role claimed twice runs on the first port only;
5. the task for the protocol gets the port (`Assignment`).

The firmware publishes what each port can carry as read-only `SERn_ALLOW`
parameters (a bit per protocol code: 1 MAVLink 2, 2 CRSF, 3 SBUS, 4 UBX,
5 SmartAudio, 6 Tramp, 7 Syslink, 8 Traffic), `SER1_ALLOW` .. `SER8_ALLOW`, so the ground station offers only the roles and protocols
that fit - no copy of the board file needed.
`boardlint` applies the same rule to the board's defaults. Board image
version 2 carries the flags.

### Syslink and flow control (ADR-0024)

`default = "syslink"` names a port hard-wired to a radio co-processor
that owns the radio link, the battery and the power button (the
Crazyflie's nRF51; protocol in `oxi-crtp`). It needs `flow = "<pin>"`: a
GPIO input, CTS style (low: the device can take bytes; high: stop
sending), any pin, not the UART's own CTS. `flow_pull_up = true` gives it
the internal pull-up. `baud = <rate>` fixes the rate of a device that
cannot be configured (the nRF51 runs syslink at 1 Mbaud); without it the
function's own rate applies. Role `Syslink` (5) comes only from the board
file: `SERn_FUNC` refuses 5 (its range reaches 6 for the traffic
receiver), because the port cannot carry anything else, and 0 still turns
it off. A port without a flow pin never offers
syslink, so the `SERn_ALLOW` of boards without one did not change.
The firmware runs the syslink task on that port (`syslink.rs`, see
[Drivers](drivers.md#the-syslink-task-firmware)): the port shows as
`syslink` in the ports STATUSTEXT, and MAVLink runs over the
co-processor's radio as a second transport beside USB.

### ADS-B traffic receiver

`default = "traffic"` (or `SERn_FUNC` 6) names a port wired to an ADS-B
receiver that sends MAVLink `ADSB_VEHICLE` (the Cube Orange's ADS-B
carrier on UART7, a pingRX-class unit elsewhere). The firmware reads it at
57600 baud, MAVLink 1 or 2, receive only (`crates/firmware/src/adsb.rs`),
and passes the reports to the ground station; the vehicle decides nothing
on traffic. Only a build for a board file with a `traffic` port carries
this code (`cfg(oxi_traffic)`, DL321); elsewhere `SERn_ALLOW` does not
offer the role and `SERn_FUNC` 6 leaves the port without a task. The PX4 comparison, the rates and the presence lines are in
[MAVLink](../reference/mavlink.md#ads-b-traffic). Both Cube board files
give UART7 this role by default, as PX4's start script for these boards
opens its receiver link there.

### I2C sensors

A sensor's bus decides how it is created: an IMU on a `[bus.spiN]` gets
its chip select (`cs`), one on a `[bus.i2cN]` its address (`addr`, for
the BMI088 the accelerometer's). The firmware reads the IMU in the
control interrupt either way; when it is on I2C, the barometer or compass
sharing that bus hold the loop interrupt off for each of their
transactions (`platform_embassy::i2c::share_with_interrupt`), so a step
never starts in the middle of one: it starts late by at most one
transaction instead. Nothing names a board; on a board whose IMU is on
SPI nothing changes.

## Motor outputs: DShot and brushed PWM

`[out.motor] protocol` picks the output driver, and nothing else does:

| `protocol` | Driver | Needs |
|---|---|---|
| `dshot150`, `dshot300`, `dshot600` | `platform_embassy::dshot` (GPIO bitbang), an ESC behind each pin | a timer channel with DMA on each pin (lint; the bitbang does not use them yet) |
| `brushed` | `platform_embassy::pwm` (timer PWM), a transistor and a brushed motor behind each pin | a timer channel on each pin and `pwm_hz` |
| `pwm`, `oneshot125` | none yet (the outputs stay off) | `pwm` may give `pwm_hz` |

`pwm_hz` is the PWM frequency of the group. All channels of a timer share
one period register, so boardlint lets outputs share a timer only with
the same protocol and the same frequency (`Res::Shared` in the solver
keys on both); `pwm_hz` on a DShot group is an error, `brushed` without
it is an error. At boot the platform takes the timer boardlint chose for
each pin, computes prescaler and period from that timer's clock
(`oxi_drivers::esc::brushed::timer_setup`: the finest period a 16-bit
counter allows, refused below 100 ticks, so below 1 % duty resolution)
and writes the duty every step. The Crazyflie's 328125 Hz on TIM2/TIM4
(84 MHz) is 256 ticks: 8-bit duty, as the stock firmware. Its safe states
are in [Drivers](drivers.md#brushed-motor-output).

**Motor order and spin of a vehicle built as a product** (ADR-0030,
ADR-0024): `[out.motor]` may say which frame position each pin drives,
`positions = [1, 4, 2, 3]` (the core's numbering of `OUTn_FUNC`, 1..8, one
per pin, none twice), and which way the rotors turn against the frame
table, `spin = "frame"` (as the table: front right and rear left
counter-clockwise on a quad X) or `"reversed"` (every rotor the other
way). With them a fresh board needs no `OUTn_FUNC` and no direction
setting: `OUTn_FUNC` -1 means the board's position (a set `OUTn_FUNC`
still overrides it), and `spin` sets the yaw sign of the core's mixer
(the vehicle's yaw coefficient turns negative). `spin` is a fact of the
vehicle, not `MOT_REV`: `MOT_REV` reverses an ESC's motor (DShot only;
on brushed outputs it does nothing). Boardlint refuses positions on
another group, a count that differs from the pins, a position outside
1..8 or one given twice. The Crazyflie's board file states both.

## Bidirectional DShot capture

ADR-0025. Reading the ESCs' replies (`MOT_BIDIR` 1) needs, per GPIO port
of the DShot motor pins, a DMA stream that a timer request paces and that
can read the port's input register. Nothing in the board file asks for
it; boardlint places it for every DShot motor group from the MCU table:

- `[mcu] gpio_dma` lists the DMA controllers whose peripheral port
  reaches the GPIO ports (`[2]` on the STM32F405: only DMA2).
- Any `timN_up` or `timN_chK` DMA request of the table on such a
  controller is a candidate (no pin is involved: a compare channel's
  request fires every timer period). The F405 table has `tim1_up` and
  `tim8_up` for this, besides the channel requests motor outputs use.
- It is solved after the main assignment, which it never changes; it
  takes a stream nothing else holds and a timer no servo output uses. The
  motor outputs' own timer and DMA picks are not held against it: they
  belong to a timer-driven DShot that never runs together with the
  CPU-timed output the capture serves.
- The result goes into the optional record `TAG_BDSHOT_CAPTURE` (5): six
  bytes per port (port index, timer, request `0` update or `1..=4`
  channel, DMA controller, stream, channel). `boardlint -v` prints it as
  `capture.portA -> tim1_ch1 + dma2.s1.c6`.
- A board where it cannot be placed passes with a warning ("no
  bidirectional DShot capture"), gets no record, and with `MOT_BIDIR` 1
  boots with plain DShot and the status line `bdshot: board has no reply
  capture, plain DShot` (arming is then refused, see
  [Drivers](drivers.md#bidirectional-dshot-motor-speed-from-the-escs-b11)).

The GEPRC F405 gets port A on TIM1's channel 1 request (DMA2 stream 1)
and port C on its channel 2 request (DMA2 stream 2). Its image and the
example board's grew by this record; the Crazyflie's (brushed) is byte
for byte the same. A firmware from before the record rejects such an
image (unknown record), so image and firmware go together.

## Firmware start after a kept bootloader (`app_offset`)

On a chip with an OxiBoot layout the firmware starts in slot A and the
board file has no `app_offset` (ADR-0042 OB3; a board still under the
bootloader it shipped with says so in `[boot.interim]`). A board that
keeps a foreign bootloader on a chip without one, or until its own
package (the Crazyflie), says where the firmware starts: `[board] app_offset = 0x4000` (bytes after the
flash base; a multiple of 0x200, the vector table's alignment). This is
a link-time fact, so it reaches the firmware twice:

- **At build time:** `OXI_BOARD=<board.toml>` in the firmware build
  (`crates/firmware/build.rs`) lints the board and, when the offset is not
  0, links the firmware at the flash base plus the offset with a region
  shorter by the offset (a moved copy of `link/memory.x`). The same build
  writes the numbers for `main.rs`: the boot CRC reads its flash from the
  link start, and the firmware points VTOR at its own vector table.
  Without `OXI_BOARD`, or with a board without an offset, the firmware
  links exactly as before. The code knows no board: one binary per
  distinct offset, not per board.
- **In the image** (record `TAG_APP_OFFSET`): at boot the firmware
  compares it with its own link offset; a mismatch is the boot fault
  `board image app_offset mismatch` and arming is refused.

## Loop rate (`loop_hz`)

`[board] loop_hz` is the control loop rate the board runs (the
Crazyflie: 500 Hz, its IMU is on I2C; ADR-0024 D8). The firmware runs the
rates in `oxi_board::load::SUPPORTED_LOOP_HZ` (500 and 1000 Hz); without
the field a board runs 1 kHz as before. Any other rate is the boot fault
`board image loop_hz unsupported` (arming refused; the IMU is not
created, the check comes first) instead of a silent 1 kHz, and boardlint
warns about it. What the rate changes in the firmware: [Timing](../architecture/timing.md#loop-rate-from-the-board-image).

## Vehicle classes (`classes`)

`[board] classes` lists the vehicle classes the board is for (DL71,
ADR-0052): `multirotor`, `plane`; the first is the board's default
class, and without the field the board is multirotor only. The firmware
is built with one `class-<name>` feature per listed class
(`tools/fw-build.sh`; only `class-multirotor` exists until ADR-0052 FW2),
and its build script refuses a build that lacks one. The image carries
the list in `TAG_CLASSES` only when it is not multirotor alone, so the
images of today's boards keep their bytes. At boot, after the
application offset and before the loop rate, the firmware compares the
image's classes with the ones it was built with; a class it lacks is the
boot fault `board image needs <class>` and arming is refused.

## Task placement (`[placement]`)

Which task runs on which core and executor (ADR-0031). A **build-time**
table like `app_offset`: the firmware is built for it, the board image
does not carry it (its format is unchanged). A board that leaves the
section out gets the MCU file's `[placement_default]` (on the F405:
everything on core `m4`, the log writer in thread mode, every other task
on the I/O executor); every single-core board does. A board that wants to
be explicit writes:

```toml
[placement]
control = "m4"            # the core that runs the control interrupt

[placement.m4]            # one section per core it uses
io = ["usb", "usb_rx", "mavlink_usb", "radio_link", "log_encoder", "escid", "hover_save",
      "bdshot", "led", "battery", "osd", "rc", "vtx", "gnss", "mag", "baro", "syslink"]
thread = ["log_writer"]
```

A list may be `"*"` (once in the whole placement): every task not named
elsewhere. The task names are the `[[task]]` names of
`crates/firmware/tasks.toml`; the order of a list does not matter (the
start order is the manifest's), so the section above builds exactly the
default binary. The MCU file names the cores:

```toml
[[core]]
id = "m4"
target = "thumbv7em-none-eabihf"
image = 0                 # cores of one image share one build
control = true            # may host the control interrupt
swi = ["UART4"]           # interrupts free to pend I/O executors
# peripherals = [...]     # classes the core reaches; absent: all

[placement_default]
control = "m4"
m4 = { io = "*", thread = ["log_writer"] }
```

An MCU whose cores run more than one image (an STM32H7's M7 and M4) also
names the RAM region every image maps at the same address, where the
bus's cross-image (`Shm`) topics are laid out (ADR-0031 P6):

```toml
[shared]
region = "SRAM4"          # linker region name: upper case, digits, _
origin = 0x38000000       # word aligned
length = 0x4000           # bytes, whole words, at least the 8-word header
hal_bytes = 0x400         # default 0; whole words, below length
# cacheable = false       # default; true is refused (no cache maintenance)
```

`hal_bytes` keeps the region's first bytes for the HAL's own cross-core
record, outside the bus's layout: on the H757, embassy's `SharedData` at
the region's origin and the HAL words (`crates/firmware/src/hal_words.rs`:
the M4's alive count and state, the M7's core time, the M7's ready word)
up to `0x38000400`. The bus's header and topics start after them;
the generated `shm::ORIGIN` and `shm::LENGTH` give that part (origin +
`hal_bytes`, length - `hal_bytes`). With 0 the bus has the whole region.
The H757's region is SRAM4's first 16 KB; SRAM4 above it is the M4
image's own RAM.

A single-image MCU (the F405) leaves it out. boardlint checks the
section on its own and that the cross-image topics fit it; `boardlint -v`
prints the layout (each topic's first word and size, the words used and
the manifest's layout hash).

boardlint (and the firmware build) reject: a core the MCU does not have;
a `control` core without `control = true`; `control` listed as a task; a
task the manifest does not know, placed twice, or not placed; a task on
an executor kind it does not run on; a `movable = false` task off the
control core; a task away from the task that starts it (`started_by`);
two roots on one executor; a task whose `needs` its core does not reach;
a topic published from two cores, or crossing cores without
`plain = true`; more I/O executors than `swi` interrupts; a `swi`
interrupt of a bus the board uses (a `[uart.*]` port does not count: the
UART driver takes no interrupt); a single-core static of the manifest's
shared-state inventory (`[[shared]]`, `share = "core"`) touched by tasks
on two cores, or any of its non-constant statics touched by tasks on two
images ([Shared state outside the
bus](../architecture/timing.md#shared-state-outside-the-bus)); a topic
crossing images without `words` (its message's word count) in the
manifest, on an MCU without `[shared]`, or with the other cross-image
topics too large for it. Only the GNSS topics of `tasks.toml` are
`plain = true` with their `words` (the mark says the message type
implements `oxi_plain::Plain`), so a placement that makes any other topic
cross cores is refused. The placement also
gives each topic its bus lane (`Local` on one core, `Smp` across cores of
one image, `Shm` across images, laid out in the shared region), from
which the firmware's topic types are generated. The firmware build handles one core per
image; how it is generated:
[Timing](../architecture/timing.md#which-task-runs-where-adr-0031) and
[Topic types](../architecture/timing.md#topic-types-from-the-placement).

### The Cube Orange+: GNSS and compass on the M4 (ADR-0031 P8b, P8c)

The one board with a placement of its own puts the GNSS task and the
compass task on the H757's M4 and everything else on the M7:

```toml
[placement]
control = "m7"
m7 = { io = "*", thread = ["log_writer"] }
m4 = { io = ["gnss", "mag"] }
```

Its four topics (`gnss_fix`, `gnss_raw`, `gnss_status`, `gnss_health`)
then cross images (lane `Shm`); `boardlint -v` prints their place in
SRAM4 (75 of the region's 3840 words). Each image is its own build: the
M7's `crates/firmware` (`tools/fw-build.sh cube-orange-plus`) and the
M4's `crates/firmware-m4` (`cargo build --release` there; `OXI_BOARD`
picks another board file). Both run the same join of `tasks.toml`, the
MCU table and the placement, so they generate the same layout, and both
compile the same sources for what they share (`src/gnss.rs`,
`src/remote.rs`, `src/hal_words.rs`). What the builds add for a crossing
topic:

- the cfgs `oxi_shm` and `oxi_shm_topic = "<name>"` (every other board's
  code is unchanged), and the feature `shm` (the plain derives), which
  the H757's `mcu-*` feature turns on;
- the topic's alias names `remote::Remote<T, N>`, a holder whose
  `static` stays where the task keeps it (`gnss::FIX`) and dereferences
  to the attached view once the region is checked, to a detached one
  before; the code that publishes and reads is the same on every board.

At boot the M7 formats the bus's part of the region and attaches its
readers, then releases the M4 (`dual_core.rs`); the M4 attaches (a
bounded wait; a region never formatted, or holding another layout, leaves
the GNSS off and says so), waits for the M7's ready word (written after
the M7's I/O tasks set up their pins: the two cores share the GPIO
ports), and opens the port whose board-file function has the GPS role
(it has no parameters, so `SERn_FUNC` is not followed). Its solutions are
stamped with the M7's core time, which the control step writes into the
HAL words every step, so they compare with the IMU's samples as before.
The M4's executor runs in thread mode with its time driver on TIM12, an
interrupt of the M4's NVIC only; the UART keeps the DMA stream the board
image gives it (`dma1.s6`). The M7's status line shows the M4: `m4
released alive N run shm ok`.

The compass (P8c) is split in two tasks in `tasks.toml`. `mag` drives the
I2C compass (the AK0991x on I2C4, which nothing else on the board uses):
probe, read at 50 Hz, publish each reading in the chip's frame with the
image's rotation code (`mag_raw`, 7 words) and its state, chip, address,
probes and errors (`mag_health`, 3 words). `mag_frame` stays on the
control core (`movable = false`) because it needs the parameters: it
applies `MAG_ROT` (a module's own mounting) or the image's rotation and
the board's mounting (`BRD_ROT`, `BRD_*_OFF`), publishes the body-frame
`mag` topic the control step reads, and reads the board's compass on SPI
when there is one. On the M7 it polls `mag_raw` every 5 ms, so a sample
reaches the step at most 5 ms later, with the time stamp the M4 gave it
(the M7's core time). The M4 image has no parameters, which is why the
rotation is not applied there. On a board with one image the `mag` task
does both parts itself and `mag_frame` starts nothing, so those boards'
compass code and control step are unchanged; only the compass's status
statics became the `mag_health` topic, as the GNSS statics did in P8b.

The I2C layer is polled (no interrupt, no DMA). Its guard against the
control interrupt (`share_with_interrupt`, statics `LOOP_BUSES`,
`LOOP_IRQ`) masks an interrupt of its own core only, and each image has
its own copy: on the M4 it is empty. That is safe because the placement
lint now keeps every bus on one core: the ends that drive a bus's sensors
(the IMU: the control interrupt; a barometer: `baro`; a compass on I2C:
`mag`; on SPI: `mag_frame`) must sit on one core, or the placement is
refused with `bus <name> carries sensors driven from more than one core`.
This is also why the barometers stay on the M7: `baro0` shares SPI4 with
both IMUs. The compass's status line on the M7 is built from
`mag_health` (`mag ak09916 i2c4 0x0c rot 6 1242 mG err 0`), and says
`mag: no report from the other core` until the M4 has published.

## Further LEDs

`[led.<name>]` with `pin` and `active_low` (required, boards wire both
ways) lists the LEDs beside the status LED (`board.led`). boardlint
checks the pins; the image does not carry them yet.

## Analog OSD (`[osd]`)

ADR-0027. A board with a character-overlay chip names it:

```toml
[bus.spi1]  # OSD only
sck = "PA5"
miso = "PA6"
mosi = "PA7"

[osd]
type = "max7456"   # also the AT7456E
bus = "spi1"
cs = "PA4"
# spi_hz = 10000000  (default and maximum)
```

boardlint requires a known chip, an SPI bus no sensor is on (the chip is
written from an I/O task; a sensor read on the same bus could interrupt
it mid-transfer) and a chip-select pin used nowhere else. The image
carries record 6 (`TAG_OSD`); the firmware sets the bus up at the fastest
clock at or under `spi_hz` (SPI1: 5.25 MHz). A board without the section
(the Crazyflie) has no record and runs no OSD task. Adding the GEPRC's
`spi1` changed none of its other solver picks.

## Log destinations (`[log]`)

ADR-0028. Where the board can write its flight log, and the limits of
each destination; the parameter `LOG_DEST` picks one at boot
([Log and replay](log-and-replay.md#destinations-where-the-board-logs-adr-0028)):

```toml
[log]
default = "flash"        # LOG_DEST 0; may be left out when one is listed

[log.dest.flash]         # the SPI NOR of the `flash` sensor (sensor.flash0)
# max_mode = 2           # highest LOG_MODE it carries (default 2: replay)

[log.dest.usb]           # live stream over the USB MAVLink link
max_mode = 2
```

Names and their `LOG_DEST` numbers: `flash` 1, `usb` 2, `internal` 3 (a
region of the MCU's flash, `address` and `size`, normal mode; reserved,
boardlint refuses it until a firmware writes it). boardlint checks: a
known name; `max_mode` 1 or 2; `address`/`size` only on a memory region;
`flash` only on a board with a `flash` sensor; a `default` that is one of
the listed destinations, required when more than one is listed; a
warning when the board has a flash sensor it does not offer. A board
without `[log]` behaves as before the section existed: its `flash`
sensor, when it has one, is its only destination (replay allowed); no
record is written for it. The image carries one record 7 per destination,
in number order.

## Optional image records

Format version 4 ends with the ADC block. Since ADR-0024 the payload may
continue with records `tag, length, data`, each only when the board uses
it:

| Tag | Record | Data |
|---|---|---|
| 1 | `TAG_APP_OFFSET` | `u32` offset |
| 2 | `TAG_LOOP_HZ` | `u16` Hz |
| 3 | `TAG_OUTPUT_HZ` | `u32` per output, image order (0: not timer PWM) |
| 4 | `TAG_UART_EXTRA` | UART index, flow pin, flags (bit 0 pull-up), `u32` baud (0: the function's own); one per UART |
| 5 | `TAG_BDSHOT_CAPTURE` | per motor GPIO port: port, timer, request, DMA controller, stream, channel ([above](#bidirectional-dshot-capture)) |
| 6 | `TAG_OSD` | bus index, chip select, chip (0 MAX7456), `u16` highest SPI clock in kHz ([above](#analog-osd-osd)) |
| 7 | `TAG_LOG_DEST` | one per log destination: kind (`LOG_DEST` number), highest `LOG_MODE`, flags (bit 0 the default), `u32` address, `u32` size (0 unless a memory region) ([above](#log-destinations-log)); a second record of the same kind is rejected |
| 8 | `TAG_MOTOR_LAYOUT` | flags (bit 0: the rotors turn the other way), then the frame position of each motor output in image order (0: not given); only with `[out.motor] positions` or `spin` |
| 9 | `TAG_CLASSES` | class bit mask (bit 0 multirotor, bit 1 plane), then the default class's bit; only when `[board] classes` is not multirotor alone ([above](#vehicle-classes-classes)) |

A board that uses none of them gives the same bytes as before (the GEPRC
and `example-f405` images were byte-identical to those built before the
records, until record 5, which every DShot board whose capture can be
placed now carries, record 6 on a board with an OSD, and record 7 on a
board with a `[log]` section: all three board files since ADR-0028; record 8 on the Crazyflie since ADR-0030), so the version stayed 4. A decoder older than the records
rejects an image that has them (trailing data), and the current decoder
rejects an unknown tag or a record of the wrong length: a board feature
is never dropped silently.

## Schema S1: what a board needs before its sensors answer (ADR-0033)

Added in BC7b for the STM32H7 boards (the Cube Orange, the Cube Orange+),
all optional; the F405 boards use none of it and their images are byte
for byte what they were (a test compares them with
`crates/board/tests/golden/`).

**Board file:**

```toml
[board]
supply = "ldo"            # how the board feeds the core supply; required
                          # when the MCU offers more than one ([power])

[[power]]                 # rails switched on in this order at boot
name = "sensors_3v3"
pin = "PE3"
active_low = false        # required: boards wire both ways
settle_ms = 20            # wait after switching on

[bus.spi1]
sck = "PA5"
miso = "PA6"
mosi = "PA7"
idle_cs = ["PC1"]         # selects of parts no listed sensor drives: held high

[sensor.imu0]
type = "icm42688p"
alternatives = ["icm45686"]   # other chips at this select, tried by their
bus = "spi4"                  # identity register at boot (no driver yet:
cs = "PC15"                   # a boardlint warning)

[storage.params]          # the key names the use
kind = "fram"
bus = "spi2"              # an SPI bus without an IMU
cs = "PD10"
# size = 32768            # absent: read from the chip

[heater]
coprocessor = true        # or: pin = "PXn", active_low = ...
target_c = 45
```

A chip may sit on an interface its driver does not read yet when the
driver manifest lists it in `other_buses`: boardlint warns, the sensor
is in the image, nothing reads it. A chip whose entry has an
`spi_module` (the MS5611 since BC7f) is read on SPI from that module's
tier on, and boardlint accepts it there without a warning.

**At boot (H7 family, BC7f):** `oxi_board::bringup::plan` turns the
block into steps: the rails on in file order, then every chip select of
the board high (the SPI sensors', the idle selects, the storage chips'),
then the last rail's settle time; the selects never go high before the
rails are on. `bringup::order` and `bringup::baro_order` give the probe
order (IMUs in key order; barometers off the IMU's bus first). See
[Firmware boot](firmware-boot.md#sensor-bring-up-h7-family-adr-0033-bc7f).

**MCU table:** `[mcu] family`, `embassy_chip`, `vector_table_align`
(the `app_offset` check uses it; absent: 128 bytes), `[[memory]]` (a
RAM region with `dma = []` may say `offers = ["cpu_only"]`: the build
places the firmware's CPU-only statics in the first such region the link
does not already use, ADR-0058 RC1, [firmware boot](firmware-boot.md)),
`[periph.<name>]` (base, stride and count, RCC enable bit, IP version),
`[reset]` (the reset-cause bits), `[power] supplies`, and the DMAMUX form:
`[dma_mux] pool` (controllers, their streams, the multiplexer channel of
stream 0) with `[dma.<request>] request = <number>` instead of fixed
`options`. On a pool table every SPI request and every UART's receive
request takes a free pool stream (`boardlint -v`: `spi4_rx ->
dma1.s4.r83`), and the image's DMA triple carries the request number in
its last byte. `[mcu] extends = "family/stm32h7"` reads
`mcu/family/stm32h7.toml` first, where the H743 and H757 agree, and lays
the chip file over it (tables merge key by key, arrays replace).

**Image: the S1 block.** Not more base records: a separate block right
after the base image's CRC, `OXS1`, `u16` version 1, `u16` length,
records `tag, length, data`, CRC-32. `BoardImage::decode` reads only the
length its header gives, so it does not see the block (and the F405
firmware did not change); `BoardSetup::decode` reads it, and returns an
empty setup when the bytes after the base image are not `OXS1` (erased
flash).

| Tag | Record | Data |
|---|---|---|
| 1 | `S1_SUPPLY` | supply code (index of `oxi_board::board::SUPPLIES`) |
| 2 | `S1_POWER` | one per switch, in order: pin, flags (bit 0 on when low), `u16` settle ms |
| 3 | `S1_IDLE_CS` | one per bus: bus index, then one pin per idle select |
| 4 | `S1_ALTERNATIVES` | one per sensor: sensor index, then driver ids (length byte, ASCII), at most 2 |
| 5 | `S1_STORAGE` | kind (0 FRAM), bus index, chip select, `u32` size (0: from the chip) |
| 6 | `S1_HEATER` | pin (`0xFF`: the co-processor), flags (bit 0 on when low, bit 1 co-processor), target C |
| 7 | `S1_UART_RX_DMA` | one per UART on a pool MCU: UART index, controller, stream, request |

No firmware reads the block yet: the H7 firmware does from BC7f (power
switches and idle selects before the first sensor probe). An F405
firmware ignores it; a board on another MCU is refused by its MCU name.

## Board mounting and the alignment tool

Two rotations stand between a chip and the vehicle (ADR-0045):

1. the chip on its board: the board file's `rotation`, a fact of the
   printed board;
2. the board in the vehicle: the user's parameters, zero for a board
   mounted as its maker intends.

| Parameter | Range | Default | Meaning |
|---|---|---|---|
| `BRD_ROT` | 0..=7 | 0 | coarse turn of the board in the vehicle: the eight names of the table above, in the vehicle's frame (1 `cw90`: arrow to the right; 6 `cw180_flip`: upside down, arrow forward; 4 `cw0_flip`: upside down, arrow backward) |
| `BRD_ROLL_OFF` | -180..=180 deg | 0 | roll of the board after `BRD_ROT` |
| `BRD_PITCH_OFF` | -180..=180 deg | 0 | pitch of the board after `BRD_ROT` |
| `BRD_YAW_OFF` | -180..=180 deg | 0 | yaw of the board after `BRD_ROT` |

The order is PX4's (`SENS_BOARD_ROT`, `SENS_BOARD_X/Y/Z_OFF`):

```text
v_vehicle = Rz(yaw) Ry(pitch) Rx(roll) * C(BRD_ROT) * FRD * chip(rotation) * v_chip
```

`oxi_board::mounting` folds it into one matrix at boot; the control
interrupt multiplies the gyro and the accelerometer by it. A value that
is not a number counts as zero. All four are read **at boot** (disarmed
only): the estimator starts in the new frame, and the accelerometer and
compass calibrations, stored per body axis, are repeated after a change
of `BRD_ROT`. With `MAG_ROT` -1 the compass is taken as fixed to the
board and follows the same mounting; a `MAG_ROT` code is a GNSS module's
own mounting and is applied alone, so a board whose compass is in a
module sets `MAG_ROT` once `BRD_ROT` is not 0.

### Manual path

Set `BRD_ROT` to the board's coarse turn and the three offsets in
degrees with `PARAM_SET`, save (`MAV_CMD_PREFLIGHT_STORAGE` param1 1),
reboot (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 1). Then check: level
reads roll and pitch near 0; roll right, nose up and clockwise give
positive `rollspeed`, `pitchspeed`, `yawspeed` in `ATTITUDE`.

### The ground station's alignment tool (contract)

The computation runs in the ground station; the firmware has no command
for it and only reads the parameters at boot. Inputs are what the
station already receives: `ATTITUDE` (roll, pitch, the rates) and the
current `BRD_*` from the parameter protocol.

1. **Preconditions.** Disarmed (`HEARTBEAT` base mode); `ATTITUDE`
   arriving. Otherwise: "Disarm first" / "No attitude from the vehicle".
2. **Pose 1, level.** The user stands the vehicle on a level surface.
   The station waits until it is still: over 1 s, roll and pitch spread
   less than 0.5 degrees and every rate is under 0.05 rad/s (PX4's level
   calibration uses 0.5 degrees). It averages roll and pitch over that
   second into `d1 = (-sin p, sin r cos p, cos r cos p)`, "down" in the
   estimator's body frame. No still second within 20 s: "Motion during
   pose 1".
3. **Pose 2, nose up.** The user raises the nose by 20 to 60 degrees
   (a block under the front) and holds it still; the same stillness test
   gives `d2`. The angle between `d1` and `d2` must be at least 15
   degrees, else "Raise the nose more (at least 15 degrees)". When the
   solved forward direction is more than 45 degrees from the current one,
   the user confirms ("The nose points N degrees from the current
   forward: confirm"). No still second within 20 s: "Motion during
   pose 2".
4. **Solve.** `z = d1`; `x = -(d2 - (d2.z) z)` normalised (the nose is
   where "down" moved away from); `y = z cross x`. The total
   board-to-vehicle rotation is `[x; y; z] * M_old` (rows `x`, `y`, `z`;
   `M_old` the mounting in use, from the current `BRD_*`, as
   `oxi_board::mounting::BoardMounting::matrix` computes it). Pick the
   code `c` in 0..=7 whose `C(c)` makes the trace of
   `rest = total * C(c)^T` largest; then roll `atan2(rest[2][1],
   rest[2][2])`, pitch `-asin(rest[2][0])`, yaw `atan2(rest[1][0],
   rest[0][0])`, in degrees. This is `two_pose` in
   `crates/board/src/mounting/tests.rs`, tested from several true
   mountings and starting settings: the station's code is checked
   against it.
5. **Write.** `PARAM_SET` `BRD_ROT`, `BRD_ROLL_OFF`, `BRD_PITCH_OFF`,
   `BRD_YAW_OFF`; each `PARAM_VALUE` echo must match (else "The vehicle
   refused BRD_x"). Then `MAV_CMD_PREFLIGHT_STORAGE` param1 1 (ACK
   accepted, else "Saving failed") and the prompt "Reboot to apply";
   `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 1 on the user's yes.
6. **After the reboot.** The station shows roll and pitch; level should
   read within 1 degree. If `BRD_ROT` changed: "Repeat the accelerometer
   and compass calibrations", and, when `MAG_ROT` is -1 on a board whose
   compass is in a GNSS module: "Set MAG_ROT for the GNSS module".

A level-only variant (PX4's level horizon, roll and pitch only) is the
same solve with a synthetic pose 2 `d2 = d1 - (0.5, 0, 0)`, which keeps
the current forward direction (tested as `level_only` beside
`two_pose`). `MAV_CMD_PREFLIGHT_CALIBRATION` param5 2 (PX4's level
calibration) stays unsupported.
