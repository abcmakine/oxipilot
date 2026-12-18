# Timing: control loop and I/O

## The rule (plan §6.1, ADR-0002)

**The control loop is not async.** It runs in a hardware timer interrupt
at a fixed rate; async (Embassy) is used only for I/O. A slow USB transfer
or a sensor bus retry can therefore never delay a control step.

## On the F405

| Context | Priority | Work |
|---|---|---|
| TIM7 interrupt, 96 kHz, **only during an ESC identification session** | `0x00` (above the control loop) | one-wire software UART tick on one motor pin, a few dozen instructions ([ESC link](../subsystems/esc-link.md)); TIM5 (Embassy's time driver) shares priority 0 |
| TIM6 interrupt, the board's `loop_hz` (1 kHz by default) | highest of the steady state (`0x10`) | read the IMU (SPI, or I2C on a board whose IMU is on I2C), take the newest baro sample, RC frame, parameter changes and commands, `Autopilot::step`, feed the flight log, keep the notices, send the DShot frames, publish outputs, feed the watchdog ([Life of a control step](control-step.md)) |
| USB (OTG_FS) interrupt | `0x60` | USB stack |
| I/O executor (interrupt `UART4` as software interrupt: the first `swi` of the MCU file's core) | `0x70` | USB device (its bus-reset hook cancels stale USB packets), MAVLink link (every packet write gives up after 100 ms), RC, barometer, VTX tasks, ESC identification session, the OSD (10 frames a second, blocking SPI calls of at most 128 bytes, [Analog OSD](../subsystems/osd.md)) |
| NN executor (interrupt `UART5`, the second `swi`; only in an NN-capable image, ADR-0054) | `0x80` | the on-board network runner (`nn::runner`): one layer per turn with a yield between, under `NN_DUTY_MAX`, paused while the loop is overloaded ([Connect a neural network](../guides/add-neural-network.md)) |
| Thread mode | lowest | flight log writer: waits for the flash (a 64 KB erase ~150 ms) hold up nothing else (ADR-0013) |

The control state is owned by the interrupt (`IsrCell`): `main` writes it
once before the timer starts, then only the handler touches it. There is
no critical section around `step` (an early version had one and starved
USB). Tasks and the interrupt exchange data through `oxi-bus` topics:
fixed ring buffers with a cursor per subscriber, safe from an interrupt.

**Overrun guard:** if the next period already elapsed when a step ends,
that period is dropped and the one after is skipped, so I/O keeps
running and the overrun is counted and reported.

## The bus between tasks

`oxi-bus` (`crates/bus`) is the platform's message bus; the core never
sees it (ADR-0003). A topic is a `static` of type `Topic<T, N>`: a ring
of `N` messages of a `Copy` type and a count of messages written. There
is no registry by name; a topic is a Rust item, so a wrong name is a
compile error. In the firmware the type of every topic static is
generated from the task manifest and the placement
([Topic types](#topic-types-from-the-placement) below).

- `publish` never waits and never fails: a full ring overwrites its
  oldest message.
- `latest()` reads the newest message without a cursor (the control
  interrupt reads its latest-value inputs this way, after comparing
  `published()` with the count it saw last step).
- `subscribe()` gives a `Subscriber` with its own cursor (`try_recv`,
  `drain_into`, `pending`); a reader that fell more than `N` behind
  continues at the oldest message and counts what it missed (`lost()`).

**Lanes (ADR-0031).** A topic's third type parameter, its lane, says
how its storage is synchronised:

```rust,ignore
pub trait Lane<T: Copy>: sealed::Sealed {
    type Cell<const N: usize>: NewCell;   // the storage of a topic in this lane
}
pub struct Topic<T: Copy, const N: usize, L: Lane<T> = Local> { /* L::Cell<N> */ }
```

The default lane is `Local`, so `Topic<T, N>` is `Topic<T, N, Local>`:
a ring behind `critical-section`, right when the publisher and every
reader run on one core (at any interrupt priority). Every topic of a
single-core board is `Local`, and the lane is a type, not a field: the
F405 binary has exactly the flash and RAM size it had before lanes
existed, and the `hotpath` gate passed on its old baseline. The trait is
sealed: only `oxi-bus` defines lanes. It is generic over the message
type because each lane decides what it asks of the message.

**The `Smp` lane** (ADR-0031 P3, `crates/bus/src/smp.rs`) is for a topic
whose ends are on different cores of one image. It is a lock-free
single-writer sequence ring in safe Rust: each slot is a sequence word
and the message's image as `AtomicU32`s. A write marks the slot odd,
stores the words, marks it with the message's even mark and then bumps
the count; a reader loads the mark, the words and the mark again, and
keeps the words only if both marks are the one it expects. A torn read is
therefore never a data race (every location is atomic) and never a
value: it is recognised and counted as lost. The same methods exist as on
`Local`; `latest` and `try_recv` give up after `READ_ATTEMPTS` (4) tries
and report "nothing new" instead of spinning. One publisher at a time: an
overlapping `publish` is refused and counted (`refused()`).

An `Smp` topic's message must implement `oxi_plain::Plain`
(`crates/plain`), a safe conversion to and from 32-bit words written by
`#[derive(Plain)]` (`crates/plain-derive`, no dependencies): field by
field, `f32` by its bits, 64-bit values as two words. Small values share
words: `bool` takes 1 bit, `u8`/`i8` 8, `u16`/`i16` 16, a fieldless
enum's tag as few bits as its variants need, and consecutive small fields
are packed low bits first (a field that would cross a word starts the
next one); a struct, enum, array or `Option` made only of small values
and within 32 bits is itself small. An enum is its tag followed by the
variant's fields. The conversion writes straight into the slot's atomics
and reads straight out of them, with no copy of the image in between.
Decoding returns an `Option`: an enum tag with no variant, an `Option`
tag other than 0/1 or a set bit that no field uses is no value, never an
invalid `T`.

```rust,ignore
#[derive(Clone, Copy, oxi_plain::Plain)]
struct MagSample { t_us: u64, field_mg: [f32; 3], healthy: bool }

static MAG: Topic<MagSample, 2, Smp> = Topic::new();
```

`core-types` derives it for `Outputs` and everything inside it behind the
optional `plain` feature (off in the firmware). The conversion still costs
more than a copy (an `Outputs` publish is ~460 static instructions and
`latest` ~1010 against ~40 on `Local`; a `Vec3` 59 / 66 against 33 / 32;
ADR-0031 "Amendments: the safe cell" has the numbers). A firmware topic
gets `Smp` only when the placement puts its ends on two cores of one
image, which no board does yet.

**The `Shm` lane** (ADR-0031 P6, `crates/bus/src/shm.rs`) is for a topic
whose ends are in different images: separate builds (the M7 and the M4 of
an STM32H7) that share one region of RAM. Rust's types do not reach
across two builds, so nothing relies on a type's memory layout being the
same in both; what they share is a **word layout** each build derives from
the same manifest, and a header that says which layout the region holds:

| Words | Contents |
|---|---|
| 0..8 | header: magic `OXSH` (stored last), protocol version, 64-bit layout hash, words used, reserved |
| per topic, in name order | messages written (3 words), then `N` slots of a sequence mark and the message's `W` words: `3 + N (1 + W)` |

The protocol is `Smp`'s (the same marks, orderings and bounded read
attempts, and the same 64-bit count code), with two differences. The
one-publisher check and the `refused()` count live in the image's own
view, not in the region: the placement proves a topic has one publishing
core, so the region sees only 32-bit loads and stores, never a
read-modify-write. And a topic's storage is borrowed: the image that owns
the region formats it once at boot (`shm::Region::format`: every word
zero, then the header, the magic word last with release ordering), every
other image attaches (`shm::Region::attach`, refused with a reason if the
magic, the protocol or the layout hash differs), and an `Shm` topic is a
view made from a checked region (`Topic::attach(&region, offset)`).
`Topic::new()` is a detached view that publishes nothing (each publish
counted as refused) and reads nothing: the dead topic of a region that
failed its check. No message is ever decoded from a refused region.

The views are made at init and handed to the tasks, so no global mutable
state holds them; the region itself comes as `&'static [AtomicU32]` from
the platform layer, which turns the MCU's fixed address into that borrow
in its one `unsafe` function (the first two-image target, ADR-0031 P8).
`oxi-bus` stays `#![forbid(unsafe_code)]`.

The **layout hash** is computed in two parts, both constants of the
build: the placement code hashes the manifest (protocol version, header
size, and per cross-image topic its name, offset, message word count and
depth; `oxi_board::placement::shm_hash`), and the generated code folds in
each message type's shape fingerprint, `oxi_plain::Field::SCHEMA` (field
and variant names, primitive types, array lengths and nesting, in order;
written by `#[derive(Plain)]`). Two builds of one manifest give the same
hash; a topic added, renamed, deepened or given another word count, and a
field moved, renamed or retyped, give another, and the region is refused.

The cost in cycles on a board comes from a bench build: the firmware's
feature `plain-bench` (off by default; off, the binary is byte for byte
the normal one) times `Local` and `Smp` publish and latest for a `Vec3`
and for `Outputs` once at boot, right after the estimator bench and in the
same way (from `main`, before the control timer starts, DWT cycle
counter, interrupts not masked), 301 times each, and adds four lines to
the 1 Hz STATUSTEXT rotation, minimum and median in CPU cycles, net of
the counter read:

```text
plain <vec3|outputs> <local|smp> pub <min>/<median> lat <min>/<median>
```

Measured on an STM32F405 at 168 MHz (2026-11-21), cycles, minimum equal to
median:

| Message | Lane | Publish | Latest |
|---|---|---|---|
| `Vec3` | `Local` | 91 | 62 |
| `Vec3` | `Smp` | 98 | 93 |
| `Outputs` | `Local` | 1799 | 945 |
| `Outputs` | `Smp` | 1576 | 7952 |

Reading a large message through `Smp` is the one expensive case (47 µs for
`Outputs`); keep such reads out of the control step.

```sh
cd crates/firmware && cargo build --release --features plain-bench
```

## Which task runs where (ADR-0031)

The table above is not written in the firmware: it is generated at build
time from three tables.

- `crates/firmware/tasks.toml`, the **task manifest**: every task as a
  `[[task]]` (in start order) with the topics it publishes and reads,
  the peripheral classes it `needs`, its `executor` kind (`io` or
  `thread`), whether it is the executor's `root` (awaited after the
  spawns) or `started_by` another task, and whether it is `movable` off
  the control core; the `[control]` section is the control interrupt's
  own topic use; `[topic.<name>]` lists the 16 topics; `[[shared]]` is the
  inventory of every other static ([Shared state outside the
  bus](#shared-state-outside-the-bus) below).
- The MCU file's `[[core]]` entries (`id`, `target`, `image`, `control`,
  `swi`, optional `peripherals`) and its `[placement_default]`.
- The board file's optional `[placement]`
  ([Board definition](../subsystems/board-image.md#task-placement-placement)).

`build.rs` joins them with `oxi_board::placement::lint` (the same checks
boardlint runs) and writes `OUT_DIR/placement.rs` and
`OUT_DIR/executors.rs`: the executor static, the `swi` interrupt's
handler and pend constant (`IO_SWI`), and per executor kind the start
list as a macro (`io_spawns!` / `io_root!`, `thread_spawns!` /
`thread_root!`). Each list invokes the firmware's `start!` arm of a
task by its manifest name; the arm holds the boot-time condition (is the
GNSS in the board image?) and the spawn, so **where** a task runs is
build time and **whether** it runs stays a boot decision (ADR-0008).

On the F405 the default gives, in this order: the USB device (started
by `mavlink_usb`, which builds it), `log_encoder`, `escid`, `hover_save`,
`bdshot`, `led`, `battery`, `osd`, `rc`, `vtx`, `gnss`, `mag`, `baro`,
`syslink` (which starts `radio_link`), then MAVLink over USB as the
executor's root; thread mode runs `log_writer`. That is exactly the
order `io_main` had written out by hand, and the F405 flash image is
byte-identical to the one before placement existed (flash 310092 B, RAM
98848 B, `hotpath` on its baseline). A host test
(`oxi_board::placement::tests::the_f405_default_is_todays_spawn_order`)
holds the order.

To add a task: write it into `tasks.toml` at its place in the start
order, add its `start!` arm in `io_main` (or `main` for thread mode),
and run boardlint; a task the manifest names but the code has no arm for
is a compile error, and a task no placement covers is a boardlint error.

### Topic types from the placement

`build.rs` also writes `OUT_DIR/topics.rs`
(`oxi_board::placement::topics_rs`), included as the firmware's `topic`
module. Per `[topic.<name>]` of the manifest it holds a `Topic` alias and
a `Subscriber` alias, named after the topic in upper camel case, with the
manifest's message `type` and `depth` and the lane the placement needs:

```rust,ignore
/// Topic `gnss_fix` (tasks.toml): `core_types::GnssFix`, depth 2, lane `Local` (ends on m4).
pub(crate) type GnssFix = ::oxi_bus::Topic<core_types::GnssFix, 2, ::oxi_bus::Local>;
/// A subscriber of [`GnssFix`].
pub(crate) type GnssFixRx<'a> = ::oxi_bus::Subscriber<'a, core_types::GnssFix, 2, ::oxi_bus::Local>;
```

The statics stay in the module of the task that owns them, with their
visibility and documentation, and name only the alias:

```rust,ignore
pub static FIX: crate::topic::GnssFix = crate::topic::GnssFix::new();
```

So type, depth and lane are written once, in the manifest: a static whose
code disagrees with its manifest entry does not compile. The lane comes
from the cores of the topic's ends (its publishers, its readers, and the
control interrupt when it is one, on the control core): one core (or no
end at all) gives `Local`, two or more cores of one image give `Smp`,
two images give `Shm`. A message type inside the firmware is written with
`crate::` in the manifest (`crate::vtx::Status`). An image gets only the
topics it has an end of.

A topic that crosses images also needs `words` in the manifest, the word
count of its message's image (`<T as oxi_plain::Field>::WORDS`): the
region is laid out at build time, before the type is compiled. The
placement lays every cross-image topic out after the header, in name
order, back to back, in the MCU file's `[shared]` region; boardlint
rejects a crossing topic without `words`, an MCU without `[shared]`, and
topics that do not fit it. Then `topics.rs` gets a module `shm`, the
same in every image of the placement except `FORMATS`:

```rust,ignore
pub(crate) mod shm {
    pub(crate) const LAYOUT: ::oxi_bus::shm::Layout =
        ::oxi_bus::shm::Layout::new(0x8223_8b8e_beef_83fc, &[::oxi_bus::shm::schema::<core_types::GnssFix>(), /* ... */], 34);
    pub(crate) const ORIGIN: usize = 0x3800_0000;  // [shared] origin
    pub(crate) const LENGTH: usize = 0x1_0000;     // [shared] length in bytes
    pub(crate) const FORMATS: bool = true;         // the control core's image formats
    pub(crate) const GNSS_FIX: usize = 8;          // the topic's first word
    // compile-time checks: oxi-bus's protocol constants, and each type's
    // word count against the manifest's `words`
}
```

`oxi_board::placement::shared_memory_x` writes the linker script fragment
that reserves the region in an image (a `MEMORY` entry and a `NOLOAD`
section with `__oxi_shared_start`/`__oxi_shared_end`); no build links it
yet. Host tests: `crates/bus/src/tests_shm.rs` includes the sources the
generator wrote for two images of one placement (`shm_fixture/`, kept
equal to the generator's output by an `oxi-board` test) and runs them as
two images over one buffer: messages both ways, a region built from a
deeper manifest or a moved field refused, a torn or overwritten slot
dropped, a detached topic inert, and a `std::thread` run with one writer
image and two reader images. The loom gate models one writer image and one
reader image over N = 1 and N = 2 (wrap-around), and an attach racing the
format.

A topic may cross cores only with `plain = true` in the manifest: the
mark says the message type implements `oxi_plain::Plain`. boardlint and
the firmware build reject an unmarked crossing topic, the generator
refuses one on its own as well, and a marked type that lacks the trait
fails to compile at the `Smp` alias. No topic is marked yet, so a
placement on two cores is still refused. On the F405 every topic is
`Local`: the aliases name exactly the types the statics had, and the
binary is unchanged (flash 310092 B, RAM 98848 B, `hotpath` on its
baseline). Host tests: `oxi_board::placement::tests` (the F405 all
`Local`; a made-up two-core, one-image MCU with plain topics crossing to
`Smp` and the rest `Local`; an unmarked crossing topic rejected; a
made-up two-image MCU with cross-image topics laid out in its shared
region, the layout hash, the fit, a bad `[shared]`).

### Shared state outside the bus

The bus is not the only channel between tasks. The firmware and its
platform layer have 208 `static` items: 16 are the topics, the other 192
(159 atomics, counting an array once; four `embassy-sync` primitives:
`escid::START`, `escid::STORE`, `syslink::DOWN`, `syslink::UP`; the log's
five hand-written rings `log::STEPS`, `DL_REQ`, `DL_OUT`, `RING`,
`STREAM`; ten `StaticCell` buffers; two `static mut` words that survive a
reset; a few `UnsafeCell` wrappers; the boot-time bench topics; three
constants) are listed in the manifest's **shared-state inventory**, the
`[[shared]]` entries at the end of `tasks.toml` (ADR-0031 P5):

```toml
[[shared]]
statics = ["gnss::BAD", "gnss::NMEA", "gnss::LAST_MS"]
writes = ["gnss"]
reads = ["mavlink_usb", "radio_link"]
share = "image"
```

`statics` are `<file module>::<NAME>` (`main.rs` is `main`; the platform
layer's have `platform_embassy::` in front). `writes` and `reads` are the
tasks whose code reaches the access, plus `control` (the control
interrupt) and `boot` (`main` before the executors start), both on the
control core. Both MAVLink links run one function, `mavlink_link`, so both
appear wherever it touches a static, even where only one transport takes
that branch at run time. `share` says how the static may be shared:

| `share` | Meaning | Statics |
|---|---|---|
| `core`, no `work` | single-core, and the manifest pins its tasks to one core (control, boot and `movable = false` tasks; or a task and the tasks it starts) | 34 |
| `image` | may be touched from several cores of one image as it is: atomics, or a one-producer ring with acquire/release indices, written by one task or only from the control core | 112 |
| `core` with `work` | single-core until the stated work is done; the text says what | 43 |
| `const` | no interior mutability (`main::FW_STAMP`, the DShot warm-up table) | 3 |

The checks, in `oxi_board::placement` (boardlint and the firmware build
run the same):

- **The placement** (`lint`): a placement that puts a `core` static's
  tasks on two cores is rejected with the entry's `work` text; any
  non-constant static whose tasks are on two **images** is rejected
  whatever its `share`, because each image is its own build with its own
  copy of every static: a value written in one image is never seen in the
  other. Such a static must become a topic first. On the F405 (one core)
  every placement passes.
- **The manifest** (`check_manifest`): every name is a task or
  `control`/`boot`; a static is listed once; `image` has one writer (not
  counting `boot`) or writers all on the control core; `core` without
  `work` really is pinned by the manifest; `work` only with `core`.
- **The inventory against the source** (`scan_statics`, `check_inventory`;
  boardlint `--statics crates/firmware/src --statics
  platform_embassy=crates/platform-embassy/src`, run by the `boardlint`
  gate): every `static` item of the two source trees is a topic (its type
  is a `crate::topic::` alias) or listed, and no listed static is gone. The
  scan is textual: it blanks comments and literals and finds every
  `static` item at any indentation (`pub`, `pub(..)`, `mut`, inside a
  function), whatever its type, so a new wrapper type cannot hide one. It
  does not see statics a macro expands to (task pools,
  `bind_interrupts!`), generated files (`OUT_DIR/executors.rs`), statics in
  other crates, or a `static` keyword split from its name by a line break.
  It checks that a static is listed, not that its `writes` and `reads`
  are right: those are read from the code by hand, as the topics' ends
  are.

Two fixtures in `tools/boardlint/tests` show the rejections on made-up
MCUs: `mcu_smp` (two cores, one image) with `hover_save` alone on the
second core is refused for four single-core statics (the hover-save
handshake `params::HOVER_AT_MS`, `escid::SAVE_PENDING`, `escid::RUNNING`,
the pending save `platform_embassy::param_flash::PENDING`), while the VTX
task alone there passes (its counters are `image`); `mcu_dual` (two
images) with the ADR-0031 example placement is refused for 15 entries the
M4 tasks share with the M7 (GNSS, magnetometer, baro, OSD, VTX and LED
state read by the links or the control interrupt, and the I2C bus
guard).

**What needs work before a second core** (`share = "core"` with `work`;
the input of the later packages):

- *Written by both MAVLink links*, serialised today by their one
  executor: the links' status-text counters (`bdshot::GOOD_SHOWN`,
  `BAD_SHOWN`, `rc::RX_SHOWN`, `vtx::ANSWERS_SHOWN`), the notices cursor
  (`notices::NEXT`, `DROPPED`), the log stream's state
  (`log::STREAM_ON`, `STREAM_GEN`, `STREAM_STOPPED`, `STREAM_BPS`,
  `STREAM_WRITE_MAX_US`, `STREAM_CMD`, `WARN_TURN`), `main::RADIO_UP_BYTES`,
  `RADIO_UP_FRAMES`, `WANT_DFU`, `WANT_REBOOT`, `USB_ABORTS`,
  `USB_RX` (with `usb_rx`), `GCS_HEARTBEATS` and `HANG_TEST` (both read by the control interrupt),
  `escid::LINK_SEEN_MS`, `platform_embassy::dfu::REQUEST` (a `static
  mut`). Needed: one copy per link, or a topic.
- *One-producer or one-consumer rings that both links reach* (only the USB
  link uses them at run time): `log::DL_REQ`, `log::DL_OUT`,
  `log::STREAM`.
- *`log::RING`*: two producers (the control interrupt in replay mode,
  `log_encoder` in normal mode), exclusive only by the log mode chosen at
  boot.
- *`embassy-sync` primitives*: `escid::START` (a `Signal`: a waker that
  must not cross a core, ADR-0031 decision 6), `escid::STORE` (a `Mutex`
  over a critical section, which excludes only its own core),
  `syslink::DOWN` and `syslink::UP` (a `Mutex` and a `Pipe`; at run time
  only `radio_link` and `syslink`, which `started_by` keeps together, but
  `mavlink_usb` reaches them through `mavlink_link`).
- *Handshakes with two writers*: `escid::RUNNING` (a link sets it, escid
  clears it), `escid::SAVE_PENDING` (links and `hover_save`),
  `params::HOVER_AT_MS` (the control interrupt and `hover_save`),
  `platform_embassy::param_flash::PENDING` (a `static mut` written by
  `hover_save` and the links; its safety note assumes one I/O executor),
  the beeper and motor test (`motors::BEEP_TONE`, `BEEP_LEFT`,
  `TEST_OUTPUT`, `TEST_PERMILLE`, `TEST_UNTIL_MS`: links and the control
  interrupt), `battery::PACK_MV` (`battery` and `syslink`, exclusive by
  the board image only).
- *A set read whole*: `rc::CH`, the 16 channels of a frame; one executor
  keeps a frame whole for the links today, a reader on another core could
  mix two frames.
- *A mechanism that is single-core*: `platform_embassy::i2c::LOOP_BUSES`
  and `LOOP_IRQ`: an I2C bus shared with the control interrupt is guarded
  by masking that interrupt in the NVIC, which excludes nothing on another
  core, so `baro` and `mag` on such a bus stay on the control core.

## Loop rate from the board image

The loop runs at the board file's `[board] loop_hz` (ADR-0024 D8): a
board whose IMU is on I2C (~0.42 ms a sample) runs at 500 Hz, every other
board at 1 kHz. A board file without the field stays at 1 kHz exactly as
before. The firmware runs a small, explicit set of rates,
`oxi_board::load::SUPPORTED_LOOP_HZ` = 500 and 1000 Hz (each divides a
second into whole microseconds); any other `loop_hz` boots with the fault
`board image loop_hz unsupported` (arming refused, the loop at
1 kHz without an IMU), never a silent fallback, and boardlint warns about
it. The rate is chosen once at boot (`fits_this_firmware`) and goes to:

- the TIM6 reload (1 MHz tick: 999 at 1 kHz, 1999 at 500 Hz);
- `Config::loop_rate_hz`, so the core's step `dt`, its filters (the gyro
  low-passes and the rate loop's D term) follow it;
- the log header's `loop_rate_hz` (the field existed; the log format did
  not change), so a replay runs the core at the same rate;
- the 1 s load window (`LoadWindow::for_rate`: one second of steps, a
  percent of that rate's period) and the yaw-oscillation second;
- every divisor the firmware wrote in steps for 1 kHz, turned into the
  same time with `oxi_board::load::steps_in_ms` at boot: the flight log's
  IMU (250 Hz), RC (10 Hz), thin-pace (10 Hz, 1 Hz) and replay-output
  (20 Hz at 1 kHz, 25 Hz at 500 Hz: it stays on a block's last step)
  divisors, the parameter-table publication (4 Hz), the DShot beep
  (50 ms) and the direction-command period (2 s).

What stays counted in steps on purpose: the log block size (10 steps a
block, a size, not a time), the DShot direction burst (10 frames, a
repeat count the ESC protocol wants), the core's one fusion source a
step (ADR-0012; at 500 Hz still 250 fusion slots a second for a 50 Hz
barometer) and the covariance prediction every fourth IMU sample (its
`dt` is summed, so the prediction is exact at any rate). Everything else
in the core is time-based already: timeouts, holds and calibration
windows compare `Timestamp`s, the estimator integrates the IMU samples'
own time stamps, and the battery filter uses the samples' spacing. The
I/O tasks (RC, telemetry, STATUSTEXT rotation, syslink, barometer) run on
Embassy timers, not on control steps. The boot-time estimator benchmark
(`bench.rs`) times synthetic 1 ms samples: a cost per sample, not a rate.
The IMU drivers keep their output data rates (BMI088 gyro 2 kHz with its
230 Hz filter, read at 500 Hz: the loop sees the newest sample; the gyro
low-pass `GYRO_LPF_HZ` at most 200 Hz stays below the 250 Hz Nyquist
limit).

## Load rule

How Oxipilot judges load, the INAV and Betaflight way, without changing
the loop (ADR-0002 stays: a hard timer interrupt at the board's rate):

- **Sustained load refuses arming.** The control interrupt adds every
  step's duration to a window of one second of steps (1000 at 1 kHz, 500
  at 500 Hz; `oxi_board::load::LoadWindow`: one add, one increment and
  one compare a step, one division a second). The window's average, as a
  percentage of the step period (1000 us, or 2000 us at 500 Hz), goes out
  as status slot 16 (`load 1s avg 20% max 23%, arm limit 80%`). A window
  at or above 80 % (`OVERLOAD_PERCENT`, a constant) sets
  `Inputs::system_overloaded`, and the core refuses every arm, the RC
  switch and the ground station alike (`SystemOverloaded`, "arm refused:
  system overloaded"); a window below 80 % clears it. INAV refuses at
  100 %; 80 % leaves margin. An armed vehicle is never disarmed by it.
  A period skipped after an overrun is not a step, so a loop whose every
  step outlasts the period reads above 100 %.
- **A single late step is jitter.** It is an overrun: counted
  (`overruns` in status slot 1; the board does not raise
  `Event::LoopOverrun` today), never a reason to refuse or disarm.
- **The worst step stays measured** (slots 1, 6 and 14).

The average rule does not replace the principle that heavy work is
spread so it does not meet in one step (ADR-0012 point 4, one fusion
source a step), and the worst-step line stays. The 1 s average has not
yet been measured on the board; from the typical step (~205 us) it should
read about 20 %.

## The step does not depend on the rest of the binary

Rule (ADR-0026): a driver or feature that is switched off must not change
the cost of the control step, and if it does, a host gate says so. The
reason was measured: adding the bidirectional DShot path (off by default)
made the plain path +25 us a step on the GEPRC F405 without a change to
its source. At `opt-level = "z"` LLVM inlines a small generic helper
mainly when it has one caller, so a second user anywhere can turn it into
a call inside the step; and its machine outliner shares instruction
sequences across the whole binary.

How the code is kept that way:

- the firmware links without the machine outliner
  (`crates/firmware/.cargo/config.toml`, +3.0 KB flash);
- the per-step driver functions are out of line (`#[inline(never)]`):
  `Motors::update`, `Dshot::send`, `TimerPwm::set`, `dshot::frame`, and the
  off-by-default `send_bidirectional`. A new driver's per-step entry point
  is written the same way;
- loops over motors and bits in them are plain index loops (`while k <
  n`), not `iter().enumerate()`, `zip` or `chunks_exact_mut`; no
  `core::hint::black_box` (`dshot::warm_table` reads a static reference
  volatile instead).

### The `hotpath` gate

`bash tools/ci/gates.sh hotpath` takes every board's release firmware
(the builds of the `size` gate, `tools/fw-build.sh <board>`), disassembles it with the toolchain's `llvm-objdump` and walks
every function reachable from `TIM6_DAC` by calls and tail branches.
Failure paths (panics, bounds-check and overflow exits) are counted as one
callee, `(cold path)`, and not followed. The result is compared with
that board's own baseline, `tools/hotpath/baseline/<board>.txt` (ADR-0049
G3: since ADR-0047 DM2 an image carries only its board's drivers, so each
board has a step of its own):

```text
hotpath: TIM6_DAC reaches 166 functions, 35699 instructions, 113588 bytes, 1113 call sites
baseline: 166 functions, 35623 instructions, 113422 bytes, 1107 call sites
  NEW FUNCTION  <...Enumerate<I> as ...Iterator>::next: 38 insns, 92 B, called from firmware::motors::Motors::update
  GREW          firmware::motors::Motors::update: 463 -> 860 insns (+85.7%), 1420 -> 2540 B
  NEW CALL      firmware::motors::Motors::update -> <...Enumerate<I> as ...Iterator>::next: 0 -> 4 sites (4 in all now)
  NEW CALL      firmware::motors::Motors::update -> core::hint::black_box: 0 -> 2 sites (2 in all now)
  note: gone          platform_embassy::dshot::Dshot::send (84 insns)
```

(The run on 8b2d0f7's `dshot.rs`, shortened.) How to read it:

- `NEW FUNCTION` / `NEW CALL` / `MORE CALLS`: the step now calls something
  out of line it did not call before, or more often. Call sites are
  static: one site in a loop over four motors and 16 bits is 64 calls a
  step. This is the line that would have caught the +25 us.
- `GREW`: a function has more than 2 % (at least 8) instructions more;
  `TOTAL GREW`: the whole set more than 1 %.
- `MORE INDIRECT`: more calls through a register.
- `note:` lines (shrank, fewer calls, gone) pass; the baseline can be
  tightened.

Names have their symbol hash removed; several instances of one generic
function share a row.

**Accepting a deliberate change** (a feature that really adds work to the
step, a core change that grows `Autopilot::step`):

```text
HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath
```

rewrites every board's baseline; `HOTPATH_WRITE="cube-orange ..."`
rewrites only the boards named. Commit them in the same PR and say there what grew
and what it costs a step, ideally with the board's worst-step line.

Every board file that builds is checked (`crazyflie-2-1`,
`cube-orange`, `example-f405`, `example-wing` (the plane fixture),
`geprc-f405-hd`, `kakute-h7`). A new board brings its
baseline, written once with `HOTPATH_WRITE=<board>`; until then the gate
fails for it. A board whose MCU has no firmware feature yet is reported
and skipped.

What the gate cannot see: cycles. Flash wait states, the flash
accelerator's cache and bus waits only show on the board, in the
worst-step line (status slot 14, `worst <us> @<s>s i.. a.. l.. m..`: the
IMU read, `Autopilot::step`, the log feed and the motor segment, in us)
and the load line (slot 16). The B11 regression read `m75..79` there
against `m46..54`.

## Stack high-water mark

The `size` gate checks that the stack has at least `STACK_MIN_B` (32 KiB)
after the static data; that figure was a guess. The firmware measures
the real worst case (DL-new), on the STM32 images (F4 and H7):

- **Paint.** cortex-m-rt's feature `paint-stack` fills the whole stack
  region, `_stack_end` (the end of static RAM; on the H7 the start of
  DTCM, the stack's own region) to `_stack_start` (the initial stack
  pointer), with `0xCCCCCCCC` at reset, before `.data` is copied and
  before any Rust code runs. No code of ours writes it.
- **Scan.** The task `stack` (`src/targets/stm32/stack.rs`, on the
  control core's I/O executor, never in the control interrupt) wakes
  every 100 ms and reads at most 256 words (1 KiB), upward from the
  bottom, until the first word that is not paint or the mark the last
  pass found. A pass ends there and publishes the deepest use; the next
  starts at the bottom again and reads only below the mark, since the
  paint never comes back. A pass over 32 KiB of untouched stack takes
  about three seconds. A word the program happens to write with the
  paint's value reads as untouched: the mark can be low by that word.
- **Report.** `stack peak N B of M B, K B free` in the status text
  rotation (a slot after the optional lines; a warning under 2 KiB
  free), and once whenever the peak grows. Bench checks GP29 (GEPRC) and
  CO21 (Cube) read it after 5 minutes armed and after a log download;
  `STACK_MIN_B` is then set from those figures with its margin.

Not on the K3 (its start is not cortex-m-rt's; `oxi_stack_paint` is not
set there) and not on the H757's M4 image (no link to report on). The
flight log carries no stack record: its only generic record, `NOTE`,
means "the log is not every step from here" and stops a replay.

## Measured cost (GEPRC F405, 168 MHz)

Measured on the board with the DWT cycle counter, never estimated from
host timings (see [Testing and measuring](../contributing/testing.md)).

| | Typical | Worst |
|---|---|---|
| Control step, IMU + 32 Hz baro (F15i) | ~200 us | ~700 us |
| + DShot600 to 4 ESCs (F15c) | ~250 us | ~750 us |
| + flight log feed (ADR-0013) | ~265 us | ~823 us |
| Later build: flash accelerator on, one fusion per step, 7/20 DShot duty; armed, motors spinning, battery | ~205 us | 603 us |

The estimator's covariance prediction runs every fourth IMU sample and
never in the same step as a fusion ([ADR-0012](../subsystems/estimator.md#rate-split)).
History of every measurement: `docs/work-packages.md`.
