<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0031: The bus across cores, and which task runs on which core

**Status:** Accepted (2026-11-20); amended 2026-11-20 (P2 as built, see "Amendments"); amended 2026-11-20 (the cross-core cell in safe Rust, P3 as built, see "Amendments: the safe cell"); amended 2026-11-21 (the derive made cheaper, ibid. 7); amended 2026-11-21 (P4 as built, see "Amendments (2026-11-21): P4 as built"); amended 2026-11-21 (P5 as built, see "Amendments (2026-11-21): P5 as built"); amended 2026-11-21 (P6 as built, see "Amendments (2026-11-21): P6 as built", and two owner decisions under "Decided by the owner (2026-11-21)"). The owner's answers to the open
questions are under "Decided by the owner"; P1 of the staged plan is the
first package. Touches ADR-0002 (the control path), ADR-0006 (determinism), ADR-0007
(build-time manifests), ADR-0008 (runtime board definition), ADR-0026 (the
step's machine code).

## Context

The owner (2026-11-20): core and function assignment can be written down,
and if it is done well it is a zero-cost abstraction; the means is a light
version of PX4's bus logic that suits Rust. Later processor families
(Embassy) must fit, and nothing board-specific may live outside
`boards/*.toml`: which task runs on which core is stated by the board file
and resolved at build time, never decided at run time.

What exists today (`feat/bus-multicore`, 3d78d40):

- `crates/bus` (`oxi-bus`, 263 lines, `#![forbid(unsafe_code)]`):
  `Topic<T: Copy, const N>` is a ring of `N` slots plus a `u64` count of
  messages written, behind `critical_section::Mutex<RefCell<_>>`.
  `publish` overwrites the oldest and never waits; `latest` reads the last
  slot; a `Subscriber` keeps its own cursor and counts what it lost
  (`try_recv`, `drain_into`, `pending`, `lost`). Topics are statics resolved
  at compile time; there is no registry by name.
- The firmware has 16 topics. Thirteen are depth 1 or 2 and used as latest
  values (battery, ESC rpm, GNSS fix/raw/status, magnetometer, baro, RC
  frame and device, OSD and parameter tables, VTX status, `OUTPUTS`); three
  are queues (`EVENT_OUTPUTS` 4, `COMMANDS` 4, parameter `CHANGES` 4).
- The control interrupt (`TIM6_DAC`, priority 0x10) reads the IMU itself
  (no topic), then per latest-value input compares `published()` with what
  it saw and calls `latest()` (two critical sections each), drains the
  commands and parameter changes, and publishes `EVENT_OUTPUTS`, `OUTPUTS`
  and the parameter table. The hotpath baseline shows it: from `TIM6_DAC`,
  12 call sites of `Mutex<RefCell<_>>::borrow_ref`, 2 of `Topic::latest`, 1
  of `Topic::publish`.
- Every I/O task runs on one `InterruptExecutor` (software interrupt UART4,
  priority 0x70); thread mode is the flight-log writer. Tasks are spawned
  conditionally at boot from the runtime board image (ADR-0008): no GNSS in
  the image, no GNSS task.
- Outside the bus the tasks share 138 atomic statics, three `embassy-sync`
  primitives (`escid::START`, `escid::STORE`, `syslink::DOWN`) and the
  log's hand-written single-producer rings (`log.rs`: `Queue`, `FrameRing`,
  `StreamRing`, with `unsafe impl Sync`). The bus is not the only channel
  between tasks.
- Pinned: `embassy-stm32` 0.6.0, `embassy-executor` 0.10.0, `embassy-sync`
  0.8.0, `critical-section` 1.2.0, `cortex-m` 0.7 with
  `critical-section-single-core`.

Today's measurement (GEPRC F405 default build): hotpath 37085
instructions, 1165 call sites; flash 310092 B, RAM 98848 B.

### What uORB is (PX4, behaviour only; clean-room log 2026-11-20)

- A topic node holds a generation counter and a queue of `o_queue` slots
  (depth 1 unless the message definition asks for more). A write copies the
  message into slot `generation % depth` and increments the generation; a
  subscription is (topic, instance, last generation). `updated` compares
  generations, `update` copies only when newer, a subscriber that fell more
  than the depth behind is moved to the oldest slot still held, without
  counting the loss.
- Publishers and subscribers are decoupled by the node: neither knows the
  other, a publisher never waits for a reader. Discovery is by name at run
  time (a device node per topic and instance); multi-instance topics (at
  most 4 on constrained builds, 10 otherwise) carry several publishers of
  the same message, e.g. several IMUs, and a reader picks an instance.
- Cost: the buffer is heap-allocated lazily on the first write; every copy,
  in and out, runs inside an interrupts-off section on NuttX; a write also
  runs every registered callback subscription inside that section (the
  callback schedules the reader's work item), then notifies pollers. The
  generation is 32-bit and wraps after about 49 days at 1 kHz.
- Crossing processors: a channel interface keyed by topic name (advertise,
  subscribe with a rate, send name + size + bytes, a receive handler) that
  a platform implements over its own transport. uORB does not cross cores
  in shared memory by itself; a remote processor is another uORB with a
  bridge. (PX4's public documentation also bridges to a companion
  computer over uXRCE-DDS; not read here, from memory.)

**So `oxi-bus` already is uORB's model** (generation, depth, per-reader
cursor, publisher never waits) without the run-time registry, the heap and
the callbacks in publisher context, and with the loss counted. "A light
uORB that suits Rust" is mostly done; what is missing is the part uORB
leaves to a bridge: crossing cores.

### Embassy and two cores, as of the pinned versions

Verified in the registry sources of the pinned crates:

- `embassy-stm32` 0.6.0 has per-core chip features for the dual-core H7
  (`stm32h745*`, `stm32h747*`, `stm32h755*`, `stm32h757*`, each `-cm7` and
  `-cm4`): **two builds, two images**. With them `init` becomes
  `init_primary(config, &'static MaybeUninit<SharedData>)` on one core and
  `init_secondary` / `try_init_secondary` on the other; `SharedData` is
  `#[repr(C)]` (an init flag, the clocks, a small config) and "must be
  placed in the same position for both cores", in a link section the user
  chooses (its doc names `.ram_d3`). Each core starts its own time driver.
  **Both cores get the whole `Peripherals` set**: nothing partitions the
  peripherals between the images; that is left to the application.
- `embassy-stm32` 0.6.0 has an `hsem` driver (hardware semaphore: one- and
  two-step lock, `try_lock`, `blocking_lock`, an interrupt with an
  `AtomicWaker` per core).
- Nothing in `embassy-stm32`, `embassy-executor` or `embassy-sync` provides
  a `critical-section` implementation. On a dual-core H7 each image uses
  `cortex-m`'s single-core one: it masks interrupts **on its own core
  only** and excludes nothing on the other. `critical-section` 1.2.0's
  README says a multicore implementation must add a hardware spinlock and
  that the chip's HAL supplies it.
- `embassy-executor` 0.10.0: the run queue is a lock-free atomic stack on
  ARMv7 (safe at the data level from either core of a symmetric chip). The
  Cortex-M pender is `SEV` for a thread executor and a write to the NVIC's
  software trigger for an `InterruptExecutor`. The NVIC is per core, so a
  waker fired on core B for a task of an interrupt executor on core A pends
  that interrupt on **core B**. Wakers therefore do not cross cores
  reliably for interrupt executors.

From the web (docs.rs, `embassy-rp` multicore module, latest): the second
core of RP2040/RP235x is started with `spawn_core1(CORE1, &mut Stack<N>,
closure)`, each core runs its own executor in one image, and `embassy-sync`
primitives work across cores with the crate's `critical-section-impl`
feature. **Unverified:** that this implementation takes one hardware
spinlock for every critical section in the binary (from memory); that the
thread executor's `SEV` wakes the other core on RP (it does on RP2040 by
the chip's event wiring, from memory). From the web (ST community): on H7
the shared region is usually SRAM4 in D3 (0x3800_0000, 64 KB), and the
M7's data cache must not hold it (MPU non-cacheable, or explicit clean and
invalidate). No Embassy example for an H7 dual-core pair was found by
search; the in-crate doc snippet is the only reference.

## Decision

1. **The control step stays whole on one core.** The control interrupt,
   the IMU read in it, `Autopilot::step`, the log feed and the motor
   segment run on the core the board names as `control`. The core
   (`core-*`) sees no core, no placement and no bus (ADR-0003); nothing is
   pipelined across cores (ADR-0006: one ordered step; ADR-0002: no await).
   What the other cores take is I/O tasks.

2. **Placement is a build-time table.** The MCU file says which cores exist
   and which image each belongs to; the board file says which task runs on
   which core and executor; the firmware's task manifest says what each
   task publishes and reads. `build.rs` joins the three into generated code
   (statics, executors, spawn functions, topic types), as the driver
   manifest does (ADR-0007). Without a `[placement]` section the MCU's
   default applies: one core, today's arrangement. ADR-0008 is kept:
   **where** a task runs is build time, **whether** it runs (the GNSS is in
   the board image) stays a boot-time decision.

3. **`Topic`'s API survives; its cell becomes a build-time choice.**
   `Topic<T, N>` gets a third parameter with a default,
   `Topic<T, N, L: Lane = Local>`, where the lane decides the storage and
   the synchronisation:
   - `Local`: today's code, moved verbatim (critical section + ring). Used
     when the publisher and every reader are on one core. Every topic of a
     single-core board is `Local`, so nothing on the F405 changes.
   - `Smp`: a single-writer **sequence ring** (below), one image, any
     number of symmetric cores.
   - `Shm`: the same sequence ring with a fixed `#[repr(C)]` layout, placed
     by the linker in the MCU's shared region at an address every image
     agrees on; for separate images (H7 M7 + M4 is two).

   Code that names `Topic<T, N>` keeps compiling and means `Local`. The
   firmware does not write the lane: the generated `topics.rs` gives each
   topic its type from the placement (writer core, reader cores).

4. **The cross-core cell is a single-writer sequence ring**, uORB's
   generation model made lock-free. `N` slots, each with its own sequence
   word; one global count `written`.
   - Write: read `written` (only the writer changes it), mark the slot's
     sequence odd, store the payload, mark it even with the message's
     number, then store `written + 1` (release). It never waits and never
     fails, exactly as `publish` today.
   - Read of number `k`: load the slot's sequence (acquire), copy the
     payload, load the sequence again; accept only if both equal the even
     mark of `k`; a mark of a newer message means "overwritten": the
     reader moves to the oldest and counts the loss, as today. N = 1 is the
     classic latest-value seqlock.
   - A reader on the control core retries at most a fixed small number of
     times (the bound: a writer at a known rate holds a slot for one copy)
     and otherwise takes "no new value this step", which the core already
     handles. The control interrupt never spins without a bound.
   - One writer per topic **per core**. Several publishers on one core (the
     USB and radio MAVLink tasks on `COMMANDS`) serialise among themselves
     with that core's local interrupt mask, which is enough because the
     placement proves they share a core. *(As built in P3, see "Amendments:
     the safe cell", 3: one publisher at a time, an overlapping publish is
     refused and counted; the core-local mask comes with decision 7's
     platform hook.)* Publishers on more than one core
     are refused by boardlint: the topic is split into instances (uORB's
     multi-instance), and the reader drains each.
   - The payload is held as **atomic 32-bit words** (relaxed loads and
     stores), so a torn copy is never a data race in Rust's model, and is
     only turned into a `T` after the sequence check. A cross-core topic's
     `T` implements a **safe conversion trait**, `oxi_plain::Plain`: to
     words and from words, field by field with safe functions
     (`f32::to_bits`/`from_bits`, integer conversions, a `u64` as two
     words), written by our own `#[derive(Plain)]`. `from_words` returns
     an `Option`: a `bool` or enum field with an invalid pattern gives "no
     value", never an invalid `T`. No padding question arises, because the
     image is defined by the fields, not by the memory layout. Topics that
     stay `Local` keep any `T: Copy`. *(Amended 2026-11-20, see
     "Amendments: the safe cell". First written as: "The payload is copied
     as machine words with relaxed atomic loads and stores [...]. That needs
     `T` to have no padding bytes: a cross-core topic's `T` must implement a
     `Plain` marker (no padding, no pointers, no references, every field
     plain; for `Shm` also `#[repr(C)]`).")*

5. **The cell is safe Rust, and proven on the host.** *(Amended
   2026-11-20.)* The sequence ring is the `Smp` lane inside `oxi-bus`, and
   the conversion trait and its derive are two small Apache-2.0 crates
   (`oxi-plain`, `oxi-plain-derive`). All three carry
   `#![forbid(unsafe_code)]`; there is no `unsafe impl Sync`, no
   transmute, no byte view of a `T`. `unsafe` remains only where it
   cannot be avoided, both **outside the bus** and both in **later
   packages**: a multi-core `critical-section` implementation (platform
   layer, the first symmetric multi-core target) and placing the shared
   region at a fixed address for two images (`Shm`, platform layer, P6).
   *First written as:* "Unsafe is contained in one new crate, and proven
   on the host. The sequence ring lives in a small crate (`oxi-seqring`,
   GPL-3.0-or-later, `no_std`, no `alloc`, about 150 lines). It is the only
   place with `unsafe` (the word view of the payload, the `Plain` trait,
   `Sync`); every block has a `SAFETY:` note. `oxi-bus` keeps
   `#![forbid(unsafe_code)]` and depends on it." **The way back:** if
   measurement on a real target shows the generated field-wise conversion
   costing more than a word copy in the control interrupt, and it cannot
   be fixed in the derive, the cell returns to the contained-unsafe raw
   copy of this decision as first written. The `Topic` API and the lane
   parameter do not change either way. Tests on the host:
   - `loom` (MIT; the cell's atomics come through a `cfg(loom)` switch):
     one writer and two readers over N = 1 (every message overwrites the
     slot a reader may be inside) and N = 4, one reader over N = 2 with
     three messages (wrap-around), every interleaving within the
     preemption bound: no torn value is ever accepted (the payload is a
     counter repeated in every word), the loss count is exact, the writer
     never blocks; one writer with three readers (N = 2), so nothing in
     the cell assumes a second reader is the last one; `latest` never
     going back; an overlapping second publisher refused; the 64-bit count
     across its carry. A mutant without the second mark check fails the
     wrap-around model ("a torn message was accepted");
   - *(Miri, first written here, is dropped: with no `unsafe` code in the
     cell there is nothing for it to check that the compiler does not.)*
   - a `std::thread` stress run for millions of messages in CI;
   - for `Shm`: the shared header carries a layout hash (size, field
     offsets, schema number of every cross-image `T`); a test fails when a
     field moves without the hash changing, and at boot both images compare
     the header, and a mismatch marks the topic dead and reports a platform
     fault (no silent garbage).

6. **No waker crosses a core.** Today every reader polls (`latest()`,
   `try_recv()` on its own timer or in the control step); that stays the
   rule for a cross-core topic. Where a task must be woken by another core,
   the platform uses a doorbell the chip has (RP: the inter-core FIFO; H7:
   the HSEM interrupt, already in `embassy-stm32`), owned by the generated
   code, not by `oxi-bus`.

7. **On a symmetric chip, single-core state keeps a core-local lock.** The
   global `critical-section` must become a hardware spinlock there, which
   would put every `Local` topic of the control interrupt behind a lock
   every other core also takes. Because the placement proves which topics
   are single-core, `Local` on such a target uses the core's own interrupt
   mask instead (a platform hook chosen at build time). This is the one
   place where build-time placement buys more than bookkeeping.

8. **Zero cost on today's board is a gate, not a claim** (see "How zero
   cost is proven").

9. **The mechanism is defined for any number of cores, not two.** The
   examples below have two because the hardware at hand has at most two;
   nothing in the cell or the tables counts to two:
   - readers are independent and lock-free: each keeps its own cursor and
     only loads; a reader on a third core costs the writer nothing;
   - the writer does not know how many readers exist (no reader list, no
     per-reader copy, no acknowledgement);
   - the MCU file lists its cores (`[[core]]`, one entry each) and the
     board file has one `[placement.<core>]` section per core it uses;
   - what does grow with the core count is stated here: a topic written
     from several cores is split into one instance per writing core, and
     its reader drains each instance; no waker crosses a core (decision 6),
     so a cross-core wake-up, when one is needed, is a later layer over
     the chip's doorbell and not part of the bus; on a chip whose cores run
     separate images, each image is its own build (`OXI_CORE=<id>`), one
     build per image, and every `Shm` topic and the shared header must fit
     the one shared region all of them map.

### The tables (proposed TOML)

The MCU file gains the cores; a single-core MCU names one:

```toml
# mcu/stm32f405.toml
[[core]]
id = "m4"
target = "thumbv7em-none-eabihf"
image = 0
control = true              # may host the control interrupt
swi = ["UART4"]             # interrupts free to pend executors (unused peripherals)

[placement_default]         # what a board without [placement] gets
control = "m4"
m4 = { io = "*", thread = ["log_writer"] }
```

```toml
# mcu/stm32h757.toml (future; when an H7 port exists)
[[core]]
id = "m7"
target = "thumbv7em-none-eabihf"
image = 0
control = true
swi = ["..."]               # from RM0399, to be verified

[[core]]
id = "m4"
target = "thumbv7em-none-eabihf"
image = 1
control = true
swi = ["..."]

[shared]                    # where Shm topics and embassy's SharedData go
region = "SRAM4"
origin = 0x38000000
length = 0x10000
cacheable = false           # the M7's MPU marks it so at boot
```

A board that states nothing gets the MCU default. A single-core board that
wants to be explicit writes exactly today's arrangement:

```toml
# boards/geprc-f405-hd.toml (optional; equal to the default)
[placement]
control = "m4"

[placement.m4]
io = ["usb", "mavlink_usb", "radio_link", "log_encoder", "escid", "hover_save",
      "bdshot", "led", "battery", "osd", "rc", "vtx", "gnss", "mag", "baro", "syslink"]
thread = ["log_writer"]
```

A dual-core board:

```toml
# a future H757 board (e.g. a Cube Orange+ definition)
[placement]
control = "m7"

[placement.m7]
io = ["usb", "mavlink_usb", "escid", "bdshot", "rc", "hover_save"]
thread = ["log_writer"]

[placement.m4]
io = ["gnss", "mag", "baro", "battery", "osd", "vtx", "led"]
```

The firmware's task manifest (new, `crates/firmware/tasks.toml`, the
ADR-0007 pattern) is what makes the board table checkable:

```toml
[task.gnss]
publishes = ["gnss_fix", "gnss_raw", "gnss_status"]
reads = []
needs = ["uart"]            # a peripheral class the core must reach

[task.mavlink_usb]
publishes = ["commands", "param_changes"]
reads = ["outputs", "params_table", "gnss_raw", "gnss_status"]
needs = ["usb"]
movable = true

[topic.gnss_fix]
type = "core_types::GnssFix"
depth = 2
plain = true                # may cross a core

[control]                   # the control interrupt, as a task
publishes = ["outputs", "event_outputs", "params_table"]
reads = ["baro", "battery", "rc_frame", "gnss_fix", "mag", "esc_rpm",
         "commands", "param_changes"]
```

`build.rs` (firmware, with `OXI_BOARD`, as `board.app_offset` already is)
emits `OUT_DIR/placement.rs`: one executor static per (core, kind), the
pend interrupt from `swi`, one `spawn_<core>_<executor>` function holding
the same `if let Some(..)` spawns as `io_main` today, and `topics.rs`, one
`pub type` per topic with its lane, plus for `Shm` a `#[link_section]` in
the shared region and the layout hash. With several images it is built
once per image (on the H757: `OXI_CORE=m7`, `OXI_CORE=m4`), each image
spawning only its own tasks and getting only the topic ends it uses.

boardlint (offline, every board on every PR) checks:

- every core named exists in the MCU file; `control` names a core with
  `control = true`;
- every task of the manifest is placed exactly once, none placed that the
  manifest does not know; `control` is not listed as a task;
- every publisher of a topic is on one core (else: split into instances);
- a topic whose ends are on more than one core has `plain = true`; across
  images it also fits, with every other cross-image topic and
  `SharedData`, in the shared region;
- a task's `needs` is reachable from its core (MCU file), and its peripheral
  is not claimed by a task on another image (embassy does not partition);
- the executors on a core fit its `swi` list, and no `swi` interrupt is a
  peripheral the board uses;
- `fwstamp` and the board image carry a placement hash; the firmware's boot
  check (`fits_this_firmware`) refuses an image built for another
  placement, as it refuses another MCU.

### How zero cost is proven

On the default single-core board every topic is `Local`, which is today's
code under a new name, and the generated spawn function is today's
`io_main`. The gates that must pass **without accepting a new baseline**:

- `hotpath`: 37085 instructions and 1165 call sites, unchanged, in
  particular the 12 `borrow_ref`, 2 `latest` and 1 `publish` call sites of
  `TIM6_DAC` (normalised names may change with the module path; a rename
  alone is the one allowed `HOTPATH_WRITE`, with the instruction counts
  equal and the reason stated);
- `size`: flash 310092 B, RAM 98848 B, exactly (a generic parameter with a
  default monomorphises to the same code; any byte of difference is
  explained in the PR before it lands);
- `test`: the 141 lines of `crates/bus/src/tests.rs` unchanged and passing,
  plus a compile-time assertion that `Topic<T, N>` is `Topic<T, N, Local>`;
- `boardlint`: every board in the repository lints clean with and without
  an explicit `[placement]`, and a host test compares the placement
  generated for the GEPRC board with today's spawn list;
- the bench step-time record is not a gate here: with the hotpath equal,
  the step's machine code is the same.

## Staged plan (each lands alone; F405 behaviour unchanged throughout)

| Stage | Package | Lands with | F405 effect |
|---|---|---|---|
| P1 | `Topic<T, N, L = Local>`: today's code behind the `Lane` trait (a sealed trait whose associated `Cell<T, N>` is the storage; `Local`'s is today's `Mutex<RefCell<Ring>>`) | bus tests, hotpath and size equal | none |
| P2 | `tasks.toml` manifest, MCU `[[core]]` and `[placement_default]`, optional board `[placement]`, boardlint checks, `build.rs` generating executors and spawns; `io_main` replaced by the generated function | boardlint tests (good and bad tables), hotpath and size equal | none |
| P3 | `oxi-plain` (safe conversion trait) and `oxi-plain-derive`; `Lane::Smp` in `oxi-bus`, safe Rust; loom and stress in CI (amended 2026-11-20; first written as "`oxi-seqring` with `Plain`; `Lane::Smp`; loom, Miri, stress in CI") | host only | none (no user) |
| P4 | generated `topics.rs`: the firmware's 16 topics get their types from the placement (all `Local` on F405) | hotpath and size equal | none |
| P5 | inventory of the other shared state (138 atomics, 3 `embassy-sync` statics, the log rings): each becomes a topic, or is declared single-core in the manifest; a host lint that a static is touched only by tasks of one image | the inventory in the work packages | none |
| P6 | `Lane::Shm`: `#[repr(C)]` ring, shared header with layout hash, linker section from the MCU's `[shared]` | host tests (layout hash, two "images" over one buffer) | none |
| P7 | a single-core H7 port (everything on the M7): `mcu/stm32h757.toml`, a board file, platform layer for H7 | its own work package; the F405 untouched | none |
| P8 | the M4 image: second build, `init_secondary`, MPU, HSEM doorbell, GNSS + magnetometer + baro on the M4 | Cube Orange+ (H757) bench | none |

Hardware that can prove what: the owner's Cube Orange+ (H757) can prove P7
and P8, the **asymmetric two-image** case, the hard one. Nothing at hand
proves `Smp` on silicon; an RP2350 board (none owned) would. Until then
the host stands in (loom and threads are symmetric cores for this
cell; the firmware's tasks themselves do not run on the host). The SpeedyBee F4 Wing and the GEPRC F405 are single-core and prove
only P1-P6's "no change".

## Consequences

- One board file states the whole arrangement; a task moves by editing it,
  boardlint says whether the move is legal, and the build makes it.
- Moving a task to another core changes the binary: two boards on the same
  MCU with different placements are two builds. This narrows ADR-0008's
  "one binary per MCU" exactly where `board.app_offset` already narrowed it.
- Cross-core topics need `Plain` message types. `core-types` is the natural
  home of `GnssFix`, `MagSample`, `Outputs`; the conversion there is our
  own small derive, not `bytemuck` (decided, 3 below), behind the optional
  `plain` feature of `core-types` (off by default; the firmware does not
  enable it before P4).
- `Outputs` is large and its copy on the control core is the step's largest
  bus cost; crossing cores does not make it cheaper. A reader on the other
  core of a big topic pays retries if it reads while the step writes.

## What this does not buy

- **No speed for the step.** The step is one core by decision 1. On the
  F405 there is no second core at all. On an H757 the M7 alone is several
  times the F405; the M4 buys **isolation** (USB, log flash, OSD and GNSS
  parsing cannot take M7 cycles or stall its flash) more than throughput.
- **On asymmetric chips "one bus" is a shared-memory protocol, not a Rust
  abstraction.** Separate images are separate compilations: Rust's types,
  lifetimes and `Sync` do not reach across them. What holds them together is a fixed
  layout, a linker address, a layout hash checked at boot, a non-cacheable
  region and our own discipline. The same `Topic` API hides it, but the
  guarantees are those of a wire format.
- **No run-time flexibility**: no task migrates, no load balancing, no
  topic found by name. That is deliberate (determinism, auditability).
- The bus does not cover the 138 atomics and the other shared statics; P5
  is real work before a second image is safe.

## Risks

- Peripheral ownership on H7: both images can take every peripheral; only
  boardlint and the generated code stop a task on the M4 from touching the
  M7's timer. A mistake there is not a compile error.
- The M4's boot on the Cube Orange+ (option bytes, which core the factory
  bootloader starts, whether the M4 can be held and released by the M7) is
  unverified; it may need its own bootloader work.
- Cache: a cacheable shared region on the M7 gives stale reads that tests
  on the host cannot see. The MPU setup is generated and checked at boot
  (read back), but only the bench proves it.
- The `Plain` bound asks a derive of every type a cross-core message
  contains (`Outputs`: 25 types). With the field-wise conversion it no
  longer pushes `#[repr(C)]` or padding fields into them (first written
  as: "may push `#[repr(C)]` and padding fields into core types that today
  do not care"); `Shm` will still need a fixed layout of the image, which
  the field-wise image already is.
- The field-wise image costs more than a copy (measured, see
  "Amendments: the safe cell", 5); the way back is in decision 5.
- A seqlock reader on the control core can, in a pathological schedule,
  miss a new value for several steps (bounded retries). The loss is counted
  and the core treats it as a stale input; the bound is a number the stress
  test measures.

## Not taken

- **A run-time registry by name, callbacks in publisher context, lazy heap
  buffers** (uORB): against ADR-0007 and rule 4; the callback loop puts
  readers' cost inside the publisher's critical section.
- **The global critical section as the cross-core lock** (the multicore
  `critical-section` implementation for the bus): correct on a symmetric
  chip, but it couples the control interrupt to every critical section of
  every other core, and it does not exist across separate images.
- **An HSEM-locked ring between images**: correct, but a lock across cores
  lets the M4 delay the M7's step; the sequence ring never makes the
  writer wait.
- **One SPSC queue per (publisher, subscriber)**: wait-free with no
  retries, but the publisher copies once per reader (the step would copy
  `Outputs` once per telemetry, log, LED, OSD reader), a full queue cannot
  drop its oldest without touching the reader's index, and the set of
  readers must be fixed per topic. Kept in mind for a single high-rate
  cross-core stream (the log frames), not as the general cell.
- **Splitting the step across cores** (estimator on one, control on the
  other): adds a step of latency and breaks ADR-0006's single ordered step.
- **Placement decided at boot from the board image**: the owner's rule, and
  it would need every executor and every topic in every image.

## Decided by the owner (2026-11-20)

1. **A different placement on the same MCU is a different build.**
   Accepted: two boards on one MCU with different placements are two
   binaries; placement is not reduced to MCU-provided presets.
2. **On the H757 the M7 runs the control step**; the M4 takes the link and
   the log (with the other I/O tasks the board file gives it).
3. **`Plain` is our own small derive**; no `bytemuck` enters the core's
   dependency tree. (Since 2026-11-20 `Plain` is a safe conversion trait,
   not a marker; see "Amendments: the safe cell".)
4. **No RP2350 board for now.** The host (threads, loom) stands in for a
   symmetric chip; revisit at P6.
5. **A one-call read for the control interrupt** (`latest_since(&mut
   seen)`: one critical section instead of two per input) is its own
   measured package after P1, not mixed into P1, because it changes the
   hotpath.

## Decided by the owner (2026-11-21)

Relayed by the lead with P6 (roadmap BC6).

6. **The RP2350 question stays deferred** (4 above, "revisit at P6",
   revisited): no RP2350 work now; the host (threads, loom) keeps standing
   in for a symmetric chip. Revisit when such a board exists.
7. **The class `share = "image"` is accepted** as P5 built it ("P5 as
   built", 2): a static that several cores of one image may touch as it
   is, refused across images.

## Amendments (2026-11-20): P2 as built

P2 (roadmap BC2) follows the tables and checks above, with these
deviations where the text did not fit the code or left a choice open:

1. **Tasks are an array, `[[task]]` with `name`.** The manifest's task
   order is the start order on every executor, and a TOML table has no
   order (the `toml` crate without `preserve_order`, which would add a
   dependency). Topics stay `[topic.<name>]`. The board's lists say only
   *where* a task runs; the order is always the manifest's. So on a
   single-core MCU every valid placement is the same binary: the GEPRC
   board with the explicit `[placement]` above builds a flash image
   byte-identical to the default build.
2. **Three manifest fields beyond the proposal**, because `io_main` was
   not a flat list of spawns: `executor` (`io` or `thread`), `root` (the
   task awaited as the executor's root after the spawns: MAVLink over USB
   on the I/O executor, the log writer in thread mode; one per executor)
   and `started_by` (spawned by another task's start code and placed with
   it: the USB device by `mavlink_usb`, which builds it; `radio_link` by
   `syslink`, under the same boot condition). `movable` means "may leave
   the control core" and defaults to true; `escid` and `bdshot` are
   `false` (they work on the motor lines the control step drives).
3. **What is generated.** `build.rs` writes `OUT_DIR/placement.rs`
   (`IO_SWI`, the core's first `swi`; per executor kind the start lists
   as macros `io_spawns!`/`io_root!` and `thread_spawns!`/`thread_root!`)
   and `OUT_DIR/executors.rs` (the executor static and the `swi`
   handler). The per-task start code (the boot-time condition from the
   board image and the spawn) stays Rust in the firmware, as the arms of
   a local `start!` macro keyed by the manifest name, and `io_main`, the
   root task that receives the boot hand-offs (USB peripherals, ports,
   drivers), stays hand-written. The generated lists invoke those arms,
   so the expanded code is token for token what `io_main` held before.
   No core id, interrupt name or start order is left in firmware source.
   Generated names carry the executor kind, not the core (one core per
   image in this stage).
4. **`[[core]] peripherals`** (optional, a list of peripheral classes:
   usb, uart, spi, i2c, adc, timer, dma, gpio, flash) is what the `needs`
   check reads. Absent means the core reaches every peripheral (the F405
   omits it).
5. **The `swi` check** compares each `swi` interrupt with the buses the
   board uses (`[bus.*]`, the sensors' and the OSD's bus). A `[uart.*]`
   port does not claim its vector: the UART driver takes no interrupt
   (polled transmit, DMA receive). Otherwise the GEPRC board's
   `[uart.uart4]` would be rejected although UART4 has been the I/O
   executor's interrupt from the start.
6. **Deferred, with the reason:**
   - *The placement hash in `fwstamp` and the board image, and its boot
     check.* By amendment 1 every valid placement on a single-core MCU is
     the same binary, so the hash protects nothing yet, and it would
     change both the F405 boot code and the image format, which P2 must
     keep. It lands with the first MCU whose placements differ (P7/P8).
     **The board image format is unchanged** (no new record, same
     version).
   - *A peripheral claimed by tasks on two images* and *cross-image topics
     fitting the shared region*: the first needs a per-instance mapping
     from task to peripheral, the second the sizes of the message types;
     neither exists before P6/P8.
   - *Two control cores*: not a check but a schema error, since
     `control` is one string.
7. **`build.rs` builds one core per image.** The image's core is
   `OXI_CORE` or, by default, the control core; a placement that puts
   tasks on two cores of one image is refused by the build until P3. The
   build lints the placement as boardlint does and fails on any finding.
8. **The manifest's bus use is read from the code (2026-11-20), not
   checked against it**; P4 (generated topic types) and P5 (the shared
   state inventory) make it checked. No topic is `plain` yet, so any
   placement that makes a topic cross a core is rejected until P3/P4
   mark the types.

## Amendments (2026-11-20): the safe cell (P3 as built)

**The decision.** On 2026-11-20 the cross-core cell was changed to be
written in safe Rust. The owner left this decision to the lead, and the
lead chose it. Decisions 4 and 5 above are reworded accordingly; their
first wording is kept there, marked "first written as".

1. **What replaced `oxi-seqring`.** No new unsafe crate. The ring is the
   `Smp` lane in `oxi-bus` (`crates/bus/src/smp.rs`, GPL-3.0-or-later).
   The conversion is `oxi-plain` (`crates/plain`, Apache-2.0, `no_std`)
   and its derive `oxi-plain-derive` (`crates/plain-derive`, Apache-2.0,
   proc macro). All three are `#![forbid(unsafe_code)]`.
   - `trait Field: Copy { const WORDS: usize; fn put(&self, dst: &mut
     [u32]); fn get(src: &[u32]) -> Option<Self>; }` is the field-wise
     conversion, implemented for the primitives (one word: `u8`..`u32`,
     `i8`..`i32`, `f32`, `bool`, `char`; two words, low first: `u64`,
     `i64`, and `usize`/`isize` so that a 32-bit and a 64-bit build agree),
     `()`, `Option<T>` (tag word, then the value), `[T; K]` and tuples of
     up to four.
   - `trait Plain: Field { type Words: WordArray; fn to_words(&self) ->
     Self::Words; fn from_words(&Self::Words) -> Option<Self>; }` is what
     a topic asks of its message. `Words` is `[u32; K]` (a sealed trait),
     so the bus sizes a slot as `[AtomicU32; K]` through an associated
     type: the word count is known to the type system on stable 1.94
     without `generic_const_exprs`, because the derive writes
     `type Words = [u32; <Self as Field>::WORDS]` for a concrete type.
     Generic message types are therefore refused by the derive (a generic
     type's word count cannot name an array length on stable).
   - `#[derive(Plain)]` writes both impls for a struct (named, tuple,
     unit) or an enum (unit, tuple and struct variants: one tag word, the
     declaration index, then the largest variant's payload). The item is
     parsed from `proc_macro` token trees by hand: **no third-party
     dependency is added** (no `syn`, `quote`, `proc-macro2`). Field
     offsets are constant expressions.
   - Invalid patterns decode to `None`: a `bool` other than 0/1, an enum
     tag with no variant, an `Option` tag other than 0/1, an integer with
     bits outside its type, a surrogate `char`, too few words.
2. **`Lane` became generic over the message type**: `trait Lane<T: Copy>
   { type Cell<const N: usize>: NewCell; }` (P1 had `Cell<T, N>` on a
   non-generic trait). That is what lets `Smp` ask `T: Plain` while
   `Local` keeps `T: Copy`. `Topic::new` is one `const fn` for every lane
   (two inherent `new`s would make `Topic::new()` ambiguous at every
   `static` in the firmware); the other methods are per lane with the same
   names (`publish`, `latest`, `published`, `subscribe`,
   `subscribe_from_oldest`; `try_recv`, `drain_into`, `pending`, `lost`).
   `Smp` adds `refused()`. `Topic<T, N>` is still `Topic<T, N, Local>`
   and `Local`'s code is unchanged.
3. **Several publishers: single-publisher `Smp` only.** The core-local
   interrupt mask of decision 4 is decision 7's platform hook, which does
   not exist yet; on a symmetric chip `critical-section` would be the
   multi-core lock, which "Not taken" rejects for the bus. So the cell
   takes **one publisher at a time**, and checks it: a `busy` flag is
   swapped on entry, and a `publish` that overlaps another one (another
   core, or a publisher that preempted the first) is refused and counted
   (`Topic::refused`), never mixed and never waited for. Sequential
   publishers from different tasks work. Serialising same-core publishers
   with the local mask lands with the hook (first symmetric target).
4. **Details as built.** The count `written` is a `u64` kept in three
   `AtomicU32` (ARMv7-M has no 64-bit atomic): the high word is stored
   before and after the low word and read in the opposite order. Slot
   marks are 32-bit (`2k + 2`, wrapping; the odd value marks a write in
   progress); a wrong message would need exactly a multiple of 2^31
   messages between two loads of one slot (ABA, stated in the code). A
   reader tries `READ_ATTEMPTS = 4` times, then reports "nothing new"
   (`latest`) or counts the overwritten message lost and returns `None`
   (`try_recv`). Write and read follow the standard seqlock orderings
   (odd mark, release fence, relaxed words, release mark; acquire mark,
   relaxed words, acquire fence, relaxed mark).
5. **The cost, measured without a board** (`thumbv7em-none-eabihf`,
   rustc 1.94, `opt-level = "z"`, fat LTO, no machine outliner, as the
   firmware; static instructions reachable from one function, with
   `Outputs` derived through its 25 types; probe outside the repository):

   | | `Outputs` (576 B, image 249 words) | `Vec3` (12 B, 3 words) |
   |---|---|---|
   | plain `Copy` | 8 + `memcpy` | 5 (2 ld, 2 st) |
   | `to_words` | 464 (117 branches) + `memclr` | — |
   | `from_words` | 1742 (376 branches) | — |
   | `Local::publish` / `latest` | 40 / 43 | 33 / 32 |
   | `Smp::publish` / `latest` | 544 / 1707 | 68 / 77 |

   At `opt-level = 3` the `Outputs` numbers are similar (to_words 537,
   from_words 1578, `Smp` publish 590, latest 1785). **The conversion is
   not a straight word copy.** Struct fields of `f32`/`u32` compile to
   straight word loads and stores, but: the image goes through a stack
   array (cleared, filled, then copied into the atomics, a loop at
   `opt-level = "z"`), so a message is moved three times instead of once;
   arrays are loops; every enum (8 `Event`s with 30 variants, the modes,
   the tags of `Option`) is a `match` with a jump table on both sides, and
   decoding validates every tag; one word per `u8`/`bool` makes the image
   1.7 times the type (`ParamId`'s 16 bytes are 16 words inside every
   event). For a small all-word message (`Vec3`) it is about twice the
   `Local` code with no branch per field. What the derive could still do
   before the way back of decision 5 is considered: write directly into
   the atomic slot instead of a stack image, pack sub-word fields into
   shared words, and give `u8` arrays a packed image. None of this is
   measured on silicon; P3 has no user, and the decision falls when a
   cross-core topic exists on a real target.
6. **Tests and gate.** `tests.rs` (the bus contract, unchanged) is
   compiled a second time with `Topic` meaning `Smp` (`tests_smp.rs`
   includes it with `#[path]`); `Outputs` crosses an `Smp` topic
   unchanged; a `std::thread` stress run (4 million messages, one writer,
   two subscribers and one `latest` reader: no torn message, order kept,
   received + lost = published) and one with two publishers (every
   publish published or refused, nothing mixed). loom tests are under
   `cfg(loom)` (`tests_loom.rs`) and run by the new gate `loom` in
   `gates.sh` (also a CI step); the preemption bound is 2 (1 for three
   readers), and the models that did not finish in five minutes were cut
   (two `latest` readers; two readers over N = 2 with three messages), so
   the gate takes about two minutes on the development machine (the
   two-reader N = 1 model is 90 s of it). `LOOM_MAX_PREEMPTIONS` deepens a
   run by hand. Miri is not used (decision 5).
7. **The derive made cheaper (2026-11-21), still safe.** The three causes
   of 5 were addressed in `oxi-plain` and its derive; everything stays
   `#![forbid(unsafe_code)]`.
   - `Field` now writes to a `Sink` and reads from a `Source` (word by
     index, `put(&self, dst, at)` / `get(src, at)`), so the `Smp` slot is
     written and read in place through its `AtomicU32`s: no stack image,
     no clearing, no copy loop. A decoded value is kept only if the slot's
     second mark matches, as before; a torn image may decode to a valid
     `T` or to `None` and is dropped either way.
   - Small values share words: `Field::BITS` (`bool` 1, `u8`/`i8` 8,
     `u16`/`i16` 16, a fieldless enum's tag in as few bits as its variants
     need, and any struct, enum, array, tuple or `Option` made only of
     such values within 32 bits). Consecutive small fields pack low bits
     first; a field that would cross a word starts the next word; whole
     words start on a word boundary. Positions are constants. Small array
     elements share words (`ParamId`'s 16 bytes are 4 words). An enum is
     its tag followed by the variant's fields laid out like a struct's.
     The `Outputs` image went from 249 to 140 words (the type is 144).
   - A fieldless enum whose discriminants are the declaration indices is
     written with `as` and read with one range check and a table load (no
     jump table). An enum with payloads still decodes through a jump
     table (`Event`, 34 variants).
   - Invalid patterns still give `None`: an enum tag with no variant, an
     `Option` tag other than 0/1, a set bit that no field claims in a word
     that holds small fields (this check is about 100 of the 1014
     instructions of `Outputs` latest), an integer standing alone with
     bits outside its type, a surrogate `char`, too few words. Whole words
     past a shorter enum variant or a `None` are not written in place and
     not read.
   - Static instructions, measured as in 5 (same probe, rebuilt):

     | `opt-level = "z"` | `Outputs` before | after | `Vec3` before | after |
     |---|---|---|---|---|
     | `to_words` | 464 | 377 | — | — |
     | `from_words` | 1742 | 942 | — | — |
     | `Local::publish` / `latest` | 40 / 43 | 40 / 43 | 33 / 32 | 33 / 32 |
     | `Smp::publish` / `latest` | 544 / 1707 | 460 / 1014 | 68 / 77 | 59 / 66 |

     At `opt-level = 3`: `Outputs` `Smp` publish 620 -> 559, latest 1778
     -> 1328; `Vec3` 57 / 194 both before and after (the 194 is the four
     read attempts unrolled, not the conversion). A `Vec3` publish is now
     three loads and three stores between the protocol's marks.
   - **Measured on a board (2026-11-21, STM32F405 at 168 MHz, opt-level
     z).** The firmware feature `plain-bench` (off by default; off, the
     flash image is byte for byte the normal one) times all eight cases
     once at boot and reports them in the STATUSTEXT rotation (book,
     "Timing"). CPU cycles, minimum equal to median in every case:

     | Message | Lane | Publish | Latest |
     |---|---|---|---|
     | `Vec3` | `Local` | 91 | 62 |
     | `Vec3` | `Smp` | 98 | 93 |
     | `Outputs` | `Local` | 1799 | 945 |
     | `Outputs` | `Smp` | 1576 | 7952 |

     A small message costs 7 more cycles to publish and 31 more to read.
     `Outputs` is cheaper to publish through `Smp` than through `Local`
     (9.4 µs against 10.7 µs) and dearer to read (47 µs against 5.6 µs).
   - **Decision 5 judged: the safe cell stays.** The control interrupt
     publishes `Outputs` and reads small inputs; on those paths the safe
     conversion costs no more than the copy it replaces, or a few tens of
     cycles. The expensive case, reading `Outputs`, runs in the tasks that
     consume it (link, log) a few tens of times a second, not in the
     control interrupt. If a large message is ever read inside the control
     step through `Smp`, measure again before accepting it.

## Amendments (2026-11-21): P4 as built

P4 (roadmap BC4) follows "The tables" and decision 3; facts of the code,
no new decision:

1. **What is generated.** `oxi_board::placement::lint` now also returns
   every topic with its lane (`Resolved::topics`, `TopicPlan`): the cores
   of its ends (publishers, readers, and the control core when the control
   interrupt is an end) give `Local` for one core or none, `Smp` for two
   or more cores of one image, `Shm` across images.
   `oxi_board::placement::topics_rs(plan, image)` writes the topic types,
   and the firmware's `build.rs` puts them in `OUT_DIR/topics.rs`, included
   as the firmware's `topic` module: per topic with an end in the image (or
   no end) a `pub(crate) type <Name> = ::oxi_bus::Topic<T, N, Lane>` and a
   `<Name>Rx<'a>` `Subscriber` alias, the name in upper camel case, `T` and
   `N` from the manifest's `type` and `depth`.
2. **Aliases, not generated statics.** The statics stay where they were
   (the module of the task that owns them, with their visibility and doc
   comments) and are declared as `static FIX: crate::topic::GnssFix =
   crate::topic::GnssFix::new();`. The definition (type, depth, lane) is
   still only in the manifest, a static that disagrees with it does not
   compile, and no static moves, so the monomorphised code and the symbols
   are the ones before.
3. **Manifest.** `plain` (already in P2's schema) is the one mark the lint
   and the generator read: a crossing topic without it is rejected by the
   lint, and `topics_rs` refuses an `Smp` lane without it on its own. A
   type marked `plain` that lacks `oxi_plain::Plain` fails to compile at
   its `Smp` alias. No field was added. A topic name must be lower snake
   case (it becomes a type name); a message type inside the firmware is
   written with `crate::` (`crate::vtx::Status`, made `pub(crate)`).
4. **Limits as built.** `topics_rs` refuses a topic that needs `Shm` (P6).
   `build.rs` still refuses tasks on two cores of one image (P2 amendment
   7: no multi-core executor yet), so an `Smp` alias is produced only by the
   host tests so far; no topic is `plain`, and every placement that makes a
   topic cross a core stays rejected.
5. **Zero cost, measured.** On the F405 every topic is `Local` and the
   aliases name exactly the types the statics had: `size` flash 310092 B,
   RAM 98848 B; `hotpath` 167 functions, 37085 instructions, 118226 bytes,
   1165 call sites, on the old baselines (no `HOTPATH_WRITE`).

## Amendments (2026-11-21): P5 as built

P5 (roadmap BC5) follows the staged plan's row; facts of the code, no new
decision, and no static converted:

1. **What there is.** `crates/firmware/src` and
   `crates/platform-embassy/src` have 207 `static` items (counted at
   `ef81c8d`): the 16 topics; 158 atomics (an array counted once; 145 in
   the firmware, 13 in the platform layer, not the 138 counted under
   "Context"); four `embassy-sync` primitives, not three
   (`escid::START`, `escid::STORE`, `syslink::DOWN`, and `syslink::UP`, a
   `Pipe`); the log's five hand-written rings (`log::STEPS`, `DL_REQ`,
   `DL_OUT`: `Queue`; `RING`: `FrameRing`; `STREAM`: `StreamRing`), each
   with one producer and one consumer index under acquire/release; ten
   `StaticCell` buffers; two `static mut` words that survive a reset
   (`dfu::REQUEST`, `param_flash::PENDING`); the `UnsafeCell` wrappers
   `main::CTRL`, `bdshot::BUFFERS`, `onewire::LINE` and the one-wire
   `Ring`s; the four boot-time bench topics of `plainbench`; three
   constants.
2. **The declaration lives in the manifest.** `tasks.toml` gained
   `[[shared]]` (one entry per group of statics with the same ends):
   `statics` (`<file module>::<NAME>`, `platform_embassy::` in front for
   the platform layer), `writes`, `reads` (tasks, plus `control` and
   `boot`, both on the control core), `share` and an optional `work`.
   `share = "core"` is P5's "declared single-core"; `share = "const"`
   marks a static without interior mutability. Beyond the plan's row,
   `share = "image"` marks a static that may be touched from several
   cores of **one** image as it is (atomics, or a one-producer ring,
   written by one task or only from the control core), as the package was
   asked to classify; across images it is refused like every other
   non-constant static. `work` (with `core` only) says what a
   single-core static needs before its tasks may be split; without it the
   manifest must pin its tasks to one core (control, boot, `movable =
   false`, or a task and the tasks it starts). The counts: 34 `core`
   pinned, 111 `image`, 43 `core` with `work`, 3 `const`.
3. **The checks.** `oxi_board::placement::lint` (boardlint and the
   firmware build) rejects a placement that puts a `core` static's tasks
   on two cores, and one that puts any non-constant static's tasks on two
   images (each image is its own build with its own copy). On the F405
   every placement passes. `check_manifest` checks the declarations.
   `scan_statics` and `check_inventory` (boardlint `--statics`, run by the
   `boardlint` gate) reject a static of the two source trees that is
   neither a topic (type `crate::topic::...`) nor listed, and a listed
   static that is gone; the scan is textual and sees every `static` item
   whatever its type, but not statics expanded from macros, generated
   files or other crates.
4. **Touch sets are read from the code, as the topics' ends are**
   (amendment 8 of P2): every task whose code reaches the access, so both
   MAVLink links appear wherever `mavlink_link` touches a static, even
   where one transport alone takes that branch at run time. They are not
   checked against the code by a tool.
5. **What the inventory shows for later stages.** The 43 statics with
   `work` are the input of P6-P8; the largest group is state written by
   both MAVLink links (serialised today by their one executor). The
   ADR's two-image example (GNSS, magnetometer, baro, battery, OSD, VTX
   and LED on the M4) is refused for 15 entries: state the M4 tasks share
   with the links or the control interrupt on the M7, and the I2C bus
   guard (`platform_embassy::i2c`), which masks the control interrupt in
   the NVIC and so excludes nothing on another core.
6. **Zero cost, measured.** No firmware source changed: `size` flash
   310092 B, RAM 98848 B; `hotpath` 167 functions, 37085 instructions,
   118226 bytes, 1165 call sites, on the old baselines (no
   `HOTPATH_WRITE`).

## Amendments (2026-11-21): P6 as built

P6 (roadmap BC6) follows decisions 3 to 5 and 9 and the staged plan's row;
facts of the code:

1. **The lane.** `oxi_bus::Shm` (`crates/bus/src/shm.rs`, still under
   `#![forbid(unsafe_code)]`) is the `Smp` protocol over a region of
   `AtomicU32` words: the same marks, orderings and `READ_ATTEMPTS`, and
   the same 64-bit count code (`smp::CountRef`, now used by both lanes).
   Two things differ, both because the region is shared by separate
   builds: the one-publisher flag and the `refused()` count are in the
   image's own view, not in the region (one publishing core per topic is
   boardlint's rule, so only publishers inside one image can overlap, and
   the region sees plain 32-bit loads and stores only, never a
   read-modify-write); and the storage is borrowed, not owned.
2. **The region is handed in at init, not found.** `shm::Region::format(words,
   layout)` (the owning image, once at boot: every word of the layout
   zero, the header, the magic word last with release) and
   `shm::Region::attach(words, layout)` (every other image: magic,
   protocol, layout hash and word count checked, in that order; a
   mismatch is an `ShmError` and no topic can be made from that region)
   take `&[AtomicU32]`. `Topic::<T, N, Shm>::attach(&Region<'static>,
   offset)` makes a live view; `Topic::new()` stays a `const fn` and gives
   a *detached* view (publishes counted as refused, nothing read): the
   dead topic of decision 5. So an `Shm` topic is not a `static` with its
   storage inside: the views are values built at init and handed to the
   tasks, which needs no global mutable state, and the region's address
   reaches the bus only as a borrow. Turning the MCU's fixed address into
   `&'static [AtomicU32]` is the one `unsafe` step; it is P8's platform
   layer, and only its signature is written down (in `shm.rs`).
3. **No `#[repr(C)]` type.** The staged plan's row says "`#[repr(C)]`
   ring"; as built the layout is defined by words, not by a Rust type, as
   decision 4 (amended) already did for the payload: 8 header words
   (magic `0x4F58_5348`, protocol 1, layout hash low and high, words used,
   3 reserved), then each cross-image topic, in topic name order, back to
   back: 3 count words, then per slot a mark word and the message's
   `Plain` image (`3 + N (1 + W)` words). Nothing assumes two builds lay a
   type out alike.
4. **The layout hash.** Decision 5 asks for "size, field offsets, schema
   number". As built it is two constants of each build, folded: the
   placement hashes the manifest (`oxi_board::placement::shm_hash`, FNV-1a
   64: protocol version, header size, per topic its name, offset, `words`
   and depth, the words used), and the generated code folds in each
   message type's **shape fingerprint**, `oxi_plain::Field::SCHEMA`, a new
   required constant of `Field`: primitive type names, field and variant
   names, array lengths and nesting, in declaration order, written by
   `#[derive(Plain)]` and by the primitive impls (`oxi_plain::schema`). A
   moved, renamed, retyped or added field changes it; renaming the type
   does not. There is no hand-kept schema number: the fingerprint takes
   its place. It is not cryptographic.
5. **Tables.** The MCU file gains `[shared]` (`region`, `origin`,
   `length`, `cacheable`; `oxi_board::mcu::SharedRegion`, unknown keys
   refused): a linker region name, a word-aligned origin, a whole number
   of words holding at least the header, inside the 32-bit space;
   `cacheable = true` is refused (no cache maintenance exists). The
   manifest's `[topic.*]` gains `words` (the message image's word count),
   allowed only with `plain = true` and required for a topic crossing
   images: the layout is computed before the type is compiled. The
   placement lint computes the layout (`ShmPlan` in `Resolved::shm`, the
   control core's image in `Resolved::control_image`) and **the fit
   check deferred by "P2 as built", 6 is in**: a crossing topic without
   `words`, an MCU without `[shared]`, and topics larger than the region
   are rejected. Embassy's `SharedData` is not counted in the region yet
   (its size is the HAL's; P8). `boardlint -v` prints the layout.
6. **What is generated.** `topics_rs` writes the `Shm` aliases like the
   other lanes' and, when any topic crosses images, a module `shm`:
   `LAYOUT` (`shm::Layout::new(manifest hash, [schema::<T>()...], words)`),
   `ORIGIN`, `LENGTH`, `FORMATS` (true in the control core's image), one
   offset constant per cross-image topic, and compile-time assertions that
   `oxi-bus`'s `PROTOCOL`, `HEADER_WORDS` and `COUNT_WORDS` are the ones
   the layout used and that each type's `WORDS` is the manifest's `words`.
   It is the same in every image of the placement except `FORMATS`. It
   still refuses (on its own as well as through the lint) a crossing
   topic without `plain`, without `words`, or without a region that holds
   it. `oxi_board::placement::shared_memory_x` writes the memory.x
   fragment for an image (a `MEMORY` entry for the region and a `NOLOAD`
   section over it with `__oxi_shared_start`/`__oxi_shared_end`); no build
   links it (the F405 has no `[shared]`; P8 includes it).
7. **Tests.** `crates/bus/src/tests_shm.rs`: the sources the generator
   writes for two images of one placement (and for an image of a manifest
   whose topic is one message deeper) are checked in as
   `crates/bus/src/shm_fixture/*.rs`, kept equal to the generator's output
   by `oxi-board`'s `the_bus_fixture_is_what_the_generator_writes`
   (`OXI_BLESS=1` rewrites them), and included as two independent
   modules; they agree on the layout and exchange messages both ways over
   one buffer; the deeper build, another protocol version and a moved
   field are refused at attach; a slot being written and a slot holding a
   newer mark are dropped (counted lost); a detached topic is inert; a
   topic outside the layout cannot attach; one writer image and two reader
   images on threads (300 000 messages) accept no torn message and account
   for every one. `oxi-board`: layout offsets, the hash equal for two builds
   and different for a depth, a word count, a topic renamed or a topic
   leaving the region; the fit; a bad `[shared]`; the generator's refusals.
   `oxi-plain`: the fingerprint follows fields, not the type name. loom
   (gate `loom`): one writer image and one reader image over N = 1 (two
   messages) and N = 2 (three, wrap-around), and an attach racing the
   format (refused or the whole header with every topic empty); a mutant
   without the second mark check fails both ring models. The three Shm models take under a second; the
   gate stays at about two minutes (115 s of tests, 2 min 12 s with the
   build, on the development machine).
8. **Not done here.** Boot order between images (a region retained across
   a reset still carries the old magic, so the attaching image must wait
   for the owner's signal; P8 with `SharedData` and the HSEM), a format
   by one image while another runs, re-checking the header after attach,
   the MPU setup and the doorbell (decision 6) are P8. The
   RP2350 is deferred ("Decided by the owner (2026-11-21)", 6).
9. **Zero cost, measured.** The F405 is one image: no `[shared]`, no `Shm`
   topic, `topics.rs` unchanged, `build.rs` unchanged: `size` flash
   310092 B, RAM 98848 B; `hotpath` 167 functions, 37085 instructions,
   118226 bytes, 1165 call sites, on the old baselines (no
   `HOTPATH_WRITE`).

## Amendments (2026-12-09): P7 and P8 as built

P7 and the first two parts of P8 ran on the owner's Cube Orange+ on
2026-12-09 (bench CP1 to CP7). Facts of the code and of the bench:

1. **P7, everything on the M7** (DL453, DL454). Feature
   `mcu-stm32h757`, chip `stm32h757zi-cm7`, `init_primary`, the direct
   SMPS supply named by the board image. The USB kernel clock is PLL3 Q
   at 48 MHz: with HSI48 the D+ line never came up.
2. **P8 is split into parts.** The row above lists one stage. It lands in
   parts, each benched on its own:
   - P8a, the M4 image (DL455): its own manifest `crates/firmware-m4`,
     code at `0x0810_0000`, `init_secondary`, released by the M7 through
     `RCC_GCR.BOOT_C2` when bank 2 holds a vector table (the option bit
     `BCM4` stays clear and is never written);
   - P8b, GNSS on the M4 (DL459): the board file's `[placement]` puts
     `gnss` on `m4`, and its topics cross through the `Shm` lane;
   - P8c, the compass on the M4 (DL-new-p8cmag);
   - later parts: the HSEM doorbell, the MPU setup, the M4's data in
     SRAM1-3, the link and the log on the M4.
3. **The barometer stays on the M7.** The row above names the baro among
   the M4's tasks. On the Cube Orange+, `baro0` shares SPI4 with both
   IMUs. A bus driven from two cores would need a lock between the cores
   on every IMU read, so the baro stays with the IMUs (DL-new-p8cmag).
   A board whose baro has a bus of its own can place it on the M4 the same
   way as the compass.
4. **The HAL owns the start of `[shared]`** (DL456). `hal_bytes = 0x400`.
   That kilobyte holds embassy's `SharedData`, the M4's alive and state
   words, the M7's core time and the M7's ready word. The bus region
   starts after it.
5. **Boot order** (decision 8's open point). The M7 formats the region,
   then writes its ready word. The M4 attaches only after it reads that
   word, so a region retained across a reset is never read as live.
6. **One time base.** The M7 writes its step time into the HAL's kilobyte
   each step. The M4 stamps its samples with it.
7. **Measured** (CP2 to CP6): M7 worst step 373 us, 0 overruns; the M4
   alive, `run shm ok`; `GPS_RAW_INT` streams from the M4's topic (no
   receiver plugged, so no fix yet).

The developer book's page is `subsystems/dual-core.md`.
