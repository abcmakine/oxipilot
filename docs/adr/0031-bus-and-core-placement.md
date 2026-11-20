<!-- SPDX-License-Identifier: Apache-2.0 -->
# ADR-0031: The bus across cores, and which task runs on which core

**Status:** Accepted (2026-11-20); amended 2026-11-20 (P2 as built, see "Amendments"). The owner's answers to the open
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
     placement proves they share a core. Publishers on more than one core
     are refused by boardlint: the topic is split into instances (uORB's
     multi-instance), and the reader drains each.
   - The payload is copied as machine words with relaxed atomic loads and
     stores, so a torn copy is never a data race in Rust's model, and is
     only turned into a `T` after the sequence check. That needs `T` to
     have no padding bytes: a cross-core topic's `T` must implement a
     `Plain` marker (no padding, no pointers, no references, every field
     plain; for `Shm` also `#[repr(C)]`). Topics that stay `Local` keep any
     `T: Copy`.

5. **Unsafe is contained in one new crate, and proven on the host.** The
   sequence ring lives in a small crate (`oxi-seqring`, GPL-3.0-or-later,
   `no_std`, no `alloc`, about 150 lines). It is the only place with
   `unsafe` (the word view of the payload, the `Plain` trait, `Sync`);
   every block has a `SAFETY:` note. `oxi-bus` keeps
   `#![forbid(unsafe_code)]` and depends on it. Tests on the host:
   - `loom` (dev-dependency, MIT; the crate's atomics come through a
     `cfg(loom)` switch): one writer and two readers over N = 1 and N = 4,
     every interleaving: no torn value is ever accepted (the payload is a
     counter repeated in every word), the loss count is exact, the writer
     never blocks; and one writer with three readers (N = 2, the
     interleavings loom's preemption bound allows), so nothing in the cell
     assumes a second reader is the last one;
   - Miri on the non-concurrent paths (layout, the word view, the
     conversion back to `T`) and on a two-thread run;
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
- `boyut`: flash 310092 B, RAM 98848 B, exactly (a generic parameter with a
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
| P3 | `oxi-seqring` with `Plain`; `Lane::Smp`; loom, Miri, stress in CI | host only | none (no user) |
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
  home of `GnssFix`, `MagSample`, `Outputs`; the padding check there is our
  own small derive, not `bytemuck` (decided, 3 below).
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
- The `Plain` bound may push `#[repr(C)]` and padding fields into core
  types that today do not care; those that would suffer stay `Local`.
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
   dependency tree.
4. **No RP2350 board for now.** The host (threads, loom) stands in for a
   symmetric chip; revisit at P6.
5. **A one-call read for the control interrupt** (`latest_since(&mut
   seen)`: one critical section instead of two per input) is its own
   measured package after P1, not mixed into P1, because it changes the
   hotpath.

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
