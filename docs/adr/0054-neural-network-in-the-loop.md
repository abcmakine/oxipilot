<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0054: Micro neural networks, from monitor to the control loop

**Status:** Proposed (2026-12-02), by a worker session for the
coordinator; decision-log row DL-new. Stages NN1..NN8 below; NN1
(`core-nn`, `tools/nngen`, the example model) is built as a prototype
for review, the rest is plan. Starts from the research note
`docs/research/micro-nn-2026-12-02.md` (its Option 1, a fixed-size MLP
in plain Rust, is taken as the main path) and from the owner's decision
of 2026-12-02: a network must be able to run **in the control loop**,
not only as an advisory, on boards from the F405 to H7 and NPU or
companion-computer boards, and developers must be guided (book
[Add a neural network](../book/src/guides/add-neural-network.md)).
Holds ADR-0002 (the step is not async), ADR-0003 (the core cannot see
the HAL), ADR-0006 (bit-exact replay), ADR-0026 (`hotpath`), ADR-0031
(bus lanes, placement, shared-state inventory) and ADR-0049 (gates over
every board file).

## 1. Context

- The control step runs in the TIM6 interrupt at the board's `loop_hz`
  (1 kHz default). GEPRC F405: worst step 498 us at rest, ~205 us
  typical armed; Cube H743 step peak 244 us. On the F405 only a network
  of ~500 multiply-adds (MACs) fits inside every step *(est.: 30-75 us)*;
  a 64-64 policy (5.2k MACs) costs 293-743 us there (RLtools, measured on
  a Crazyflie F405) and 53-133 us on an H743.
- The core is pure: `Autopilot::step(t, &Inputs) -> Outputs`, no clock,
  no I/O, no allocation, no `f64`, no panic. A network that runs in the
  core obeys the same rules; a network that runs elsewhere (another
  task, core, NPU or computer) reaches the core only through `Inputs`.
- The log is input-complete and `replay` re-runs the core bit for bit
  (`--tol 0` in the `jsbsim` gate). A network must not break that.
- PX4 runs a network in two ways: `mc_nn_control` (64-32 MLP on TFLM,
  H743 at 650 Hz) replaces controller and allocator as an external mode;
  RAPTOR is an experimental policy behind a dead-man switch. Neural-Fly
  keeps the inner loop classical and adds an outer-loop residual. Both
  patterns appear below, the residual first.

The questions this ADR answers: where a network may sit, what it sees,
what the loop gets back, how it runs on each class of board without
making the step async, how it stays safe, and how a model is made,
named and checked.

## 2. Decision: placement

### 2.1 One crate, one shape

`crates/core-nn` (core side, `#![no_std]`, `#![forbid(unsafe_code)]`,
no dependency; NN1 built it, section 8.2):

```rust,ignore
/// I inputs, O outputs, W the widest layer (the two stack buffers).
pub struct Mlp<const I: usize, const O: usize, const W: usize> {
    pub name: &'static str,
    pub layers: &'static [Layer<'static>],   // sizes, weights, bias, activation
    pub norm: Norm<'static>,                 // input mean/scale/min/max, output scale/offset
    pub hash: u32,
}

pub trait Model<const I: usize, const O: usize> {
    /// One full inference. `None` on a non-finite input or output.
    fn infer(&self, x: &[f32; I]) -> Option<[f32; O]>;
    /// The model's identity: hash of its canonical tables.
    fn hash(&self) -> u32;
    fn macs(&self) -> u32;
}

// Planned (NN2): the resumable form (section 5, model b), one chunk per call.
pub struct Pass<const I: usize, const O: usize, const W: usize> { /* activations, cursor */ }
impl Pass { pub fn start(&mut self, x: &[f32; I], seq: u32);
            pub fn run(&mut self, m: &Mlp<I, O, W>, macs: u32) -> Option<Done<O>>; }
```

- Layers are dense with ReLU, hard-tanh or identity (no `exp`); the
  weights are `&'static [f32]` const arrays in flash written by `nngen`
  (section 8); activations live in the caller's state (at most `W`
  floats, the widest layer), never on the heap.
- Plain index loops, `#[inline(never)]` on `infer_full` and `Pass::run`
  (ADR-0026), only IEEE `+` and `*` (no `mul_add`, no intrinsics), so the
  host and the board compute the same bits.
- A model's sizes are types: a wrong input or output length does not
  compile.

### 2.2 Insertion points

A network is attached at a named **insertion point**, and each point has
a hard authority bound written as a constant in the consumer's code. A
parameter may lower the bound, never raise it past the constant.

| Point | What the output does | Hard bound (constant) | Rate limit | Stage |
|---|---|---|---|---|
| **Monitor** (motor/prop health, vibration, tune health) | a score; events, status text, log; under the strict profile a pre-arm refusal | no actuation | none | NN2-NN4 |
| **Rate feedforward** (rate loop, ADR-0030 `FF` term) | added to the normalised torque per axis after the PID | 0.10 per axis (10 % of authority) | 1.0 /s per axis | NN6 |
| **Rate set-point residual** (attitude loop output) | added to `rate_sp_rps` | 0.5 rad/s per axis | 10 rad/s² | NN6 |
| **Acceleration residual** (PositionHold, Neural-Fly style) | added to the acceleration set point | 1.5 m/s² horizontal, 0.15 x hover thrust vertical | 10 m/s³ | NN6 (after Phase D) |
| **Hover thrust correction** | added to the estimator's hover thrust | ±0.05 | 0.05 /s | NN6 |
| **Estimator pre-filter** (gyro denoise, innovation score) | never in the loop: everything downstream trusts the estimate | shadow only | - | NN3 (shadow) |
| **NN flight mode** (full controller) | rate and collective set points into the classical rate loop and allocator | the mode's own envelope | the mode's own | NN8, its own ADR |

Rules for every additive point:

1. The classical term is **always computed** in the same step; the
   network's term is added after it, so the fallback is the value that
   was already there. Removing the network is setting its term to zero.
2. The term is clamped to the bound, then slew-limited to the rate
   limit, then multiplied by the blend factor (section 4.3), in that
   order. A test holds each of the three.
3. The term enters before the allocator and before the output check:
   saturation, desaturation, airmode and the output check see the sum
   and stay in charge.
4. No point reaches the motors directly. The full NN mode (NN8) outputs
   set points too; a direct-motor policy (PX4 `mc_nn_control` style) is
   a later amendment of NN8's ADR, not of this one.

## 3. Decision: data in, the snapshot

The network never reads the autopilot's state. The consumer fills a
**snapshot**: a fixed-size `Copy` struct declared next to the consumer,
copied from the step's state at one point in the step.

```rust,ignore
#[derive(Clone, Copy)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct NnSnapshot<const I: usize> {
    pub seq: u32,          // the step counter of the step that filled it
    pub t_us: u64,         // that step's time
    pub x: [f32; I],       // raw inputs, in the model's input order
}
```

- **Where it is filled:** in the insertion point's file (`core-autopilot/src/nn/<point>.rs`, section 8.2), after the
  estimator and before control (step order of
  [Life of a control step](../book/src/architecture/control-step.md)):
  state, rate error, motor commands, battery voltage, band energies from
  the existing filters. One copy, a few dozen floats.
- **Normalisation travels with the model.** `nngen` writes the per-input
  mean and scale and the clamp range (the training data's range) into
  the generated model file; `core-nn` applies them inside `infer` (one
  multiply-add and one clamp per input). The snapshot holds raw values in
  SI units. A changed model therefore never needs a changed consumer.
- **Out of distribution.** The count of inputs that hit their clamp
  goes out with the result (`ood: u8`). A consumer may treat
  `ood > 0` as `None` (the in-loop points do).
- **No reads outside the snapshot.** The model sees `x` and its own
  constants; it has no reference to `Autopilot`, `Inputs` or parameters.
  This is what makes models (c) and (d) possible: the snapshot is the
  whole question.

## 4. Decision: data out, the result

### 4.1 A tagged result

```rust,ignore
#[derive(Clone, Copy)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct NnResult<const O: usize> {
    pub seq: u32,          // the snapshot's seq this was computed from
    pub model_hash: u32,   // which model computed it
    pub ood: u8,           // inputs clamped
    pub y: [f32; O],       // de-normalised outputs, SI units
}
```

### 4.2 Age

- **Age** is `seq_now - result.seq` in steps (wrapping `u32`
  arithmetic). Each insertion point has a maximum age in steps
  (a constant ceiling, a parameter may lower it): for example 2 steps
  for rate feedforward at 1 kHz, 20 for the acceleration residual, 200
  for a monitor.
- A result older than the limit, with another `model_hash` than the
  loaded model's, with a `seq` in the future, or with a non-finite `y`
  is `None`. The consumer cannot tell "stale" from "absent", by design.
- The age is in steps, not microseconds, because steps are what replay
  counts; the step period is fixed per image.

### 4.3 Blending

- A blend factor `b` in 0..1 per insertion point. Engage: `b` ramps
  from 0 to 1 over `NN_RAMP_S` (default 1 s) after the first valid
  result while the point is enabled and armed in a mode that allows it.
- Disengage on `None` (stale, absent, ood): the last good term decays
  linearly to zero over 0.1 s (a constant): bounded, because the term
  was within its bound, and smooth, so the classical loop sees no step.
- Disengage on a plausibility fault (section 6.2): the term is zero at
  once and the point is **latched off** until disarm.
- The blend factor and the term are in `Outputs` (section 5.5), so the
  log shows what the network did to every step.

### 4.4 The classical path is the fallback

The classical controller runs every step whatever the network does, so
fallback costs no transition logic and no time. For the full NN mode
(NN8), where the network replaces the controller's set points, the
classical controller must stay **computable**: it keeps its integrators
reset to the current state each step (as on a mode change today), so a
switch back is an ordinary mode change.

## 5. Decision: execution models, by tier

The step itself is never async (ADR-0002). Every model below keeps
`Autopilot::step` a straight synchronous function with a bounded cost;
the only thing that varies is **who** runs `infer` and **when** its
result enters.

```text
                 step k                      step k+1 ...
  (a) sync   [ snapshot -> infer -> term ]            same step, age 0
  (b) split  [ snapshot, chunk 1 ][ chunk 2 ][ chunk n -> result ]  age n-1
  (c) async  [ snapshot -> publish ]  ...task/core/NPU: infer...
             [ ... latest result (seq j) -> age k-j ]  in Inputs
  (d) comp.  [ snapshot -> link task -> MAVLink ] ... computer ...
             [ ... result (seq j) back over the link ] in Inputs
```

### 5.1 (a) Synchronous in the step

- **When:** the model's MACs fit the per-step budget of section 7
  (F405: ~500 MACs; H743: ~5k).
- **How:** the consumer fills the snapshot and calls `infer` in the same
  step. Age 0.
- **Determinism and replay:** pure function of the snapshot; replay
  recomputes it bit for bit. Nothing extra is logged for correctness.
- **Worst case:** fixed: a dense MLP has no data-dependent branches
  except the non-finite check. Measured once per model on the bench with
  the step timer; `hotpath` sees one out-of-line function.

### 5.2 (b) Split across steps

- **When:** the whole model does not fit one step but its widest chunk
  does, and the insertion point's maximum age allows `n` steps
  (monitors, acceleration residual at 50-250 Hz).
- **How:** a resumable state machine in the core (`core-nn::Pass`): the
  snapshot is copied at the start of a pass; each step runs at most the
  budget's MACs (a chunk is whole output rows of a layer, so a wide
  layer splits too); after the last chunk the result carries the
  snapshot's `seq`, and the next pass starts with the next step's
  snapshot. No async, no task, no interrupt: the step calls
  `Pass::run` once.
- **Determinism and replay:** the chunk schedule depends only on the
  model's sizes and the budget, both in the log header (section 7), so
  replay runs the same chunks in the same steps.
- **Worst case:** one chunk per step, bounded by the budget; the
  result's age is `n - 1` steps, constant.

### 5.3 (c) Asynchronous: lower-priority task, other core, NPU

- **When:** the model is too large for (a) or (b) at the age it needs,
  and the board has spare cycles outside the step: the I/O executor on
  the same core (time the step does not use), a second core (H757's M4,
  ADR-0031), or an NPU behind a platform driver.
- **How:** two `oxi-bus` topics, declared in `crates/firmware/tasks.toml`
  like every other topic, so no new hand-written static exists:

  ```text
   TIM6 (control)                          nn task (io executor, other core, NPU driver)
   step k: Autopilot::step(t, &inputs{nn_result})
           ap.nn_snapshot() -> NN_SNAPSHOT.publish(s)   ----> latest() -> infer(s.x)
                                                                       -> NN_RESULT.publish(r)
   step k+m: NN_RESULT.latest() if new -> Inputs::nn_result  <----
  ```

  - The core exposes the snapshot through an accessor
    (`Autopilot::nn_snapshot(&self) -> Option<&NnSnapshot<I>>`), read by
    the firmware after `step`. It is a function of the state, so it is
    not logged.
  - The result enters as `Inputs::nn_result: Option<NnResult<O>>`, like
    any sensor sample; `None` is "nothing new this step", never a fault.
  - Both topics are depth 1 or 2 latest-value rings. `publish` never
    waits and overwrites; `latest()` never waits. Their lane comes from
    the placement: `Local` on one core, `Smp` (the seqlock ring of
    ADR-0031 P3) across cores of one image, `Shm` across images. The
    messages derive `oxi_plain::Plain`. A torn read is "nothing new",
    not a value.
  - The task waits on its own timer at the model's rate, or, on the
    control core only, on a signal the control interrupt sets (a waker
    never crosses a core, ADR-0031 decision 6). It is listed in
    `tasks.toml` with `movable = true`.
- **How ADR-0002 holds:** the step publishes and reads, it never awaits,
  polls or blocks; the async part is the task's, exactly like the GNSS or
  baro task feeding `Inputs`. A slow or dead task only ages the result
  into `None`.
- **Determinism and replay:** the result's arrival step depends on
  scheduling and is not reproducible, so it is **logged as an input**
  (the `STEP` record carries `nn_result` when present, with its `seq`).
  Replay feeds the logged result and stays bit-exact whatever backend
  computed it (int8 NPU, CMSIS-NN, a computer). `replay --nn-recompute`
  (NN5) additionally re-runs the model on the host from the logged
  snapshot sequence and reports the difference, with a tolerance, as a
  check of the backend, not of the core.
- **Worst case:** not bounded, by design; the age limit is the bound.
  The step's own cost is one snapshot publish and one `latest()`
  (constant, a few us).

### 5.4 (d) Companion computer

- **When:** vision, large networks, any framework (PyTorch, ONNX
  Runtime) on a Pi- or Jetson-class computer.
- **How:** as (c), with the link task as the other end: the snapshot
  goes out as a MAVLink 2 message (a dialect message of ours, or
  `DEBUG_FLOAT_ARRAY` while prototyping) at the model's rate, the result
  comes back with the same `seq` and `model_hash`. The result enters as
  `Inputs::nn_result`; it never enters the 1 kHz step in any other way.
- **Latency budget:** the round trip (serial or USB at 921600 baud and
  up, 10-100 Hz) is several ms, so (d) serves only points whose maximum
  age is at least 20 steps at 1 kHz (acceleration residual, monitors,
  NN mode set points at 50-100 Hz); the rate feedforward refuses it at
  boot (`NN off: latency`).
- **Determinism and replay:** as (c): the result is a logged input.
- **Worst case:** unbounded; the link's loss is a stale result and a
  ramp-out, not a failsafe. A lost companion is reported once.

### 5.5 What the log carries

| Model | Header | `STEP` (inputs) | `OUTPUTS` |
|---|---|---|---|
| all | model hash, version, sizes, MACs per point; the board's NN budget and backend; the chosen model per point | - | per point: state (off, shadow, engaged, latched), blend factor, term, age |
| (a), (b) | - | nothing | as above |
| (c), (d) | - | `nn_result` when one arrived | as above |

Each of these is a log schema change (`oxi_log::SCHEMA_VERSION`) in the
stage that adds it.

### 5.6 Which model runs

Chosen once at boot from data, deterministic, written to the log header:

```text
model MACs <= step budget                      -> (a)
max chunk <= step budget and n-1 <= max age     -> (b)
backend async (cpu task, core, npu) available   -> (c)
backend companion and max age >= link latency   -> (d)
otherwise                                       -> off ("NN off: budget")
```

A board may force a lower choice in its file (for example (b) instead
of (a) to keep step margin); never a higher one.

## 6. Decision: safety

### 6.1 Arming checks

- **Model identity:** the image (or later the model store, NN7) carries
  each model's hash, `nngen` version and an **airframe signature**
  (vehicle class, frame type, motor count, and the free `NN_AIRFRAME_ID`
  the trainer wrote). With a point active, a mismatch with the running
  vehicle is `RejectReason::NnModelMismatch` under the strict profile;
  under the hobby profile the point drops to shadow and the pre-arm line
  says why.
- **Budget:** a point active whose model cannot run (section 5.6) refuses
  arming under strict, drops to off under hobby.
- **Health before take-off:** an in-loop point needs a valid result
  (age within limit, ood 0) before arming, as `MOT_BIDIR` needs ESC rpm.

### 6.2 Monitors on the output

- non-finite output: `None` at once (inside `infer`);
- output at its hard bound for more than 0.5 s, or slew-limited for
  more than 0.5 s: plausibility fault;
- disagreement with the classical estimate of the same quantity, where
  one exists (the residual against the measured minus modelled
  acceleration, over a 1 s window): plausibility fault;
- stale or ood more than 10 % of a 1 s window: plausibility fault;
- a plausibility fault latches the point off until disarm.

### 6.3 Events and status texts

`Event::NnEngaged { point }`, `Event::NnFallback { point, reason }`
(stale, ood, bound, slew, disagreement, mismatch, budget, latency),
`Event::NnHealthScore { point, score }` (monitors, on a threshold
crossing); each becomes a STATUSTEXT through `firmware/src/notices.rs`
("NN rate ff off: stale"), at most once per second per point. New tags
are appended in `crates/log/src/wire.rs`.

### 6.4 Parameters

A group `NN` (one `group!`, ADR-0043):

- `NN_<POINT>_MODE` per point: 0 off (default), 1 shadow (computed and
  logged, no effect), 2 advisory (events and texts), 3 active (in loop;
  monitors: may refuse arming under strict). Every point's default is 0.
- `NN_<POINT>_GAIN`: 0..1 times the hard bound.
- `NN_STRICT`: 0 hobby (default: problems drop the point to shadow and
  say so; the vehicle still flies classically), 1 strict (problems refuse
  arming; monitors may refuse arming). This is the hobby-to-industry
  balance: a hobby user is never left on the ground by a network, a
  strict operator gets the hard checks by one parameter.
- `NN_RAMP_S`: engage ramp, 0.2..5 s.

The parameter that turns everything off is the per-point mode at 0; no
build flag is needed to disable a network (a build without models has
no `NN` group entries to show, ADR-0052's class tag pattern).

## 7. Decision: board capability in data

- **The MCU table** (`mcu/<name>.toml`) gets an `[nn]` table:
  `step_macs_per_ms` (MACs one step may spend per ms of step period,
  measured on the bench, conservative), `backend` (`cpu`, `npu`,
  `none`) and, with `npu`, `npu_macs_per_ms`. The F405 starts at 500
  (from the research note's estimate, to be measured in NN2), the H743
  at 5000; an M0+ without FPU at 0 (`backend = "none"`).
- **The board file** may override with its own `[nn]`: a lower
  `step_macs_per_ms`, `backend = "companion"` with the link port, a
  forced execution model (section 5.6). `boardlint` checks names and
  ranges; a board cannot raise its MCU's number.
- The build passes the result to the firmware, the firmware to the core
  through `Config` (so it is in the log header and replay knows it); the
  per-step budget is `step_macs_per_ms x period_ms`.
- **No board-specific code:** the firmware branches on the backend kind
  from data, never on a board or chip name (ADR-0049). An NPU backend is
  a platform driver for the MCU family behind `cfg(oxi_family)`, like
  any peripheral; a vendor runtime with a restrictive licence is not
  accepted (section 3 of `docs/licensing.md`; open question 3).
- **Graceful absence:** a board whose budget or backend cannot run a
  model sets the point off at boot, the pre-arm list and a status text
  say "NN off: budget", and the vehicle is the classical vehicle. Small
  boards lose a feature, never flight.

## 8. Decision: model lifecycle and the integration path

The path from a trained model to a running network is a few fixed
steps, each with one place in the repository. A developer who follows
it writes no inference code, no generated file by hand and no safety
test from scratch. NN1 built the part up to the generated model and its
tests; the rest is marked with its stage.

```text
 any trainer ──export──> models/<name>/model.json   (format oxipilot-mlp-1; ONNX in NN1b)
                         models/<name>/golden.json  (inputs and the trainer's outputs)
                                    │
                    cargo run -p nngen -- models/<name>
                                    │ checks shapes, ranges, origin; runs golden through core-nn; hashes
                                    ▼
                    crates/core-nn/src/models/<module>.rs  (generated: SPDX, const tables, HASH, golden)
                    crates/core-nn/src/models/mod.rs       (one `pub mod <module>;` line, kept by nngen)
                    crates/core-nn/tests/models.rs         (one `model_tests!(<module>);` line, kept by nngen)
                                    │
                    crates/core-autopilot/src/nn/<point>.rs: one line naming the model   (NN3)
                                    │
                    image ──> log header (hash) ──> replay                               (NN2, NN3)
```

### 8.1 Folder conventions

| Path | Holds | Written by |
|---|---|---|
| `models/<name>/model.json` | the model in nngen's format (below): name, origin and licence of the weights, inputs in order with units and training range (mean, scale, min, max), outputs with units and scale, the layers | the trainer's export |
| `models/<name>/model.onnx` | NN1b: the source model as ONNX, next to a small `model.json` without `layers` | the trainer's export |
| `models/<name>/golden.json` | 1..256 input vectors and the trainer's outputs for them | the export, or `tools/nn-train/golden.py` |
| `crates/core-nn/src/models/<module>.rs` | the generated model | `nngen` only; never edited |
| `crates/core-nn/src/models/mod.rs` | the list of models, one line each | `nngen` only |
| `crates/core-nn/tests/models.rs` | one `model_tests!` line per model | `nngen` only |
| `crates/core-autopilot/src/nn/<point>.rs` | NN3: one insertion point: its snapshot fill, bound, slew, age, and the one line naming its model | the developer, once per point |
| `tools/nn-train/` | `golden.py` (NN1: a reference forward pass, standard library only); training scripts, `.oxl` feature extraction and the ONNX export helper later | the developer |

`<name>` is lower case letters, digits, `-` and `_`, starting with a
letter (`example-mlp`, `motor-health`); `<module>` is the same with `-`
as `_` (`example_mlp`).

### 8.2 Code layout, one topic per file

```text
crates/core-nn/src/                          (NN1)
  lib.rs         the `Model` trait, `Inference`, re-exports (thin root)
  activation.rs  identity, ReLU, hard-tanh; a NaN passes through
  dense.rs       one layer, y = W x + b, fixed summation order
  norm.rs        input clamp, normalisation, ood count; output scale
  model.rs       `Layer`, `Mlp`, the forward pass over two buffers
  hash.rs        CRC-32 of the canonical tables
  testkit.rs     `model_tests!` and the golden tolerance
  models/        generated models and their `mod.rs`
  pass.rs        NN2: the resumable pass (execution model b)
  age.rs         NN3: freshness of a result (age, model hash) -> Option
crates/core-autopilot/src/nn/                (NN3, NN6)
  mod.rs         the point registry: which points exist, their parameters
  blend.rs       clamp, slew, blend, ramp-out, latch (shared by every point)
  monitor.rs  rate_ff.rs  accel_residual.rs ...  one file per insertion point
  tests.rs       `point_tests!` (bound, slew, stale, fallback, latch) per point
tools/nngen/src/                             (NN1)
  main.rs        arguments, the steps in order, the lists
  read.rs        reading and checking `model.json` and `golden.json`
  check.rs       the golden run through core-nn's own forward pass
  emit.rs        writing the model file and the two lists
  onnx.rs        NN1b: reading ONNX (a small protobuf reader of our own)
```

### 8.3 The pieces

- **Input format: `model.json` first (NN1), ONNX next (NN1b).** The
  format `oxipilot-mlp-1` is a plain JSON file any trainer can write in
  a few lines (`Linear.weight.tolist()` is a layer's `weights`):

  ```text
  { "format": "oxipilot-mlp-1", "name": "example-mlp",
    "origin": "where the data came from", "licence": "BSD-3-Clause",
    "inputs":  [ { "name": "gyro_x", "unit": "rad/s", "mean": 0, "scale": 0.5, "min": -6, "max": 6 }, ... ],
    "outputs": [ { "name": "score_a", "unit": "1", "scale": 0.5, "offset": 0.5 }, ... ],
    "layers":  [ { "activation": "relu", "weights": [[..per input..] per output], "bias": [..] }, ... ] }
  ```

  An input is clamped to `min..max` and becomes `(x - mean) * scale`; an
  output is `y * scale + offset`; activations are `identity`, `relu`,
  `hardtanh`. It is read with `serde_json`, already in the lock file, so
  NN1 adds no crate. ONNX (NN1b) is what PyTorch, TensorFlow, JAX and
  scikit-learn export: `nngen` will accept the subset `core-nn` runs
  (`Gemm`, or `MatMul` then `Add`, `Relu`, `Clip`, `Identity`, `Flatten`
  of a vector, f32 initializers), refusing anything else by node name
  and op, with a small protobuf reader of its own (open question 7); the
  units and ranges stay in `model.json`, without `layers`.
- **`tools/nngen`** (Rust, in the workspace, like `paramgen` and
  `magtable`): `cargo run -p nngen -- models/<name>` (or no argument for
  every model) checks shapes, finiteness, ranges, origin and licence,
  runs `golden.json` through `core-nn`'s own forward pass (the code the
  board runs) and refuses the model if an output differs from the
  trainer's by more than 1e-5 + 1e-4 x |expected|, computes the hash
  (CRC-32 of the canonical little-endian sizes, activation codes,
  weights and normalisation; `core_nn::hash`) and writes the generated
  model and the two lists. It prints the MACs, the parameters and the
  weight bytes; the execution model per MCU table comes with NN2.
  `nngen --check` regenerates in memory and fails on any difference; a
  host test of `nngen` runs the same check, so the `test` gate already
  catches a stale model (a gate entry of its own is the coordinator's
  choice).
- **The generated model** holds `INPUTS`, `OUTPUTS`, `WIDTH`, `MACS`,
  `HASH`, the `MODEL` constant (`Mlp<INPUTS, OUTPUTS, WIDTH>`) and the
  golden vectors (`GOLDEN_IN`, `GOLDEN_OUT`; constants that no firmware
  code names are not linked). It is excluded from `rustfmt` by its `mod`
  line, so its layout is nngen's and the check is byte for byte.
- **Registration is one line** (NN3) in the insertion point's file:
  `pub type Model = core_nn::models::motor_health::Model;` or a
  reference to its `MODEL`. The point owns the snapshot fill, the bounds
  and the age; the model owns its weights and normalisation. A new model
  for an existing point is that one line; a new point is a new file, its
  `point_tests!` line, its parameters, and an amendment of section 2.2.
- **Tests from templates.** `model_tests!(<module>)` (NN1) gives, per
  model: golden outputs match the trainer, a non-finite input gives
  `None`, two runs give the same bits, an input outside its range is
  counted as ood, the stored hash is the hash of the tables, the MACs
  are the generated ones; NN2 adds "the chunked pass equals the whole".
  `point_tests!(<point>)` (NN6) gives, per point: bound, slew, stale
  ramp-out, other model ignored, fallback bit-equal to the point off,
  latch until disarm. A developer adds behaviour tests of their own; the
  safety ones are never skipped because nobody writes them by hand.
- **Training: `tools/nn-train/`, in the repository, not a cargo
  package.** NN1 puts only `golden.py` there: a reference forward pass of
  the format in double precision with the Python standard library, which
  shares no code with `core-nn` (the example model's golden file comes
  from it). Training scripts follow with the first real model (NN3):
  Python (PyTorch, NumPy, `onnx`: BSD, BSD and Apache-2.0, all accepted
  by `docs/licensing.md` section 3) with a pinned `requirements.txt`, set
  up in `target/nnvenv` the way the `jsbsim` gate sets up
  `target/simvenv` (precedent: `sim/jsbsim/oxi_jsbsim.py`); the `.oxl`
  feature extraction and an `export.py` that writes `model.json` (and
  later `model.onnx`) and `golden.json` from a trained
  `torch.nn.Sequential`. No gate runs it and no Rust build needs it. In
  the repository rather than outside it because the format, the feature
  extraction and the script that made a model must be versioned with the
  hash the log carries; otherwise a log names a model nobody can
  rebuild. Not a cargo package, so the `licence` gate and the workspace
  stay untouched. Logs are not committed; `model.json`'s `origin` names
  the data they came from.
- **Model hash in the log header** (NN2) for each loaded model, with the
  `nngen` version; `logdec --summary` prints it, `replay` refuses a log
  whose hash differs from the build's model unless `--nn-allow-other`.
- **Model per airframe is data:** a model trained for one airframe is a
  model folder, like a board file. Stages NN1-NN6 compile models into
  the image (a model no point names is not linked; a board too small
  for a model's weights leaves it out with `[nn] exclude`); NN7 adds a
  model store (a fixed-capacity flash region, loaded at boot into
  fixed-size tables, checked by hash and signature) so a user loads a
  model without a build. The airframe signature joins `model.json` in
  NN4.
- **Training data is our own logs and simulations.** Third-party
  pretrained weights of unclear licence are never shipped; `model.json`
  carries the origin and licence statement and `nngen` refuses a model
  without them.

## 9. Gates

- `hotpath`: a consumer reachable from the step adds `infer` or
  `Pass::run` once; a new model of the same sizes changes only flash
  data, a model with other sizes changes the loop bounds: a new baseline
  with `HOTPATH_WRITE=1` and the reason in the PR. A point that is off
  still has its code in the step (the parameter decides at run time).
- `size`: weights are 4 B per parameter in flash (500-MAC model ~2 KB,
  5.2k ~21 KB); every board image is checked against its MCU's regions
  as today. A board whose image does not fit leaves the model out of its
  `[nn] models`; that is a board-file choice, not code.
- `scenarios`, `jsbsim`: NN6 adds scenarios that inject a stale, an
  out-of-bound and a non-finite result and check the ramp-out, the latch
  and that the classical flight continues; replay of a run with (c)
  results stays `--tol 0`.
- `nostd`, `forbidden`: `core-nn` builds for `thumbv7em-none-eabihf`
  and has no `f64`, no allocation, no panic path.

## 10. Stages

One worker session per stage, one PR each; every stage updates its book
page and adds its decision-log row. A stage that runs on a board is
benched by the coordinator before the merge (DL303).

| Stage | Area and files | Gates | Bench |
|---|---|---|---|
| **NN1** `core-nn` and `nngen` (host only; built 2026-12-02 as a prototype) | Core: `crates/core-nn` (the NN1 files of section 8.2, `model_tests!`); `tools/nngen` (`model.json` in, golden run, the three generated files, hash, `--check`); `tools/nn-train/golden.py`; the example model `models/example-mlp/` (6-8-2, demonstration weights, not trained); book guide walkthrough | `quick`, `core`, `docs`, `licence`, `deps` | none |
| **NN1b** ONNX and the export helper | Tools: `tools/nngen/src/onnx.rs` (own protobuf reader, the subset of section 8.3), `tools/nn-train/export.py` and `requirements.txt` (PyTorch: `model.onnx`, `model.json` without layers, `golden.json`); the walkthrough's PyTorch path; `nngen --check` in the gate script (coordinator) | `quick`, `docs` | none |
| **NN2** board capability and the chooser | Boards: `[nn]` in `mcu/*.toml` and the board file, `crates/board`, `tools/boardlint`; Core: `Config` budget and backend, the chooser (section 5.6), log header (schema bump); Firmware: pass the budget; `core-nn/src/pass.rs` (model b) and its `model_tests!` line | `boards`, `firmware`, `core`, `docs` | GEPRC and Cube: measure `infer` of the fixture at 500 and 5000 MACs with the step timer; set `step_macs_per_ms` from the result |
| **NN3** shadow health score (pilot A) | Tools: `tools/nn-train` (feature extraction from `.oxl`, autoencoder on healthy flights); Core: `core-autopilot/src/nn/mod.rs` and `nn/monitor.rs` (the monitor point; a cut it may ask for later goes through the guards), snapshot of motor commands, ESC rpm, band energies; `NN_MONITOR_MODE` 1 shadow; `Outputs` per-point status (schema bump); `logdec --nn`; `scenarios/nn-monitor-shadow.toml`; the first real model in `models/motor_health/` | `core`, `quick`, `scenarios`, `docs` | GEPRC: hover with a good and a chipped prop (owner), score logged; Cube: step time unchanged within the measured cost |
| **NN4** advisory and safety plumbing | Core: events, `RejectReason::NnModelMismatch`, `NN_STRICT`, airframe signature, pre-arm lines; Firmware: `notices.rs` texts; OxiDeck: new tags (its repo) | `core`, `firmware`, `docs` | GEPRC: mismatch refusal under strict, shadow under hobby |
| **NN5** async exchange (c) | Firmware: `nn_snapshot` and `nn_result` topics and the `nn` task in `tasks.toml`; Core: `Inputs::nn_result`, accessor, age handling; Log: `STEP` carries `nn_result` (schema bump); Replay: feed the logged result, `--nn-recompute` | `firmware`, `core`, `quick`, `docs` | Cube: the health model run in the I/O task at 100 Hz, age distribution logged, step time unchanged |
| **NN6** bounded in-loop residual | Core: `core-autopilot/src/nn/` (`blend.rs`, `point_tests!`), one in-loop point first (rate feedforward on SITL data, or the acceleration residual after Phase D), bound, slew, blend, monitors, latch; Simulation: fault-injection scenarios, JSBSim run with the point active, replay `--tol 0` | `core`, `scenarios`, `jsbsim`, `docs` | GEPRC tethered or in a cage: shadow then active at 0.25 gain, owner's word per flight |
| **NN7** model store and companion (d) | Firmware and core: model store region, load and check at boot; MAVLink snapshot/result messages, the companion path; book guide updated | `firmware`, `core`, `protocols`, `docs` | Cube with a companion computer (if the owner has one) |
| **NN8** NN flight mode | Its own ADR (entry, exit, envelope, the classical mode kept computable, direct-motor question) | - | - |

NN1 first. NN1b and NN2 need NN1 and can run side by side. NN3 needs NN2. NN4 can run beside NN3 (other
files). NN5 needs NN3. NN6 needs NN4 and NN5's age handling (not the
task). NN7 needs NN5. NN8 needs NN6 flown.

## 11. Consequences

- A network is an add-on to a classical vehicle at every tier: the
  classical path always runs, a model that is missing, late, wrong or
  too big is `None`, and `None` is the vehicle as it flies today.
- The step stays synchronous with a bounded cost on every board; the
  async models move work out of the step and bring results back as
  inputs, so replay stays bit-exact for all four models.
- The same weight file and the same consumer serve the F405 (sync or
  split), the H7 (sync, split or async), a dual-core or NPU part (async)
  and a companion computer; the board's data, not code, picks.
- New log fields and tags in NN2, NN3 and NN5; OxiDeck follows.
- A Python folder (`tools/nn-train/`) and a `models/` folder in the
  repository; neither is built by cargo or run by a gate.

## 12. Alternatives and why they were rejected

- **A C runtime (TFLM, CMSIS-NN, emlearn) as the main path:** no
  bit-exact replay, a C toolchain in the build, ~50 KB flash. Kept only
  as a possible async backend on the platform side (model c).
- **The step awaiting the network** (async inference in the control
  path): breaks ADR-0002 and WCET measurement.
- **The core reading the result from a shared static:** breaks ADR-0003
  and the shared-state inventory; the result is an input instead.
- **Logging nothing for (c) and recomputing in replay:** the arrival
  step is not reproducible, so replay would diverge.
- **Networks replacing the classical controller first** (PX4's
  approach): the most authority with the least evidence; the residual
  points come first, the mode last behind its own ADR.
- **Training outside the repository:** a log's model hash would point
  to scripts nobody versions with the format.
- **ONNX as the only input from the start:** a protobuf reader is a
  day's work of its own; a JSON format any trainer writes in a few
  lines gave a working path first, and stays the fallback.
- **Reading ONNX with an existing crate** (`tract-onnx`, `prost`):
  a large dependency tree in a tool for a dozen fields of the format;
  a small reader of our own covers the subset `core-nn` runs.
- **Hand-written inference per model:** every model would carry its
  own bugs and tests; one generated shape is tested once.
- **NN budget in the board file only:** every board of one MCU would
  repeat the number; the MCU table holds it once, the board lowers it.

## 13. Open questions for the owner

1. **First in-loop point:** rate feedforward (flies now, smallest
   authority) or the acceleration residual (Neural-Fly, needs Phase D)?
   Proposed: shadow on both, active rate feedforward first.
2. **Model store (NN7):** compiled-in models only, or a store a user
   loads without a build? Proposed: compiled in until NN6 has flown.
3. **Vendor NPU runtime:** an NPU reached only through a proprietary
   toolchain (ST Edge AI on the N6) conflicts with `docs/licensing.md`.
   Exclude such NPUs, or allow a vendor blob behind an ADR exception?
4. **Hard bounds:** are the constants of section 2.2 acceptable as
   ceilings, or should an industrial user be able to raise them (a build
   option, never a parameter)?
5. **Python in the repository:** `tools/nn-train/` with PyTorch, as
   proposed, or a separate repository with the format spec here?
6. **Companion hardware:** is a companion computer (Pi, Jetson) or an
   N6-class board planned, so that NN7 has a bench?
7. **ONNX reader:** a small protobuf reader of our own in `nngen`
   (proposed, no new crate), or a crate such as `prost` with your
   permission?
8. **Top-level `models/` folder:** acceptable at the repository root,
   or under `crates/core-nn/models/` beside the generated code? (NN1
   uses the root.)
