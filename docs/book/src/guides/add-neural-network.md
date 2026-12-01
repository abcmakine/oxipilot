# Add a neural network

> **Status: planned.** This guide describes the design of ADR-0054
> (`docs/adr/0054-neural-network-in-the-loop.md`, Proposed).
> `core-nn`, `tools/nngen` and `tools/nn-train` arrive in stages NN1 to
> NN7; until a stage is merged, the names below are the plan, not code.
> Each stage updates this page, and NN1 checks the walkthrough by
> running it.

A network in Oxipilot is a small fixed-size MLP (`core-nn`) attached to
a classical vehicle at a named **insertion point**. The classical path
always runs; the network adds a bounded term, a score, or (much later)
a whole mode. A network that is missing, late, out of range or too big
for the board is `None`, and `None` is the vehicle as it flies without
one. Read [Life of a control step](../architecture/control-step.md) and
[Timing](../architecture/timing.md) first.

```text
              step k (TIM6, synchronous, bounded)
  state ──> fill snapshot ──> [ run or fetch model ] ──> result (seq, age)
                                                            │
  classical term ───────────────────────────────┐           ▼
                                                ├──> + clamp(bound) -> slew -> x blend
                                                ▼
                                       allocator -> output check -> motors
```

## Where things go

| You write | Path |
|---|---|
| the trained model, exported | `models/<name>/model.onnx` |
| what its inputs and outputs mean | `models/<name>/model.toml` (copy `tools/nngen/template/model.toml`) |
| reference inputs and outputs | `models/<name>/golden.json` (written by `tools/nn-train/export.py`) |
| the one registration line | `crates/core-autopilot/src/nn/<point>.rs` |
| behaviour tests of your own, if any | beside the point, in `crates/core-autopilot/src/nn/tests.rs` |

| `nngen` writes (never edit) | Path |
|---|---|
| the generated model | `crates/core-nn/src/models/<name>.rs` |
| its module line | `crates/core-nn/src/models/mod.rs` |
| its test line, `model_tests!(<name>);` | `crates/core-nn/tests/models.rs` |

`<name>` is lower snake case and the same word everywhere: folder,
generated file, Rust module.

## First network in 15 minutes

A tiny motor-health score, attached to the existing **monitor** point
in shadow (computed and logged, no effect on flight), run in SITL. No
board, no new point, no new parameter.

```text
 1 train + export   2 describe   3 generate   4 register   5 test   6 fly in SITL
   (Python)           (toml)       (nngen)      (1 line)     (cargo)  (shadow)
```

1. **Train and export** (2 minutes on a laptop). Set up the venv once:
   `python -m venv target/nnvenv` and
   `target/nnvenv/bin/pip install -r tools/nn-train/requirements.txt`.
   Then any `torch.nn.Sequential` of `Linear`, `ReLU` and `Hardtanh`
   layers:

   ```python
   import torch
   from export import export              # tools/nn-train/export.py
   net = torch.nn.Sequential(torch.nn.Linear(8, 16), torch.nn.ReLU(),
                             torch.nn.Linear(16, 4))
   # ... train on features from tools/nn-train/features.py (reads .oxl) ...
   export(net, "models/motor_health_demo", samples=features[:32])
   ```

   `export` writes `model.onnx` (`torch.onnx.export`) and `golden.json`
   (the samples and the network's outputs for them). Any other trainer
   works if it writes ONNX with `Gemm`/`MatMul`+`Add`, `Relu`, `Clip`.

2. **Describe it** (5 minutes). Copy the template to
   `models/motor_health_demo/model.toml` and fill it:

   ```toml
   name = "motor_health_demo"
   point = "monitor"
   inputs = [   # in the model's order; raw SI units; ranges from the training data
     { name = "m1_cmd", unit = "1", mean = 0.45, scale = 0.2, clamp = [0.0, 1.0] },
     # ... seven more ...
   ]
   outputs = [ { name = "m1_score", unit = "1" }, ] # ... four in all
   airframe = { class = "multirotor", frame = "quad_x", motors = 4 }
   origin = "SITL logs, sim-runner --log, 2026-12-02; own data"
   licence = "BSD-3-Clause"
   ```

3. **Generate** (1 minute):

   ```text
   cargo run -p nngen -- models/motor_health_demo
   ```

   It refuses an op it cannot run, a shape that does not match the
   toml, or a golden output that differs; otherwise it writes the three
   generated files and prints the MACs, the flash bytes and the
   execution model per MCU table (here: about 200 MACs, (a) on every
   board).

4. **Register** (1 line). In `crates/core-autopilot/src/nn/monitor.rs`:

   ```rust,ignore
   pub type Model = oxi_core_nn::models::motor_health_demo::Model;
   ```

5. **Test** (3 minutes):

   ```text
   cargo test -p core-nn models::motor_health_demo   # model_tests!: golden, split = whole, NaN, ood, hash
   cargo test -p core-autopilot nn::                 # point_tests!: bound, stale, fallback, latch
   ```

6. **Fly it in SITL, in shadow** (3 minutes). The scenario
   `scenarios/nn-monitor-shadow.toml` (added by NN3) hovers with
   `params = { NN_MONITOR_MODE = 1 }`:

   ```text
   cargo run --release -p sim-runner -- --scenario scenarios/nn-monitor-shadow.toml \
       --log target/nn.oxl
   cargo run --release -p logdec -- --nn target/nn.oxl     # score, age, ood per step
   cargo run --release -p replay -- target/nn.oxl          # still bit-exact
   ```

That is the whole path. A real model differs only in step 1 (real data
and more training) and step 2 (real ranges). Going active, a new
insertion point and the board come next, in the steps below.

## Steps

1. **Choose the insertion point.** One of the table in ADR-0054
   section 2.2. Start at the lowest authority that answers your
   question:

   | You want | Point | Can act? |
   |---|---|---|
   | to detect a bad prop, vibration, a bad tune | Monitor | events and texts; under `NN_STRICT` 1 a pre-arm refusal |
   | to correct a rate-loop error the PID leaves | Rate feedforward | yes, at most 10 % torque |
   | to correct the attitude loop | Rate set-point residual | yes, at most 0.5 rad/s |
   | to cancel wind or drag (Neural-Fly) | Acceleration residual | yes, at most 1.5 m/s² (after Phase D) |
   | to replace the controller | NN flight mode | its own ADR (NN8) |

   An estimator pre-filter is shadow only: everything downstream trusts
   the estimate. A point that exists needs only the registration line;
   a new point is a new file `crates/core-autopilot/src/nn/<point>.rs`,
   its `point_tests!(<point>);` line in `nn/tests.rs`, its parameters,
   and an amendment of ADR-0054 section 2.2 with its bound, rate limit
   and maximum age.

2. **Define the snapshot** (new point only). The point's file declares
   the input count `I` and fills `NnSnapshot<I>` at one place in the
   step, after the estimator, from state the step already has (state,
   rate error, motor commands, battery, band energies): `seq`, `t_us`
   and `x` in **raw SI units**, in the order `model.toml` lists. The
   model must not read anything else: no `Autopilot`, no `Inputs`, no
   parameters. If you need a value the step does not have, add it to
   the step first, as any feature would. Normalisation is not your
   code: `nngen` puts the toml's mean, scale and clamp into the model.

3. **Define the output** (new point only). `NnResult<O>`: `seq` of the
   snapshot, `model_hash`, `ood` (inputs clamped), `y: [f32; O]` in SI
   units. The point turns `Option<NnResult<O>>` into its term with the
   shared code in `nn/blend.rs`:

   ```rust,ignore
   let r = self.fresh(seq_now, MAX_AGE_STEPS);     // None if stale, other model, ood, non-finite
   let term = self.shape(r, BOUND, SLEW_PER_S, dt); // clamp, slew, blend, ramp-out, latch
   tau += term;                                     // the classical tau is already computed
   ```

4. **Set the bounds.** The hard bound, slew limit and maximum age are
   `const`s in the point's file (ADR-0054 section 2.2 gives the
   ceilings); `NN_<POINT>_GAIN` scales the bound down, never up. Pick
   the maximum age from the dynamics the point acts on, not from what
   the board can deliver: 2 steps for rate feedforward at 1 kHz, about
   20 for an acceleration residual, 200 for a monitor.

5. **Choose the execution model for the target tiers.** `nngen` prints
   the model's MACs and the choice per MCU table; the boot makes the
   same choice from the board's budget (`step_macs_per_ms x period_ms`
   from `[nn]` in the MCU table or the board file). Check that it
   reaches every board you care about:

   ```text
   MACs <= step budget                    -> (a) sync in the step, age 0
   widest chunk <= budget, n-1 <= max age -> (b) split, one chunk per step, age n-1
   async backend (task, core, NPU)        -> (c) result as Inputs::nn_result, age varies
   companion and max age >= link latency  -> (d) over MAVLink, age several ms
   otherwise                              -> off, "NN off: budget"
   ```

   | Tier | Example | 1 kHz step budget *(est.)* | Typical model |
   |---|---|---|---|
   | Low | F405 | ~500 MACs | 12-16-16-4 in (a); 16-32-32-4 in (b) |
   | Mid | H743 | ~5000 MACs | 13-64-64-4 in (a) |
   | High | dual core, NPU, companion | async | anything; age decides the point |

   A rate feedforward that only fits as (c) or (d) on a board is off on
   that board: its age limit is 2 steps. Design so that the small board
   loses the feature, never the flight.

6. **Generate the model.** As in the walkthrough: export to
   `models/<name>/`, fill `model.toml` (the origin and licence lines are
   required; never commit third-party pretrained weights), run
   `cargo run -p nngen -- models/<name>`, add the registration line.
   `cargo run -p nngen -- --check` regenerates every model and fails on
   a difference: run it before a PR.

7. **Wire the parameters** (new point only). `NN_<POINT>_MODE` (0 off,
   1 shadow, 2 advisory, 3 active; default 0) and `NN_<POINT>_GAIN` as
   field lines in the `NN` group ([Add a parameter](add-parameter.md)),
   then `paramgen`. Bring a point up in this order on every vehicle:
   shadow (logged, no effect), advisory, active at a small gain.

8. **Events and texts.** The points use `NnEngaged`, `NnFallback` and
   `NnHealthScore` with their point code; a new reason is a new tag
   ([Add an event or a reject reason](add-event-or-reason.md)) and a
   line in `firmware/src/notices.rs`.

9. **Tests.** The safety tests come from the templates and are not
   written by hand:

   | Template | Test | What it shows |
   |---|---|---|
   | `model_tests!` | golden | the Rust model gives the trainer's outputs |
   | `model_tests!` | split equals whole | (b) after `n` steps gives the same bits as (a) |
   | `model_tests!` | non-finite | NaN or infinity in the input gives `None` |
   | `model_tests!` | ood | an input outside its clamp range counts in `ood` |
   | `model_tests!` | hash | `MODEL_HASH` is what `nngen` printed |
   | `point_tests!` | bound | an output of 1e6 gives exactly the bound, `-1e6` the negative bound |
   | `point_tests!` | slew | a step in the output reaches the term no faster than the slew limit |
   | `point_tests!` | stale | a result older than the maximum age is ignored and the term decays to zero in 0.1 s |
   | `point_tests!` | other model | a result with another `model_hash` is ignored |
   | `point_tests!` | fallback | with the point off, `Outputs` equal those of a build without it, bit for bit |
   | `point_tests!` | latch | a plausibility fault holds the point off until disarm |

   Add behaviour tests of your own (the score rises on a damaged-prop
   log) and, for an in-loop point, a scenario in `scenarios/` that
   injects a stale, an out-of-bound and a non-finite result in flight
   and expects the classical flight to continue. A SITL run with the
   point active must replay with `--tol 0`; with (c), the logged
   `nn_result` is what replay feeds.

10. **Run the gates and accept baselines.** `bash tools/ci/gates.sh core`
    for the core part. A point reachable from the step adds `infer` or
    `Pass::run` to the step's code once: `hotpath` asks for each board's
    baseline; rewrite it with `HOTPATH_WRITE=1 bash tools/ci/gates.sh
    hotpath` and give the reason in the PR. A new model with the same
    layer sizes changes only flash data; other sizes change the loop
    bounds and the baseline again. `size` checks the weights (4 B per
    parameter) on every board; a board too small leaves the model out
    with `[nn] exclude` in its board file.

11. **Bench it** (the coordinator's, with the owner's word; a worker
    reports when its gates pass, DL303). Disarmed first: the step timer
    (status slots 1, 6, 14) with the point in shadow against the same
    build with it off; the difference is the model's cost and must fit
    the board's budget with margin. Then the load line (slot 16) stays
    under the arm limit. Then a flight in shadow, `logdec --nn` on the
    log: the score or term, its age and ood count. Only then active, at
    a small gain, tethered or in a cage for an in-loop point.

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| An op or shape the core cannot run | `nngen` |
| The Rust model differs from the trainer's | `nngen` (golden), `test` (`model_tests!`) |
| Generated model edited by hand or stale | `nngen --check` (proposed for the gate script) |
| `f64`, allocation or panic in `core-nn` | `nostd`, `forbidden`, `lint` |
| A point without its safety tests | review: the `point_tests!` line is part of a new point |
| The step's code grew | `hotpath` |
| The image does not fit | `size` |
| Replay diverges | `jsbsim` (`--tol 0`), your replay test |
| Parameter page | `docs` |
| Model too slow on the real board | only the bench (step 11) |
| Model wrong for this airframe | the arming check (strict) or the pre-arm line (hobby) |
