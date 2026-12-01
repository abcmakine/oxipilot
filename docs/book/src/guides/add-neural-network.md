# Add a neural network

> **Status.** ADR-0054 (`docs/adr/0054-neural-network-in-the-loop.md`,
> Proposed). Stage NN1 exists: `crates/core-nn`, `tools/nngen`,
> `tools/nn-train/golden.py` and the example model `models/example-mlp/`;
> the walkthrough's steps 1 to 4 are real commands. Everything marked
> *(planned, NNx)* is the design of a later stage, not code yet; each
> stage updates this page.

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
| the trained model, exported | `models/<name>/model.json` (format `oxipilot-mlp-1`, below); ONNX *(planned, NN1b)* |
| reference inputs and the trainer's outputs | `models/<name>/golden.json` |
| the one registration line *(planned, NN3)* | `crates/core-autopilot/src/nn/<point>.rs` |
| behaviour tests of your own, if any *(planned, NN3)* | `crates/core-autopilot/src/nn/tests.rs` |

| `nngen` writes (never edit) | Path |
|---|---|
| the generated model | `crates/core-nn/src/models/<module>.rs` |
| its module line | `crates/core-nn/src/models/mod.rs` |
| its test line, `model_tests!(<module>);` | `crates/core-nn/tests/models.rs` |

`<name>` is lower case letters, digits, `-` and `_`, starting with a
letter; `<module>` is the same with `-` as `_` (`example-mlp` gives
`example_mlp`).

The format, one JSON file any trainer can write:

```text
{ "format": "oxipilot-mlp-1", "name": "<name>",
  "origin": "where the training data came from", "licence": "licence of the weights",
  "inputs":  [ { "name": "gyro_x", "unit": "rad/s", "mean": 0, "scale": 0.5, "min": -6, "max": 6 }, ... ],
  "outputs": [ { "name": "score_a", "unit": "1", "scale": 0.5, "offset": 0.5 }, ... ],
  "layers":  [ { "activation": "relu", "weights": [[w per input] per output], "bias": [b per output] }, ... ] }
```

An input (raw SI units) is clamped to `min..max`, the range of the
training data, and counted as out of distribution if it was outside;
then it becomes `(x - mean) * scale`. An output is
`y * scale + offset`. Activations: `identity`, `relu`, `hardtanh`.
`weights` is PyTorch's `Linear.weight` (one row per output).
`golden.json` is `{ "inputs": [[...], ...], "outputs": [[...], ...] }`,
raw units both, 1 to 256 pairs.

## First network in 15 minutes

```text
 1 export      2 golden      3 generate     4 test      5 register     6 fly in SITL
 (any tool)    (trainer or   (nngen)        (cargo)     (1 line,       (shadow,
               golden.py)                               planned NN3)   planned NN3)
```

**Try the example first** (1 minute): the repository already has one
model, `models/example-mlp/` (6 inputs, 8 hidden, 2 outputs, 64 MACs;
demonstration weights, not trained).

```text
cargo run -p nngen -- --check            # the generated files are current
cargo test -p core-nn --test models      # model_tests!(example_mlp): 6 tests
```

Then your own:

1. **Export** (5 minutes). From PyTorch, a `Sequential` of `Linear`,
   `ReLU` and `Hardtanh` layers, with the input statistics of the
   training data (`mean`, `std`, `lo`, `hi` per input). A few lines of
   your own until `tools/nn-train/export.py` arrives *(planned, NN1b,
   with ONNX)*:

   ```python
   import json, torch
   acts = {torch.nn.ReLU: "relu", torch.nn.Hardtanh: "hardtanh"}
   mods = list(net)
   layers = []
   for k, m in enumerate(mods):
       if isinstance(m, torch.nn.Linear):
           nxt = mods[k + 1] if k + 1 < len(mods) else None
           layers.append({"activation": acts.get(type(nxt), "identity"),
                          "weights": m.weight.tolist(), "bias": m.bias.tolist()})
   model = {"format": "oxipilot-mlp-1", "name": "my-model",
            "origin": "SITL logs of 2026-12-02, sim-runner --log", "licence": "BSD-3-Clause",
            "inputs": [{"name": n, "unit": u, "mean": m, "scale": 1 / s, "min": a, "max": b}
                       for n, u, m, s, a, b in zip(names, units, mean, std, lo, hi)],
            "outputs": [{"name": "score", "unit": "1", "scale": 1.0, "offset": 0.0}],
            "layers": layers}
   json.dump(model, open("models/my-model/model.json", "w"), indent=1)
   ```

   A `Hardtanh` must have its default range `-1..1`.

2. **Golden vectors** (2 minutes). Best: 32 inputs from your data and
   the trainer's outputs for them, in raw units (normalise and
   de-normalise as above), written as `golden.json`. Without them, the
   framework-independent reference pass writes them from `model.json`:

   ```text
   python tools/nn-train/golden.py models/my-model --count 32
   ```

3. **Generate** (1 minute):

   ```text
   cargo run -p nngen -- models/my-model
   ```

   It refuses a shape that does not chain, a non-finite value, an
   unknown activation, a missing origin or licence, or a golden output
   the Rust model does not reproduce; otherwise it prints the MACs,
   parameters and weight bytes, and writes the model file and the two
   lists.

4. **Test** (2 minutes):

   ```text
   cargo test -p core-nn --test models my_model   # golden, NaN, same bits, ood, hash, MACs
   cargo run -p nngen -- --check                   # what a reviewer runs
   ```

   Commit the model folder and the three generated files together.

5. **Register** *(planned, NN3)*. One line in the insertion point's
   file, for example `crates/core-autopilot/src/nn/monitor.rs`:

   ```rust,ignore
   pub type Model = core_nn::models::my_model::Model;
   ```

6. **Fly it in SITL, in shadow** *(planned, NN3)*. The scenario
   `scenarios/nn-monitor-shadow.toml` hovers with
   `params = { NN_MONITOR_MODE = 1 }`:

   ```text
   cargo run --release -p sim-runner -- --scenario scenarios/nn-monitor-shadow.toml \
       --log target/nn.oxl
   cargo run --release -p logdec -- --nn target/nn.oxl     # score, age, ood per step
   cargo run --release -p replay -- target/nn.oxl          # still bit-exact
   ```

That is the whole path. A real model differs only in step 1 (real data
and training). Going active, a new insertion point and the board come
next, in the steps below; they are the design of NN2 to NN7.

## Steps

Only step 6 and the `model_tests!` rows of step 9 exist today (NN1);
the other steps are the design of NN2 to NN7.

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
   and `x` in **raw SI units**, in the order `model.json` lists. The
   model must not read anything else: no `Autopilot`, no `Inputs`, no
   parameters. If you need a value the step does not have, add it to
   the step first, as any feature would. Normalisation is not your
   code: `nngen` puts the mean, scale and range of `model.json` into the model.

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
   `models/<name>/` (the origin and licence lines are required; never
   commit third-party pretrained weights), run
   `cargo run -p nngen -- models/<name>`, add the registration line.
   `cargo run -p nngen -- --check` regenerates every model in memory
   and fails on a difference; a host test of `nngen` runs the same
   check, so `bash tools/ci/gates.sh quick` catches a stale model.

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
   written by hand (`model_tests!` exists since NN1; `point_tests!` is
   *planned, NN6*, and the chunked test *NN2*):

   | Template | Test | What it shows |
   |---|---|---|
   | `model_tests!` | golden | the Rust model gives the trainer's outputs |
   | `model_tests!` | non-finite | NaN or infinity in any input gives `None` |
   | `model_tests!` | same bits | two runs give the same bits |
   | `model_tests!` | ood | an input outside its training range is counted |
   | `model_tests!` | hash | the stored `HASH` is the hash of the tables |
   | `model_tests!` | sizes | `MACS` is the model's cost |
   | NN2 | split equals whole | (b) after `n` steps gives the same bits as (a) |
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
| A shape, value or activation the core cannot run | `nngen` |
| The Rust model differs from the trainer's | `nngen` (golden), `test` (`model_tests!`) |
| Generated model edited by hand or stale | `test` (the `nngen` host test runs `--check`) |
| `f64`, allocation or panic in `core-nn` | `nostd`, `forbidden`, `lint` |
| A point without its safety tests | review: the `point_tests!` line is part of a new point |
| The step's code grew | `hotpath` |
| The image does not fit | `size` |
| Replay diverges | `jsbsim` (`--tol 0`), your replay test |
| Parameter page | `docs` |
| Model too slow on the real board | only the bench (step 11) |
| Model wrong for this airframe | the arming check (strict) or the pre-arm line (hobby) |
