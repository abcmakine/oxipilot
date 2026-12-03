# Connect a neural network

> **Status.** ADR-0054 (`docs/adr/0054-neural-network-in-the-loop.md`,
> Proposed). What exists today is the optional reference runner (stage
> NN1): `crates/core-nn`, `tools/nngen`, `tools/nn-train/golden.py` and
> the example model `models/example-mlp/`; its commands below are real.
> Everything marked *(planned, NNx)* is the design of a later stage, not
> code yet; each stage updates this page.

Oxipilot does not decide which network you connect or what it is for.
It gives you a **door**: a standard observation vector out, a bounded
result in, through the OxiBus topics every other task already uses
(ADR-0031). The classical vehicle always flies; your network adds a
bounded term or a score on top of it. A result that is missing, late,
out of range or non-finite is `None`, and `None` is the vehicle as it
flies without a network. Read [Life of a control step](../architecture/control-step.md)
and [Timing](../architecture/timing.md) first.

```text
 control core, every step                         your network, anywhere
 state ──> NN_SNAPSHOT (observation vector) ────> a task, another core, an NPU,
                                                   a companion computer, SITL
 Inputs::nn_result <── NN_RESULT (port, seq, hash, y) <──┘
       │
 classical term ──> + clamp(bound) -> slew -> x blend ──> allocator -> output check -> motors
```

## The door

- **`NN_SNAPSHOT`** *(planned, NNa/NNb)*: published by the control step
  after `step`, one per step. Fields: `schema`, `len`, `seq` (the step
  counter), `t_us`, `flags`, `x: [f32; 64]` in raw SI units.
- **`NN_RESULT`** *(planned, NNa/NNb)*: published by whoever computes.
  Fields: `port`, `len`, `seq` (of the snapshot it was computed from),
  `model_hash`, `ood` (inputs outside the training range),
  `y: [f32; 8]` in SI units.
- The step reads the result with `latest()` and never waits for it. A
  result is ignored when it is older than its port's maximum age, from
  the future, from another model than the one expected at boot, of the
  wrong length, non-finite, or (in-loop ports) out of distribution.
- Two sources (say a firmware task and a companion) are two result
  instances; the board file chooses one at boot, and `boardlint` refuses
  two writers of one instance.
- A board that places no NN task builds the same image, byte for byte,
  as a build without the NN code (`hotpath`, `size`).

## The observation vector

One vector for every network, versioned by `schema`; your model picks
the indices it needs (listed in its own metadata) and owns its
normalisation. Schema 1 *(planned, NNa; the exact index table lands with
it)*:

| Group | Signals | Unit |
|---|---|---|
| Attitude | quaternion w, x, y, z | 1 |
| Rates | body rates; rate set point; rate error | rad/s |
| Attitude set point | quaternion | 1 |
| Acceleration | body acceleration | m/s² |
| Navigation | velocity error, position error (NaN when unknown) | m/s, m |
| Commands | collective, torque per axis, motor commands | normalised 0..1, -1..1 |
| Power | battery voltage, current | V, A |
| Vibration | band energies from the existing filters | (rad/s)² |
| Model | hover-thrust estimate | normalised |
| Flags (in `flags`) | armed, mode, landed, failsafe, overloaded, a validity bit per group | bits |

Signals are only ever appended. An unknown value is `NaN` with its
validity bit clear. A model built for a newer schema than the image is
refused at boot. At most 64 inputs and 8 outputs.

## The ports

A port is where a result may act. Its bound, slew limit and maximum age
are constants in the core; a parameter can lower them, never raise
them. No port reaches the motors: every term enters before the
allocator and the output check.

| Port | Effect | Hard bound | Slew | Max age at 1 kHz | Execution models |
|---|---|---|---|---|---|
| Monitor | score: events, text, log; pre-arm refusal under `NN_STRICT` 1 | no actuation | - | 200 steps | sync, split, async, companion |
| Rate feedforward | + torque per axis after the PID | 0.10 | 1.0 /s | 2 steps | sync (async only if it delivers in time) |
| Rate set-point residual | + `rate_sp_rps` | 0.5 rad/s | 10 rad/s² | 5 steps | sync, split, async |
| Acceleration residual | + acceleration set point | 1.5 m/s² horizontal, 0.15 x hover vertical | 10 m/s³ | 20 steps | sync, split, async, companion |
| Hover-thrust correction | + hover-thrust estimate | ±0.05 | 0.05 /s | 200 steps | sync, split, async, companion |

The maximum age is what decides where your network can run: a companion
round trip of several ms is fine for a monitor, useless for rate
feedforward.

For every additive port, in order: the classical term is computed; your
term is clamped, slew-limited and multiplied by the blend `b` (0 to 1
over `NN_RAMP_S` after the first valid result); on `None` the last term
decays to zero over 0.1 s; on a plausibility fault (at the bound or
slew-limited for 0.5 s, stale or ood over 10 % of a second, disagreement
with a classical estimate) it is zero at once and latched off until
disarm. Parameters *(planned, NNa)*: `NN_<PORT>_MODE` (0 off by default,
1 shadow, 2 advisory, 3 active), `NN_<PORT>_GAIN`, `NN_RAMP_S`,
`NN_STRICT` (0: problems drop the port and say why; 1: they refuse
arming).

## Path 1: a Python network on the simulator *(planned, NNc)*

The recommended first path: no firmware, no Rust.

1. Run the SITL with its MAVLink link:

   ```text
   cargo run --release -p sim-runner -- --mavlink 127.0.0.1:14550
   ```

   (This command exists today; carrying the snapshot and result messages
   over it is NNc.)
2. Your client (any language) receives the decimated snapshot message,
   runs the network, and sends the result back with the same `seq`, your
   `port` and `model_hash`.
3. Set `NN_<PORT>_MODE` to 1 (shadow) and watch the logged term and age;
   then 3 (active) at a small `NN_<PORT>_GAIN`.

The same client then talks to a real board over USB or a radio link
(companion computer); only ports with a maximum age of 20 steps and more
accept it.

### Over USB *(planned, NNc)*

Connect the companion (a Pi or a Jetson on the vehicle, or a PC on the
bench) to the board's USB port. The client is the same as on the
simulator. USB carries much more data than a serial link, but a
desktop OS adds a few ms of delay, sometimes over 10 ms.

Which ports a USB companion can feed:

- monitor and hover-thrust correction: yes;
- acceleration residual: only marginally;
- rate feedforward: no, refused at boot with `NN off: latency`.

If the cable is pulled, the network's term fades out within 0.1 s and
the vehicle flies on the classical controller. When the cable comes
back, `NN_STRICT` decides what happens:

- strict: the port stays off until disarm;
- hobby: the port ramps back in.

## Path 2: in the firmware with the reference runner

`core-nn` runs a small dense MLP (ReLU, hard-tanh, identity) in plain
Rust, bit for bit the same on the host and the board. Using it is
optional: your own runtime can publish `NN_RESULT` just as well.

**Try the example** (exists today):

```text
cargo run -p nngen -- --check            # the generated files are current
cargo test -p core-nn --test models      # model_tests!(example_mlp)
```

**Your own model** (exists today up to the test):

1. Export `models/<name>/model.json` (format `oxipilot-mlp-1`):

   ```text
   { "format": "oxipilot-mlp-1", "name": "<name>",
     "origin": "where the training data came from", "licence": "licence of the weights",
     "inputs":  [ { "name": "gyro_x", "unit": "rad/s", "mean": 0, "scale": 0.5, "min": -6, "max": 6 }, ... ],
     "outputs": [ { "name": "score_a", "unit": "1", "scale": 0.5, "offset": 0.5 }, ... ],
     "layers":  [ { "activation": "relu", "weights": [[w per input] per output], "bias": [b per output] }, ... ] }
   ```

   An input is clamped to `min..max` (counted as ood if outside), then
   becomes `(x - mean) * scale`; an output is `y * scale + offset`.
   `weights` is PyTorch's `Linear.weight`. The observation indices the
   model reads join this file in NNa *(planned)*. An example export from
   PyTorch (yours to keep outside the repository; training is not part
   of Oxipilot):

   ```python
   import json, torch
   acts = {torch.nn.ReLU: "relu", torch.nn.Hardtanh: "hardtanh"}
   mods, layers = list(net), []
   for k, m in enumerate(mods):
       if isinstance(m, torch.nn.Linear):
           nxt = mods[k + 1] if k + 1 < len(mods) else None
           layers.append({"activation": acts.get(type(nxt), "identity"),
                          "weights": m.weight.tolist(), "bias": m.bias.tolist()})
   ```

   ONNX input to `nngen` is *(planned, NNd)*.
2. Golden vectors `models/<name>/golden.json`
   (`{ "inputs": [[...]], "outputs": [[...]] }`, raw units, 1 to 256
   pairs): from your trainer, or from the independent reference pass:

   ```text
   python tools/nn-train/golden.py models/<name> --count 32
   ```

3. Generate and test:

   ```text
   cargo run -p nngen -- models/<name>
   cargo test -p core-nn --test models <module>
   cargo run -p nngen -- --check
   ```

   `nngen` refuses a shape that does not chain, a non-finite value, an
   unknown activation, a missing origin or licence, or a golden output
   the Rust model does not reproduce; it prints MACs, parameters and
   weight bytes. Commit the model folder with the generated
   `crates/core-nn/src/models/<module>.rs` and the two list lines.
4. Run it in an execution model *(planned, NNb)*: synchronous in the
   step if its MACs fit the board's per-step budget, split across steps,
   or as a task on the NN executor (below).

## For a pilot: trying a network *(planned, NNe)*

A pilot who flies the ordinary firmware can try a network one day
without building anything, on any board whose release image is
NN-capable:

1. Get a model file (a `.oxnn` file: weights, layer table, the signals
   it reads, the port it feeds, its hash) from whoever published it.
2. In OxiDeck, disarmed: *Neural networks* → *Load model*. OxiDeck shows
   what the model reads, which port it feeds, how much of the board's
   budget it uses, and refuses a file the board cannot run, in words.
3. Set `NN_ENABLE` to 1 and the port to **shadow**; reboot. The network
   runs and is logged, but does not touch the vehicle. Fly and look at
   what it would have done.
4. Set the port to **active** at a small gain. The port's hard bound
   stays whatever the gain; a stale or wrong result fades out in 0.1 s
   and the classical controller carries on.
5. To stop: `NN_ENABLE` 0. The vehicle is the ordinary vehicle again.

## Placing it on a board *(planned, NNb)*

- **Budget.** `[nn]` in the MCU table: `step_macs_per_ms`,
  `window_bytes`, `backend`; a board file may only lower them. A port
  whose source does not fit is off at boot with `NN off: budget`.
- **The task.** An NN task is listed in `crates/firmware/tasks.toml`
  (it reads `NN_SNAPSHOT`, publishes `NN_RESULT`, `movable = true`) and
  placed by the board file's `[placement]`.
- **One core (F405, H743).** Never on the I/O executor: it is
  cooperative, and a long inference would hold RC (a failsafe), GNSS and
  MAVLink. The task gets its own interrupt executor on a free `swi` of
  the MCU table, below the I/O executor (`0x70`) and above the thread-mode
  log writer; it yields between layers or chunks, keeps under its duty
  cycle and pauses while `system_overloaded` is set. The F405 table needs
  a second free `swi` for this (NNb).
- **Another core (H757, symmetric chips).** The step stays on the
  control core; the task runs on another core over the `Smp` or `Shm`
  lane, polling on its own timer or woken by the chip's doorbell.

## Networks that need a time window

- **The task keeps the window, the step does not.** A topic has depth
  `N`; each reader has its own cursor and a loss count. Your task reads
  every snapshot (or every k-th) and keeps the window in its own RAM. A
  loss count above 0 marks the window incomplete; your model's metadata
  says whether it may run with a gap.
- **Window RAM is a budget:** `window_bytes` in `[nn]`. Example: 2 s x
  100 Hz x 16 signals x 4 B = 12.8 KB, fine on an H7, tight on an F405.
- **No buffer at all:** a recurrent model (a GRU state, running
  statistics) carries history in its state. It is reset on arm, on a
  mode change and on a gap. Replay stays bit-exact because the result is
  a logged input; `replay --nn-recompute` *(planned, NNa)* rebuilds the
  snapshot sequence and re-runs your model on the host.
- **Use the slow features:** band energies and the hover-thrust
  estimate are already in the vector, so a window model can run at a
  low rate.
- **Companion bandwidth:** 921600 baud is about 90 KB/s; the raw vector
  at 1 kHz is 256 KB/s. The companion gets a decimated snapshot (for
  example 100 Hz x 32 floats = 12.8 KB/s) and keeps the window. For
  full-rate data it can read the USB flight-log stream (ADR-0028) with
  the `crates/log` and `logdec` decoders, aligned by step `seq`, and
  send the result back over MAVLink. That stream is the boot's log
  destination (`LOG_DEST` = USB), so it needs a USB cable and that boot
  writes no flash log: your companion holds the only copy.
- **Train on what the board sees:** extract training features from
  `.oxl` logs through replay, with the same function that builds the
  vector on board *(planned, NNa)*.
- **Ports:** window models fit the monitor, acceleration-residual and
  hover-thrust ports, not rate feedforward.

## When the door does not fit: extending it *(planned, NNa and NNb)*

Only the safety envelope is fixed (ports, bounds, ages, fallback, the
logged result). Everything else is extended by a declaration
([ADR-0054](../../../adr/0054-neural-network-in-the-loop.md) section 11):

| You need | Do this |
|---|---|
| A signal the vector does not have | read its OxiBus topic directly from your task (declared in `tasks.toml`), or append one line to the vector's declaration |
| Raw data at full rate (IMU, ESC rpm) | read the sensor's topic in your task; the step is not involved |
| Your network to estimate a quantity (airspeed, wind, thrust) | publish it as a virtual sensor on that sensor's topic; the estimator's own gates decide whether to use it |
| Your network to act where no port exists | add a port: one declaration in the loop's file with its bound, slew limit, maximum age and `port_tests!` |
| A result for the ground station or the log only | publish it on a topic of your own; the link task sends it over MAVLink |
| More inputs or outputs than 64 / 8 | set `NN_OBS_MAX` / `NN_OUT_MAX` in the board's `[nn]` table |
| Several networks | one result instance per source; each may feed several ports |
| Another runtime, an NPU, another computer | publish the result contract from it; the reference runner is optional |

## Testing and replay

- `model_tests!` (exists): golden outputs match the trainer, non-finite
  input gives `None`, two runs give the same bits, ood is counted, the
  hash is the tables' hash, `MACS` is right.
- `port_tests!` *(planned, NNa)*: bound, slew, stale ramp-out over
  0.1 s, other model ignored, port off equals no network bit for bit,
  latch until disarm.
- A scenario that injects a stale, an out-of-bound and a non-finite
  result must show the classical flight continuing; a SITL run with
  logged results replays with `--tol 0` *(planned, NNa)*.
- Gates: `bash tools/ci/gates.sh core` for the core side; `hotpath`
  asks for a baseline only on a board that places an NN task.
- On a real board the coordinator benches first (DL303): step time with
  the network absent and present, RC and MAVLink latency, then shadow,
  then active at a small gain.

## What the autopilot guarantees, and what it refuses

| Guarantees | Refuses |
|---|---|
| the classical path runs every step | a result older than the port's maximum age |
| your term never exceeds the port's hard bound | a result from another model hash or schema |
| a lost source ramps out over 0.1 s, a fault latches off | non-finite or out-of-distribution output (in-loop ports) |
| the step never waits for your network | two writers of one result instance |
| replay is bit-exact (results are logged inputs) | an NN task on the I/O executor |
| a board without NN pays nothing | a budget above the MCU's; arming under `NN_STRICT` 1 with a mismatch |
| | a full controller or a motor output (that needs its own ADR) |
