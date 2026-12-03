# Connect a neural network

> **Status.** ADR-0054 (`docs/adr/0054-neural-network-in-the-loop.md`,
> Proposed). What exists today: the optional reference runner (stage
> NN1: `crates/core-nn`, `tools/nngen`, `tools/nn-train/golden.py`, the
> example model `models/example-mlp/`) and the core contract (stage NNa:
> the observation vector, the result contract, the five ports, the `NN_*`
> parameters, the log records and replay), all in the host build and in
> SITL. No board image carries the door yet (stage NNb). Everything
> marked *(planned, NNx)* is the design of a later stage, not code yet;
> each stage updates this page.

**Two switches.** The cargo feature `nn` of `core-autopilot` (and of
`core-types`, `core-control`, `oxi-log`) makes an image able to carry
the door; without it the step's machine code is that of a build without
the door, byte for byte, which is what every board image is today. In an
image with it, the parameter `NN_ENABLE` (0 by default) turns the door
on: at 0 the step does one branch for it, fills no snapshot and every
port reports off. The host workspace builds with the feature (as with
the plane class, through `paramgen`), so SITL, `logdec` and `replay`
have it.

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

- **`NN_SNAPSHOT`** (the topic is *planned, NNb*; the message exists):
  `core_types::nn::NnSnapshot`, from `Autopilot::nn_snapshot()` after
  `step` (`None` with `NN_ENABLE` 0). Fields: `schema`, `len`, `seq` (the
  step counter, wrapping `u32`), `t_us`, `flags`, `x: [f32; 64]` in raw
  SI units.
- **`NN_RESULT`** (the topic is *planned, NNb*; the message exists):
  `core_types::nn::NnResult`, given to the step as
  `Inputs::nn_result`. Fields: `port`, `len`, `seq` (of the snapshot it
  was computed from), `model_hash`, `ood` (inputs outside the training
  range), `y: [f32; 8]` in SI units. Both derive `oxi_plain::Plain`
  with `core-types`' `plain` feature, so they can cross a core.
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
normalisation. The table is declared once, in
`crates/core-autopilot/src/nn/signals.rs`, one line per signal; one fill
function (`nn/observation.rs`) builds the vector on the host and on the
board. The table below is that declaration (a test keeps them equal).
Schema 1:

| Index | Name | Unit | Group | Schema |
|---|---|---|---|---|
| 0 | `ATT_QW` | 1 | attitude | 1 |
| 1 | `ATT_QX` | 1 | attitude | 1 |
| 2 | `ATT_QY` | 1 | attitude | 1 |
| 3 | `ATT_QZ` | 1 | attitude | 1 |
| 4 | `RATE_X` | rad/s | rates | 1 |
| 5 | `RATE_Y` | rad/s | rates | 1 |
| 6 | `RATE_Z` | rad/s | rates | 1 |
| 7 | `RATE_SP_X` | rad/s | rate set point | 1 |
| 8 | `RATE_SP_Y` | rad/s | rate set point | 1 |
| 9 | `RATE_SP_Z` | rad/s | rate set point | 1 |
| 10 | `RATE_ERR_X` | rad/s | rate set point | 1 |
| 11 | `RATE_ERR_Y` | rad/s | rate set point | 1 |
| 12 | `RATE_ERR_Z` | rad/s | rate set point | 1 |
| 13 | `ATT_SP_QW` | 1 | attitude set point | 1 |
| 14 | `ATT_SP_QX` | 1 | attitude set point | 1 |
| 15 | `ATT_SP_QY` | 1 | attitude set point | 1 |
| 16 | `ATT_SP_QZ` | 1 | attitude set point | 1 |
| 17 | `ACC_X` | m/s2 | acceleration | 1 |
| 18 | `ACC_Y` | m/s2 | acceleration | 1 |
| 19 | `ACC_Z` | m/s2 | acceleration | 1 |
| 20 | `POS_ERR_N` | m | position error | 1 |
| 21 | `POS_ERR_E` | m | position error | 1 |
| 22 | `COLLECTIVE` | 1 | commands | 1 |
| 23 | `TORQUE_X` | 1 | commands | 1 |
| 24 | `TORQUE_Y` | 1 | commands | 1 |
| 25 | `TORQUE_Z` | 1 | commands | 1 |
| 26 | `MOTOR_0` | 1 | motors | 1 |
| 27 | `MOTOR_1` | 1 | motors | 1 |
| 28 | `MOTOR_2` | 1 | motors | 1 |
| 29 | `MOTOR_3` | 1 | motors | 1 |
| 30 | `MOTOR_4` | 1 | motors | 1 |
| 31 | `MOTOR_5` | 1 | motors | 1 |
| 32 | `MOTOR_6` | 1 | motors | 1 |
| 33 | `MOTOR_7` | 1 | motors | 1 |
| 34 | `BAT_V` | V | battery voltage | 1 |
| 35 | `BAT_A` | A | battery current | 1 |
| 36 | `HOVER_THRUST` | 1 | hover | 1 |

- **Units.** Attitude and its set point are quaternions (body to NED);
  rates and the acceleration (specific force) are body frame;
  `RATE_ERR` is set point minus rate; the position error is target
  minus estimate, north and east; collective and torque are the
  normalised commands (ADR-0030), the motors the commands 0..1.
- **`flags`:** bit 0 armed, 1 landed, 2 failsafe, 3 overloaded; bit
  `8 + g` the validity of group `g` in the order of the table's groups
  (attitude 0, rates 1, rate set point 2, attitude set point 3,
  acceleration 4, position error 5, commands 6, motors 7, battery voltage
  8, battery current 9, hover 10); bits 24..31 the flight mode's code.
- **Not in schema 1:** the velocity error (the core keeps no velocity
  target between steps) and vibration band energies (no filter computes
  them yet). Each is an appended line when the core has it.

Signals are only ever appended: a new line names the schema it came in,
and the schema is the newest line's (a line that names an older one
does not compile). An unknown value is `NaN` with its validity bit
clear. A model built for a newer schema than the image is refused at
boot *(planned, NNb)*. At most 64 inputs and 8 outputs; their build-time
setting from `[nn]` is *planned, NNb*.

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
feedforward. Ages are counted in steps and scaled from 1 kHz to the loop
rate.

Where each acts (`crates/core-autopilot/src/multirotor/nn/`, one file
per port, its envelope one `PortSpec` constant): the rate feedforward is
added to the torque after the rate PID (`control.rs`), the rate
set-point residual to every rate target (`core-control`), the
acceleration residual to the horizontal acceleration before the tilt
(`flight.rs`) and to the vertical one before the collective
(`control.rs`; components north, east, up), the hover-thrust correction
to the hover estimate the step uses. A port that is not acting adds
nothing at all, not a zero, so the loop's numbers are those of a build
without the door.

For every additive port, in order: the classical term is computed; your
term is clamped to the bound times `NN_<PORT>_GAIN`, slew-limited and
multiplied by the blend `b` (0 to 1 over `NN_RAMP_S` after the first
valid result in the air); on `None` (or landed) the last term decays
linearly to zero over 0.1 s; on a plausibility fault it is zero at once
and latched off until disarm. The faults built: at the bound, or a
network output that moves faster than the slew limit, for more than
0.5 s (an approach to a steady target is slew-limited by design and is
not one); more than 10 % of the steps of a 1 s window stale or refused.
The disagreement with a classical estimate is *planned* (no port has a
classical estimate of its own quantity yet). A port acts only armed and
not landed; the monitor scores at any time and never acts.

Parameters (reference: [Parameters](../reference/parameters.md),
"Neural network"): `NN_ENABLE`, `NN_<PORT>_MODE` (0 off by default, 1
shadow: checked, computed and logged, never applied; 2 active),
`NN_<PORT>_GAIN` (0..1, lowers the bound), `NN_<PORT>_HASH` (the model
whose results the port takes: the 32 bits of its hash as an `int32`),
`NN_RAMP_S`, `NN_STRICT` (0: problems drop the port and say why; 1: they
refuse arming, *planned, NNb*). `<PORT>` is `MON`, `RATE_FF`, `RATE_SP`,
`ACC`, `HOVER`.

**Status.** `Outputs::nn` holds each port's state (off, shadow,
standby, engaged, latched), its events of the step (engaged, latched,
model mismatch: bits, once per occurrence), the blend, the term (after
blend; in shadow what would be added; the monitor's score) and the age
of its newest valid result. The events are bits of the status, not
`Event` variants, so the event types of an image without the door stay
as they are; NNb turns them into notices.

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
3. Set `NN_ENABLE` 1, the port's `NN_<PORT>_HASH` to your model's hash
   and `NN_<PORT>_MODE` to 1 (shadow); watch the logged term and age;
   then 2 (active) at a small `NN_<PORT>_GAIN`.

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
  a logged input; `replay --nn-recompute` *(planned, a later stage)*
  rebuilds the snapshot sequence and re-runs your model on the host.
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
  vector on board (the function exists; the extraction command is
  *planned, a later stage*).
- **Ports:** window models fit the monitor, acceleration-residual and
  hover-thrust ports, not rate feedforward.

## When the door does not fit: extending it

(The vector's declaration and a new port exist since NNa; topics,
instances and sizes are *planned, NNb*.)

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
- `port_tests!(SPEC)` (exists; one line in each port's file): the
  bound and the gain, the slew, the ramp-in, the 0.1 s ramp-out of a lost
  source, the latch until disarm, a NaN, a stale and a future result,
  another model, off and shadow never acting, nothing on the ground.
- At the `step()` contract (`core-autopilot/src/tests_nn.rs`, with
  `--features nn`): with `NN_ENABLE` 0 every port is off; with every
  port off a result changes nothing, bit for bit; shadow logs and adds
  nothing; an active port adds exactly its bounded term; a stale result
  has no effect.
- **The log.** Schema 31 in a build with the door: a `STEP` record ends
  with the result when the step had one, an `OUTPUTS` record with the
  ports' status when one is not off; without them the records are schema
  30's, which such a build also reads. `logdec` writes `nn_result.csv`
  and `nn_ports.csv`; `replay` feeds the logged result and compares the
  ports' status, bit-exact (`tools/replay` tests). A `BLOCK` record has
  no room for a result: a step with one goes in a `STEP` record (the
  firmware's writer does that in NNb).
- A scenario that injects a stale, an out-of-bound and a non-finite
  result into a SITL flight *(planned: `sim-runner` has no result source
  yet; NNc)*.
- Gates: `bash tools/ci/gates.sh core` for the core side, and
  `cargo test -p core-autopilot --features nn`, `cargo clippy
  --all-targets --features nn -p core-autopilot` (the `test` gate runs
  the workspace, which has the feature through `paramgen`); `hotpath`
  and `size` show every board image unchanged; `hotpath` asks for a
  baseline only on a board that places an NN task.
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
