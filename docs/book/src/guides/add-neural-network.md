# Connect a neural network

> **Status.** ADR-0054 (`docs/adr/0054-neural-network-in-the-loop.md`,
> Proposed). What exists today: the optional reference runner (stage
> NN1: `crates/core-nn`, `tools/nngen`, `tools/nn-train/golden.py`, the
> example model `models/example-mlp/`), the core contract (stage NNa:
> the observation vector, the result contract, the five ports, the `NN_*`
> parameters, the log records and replay), the firmware door (stage NNb:
> NN-capable images for the Cube Orange and the GEPRC F405, the NN topics,
> the NN executor with the reference runner) and the MAVLink door (stage
> NNc: `OXI_NN_SNAPSHOT` and `OXI_NN_RESULT` on the board's links and on
> `sim-runner --mavlink`). Everything marked *(planned, NNx)* is the
> design of a later stage, not code yet; each stage updates this page.

**Two switches.** The cargo feature `nn` of `core-autopilot` (and of
`core-types`, `core-control`, `oxi-log`) makes an image able to carry
the door; without it the step's machine code is that of a build without
the door, byte for byte. A board image gets it when its `[nn]` budget is
above zero (below, "Placing it on a board"): the Cube Orange and the
GEPRC F405 today. In an image with it, the parameter `NN_ENABLE` (0 by
default) turns the door on: at 0 the step does one branch for it (the
ports' code is out of line), fills no snapshot and every port reports
off. The host workspace builds with the feature (as with the plane
class, through `paramgen`), so SITL, `logdec` and `replay` have it.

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

- **`NN_SNAPSHOT`** (topic `nn_snapshot`, static `nn::SNAPSHOT` in the
  firmware, depth 2): `core_types::nn::NnSnapshot`, from
  `Autopilot::nn_snapshot()`, published by the control interrupt after
  `step` and after the motors (`None` with `NN_ENABLE` 0: nothing is
  published). Fields: `schema`, `len`, `seq` (the step counter, wrapping
  `u32`), `t_us`, `flags`, `x: [f32; 64]` in raw SI units.
- **`NN_RESULT`** (topics `nn_result`, instance 0, the on-board runner,
  and `nn_result_1`, instance 1, a companion over MAVLink; depth 2 each):
  `core_types::nn::NnResult`, given to the step as
  `Inputs::nn_result`. Fields: `port`, `len`, `seq` (of the snapshot it
  was computed from), `model_hash`, `ood` (inputs outside the training
  range), `y: [f32; 8]` in SI units. Both derive `oxi_plain::Plain`
  with `core-types`' `plain` feature, so they can cross a core.
- The step reads the result with `latest()` and never waits for it. A
  result is ignored when it is older than its port's maximum age, from
  the future, from another model than the one expected at boot, of the
  wrong length, non-finite, or (in-loop ports) out of distribution.
- Two sources are two result instances, one writer each. Which one a
  port takes is a parameter, `NN_<PORT>_SRC` (0 the on-board runner, 1
  a companion), runtime data like the hash. The control interrupt hands
  the step one result a step: the newest of each instance not handed
  over yet, if its port takes that instance (a second instance's waits
  for the next step; one for a port that takes the other instance is
  dropped and counted).
- A board without the capability builds the same image, byte for byte,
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
added to the torque after the rate PID (`multirotor/control.rs`), the rate
set-point residual to every rate target (`core-control`), the
acceleration residual to the horizontal acceleration before the tilt
(`flight.rs`) and to the vertical one before the collective
(`multirotor/control.rs`; components north, east, up), the hover-thrust correction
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
whose results the port takes: the **low 24 bits** of its hash, 0 to
16777215; a MAVLink parameter travels as a `float`, exact only up to
2^24, so a full 32-bit hash set from a ground station would never
match), `NN_<PORT>_SRC` (the result instance it takes, 0 or 1),
`NN_RAMP_S`, `NN_STRICT` (0: problems drop the port and say why; 1: they
also refuse arming, see
[the boot check](#the-boot-check-and-nn_strict)). `<PORT>` is `MON`,
`RATE_FF`, `RATE_SP`, `ACC`, `HOVER`. The platform's side: `NN_RUN_HZ`, `NN_RUN_PORT`,
`NN_RUN_IN0`..`NN_RUN_IN5`, `NN_DUTY_MAX` (the on-board runner, below)
and `NN_TX_HZ` (the companion link).

**Seeing it on the bench, disarmed.** A port in shadow (mode 1) judges
every result also disarmed and landed, and never acts. Its state, age
and term are in `OUTPUTS` (the log); every port also counts what it took
and why it refused (`Autopilot::nn_tally`: another hash, too old or from
the future, non-finite, wrong length, out of distribution; not logged).
With `NN_ENABLE` 1 the board sends three `STATUSTEXT` lines in turn,
one every 2 s:

```text
nn mon shadow src0 age 3 y0 0.412            the first port not off: state, source, age (steps), first term
nn ok 1234 stale 0 hash 0 nan 0 len 0 ood 0  every port's counts: taken, refused by reason
nn run 9us 0.05% n 1234 tx 0 rx 0            the runner: state, last inference, duty; link: sent, received
```

The runner's state is `idle` (`NN_ENABLE` 0 or `NN_RUN_HZ` 0), `run`,
`overload` (paused), `duty` (over `NN_DUTY_MAX`) or `fail`; ` sk N`
follows when turns were skipped or results dropped for their source
(or for a port that fails its boot check).

### The boot check and `NN_STRICT`

Before a port is handed a result, the board checks that its source can
feed it (`boot::check` in `core-autopilot/src/multirotor/nn/boot.rs`, a
pure function of the port, the parameters, the loop rate and what the
image carries: the on-board runner's model and the board's `[nn]`
budget). The verdicts, in this order:

| Text | When |
|---|---|
| `NN off: <port> no source` | `NN_<PORT>_SRC` 0 and the image has no runner, `NN_RUN_HZ` is 0, or `NN_RUN_PORT` is another port |
| `NN off: <port> input <n> index <i>` | an `NN_RUN_INn` is not an index of the observation vector |
| `NN off: <port> model <got> != <want>` | the runner's model hash is not `NN_<PORT>_HASH` (low 24 bits, hex) |
| `NN off: <port> latency` | a companion (`_SRC` 1) for the rate feedforward or the rate set-point residual (a maximum age under 20 steps at 1 kHz), or a runner whose period is longer than the port's maximum age (50 Hz is 20 steps; the rate feedforward takes 2) |
| `NN off: <port> budget` | the runner's MACs times `NN_RUN_HZ` above `NN_DUTY_MAX` of the board's MACs per ms (`[nn] step_macs_per_ms`) |

A port that fails is handed no result, so it stays in standby and adds
nothing; the vehicle flies classically. The board says the line once (a
WARNING `STATUSTEXT`) for each port whose mode is not 0, again when the
reason changes and after `NN_ENABLE` went to 0 and back; it checks once
a second against the parameters as they are, so fixing a binding
parameter clears it without a reboot. A companion's model is known only
from its results, which the port refuses by hash.

With `NN_STRICT` 1 (and `NN_ENABLE` 1) an arm is also refused for the
first port in **active** mode (2) that

- fails its boot check: `NnBudget` (latency or budget) or
  `NnModelMismatch` (model or input);
- last refused a result of another model: `NnModelMismatch`;
- has no fresh valid result (its source is silent, or every result is
  refused): `NnNoSource`. For the monitor this means nothing watches.

The texts are `arm refused: NN model mismatch (NN_STRICT 1)`,
`NN over budget or late (NN_STRICT 1)` and
`NN port has no result (NN_STRICT 1)` (row 11b of the
[arming table](../subsystems/modes-and-failsafe.md#arming)). A port off
or in shadow never refuses; nor does `NN_STRICT` 0, the default. The
monitor has no score threshold yet: it refuses only when it is not fed.

**Status.** `Outputs::nn` holds each port's state (off, shadow,
standby, engaged, latched), its events of the step (engaged, latched,
model mismatch: bits, once per occurrence), the blend, the term (after
blend; in shadow what would be added; the monitor's score) and the age
of its newest valid result. The events are bits of the status, not
`Event` variants, so the event types of an image without the door stay
as they are; NNb turns them into notices.

## Path 1: a Python network on the simulator

The recommended first path: no firmware, no Rust.

1. Run the SITL with its MAVLink link:

   ```text
   cargo run --release -p sim-runner -- --mavlink 127.0.0.1:14550
   ```

2. Your client (any language) receives `OXI_NN_SNAPSHOT` (id 54600) at
   `NN_TX_HZ`, runs the network, and sends `OXI_NN_RESULT` (id 54601)
   back with the snapshot's `seq`, your `port`, the port's `len` and your
   `model_hash`. Both messages, field by field: [MAVLink reference](../reference/mavlink.md),
   "Neural-network companion".
3. Set `NN_ENABLE` 1, `NN_TX_HZ` (50, say), the port's `NN_<PORT>_SRC`
   to 1, its `NN_<PORT>_HASH` to the low 24 bits of your model's hash
   and `NN_<PORT>_MODE` to 1 (shadow); watch the logged term and age;
   then 2 (active) at a small `NN_<PORT>_GAIN`.

The same client then talks to a real board over USB or a radio link
(companion computer); only ports with a maximum age of 20 steps and more
accept it.

**A client in the Python standard library** (yours to copy; the
repository does not build or ship it). It sets the parameters, answers
every snapshot with a monitor score, and prints the board's `nn` lines.
`python nn_client.py udp` for the SITL, `python nn_client.py COM7` (or
`/dev/ttyACM0`) for a board on USB; close the ground station first, a
serial port has one owner.

```python
import os, socket, struct, sys, time

SNAP_ID, SNAP_CRC = 54600, 153      # OXI_NN_SNAPSHOT
RES_ID, RES_CRC = 54601, 235        # OXI_NN_RESULT
PARAM_SET_ID, PARAM_SET_CRC = 23, 168
TEXT_ID, TEXT_CRC = 253, 83         # STATUSTEXT
KNOWN = {SNAP_ID: SNAP_CRC, TEXT_ID: TEXT_CRC}
HASH = 0x123456                     # your model: the port compares the low 24 bits
PORT, PORT_LEN = 0, 1               # the monitor: one output

def crc16(data, crc=0xFFFF):        # CRC-16/MCRF4XX
    for b in data:
        t = (b ^ crc) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc

out_seq = 0
def frame(msgid, extra, payload):   # MAVLink 2, unsigned, from system 255
    global out_seq
    while len(payload) > 1 and payload[-1] == 0:
        payload = payload[:-1]      # trailing zeros are cut
    body = bytes([len(payload), 0, 0, out_seq & 0xFF, 255, 190])
    body += msgid.to_bytes(3, "little") + payload
    out_seq += 1
    return b"\xfd" + body + struct.pack("<H", crc16([extra], crc16(body)))

def frames(buf):                    # ([(msgid, payload)], the rest of buf)
    out = []
    while True:
        i = buf.find(b"\xfd")
        if i < 0:
            return out, b""
        buf = buf[i:]
        if len(buf) < 12:
            return out, buf
        n = buf[1]
        total = 12 + n + (13 if buf[2] & 1 else 0)
        if len(buf) < total:
            return out, buf
        msgid = int.from_bytes(buf[7:10], "little")
        extra = KNOWN.get(msgid)
        if extra is None:
            buf = buf[total:]       # a message this client does not read
        elif crc16([extra], crc16(buf[1:10 + n])) == struct.unpack_from("<H", buf, 10 + n)[0]:
            out.append((msgid, buf[10:10 + n]))
            buf = buf[total:]
        else:
            buf = buf[1:]           # a bad CRC: look for the next start

class Udp:                          # the SITL sends to 127.0.0.1:14550
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 14550))
        self.s.settimeout(0.1)
        self.peer = None
    def read(self):
        try:
            data, self.peer = self.s.recvfrom(4096)
            return data
        except socket.timeout:
            return b""
    def write(self, b):
        if self.peer:
            self.s.sendto(b, self.peer)

class UsbPort:                      # USB CDC: no baud rate to set
    def __init__(self, name):
        self.posix = name.startswith("/")
        if self.posix:
            import tty
            self.fd = os.open(name, os.O_RDWR | os.O_NOCTTY)
            tty.setraw(self.fd)
        else:
            self.f = open(r"\\.\%s" % name, "r+b", buffering=0)
    def read(self):                 # Windows: the standard library cannot ask
        return os.read(self.fd, 4096) if self.posix else self.f.read(1)
    def write(self, b):
        os.write(self.fd, b) if self.posix else self.f.write(b)

def network(x):                     # yours: here, the body rates' squared length
    return x[4] * x[4] + x[5] * x[5] + x[6] * x[6]

def main():
    link = Udp() if sys.argv[1] == "udp" else UsbPort(sys.argv[1])
    buf, configured = b"", False
    while True:
        buf += link.read()
        got, buf = frames(buf)
        if not configured and (got or isinstance(link, UsbPort)):
            for name, v in (("NN_ENABLE", 1), ("NN_MON_MODE", 1), ("NN_MON_SRC", 1),
                            ("NN_MON_HASH", HASH & 0xFFFFFF), ("NN_TX_HZ", 50)):
                p = struct.pack("<fBB16sB", float(v), 1, 1, name.encode(), 6)
                link.write(frame(PARAM_SET_ID, PARAM_SET_CRC, p))
                time.sleep(0.05)    # one at a time: the vehicle takes a few a step
            configured = True
        for msgid, p in got:
            if msgid == TEXT_ID:
                text = p[1:51].split(b"\0")[0].decode(errors="replace")
                if text.startswith("nn "):
                    print(text)
                continue
            p = p.ljust(255, b"\0")  # the cut zeros back
            t_us, seq, flags = struct.unpack_from("<QII", p, 0)
            x = struct.unpack_from("<59f", p, 16)
            schema, n = struct.unpack_from("<HB", p, 252)
            y = [network(x[:n])] + [0.0] * 7
            r = struct.pack("<II8fBBB", seq, HASH, *y, PORT, PORT_LEN, 0)
            link.write(frame(RES_ID, RES_CRC, r))

main()
```

On Windows the standard library reads the port one byte at a time;
with `pyserial` installed, `serial.Serial("COM7", timeout=0.01)` in
place of `UsbPort` reads what is waiting. On the SITL no `nn` lines come
(the bridge sends none); watch `OUTPUTS` in the log, or the result's age
in your client.

### Over USB

Connect the companion (a Pi or a Jetson on the vehicle, or a PC on the
bench) to the board's USB port. The client is the same as on the
simulator: the board's link task sends `OXI_NN_SNAPSHOT` at `NN_TX_HZ`
(the telemetry is then paced by the clock, as with the log stream) and
publishes every `OXI_NN_RESULT` as result instance 1. USB carries much
more data than a serial link, but a desktop OS adds a few ms of delay,
sometimes over 10 ms.

Which ports a USB companion can feed:

- monitor and hover-thrust correction: yes;
- acceleration residual: only marginally;
- rate feedforward: no, refused at boot with `NN off: latency`.

If the cable is pulled, the network's term fades out within 0.1 s and
the vehicle flies on the classical controller. When the cable comes
back, `NN_STRICT` decides what happens:

- strict: the port stays off until disarm *(planned)*;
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
4. Run it in an execution model: as a task on the NN executor (built:
   the reference runner below runs `example_mlp` there); synchronous in
   the step or split across steps *(planned)*.

**The on-board runner** (stage NNb, every NN-capable image):
`crates/firmware/src/nn.rs`, `runner`, on the NN executor. At
`NN_RUN_HZ` (50 by default; 0 stops it) it takes the newest snapshot it
has not run, reads its six inputs at the observation indices
`NN_RUN_IN0`..`NN_RUN_IN5`, runs `example_mlp` one layer per turn
(`core_nn::pass::Pass`, bit for bit the one-call result) with a yield
between, and publishes result instance 0 for port `NN_RUN_PORT` (0, the
monitor, by default) with the snapshot's `seq`, the model's hash
(`0xAD6CA29B`: `NN_MON_HASH` 7119515, its low 24 bits) and its `ood`. A
non-finite (unknown) input is taken as 0 and counted in `ood`. The
default inputs follow what `example_mlp` was declared with: `RATE_X`,
`RATE_Y`, `RATE_Z` (4, 5, 6) for its three gyro inputs, `MOTOR_0` (26)
for its throttle (known also disarmed, unlike `COLLECTIVE`), `BAT_V`
(34) for its battery voltage and `BAT_A` (35) for its vibration input
(schema 1 has no vibration signal; the current is in a similar range).
It measures its own compute time with the cycle counter, skips a turn
when its share of the last second is over `NN_DUTY_MAX` (50 %), and
pauses while the loop's load is at or above 80 %. `example_mlp` is 64
MACs: one inference takes a few µs.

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

## Placing it on a board

- **Budget.** `[nn]` in the MCU table: `step_macs_per_ms`,
  `window_bytes`, `backend` (`cpu`, `npu`, `none`); the H743 has 5000,
  32768, `cpu`, the F405 500, 4096, `cpu` (conservative, to be measured
  on the bench), the others none. A board file may only lower them; its
  own `[nn]` with `backend = "none"` (or `step_macs_per_ms = 0`) turns
  the door off for that board (the Kakute H7, the Crazyflie and the
  example F405 do, so their images stay as they were). `boardlint`
  refuses a board value above its MCU's and an unknown backend. An image
  is NN-capable when the budget left is above zero: `tools/fw-build.sh`
  then builds with the firmware's feature `nn`, and its `build.rs`
  refuses a build where the feature and the files disagree. The
  per-port budget check (`NN off: budget`) is in
  [the boot check](#the-boot-check-and-nn_strict).
- **The task.** `crates/firmware/tasks.toml` lists the NN task (`nn`:
  reads `nn_snapshot`, publishes `nn_result`, `executor = "nn"`) and the
  three NN topics with `when = "nn"`: an entry whose capability the image
  lacks is not in it, nor is any reference to it (`oxi_board::placement`,
  `TaskManifest::for_capabilities`). The MCU's `[placement_default]` puts
  it on the NN executor (`nn = ["nn"]`).
- **One core (F405, H743).** Never on the I/O executor: it is
  cooperative, and a long inference would hold RC (a failsafe), GNSS and
  MAVLink. The task gets its own interrupt executor (`NN_EXECUTOR`,
  generated by `build.rs`) on the second `swi` of the MCU table, at
  `0x80`: below the I/O executor (`0x70`) and above the thread-mode log
  writer. The F405 table's second `swi` is `UART5` (its driver takes no
  UART interrupt: polled transmit, DMA receive, as for `UART4`), the
  H743's is `CEC`. It yields between layers, keeps under its duty cycle
  and pauses while the loop is overloaded.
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

(The vector's declaration and a new port exist since NNa, the topics
and the two result instances since NNb; sizes from `[nn]` are
*planned*.)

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
- At the `step()` contract (`core-autopilot/src/tests/nn.rs`, with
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
  no room for a result: a step with one goes in a `STEP` record of its
  own, after the block so far (the firmware's writer, both log modes).
- `sim-runner --mavlink` takes `OXI_NN_RESULT` as the board does
  (`mavlink_link` test: a companion gets the snapshots and its result
  reaches the monitor). A scenario that injects a stale, an
  out-of-bound and a non-finite result into a SITL flight is *planned*.
- Gates: `bash tools/ci/gates.sh core` for the core side, and
  `cargo test -p core-autopilot --features nn`, `cargo clippy
  --all-targets --features nn -p core-autopilot` (the `test` gate runs
  the workspace, which has the feature through `paramgen`); `hotpath`
  and `size` show every board image without the capability unchanged;
  `hotpath` asks for a new baseline only on an NN-capable board.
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
