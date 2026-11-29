# Validation: SITL, replay, HIL

Plan §6.5 names four tools. Status:

| Tool | What it proves | Status |
|---|---|---|
| **SITL** (`sim-runner`) | The core flies a physics model, faster than real time, in CI | In use: flight, failsafe, compliance, mission, estimator and watchdog tests; TOML regression scenarios |
| **External simulator** (`oxi-simlink`) | The same core against an independent physics engine | JSBSim gate: hold, landing, and the replay of that flight bit-exact |
| **Replay** (`replay`) | A logged flight re-runs in the core and gives the same outputs | In use; the log header carries the whole `Config` (ADR-0006) |
| **SIH** (physics on the MCU) | The core on the real MCU without sensors | Not yet (`sim-physics` is already `no_std` for it) |
| **HIL** (`platform-hil`) | Real MCU, host physics over a link | Crate exists, not yet used |
| **Bench on hardware** | Drivers, timing, storage on a real board | GEPRC F405; boot bench and step timing reported over MAVLink |

## Determinism

Everything random in the core comes from one seed in `Config`
(ADR-0006); time is an argument; there is no global state. So the same
`Config` and the same `Inputs` give the same `Outputs`, which is what
replay checks with a tolerance of zero.

## What a result is allowed to say

A tool reports only what it looked at.

**A scenario run** (`sim-runner --scenario`) ends in one of three:
passed (exit 0), failed (1), invalid (2).

- **Every number finite, always** (DL255). After each step the runner
  looks at the motor and servo commands and at the plant's position,
  velocity, body rate and attitude. One value that is `NaN` or infinite
  stops the run and fails it (`[FAILED] every number finite`), whatever
  the scenario asserts: the plant reads a `NaN` command as zero. A `NaN`
  sample inside a `max_*` or `min_*` check fails that check; it used to
  be dropped by `f32::max`.
- **No evidence is not a pass** (DL256). A run is **invalid** when the
  scenario has no check, when a check's window held no step (`[NO
  EVIDENCE]`), or when an event was never applied. A file is refused at
  load when an event sits at or after `duration_s` (the last step is one
  period earlier) or a window starts there. A check with
  `after_touchdown_s` still fails without a touchdown: the missing
  touchdown is the failure.
- **Checks that only say "nothing bad happened"** (`events ... max = 0`,
  `no_touchdown`, an upper bound, `mode == Disarmed` at the end) also
  hold for a vehicle that never armed. A scenario needs a check its
  events must cause: an event with `min`, a height with `min` before the
  fault, a motor command with `min`. The survey
  `cargo test --release -p sim-runner evidence_survey -- --ignored --nocapture`
  lists the scenarios that still pass with none of their events applied;
  it listed five on 2026-11-26 and lists none now (DL257). It is a
  survey, not a gate: a scenario may pass it and still miss the evidence
  for one of its events.

**Replay** stops and reports instead of stepping on when the log is not
every step of one boot, and tells erased flash from damage
([log and replay](../subsystems/log-and-replay.md)).

**On another chip.** `extras/esp32-sih` runs the core with the simulated
vehicle in lockstep, as `sim-runner` does but with no `std` and no
allocation, on an ESP32 (Xtensa LX6), a chip the project has no board
for. The flight is one ground-station take-off to 2 m, a hover and a
landing; `cargo test` in that folder runs it on the host and the board
prints the same report on its serial port, so the heights, the
touchdown, the final mode and a sum of every motor command compare line
by line, beside the time of each step on that chip. The flight is two
halves, the plant (sensor models, physics) and the pilot (the core), that
exchange one plain message each way per step: on the chip they run on one
core, then on its two cores over `oxi-bus` `Smp` topics (the lane's first
run on silicon, ADR-0031), then with the pilot paced at a fixed tick as a
flight controller, and every run gives the host's flight bit for bit.
With the step's hot path placed in the chip's internal RAM by a linker
file (no source change) the paced run is a real 1 kHz loop. It
is a portability check outside the workspace and the gates (DL-new); its
README has the commands and the bench numbers.

Not covered yet (audit plan J.2, J.3): sensor delay and phase, a
degraded GNSS fix, and checks on the estimate's height and attitude
error.
