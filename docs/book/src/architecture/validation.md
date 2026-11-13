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
