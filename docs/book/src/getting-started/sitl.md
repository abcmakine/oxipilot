# Simulation (SITL) and replay

The simulator runs the real core in lockstep with a physics model, faster
than real time. Physics, vehicles and sensor models (`sim/physics`,
`sim/vehicles`, `sim/sensors`) are Apache-2.0; the runner (`sim/runner`)
links the core and is GPL.

```sh
cargo run --release -p sim-runner -- --alt 10 --duration 3            # one flight
cargo run --release -p sim-runner -- --duration 3 --log target/u.oxl # with an input-complete log
cargo run --release -p replay -- target/u.oxl                         # re-run the log in the core
cargo run --release -p sim-runner -- --scenario scenarios             # TOML regression scenarios
bash tools/ci/kapilar.sh jsbsim                                       # flight in JSBSim (venv: target/simvenv)
```

Scenario exit codes: 0 passed, 1 failed, 2 invalid scenario; both 1 and 2
break the gate.

The runner also speaks MAVLink 2 over UDP, so a ground station (OxiDeck)
can fly the simulated vehicle. Fault injection is part of the runner API:
corrupted IMU, wind gusts, a hung core (the [virtual watchdog](../subsystems/firmware-boot.md#watchdog)).

The runner's `rate_hz` sets the loop (and physics) rate; the nano vehicle
tests (`sim/runner/src/tests_nano.rs`) fly the nano plant at 500 Hz, as
its board runs, only through MAVLink as the ground station will: arm,
AltHold, `MANUAL_CONTROL` virtual sticks (throttle up to 0.3 m on the
telemetry height, then centred), `NAV_LAND`; and a link loss (the sticks
stop) with `FS_HOLD_T` 0. GNSS and compass are off (barometer-only
height, the barometer at its driver's 1.3 Pa noise). Measured there
(seeds 41..44, simulation only, with 0.2 m/s gusts):

| Run | Height error in a 5 s hover at 0.3 m | Tilt max | Touchdown |
|---|---|---|---|
| hop, hover, `NAV_LAND` | 0.064 m (mean height 0.256 m) | 1.23 deg (0.73 on the way down) | 0.61 m/s |
| link loss after the hover (RC loss 1.0 s after the last stick) | - | 2.58 deg | 0.69 m/s |
| hop with model error (+20 % mass, -15 % thrust, +30 % inertia, +50 % motor lag) | 0.159 m | 1.12 deg | 0.51 m/s |

The height error is mostly the barometer: the estimate sits about 0.1 m
off the true height from the ground on. The TOML scenarios have no
stick or command events yet, so these are Rust tests.

What each of these proves and how to read a failure:
[Testing and measuring](../contributing/testing.md).
