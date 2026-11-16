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

What each of these proves and how to read a failure:
[Testing and measuring](../contributing/testing.md).
