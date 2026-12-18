# Simulation (SITL) and replay

The simulator runs the real core in lockstep with a physics model, faster
than real time. Physics, vehicles and sensor models (`sim/physics`,
`sim/vehicles`, `sim/sensors`) do not depend on the core; the runner
(`sim/runner`) links the core.

```sh
cargo run --release -p sim-runner -- --alt 10 --duration 3            # one flight
cargo run --release -p sim-runner -- --duration 3 --log target/u.oxl # with an input-complete log
cargo run --release -p replay -- target/u.oxl                         # re-run the log in the core
cargo run --release -p sim-runner -- --scenario scenarios             # TOML regression scenarios
cargo run --release -p sim-runner -- --vehicle plane --duration 30    # the plane plant gliding (or flying-wing)
bash tools/ci/gates.sh jsbsim                                       # flight in JSBSim (venv: target/simvenv)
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
off the true height from the ground on.

The **commanded** flight (ADR-0024 D2 option B, 2026-11-19): `RC_NEED`
0, no RC transmitter at all, the ground station's 1 Hz heartbeat, arm,
`NAV_TAKEOFF` param7 0.3, `NAV_LAND`; the height loop is on board
(seeds 51..53, the same plant and gusts):

| Run | Result |
|---|---|
| take-off, 5 s hover, `NAV_LAND` | 90 % of 0.3 m in 1.30 s, highest 0.337 m; hover height error 0.046 m, tilt 2.72 deg; touchdown 0.65 m/s; horizontal drift 4.7 m in the 5 s (no position: the vehicle goes with its tilt error and the air) |
| ground station closed in the hover | loss seen 2.9 s after the close (3 s after the last heartbeat), landed in place, 0.65 m/s |
| ground station silent from 2.5 s before the take-off | loss 3.00 s after the last heartbeat at 0.15 m in the climb, landed, 0.69 m/s |

The same flights as TOML scenarios (`scenarios/gcs/`, the `scenarios`
gate): `commanded_hop_and_land`, `link_loss_in_hover`,
`link_loss_on_the_ground` (`command` and `gcs_link_up` / `gcs_link_down`
events; [Testing](../contributing/testing.md#scenarios)).

Other event kinds (the format's authority is the module comment of
`sim/runner/src/scenario.rs`; the kinds are in `scenario_events.rs`): `param` (`param`, `value`: the ground
station sets a parameter, which the core may refuse;
`scenarios/gcs/param_rejected_return_alt.toml`); `remote_id`
(`healthy`) and `remote_id_off` (the transmitter reports every step, or
goes silent), with `remote_id_required = true` in `[scenario]` making
the core need it to arm
(`scenarios/compliance/remote_id_silent_refuses_arm.toml`);
`clock_jump` (`jump_s`: the next step is stamped that far ahead, the
following ones on time again;
`scenarios/regression/clock_jump_10s_rc_loss.toml`).

What each of these proves and how to read a failure:
[Testing and measuring](../contributing/testing.md).
