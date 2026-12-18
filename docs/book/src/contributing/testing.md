# Testing and measuring

Six layers, cheapest first. A change is tested at the lowest layer that
can show it; behaviour in flight needs SITL; anything about timing,
hardware or the real vehicle needs the board. What each layer proves is
summarised in [Validation](../architecture/validation.md).

| Layer | Command | Failure means |
|---|---|---|
| Unit tests | `cargo test` (or `cargo test -p <crate>`) | a behaviour of one crate changed |
| SITL tests | `cargo test -p sim-runner` | the core no longer flies, fails over or lands as it did |
| Scenarios | `cargo run --release -p sim-runner -- --scenario scenarios` | exit 1: a check failed; exit 2: a scenario file is invalid |
| Replay | `cargo run --release -p replay -- <log.oxl>` | exit 1: the core gives different outputs for the same inputs; exit 2: unreadable log, other schema version, or a normal-mode log |
| JSBSim | `bash tools/ci/gates.sh jsbsim` | the core does not hover in an independent physics engine, or its log does not replay bit for bit |
| Bench and board | `msp-bench`, flashing, the desk checks below | the hardware, the drivers or the timing differ from what the host assumed |

`bash tools/ci/gates.sh` runs every gate as CI does
([CI gates](../reference/gates.md)); run it before a pull request.

## Unit tests

Every crate tests itself on the host. Where they are:

- **Core:** `crates/core-autopilot/src/tests/<topic>.rs`, one file per
  topic (arming, failsafe, calibration, rc, land, manual, ...; the largest
  set; `tests/mod.rs` keeps the shared helpers and the `step()` contract
  tests: the first step, time going backwards, determinism), `params/tests.rs` (table
  rules), `crates/core-estimator/src/tests/` (one file per topic: Jacobians against numeric
  derivatives, the rate split against the per-sample filter, health),
  `crates/core-math/src/tests.rs`, and tests inside `core-control`,
  `core-allocation`, `core-compliance`, `core-mission`, `core-types`.
- **Formats:** `crates/log/src/tests/` (round trips, corrupt frames,
  header size), `crates/params/src/tests.rs`, `crates/mavlink/src/tests/`
  (CRC extras from the definitions, round trips, garbage recovery),
  `crates/board/src/*` (lint, image, ports, firmware stamp),
  `tools/boardlint/tests` (board fixtures that must be rejected).
- **Drivers:** `crates/drivers/src/tests.rs` and each driver's module;
  register traces from the datasheets replayed on fake buses
  (`crates/drivers/src/trace.rs`, traces in `crates/drivers/tests/traces`);
  `esc::dshot::esc_frames`, the one decision about ESC frames, is tested
  here. Stream protocols are tested with byte arrays: the UBX tests
  (`gnss/ubx_tests.rs`) also run the receiver search against a simulated
  u-blox receiver of each generation (factory baud, refused rate, fixed
  baud, output off, absent, power-cycled) and feed random bytes. The
  compass probe runs on a fake I2C bus with chips at addresses
  (`mag/tests.rs`).
- **Tools:** `tools/replay/src/tests.rs`, `tools/logdec/src/tests.rs`
  (SITL and synthetic normal-mode logs, padding, damage, the gyro
  spectrum), `tools/logdec/src/tests/download.rs` (the log download end
  to end, below), `tools/logdec/src/tests/analyses/` (the flight
  analyses, below), `tools/logget/src/tests.rs` (retries against a
  vehicle that loses messages).

Tests describe behaviour ("division by zero does not panic"), not field
assignment ([Code style](style.md)). Optimised code is tested for
equivalence with the plain version.

`crates/firmware` and `crates/platform-embassy` are outside the
workspace: `cargo test` does not build them. Logic that must be tested
lives in a host crate and the firmware calls it (`esc_frames`,
`oxi_board::ports::check`, `params::motor_outputs`). Their build is
checked by the `size` gate.

## SITL tests

`sim/runner/src/tests_*.rs` fly the real core against `sim-physics` in
lockstep with seeded noise, so a run is deterministic:

| File | Covers |
|---|---|
| `tests_flight.rs` and the `tests_<topic>.rs` it mounts (`tests_stabilize.rs`, `tests_althold.rs`, `tests_poshold.rs`, `tests_return_home.rs`, ...) | take-off, modes, landing, RC loss, GNSS and height loss, Return, model error, wind and gusts, every frame, vehicles nothing is told about (hover thrust learned), Manual |
| `tests_airframe.rs` | the rate loop's base gains across vehicle classes (ADR-0030): the 5-inch plant in a hover and in yaw and roll steps, the props-off bench plant on a table; `airframe_table` (ignored) prints the whole table |
| `tests_compliance.rs` | geofence breach and restore, Remote ID, the bench profile |
| `tests_battery.rs` | the battery rules (ADR-0023) on the simulated pack (`SimConfig::battery`, `sim_vehicles::battery`): no sample, USB power and a silent sensor change nothing; arming refused under the warning level; one warning in flight; critical lands where it is, `BAT_CRIT_ACT` 0 and 2; a throttle punch triggers nothing; RC loss during a battery landing; critical during an RC-loss Return lands |
| `tests_estimator.rs` | the estimate against the simulator's truth: on the ground, hovering, in free fall; determinism per seed |
| `tests_mission.rs` | mission upload and flight |
| `tests_timing.rs` | host-side cost of a step (a trend only; numbers are measured on the board) |
| `tests_watchdog.rs` | a hung core, the virtual watchdog, the restart refusing to arm |
| `mavlink_link/tests*.rs` | the SITL MAVLink contract |
| `scenario_tests.rs` | the scenario parser and checks |

Fault injection is part of `Sim`: `set_imu_corrupt`, `hang_core`, wind
and gusts in `SimConfig`, `set_rc(None)` for RC loss, `sensors_mut` for a
sensor off or dropping samples, `set_motor_override`, `battery_mut` (set
the pack's charge) and `set_battery_silent`. `SimConfig::params` boots the
autopilot from a saved table (a restart).

The plant is not the core's model. `sim_vehicles::QuadParams` has rotor
reaction torque (`rotor_inertia_kgm2`, `rotor_max_speed_rps`) and an
output delay (`motor_delay_s`); `quad_5inch` and `quad_5inch_props_off`
are a 5-inch class from typical parts (assumed, not measured), and
`Environment::ground_yaw_friction_nms` lets a frame on the ground turn in
yaw (the props-off bench). A result on these plants is a simulation
result: say so when you quote it.

```sh
cargo test --release -p sim-runner airframe_table -- --ignored --nocapture
```

One free flight from the command line:

```sh
cargo run --release -p sim-runner -- --alt 10 --duration 3
cargo run --release -p sim-runner -- --mavlink 127.0.0.1:14550   # fly it from a ground station
```

## Scenarios

A scenario (`scenarios/**/*.toml`) is data: a header (`vehicle`,
`quad_x_2kg` or `quad_nano`, `duration_s`, `seed`, start height, mean
wind, gusts `gust = { sigma_mps = 1.0, tau_s = 3.0 }`, `rate_hz`,
optionally a battery pack
`battery = { cells = 4, charge = 0.05, capacity_ah = 5.0 }`; without it
there is no battery sensor; a geofence
`geofence = { radius_m = 30.0, ceiling_m = 30.0, margin_m = 5.0, action = "return" }`
(`warn`, `return` or `land`; without it the SITL default cylinder);
`[scenario.plant]` errors the core is not told (thrust, centre of
gravity, floor slope, motor lag, accelerometer offset, air drag
`drag_ns_per_m`, a slowly wandering GNSS solution `gnss_drift_m` /
`gnss_drift_tau_s`); and optionally the core's boot parameters
`params = { RC_NEED = 0, THR_HOVER = 0.7 }`, by name; without a table the
runner boots the core with the plant's hover command as `THR_HOVER` and its
drag as `EKF_DRAG`, as an airframe file would),
timed `[[events]]`
(`sensor_fault` / `sensor_restore` on `imu0`, `baro0`, `gnss0`, `mag0`
with `off`, `dropout` or `corrupt`, or `offset`: a GNSS jump
`offset_m = [north, east]` on `gnss0`, a compass field turned by
`heading_deg` on `mag0`, taken back by `sensor_restore`; `command` with `command = "arm"`,
`"disarm"`, `"takeoff"` (and `alt_m`), `"land"`, `"return"`,
`"mission_start"` (from the first item) or
`"set_mode"` (and `flight_mode = "PositionHold"`, the core's mode name),
sent as a ground station's; `mission` with `items`, a ground station's
upload (`{ item = "takeoff", alt_m }`, `{ item = "waypoint", north_m,
east_m, alt_m, hold_s, accept_radius_m }` north and east of the
simulation origin, `{ item = "land" }`, `{ item = "return" }`;
`scenarios/mission/`); `rc` with `sticks = [roll, pitch, throttle,
yaw]` in µs, a transmitter that sends them from then on, and `rc_off`;
`gcs_link_up` / `gcs_link_down`, a ground station's 1 Hz
heartbeat starting or stopping; `motor_fault`; `param` with `param` and
`value`, a ground station's parameter write; `remote_id` with `healthy`
and `remote_id_off`, what the Remote ID transmitter reports (with
`remote_id_required = true` in `[scenario]`, the default arming path);
`clock_jump` with `jump_s`, one step stamped that far ahead), and `[[assert]]` checks (`mode`,
`events` with an `event` name and `severity`, `dropped_events`,
`samples`, `max_alt_m`, `min_alt_m`, `touchdown_time_s`,
`touchdown_speed_mps`, `no_touchdown`, `max_motor_cmd`, `max_tilt_deg`,
`max_drift_m` and `max_yaw_change_deg` from the window's start,
`max_home_dist_m` and `touchdown_home_dist_m` from the take-off point,
`max_pos_error_m`, `max_heading_error_deg`, `max_tilt_error_deg` and
`max_height_error_m` of the core's estimate against the truth) over a
time window. An unknown key is an error, so a
typo cannot turn into a check that always passes. The format is
documented in the module comment of `sim/runner/src/scenario.rs`.

`scenarios/position/` is roadmap D5..D7 in SITL: PositionHold in light
wind, Return and Land, and the geofence (breach with Return, breach with
Land, PositionHold stopping inside). They fly with the transmitter on
(`rc` events), 3.4 m/s wind with 1 m/s gusts, a 0.5 N/(m/s) frame and a
GNSS wandering by 1 m; every pass criterion is against the true state.
Since D7c also the GNSS faults of ADR-0037 (`gnss_glitch_*`, a 15 m jump
for 2, 6 and 20 s in PositionHold and in Return; `gnss_loss_*`;
`gnss_walk_poshold`, a solution creeping at 0.3 m/s with `rate_mps` on a
`gnss0` offset) and the fence's escalation and Return's progress check
(`fence_compass_return`, `fence_strong_wind_return`,
`return_strong_wind_stalls`, `return_climb_stalled`); the mission with
the same GNSS faults is a Rust test (`tests_dead_reckoning.rs`: the
format cannot upload a mission).

```sh
cargo run --release -p sim-runner -- --scenario scenarios                          # all, the scenarios gate
cargo run --release -p sim-runner -- --scenario scenarios/regression/imu_dropout.toml --log target/s.oxl
```

Add a scenario when a fault path matters for regulation or safety and
can be described by injected faults and observable checks; add a Rust
test when the check needs logic.

## Replay

Any input-complete log replays: SITL (`--log`), JSBSim, `msp-bench --log`,
and the board with `LOG_MODE` 2.

```sh
cargo run --release -p sim-runner -- --duration 3 --log target/u.oxl
cargo run --release -p replay -- target/u.oxl            # tolerance 1e-5
cargo run --release -p replay -- target/u.oxl --tol 0    # bit for bit
```

A difference means either the core changed (a regression, or an
intended change: then old logs are expected to differ) or something in
the core is not deterministic (a clock, uninitialised state, an
iteration order): that is a bug. A log of another schema version is
refused, never misread ([Input-complete log](../subsystems/log-and-replay.md)).

## Logs: decode and download

Every log decodes to CSV, a summary and a gyro spectrum, replayable or
not (`logdec`); a board log comes off the flash over MAVLink (`logget`):

```sh
cargo run --release -p logdec -- target/u.oxl --summary          # header, LOG_MODE, counts, gaps
cargo run --release -p logdec -- target/u.oxl                    # CSV files in target/u_csv/
cargo run --release -p logdec -- target/u.oxl --gyro-spectrum --from 5 --to 15
cargo run --release -p logget -- --port COM7 --list
cargo run --release -p logget -- --port COM7 --last --out target/b.oxl
```

The download is tested on the host end to end
(`tools/logdec/src/tests/download.rs`): flights written by the board's
writer policy (`oxi_log::store`) on a simulated flash, served by the
board's download logic (`oxi_log::download::Server`) as MAVLink over a
link that loses every 13th message, fetched by `logget`'s client and
decoded by `logdec` back to the samples written. The firmware's part
(the USB link task and the writer task around the same `Server`) is
only build-checked; on the board it is a bench check
([Input-complete log](../subsystems/log-and-replay.md#download-over-mavlink)).

### The flight analyses

`logdec --steps / --vibration / --oscillation / --motors` (or
`--analyse`) judge a flight from its log
([Reading a flight log](../subsystems/log-and-replay.md#reading-a-flight-log)).
They are tested in `tools/logdec/src/tests/analyses/` against known
answers:

- **Synthetic signals** for the math: a sine comes out at its frequency
  and amplitude (within 3 %) and its RMS in its band; white noise spreads
  over the bands in proportion to their width; 200 Hz sampled at 250 Hz
  shows at 50 Hz; a first-order rate step gives `τ·ln(1/0.37)` to 63 %,
  `τ·ln 9` from 10 to 90 % and `τ·ln 20` to settle (within 1..2 ms); an
  angle step is read from 25 Hz attitude and 250 Hz gyro with a gyro bias
  the attitude does not have; a 4 s sine is an oscillation, a 0.6 s
  burst and a train of stick pulses are not; the filter rule moves the
  cutoff an octave below a strong line, keeps it for a quiet gyro and for
  a line that is a limit cycle.
- **Simulated flights** (`tools/logdec/src/tests/flights.rs`, the plants
  of `sim/runner/src/tests_airframe.rs`), each as its SITL replay log and
  as the normal-mode copy a board would have written
  (`logdec::thin::thin_to_normal`, a mirror of the firmware's
  `LOG_MODE` 1 rules): 12 stick steps on the 5-inch give the true time
  to 63 % within 3 ms from the replay log and a range that holds it from
  the normal one; the props-off bench of 2026-11-17 is found cycling in
  yaw at the true frequency (within 0.5 Hz) and amplitude (15 %), all of
  its motor differences yaw; the same bench with the matched model and a
  calm hover are not flagged and keep the filter.

The example writes those flights for a look at the reports:

```sh
cargo run --release -p logdec --example sitl_flight -- steps target/steps.oxl --normal target/steps-n.oxl
cargo run --release -p logdec --example sitl_flight -- bench-cycle target/bench.oxl   # also hover, bench-calm
cargo run --release -p logdec -- target/steps-n.oxl --analyse
```

### After a flight

The procedure for a real flight log is on the log page
([After a flight](../subsystems/log-and-replay.md#after-a-flight)): fetch
with `logget`, `--summary` for gaps and drops, then `--analyse --out DIR`,
oscillation first. None of it has been run on a real flight log yet: the
analyses are proven on simulated flights and synthetic signals only.

## JSBSim

`bash tools/ci/gates.sh jsbsim` creates `target/simvenv` if needed,
installs JSBSim 1.3.3 there, starts `sim-runner --external` with
`--expect-hover` and a log, runs the adapter `sim/jsbsim/oxi_jsbsim.py`
for 40 s and replays the log with tolerance 0. The flight profile and
the hover criteria are in `sim/jsbsim/README.md`. A failure of the hover
criteria with SITL still passing points at a model assumption the
simulator shares with the core; a replay failure points at
non-determinism.

## The bench: msp-bench

Before the firmware runs on a board, or to compare with a known-good
estimator, a board still running Betaflight streams its IMU and
barometer over MSP and the core runs on the host:

```sh
cargo run --release -p msp-bench -- --port COM6 --seconds 20 [--axes +x,-y,-z] [--log target/b.oxl]
```

Only MSP read requests are sent; nothing is written to the board. The
output compares Betaflight's attitude with the core's. `--axes` maps
Betaflight's sensor axes to FRD; the default was checked on the GEPRC
F405 by tilting.

## On the board

Build, stamp and flash as in [Running on a board](../getting-started/board.md).
Then, on the desk, **props off**:

1. **Boot.** The STATUSTEXT rotation (once a second, see
   [MAVLink contract](../reference/mavlink.md#board-statustext)) shows the
   boot result and reset cause, the parameter store outcome and the
   firmware CRC. A CRITICAL heartbeat or the fast LED blink means a boot
   fault: do not go further.
2. **Timing.** The loop line: overruns 0, the maximum step well under
   1 ms; the worst step with and without a barometer sample, and taken
   apart (slot 14: which part of the step took the time and what the step
   carried); the estimator bench. A performance change is accepted on these numbers,
   never on host timings (the F405 has no cache model, wait states and a
   single-precision FPU).
3. **Sensors and axes.** Attitude level near 0, and the axis checks of
   [Add a board](../guides/add-board.md) (step 8).
4. **RC.** Receiver pinged and answering, channels in `RC_CHANNELS`, arm
   and mode switches give the expected notices.
5. **Motors** with `BENCH_PROFILE` on: motor test per output, order and
   direction; arming from the transmitter, the outputs in
   `SERVO_OUTPUT_RAW` follow the sticks within the bench cap.
6. **Storage.** Change a parameter, Save, check it after the reset.
7. **USB replug.** `PREFLIGHT_REBOOT_SHUTDOWN` param1 98 takes the board
   off the USB bus for two seconds. After it the port must open again and
   telemetry must flow; `ua` in status slot 7 has grown.
8. **Watchdog.** `PREFLIGHT_REBOOT_SHUTDOWN` param1 99 stalls the loop on
   purpose: the board must reset and then refuse to arm until a normal
   restart.
9. **ESC identification** (battery in, props off). Command 31011 param1 0
   gives one line per ESC and `ESC identify done: 4/4 answered`; the
   motors still spin on the next arm; arming during the session is
   refused. Full procedure: [ESC link](../subsystems/esc-link.md).
10. **Yaw oscillation** (battery in, props off, bench profile,
    Stabilize, throttle raised, sticks centred). Status slot 17 (`yaw osc
    N Hz P dps, max N Hz P dps`) must read 0 Hz (or a few Hz from the
    hand) and a peak of a few deg/s; a frequency of tens of Hz with
    10 deg/s or more is a limit cycle of the rate loop (as on 2026-11-17
    with INDI's reference model). Do not judge it from `SERVO_OUTPUT_RAW`:
    at 8 Hz it aliases a 40 Hz cycle into a steady difference.
11. **Battery voltage against a multimeter** (B1; done on the GEPRC on 2026-11-18: a 6S pack read 22.26 V against 22.65 V on the meter).
    Battery in, props off. Measure the pack at the balance or main lead
    with a multimeter and compare with `SYS_STATUS.voltage_battery` in the
    ground station (and the boot notice `battery 4S, 16.42 V`). They must
    agree within about 1 %; if they differ by a constant ratio, set
    `BAT_V_SCALE` to its value times multimeter / board, Save, and check
    again (the ADC reference is taken as 3.3 V, so a ratio error is either
    the divider or the board's 3.3 V rail). Then the arming refusal: with
    `BAT_WARN_V` raised above the pack's cell voltage (for example 4.3)
    the arm must be refused with `arm refused: battery low (BAT_WARN_V)`;
    set it back. On USB power alone the board must report no battery
    (`SYS_STATUS.voltage_battery` 65535 or a value under 2.5 V, no battery
    notice) and arm as before.

11. **GNSS** (outdoors or by a window; the receiver gets its power from
    the board's 5 V pad, which on many boards needs the battery). Connect
    the module's TX to the GPS port's RX pad and its RX to TX (USART6,
    `T6/R6` on the GEPRC F405, or the port whose `SERn_FUNC` is 3). Slot
    18 must go from `gps usart6: searching, ... baud` to
    `gps6 115200 m10 10Hz nofix sat N ...` within about 15 s of the
    receiver getting power (the generation as `MON-VER` reports it; an
    M8 shows `m8`), then to `3d` with more than 6 satellites and `hacc`
    of a few metres after the first fix (a cold start takes 30 s to a
    few minutes). `GPS_RAW_INT` in the ground station shows the same fix,
    satellites and accuracy, 5 per second; `bad` stays at or near 0.
    Pull the module's power and give it back: slot 18 goes to searching
    and back to running. Note what each step took and the module's name
    under the board's bench page, `docs/bench/<board>.md`.
12. **Compass** (the GNSS module's SCL/SDA to the board's I2C1 pads,
    PB8/PB9 on the GEPRC F405; the new board image with `mag0` flashed).
    Slot 19 must show the chip (`mag qmc5883l i2c1 0x0d` or `mag ist8310
    i2c1 0x0e`) and a field of roughly 250..650 mG; `err` stays near 0.
    Unplug SDA: the line goes to `no compass answers` and back after
    re-plugging. Axes, module flat and arrow forward, away from metal:
    point the nose north and the vehicle's heading in the ground station
    reads about 0 (plus the declination); turn it east: about 90; tilt it
    by 30 degrees in roll and in pitch: the heading moves by a few degrees
    at most. If it runs the wrong way or jumps with the tilt, try the
    `MAG_ROT` values (the module maker's Betaflight `align_mag` value is
    the first guess) and note the one that works. Heading checks are
    rough before the calibration (step 13).
13. **Compass calibration** (module mounted where it flies, battery in,
    props off, away from metal). `PREFLIGHT_CALIBRATION` param2 1 (the
    MAVLink contract's compass calibration); turn the vehicle through
    every attitude. The octant notices must come one by one
    (`mag cal N/8`), then `mag calibration done: <field> mG`; the field
    should be the local Earth field (look it up for the place, about 450..500
    mG in Turkey). Read `MAG_OFF_*` and `MAG_SCALE_*`, Save, power cycle,
    read them again. Then repeat the heading checks of step 12: north,
    east, south, west within about 5 degrees, and tilting no longer moves
    the heading. A deliberate bad run (a screwdriver moved next to the
    module during the turns) must end in `readings inconsistent` with the
    parameters unchanged. Note the offsets, scales and field
    under the board's bench page, `docs/bench/<board>.md`.

One-off experiments on the board (a register flipped to test a
hypothesis) are flashed, measured and reverted; only the conclusion is
committed. Every board measurement goes into the board's bench page
(`docs/bench/<board>.md`, by check id and commit) and changes its cells
in `docs/hardware-status.md`; a size change goes into the notes of the
package's ADR (its status line or notes section). `docs/work-packages.md` is frozen as of
2026-11-21.
