<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0044: Redundant sensors, stage one: read all, one primary, report disagreement

**Status:** Proposed (2026-11-26, by a worker session for the coordinator;
the owner accepts ADRs; decision-log rows DL270 to DL280). Design and
staged plan only; no code is changed. Basis:
`docs/research/sensor-redundancy-2026-11-26.md` (stages S0 and S1) and the
owner's decision of 2026-11-26: follow PX4's logic, start with S0 plus S1,
no automatic fail-over yet. Touches ADR-0003, ADR-0006 (log header),
ADR-0009 (tiers), ADR-0010, ADR-0026 (`hotpath`), ADR-0033 (the Cube),
ADR-0041, ADR-0043 and DL71 (what is not built does not exist).

## 1. Today

One sensor of each kind is chosen at boot by the firmware; nothing is
compared. `Inputs` carries slices and every sample a `SensorId`, but every
driver uses `SensorId(0)` and the estimator integrates every IMU sample
whatever its id (`core-estimator/src/lib.rs:621`, `:768`): two IMUs would
be integrated as one with alternating biases. Nothing raises
`Event::SensorTimeout`. Two of the Cube's IMUs and one barometer are idle.

## 2. The reference, verified

Read in the PX4 tree on 2026-11-26 (reading log, rows "ADR-0044"). Paths
are under `src/modules/` unless they start with `src/`.

| Rule | Number | File |
|---|---|---|
| Instances per kind | 4 | `src/lib/sensor_calibration/*.hpp` |
| Default priority (0 off, 1 to 100) | 50 internal; external gyro and accelerometer 25, external barometer and compass 75 | same |
| Time-out, IMU | 40 ms (500 ms in HIL) | `sensors/data_validator/DataValidator.hpp`, `sensors/voted_sensors_update.cpp` |
| Time-out, barometer and compass | 300 ms | `sensors/vehicle_air_data/VehicleAirData.cpp`, `sensors/vehicle_magnetometer/VehicleMagnetometer.cpp` |
| Stale value | an equal-value counter above 100 (compass 1000); it counts each axis equal to within 1e-6 and is zeroed by any axis that moved, so a frozen three-axis sensor trips at its 34th repeated sample (compass: 334th) | `DataValidator.cpp`, `.hpp` |
| Error count | above 10 000: confidence 0 | `DataValidator.hpp` |
| Error density | rises by each new driver error, falls by one per sample; confidence = 1 - density / 100 | `DataValidator.cpp` |
| Selection | higher confidence at equal or higher priority; higher priority within 0.01 of confidence; a current sensor below 0.9 is left for one at or above 0.9; priority 0 is never chosen | `sensors/data_validator/DataValidatorGroup.cpp` |
| After a failover | emergency text and `sensor_failover` event with the reason flags; the failed sensor's priority becomes 1 | `voted_sensors_update.cpp` |
| Inconsistency, gyro and accelerometer | per sensor, low-pass (0.95 old, 0.05 new, per hub update) of its difference to the mean of all enabled sensors; the norm is published | `voted_sensors_update.cpp` |
| Arming check, IMUs | refused above `COM_ARM_IMU_ACC` 0.7 m/s² (0.1 to 1.0) or `COM_ARM_IMU_GYR` 0.25 rad/s (0.02 to 0.3); the worst sensor is named; **skipped while armed**; no value disables it | `commander/HealthAndArmingChecks/checks/imuConsistencyCheck.cpp`, `commander/commander_params.yaml` |
| In flight, IMUs | (inconsistency - 7 deg/s) integrated, floored at zero, faulty above 15 deg; 1 m/s² into 2 m/s; time step capped at 20 ms; three or more sensors name the largest, two only say a fault is present | `ekf2/EKF2Selector.cpp`, `ekf2/params_selector.yaml` |
| Compasses | low-passed (0.95, 0.05) angle between each compass and the **primary**; arming refused above `COM_ARM_MAG_ANG` 60 deg (3 to 180, below zero disables) | `VehicleMagnetometer.cpp`, `checks/magnetometerCheck.cpp` |
| Barometers | priority and health only; an estimator barometer fault drops the instance to priority 1; **no comparison between barometers**; the arming check asks for data newer than 1 s | `VehicleAirData.cpp`, `checks/baroCheck.cpp` |

Where the research report and the source differ, the source stands:

1. "Same value repeated 100 samples" is 34 samples of a frozen three-axis
   sensor (the counter adds per axis), 334 for a compass.
2. The 40 ms time-out is the IMUs'; barometer and compass use 300 ms.
3. The in-flight accumulation lives in the estimator selector, which is
   only started with several filters (`EKF2_MULTI_IMU`, `ekf2/EKF2.cpp`
   near line 3100). With the default single filter **nothing acts on an
   IMU disagreement in flight**; the arming check is the only consumer.
4. `COM_ARM_IMU_ACC` and `COM_ARM_IMU_GYR` have no "off" value (the
   report proposed one; ours is a separate parameter, section 5).
5. The compass angle is against the primary, not against the mean.
6. Default priorities by placement (the report: not read) are above.
7. The low-pass has no time constant of its own: about 0.1 s at the
   default 200 Hz (`sensors/vehicle_imu/imu_parameters.yaml`), derived.

## 3. Decision: ids, capacity and what `Inputs` carries

**Id.** `SensorId(n)` is the number in the board file's key (`imu2` is
`SensorId(2)`), as `core-types/src/sensor.rs` documents. A sensor that
does not answer leaves a gap and the others keep their ids: a log, a
calibration and a text mean the same sensor on every boot.

**Capacity.** A cargo feature `multi-sensor` on `core-autopilot`, off by
default. Off (tier 0, the F405): capacity one per kind, the primary is
id 0 by construction, and no priority, selection, comparison or parameter
of this ADR is built (DL71). On (tier 1: the H7 firmware, the simulator,
replay): `MAX_IMU` 3 and `MAX_BARO` 2 of `core-types/src/limits.rs`; the
compass stays at one in this stage. With one sensor per kind the two
builds produce bit-identical outputs; a test replays one log in both.

**`Inputs`.** The type does not change; its contract in `io.rs` does:
`imu`, `baro` and `mag` are **grouped by sensor in id order, in time order
within a sensor**. With one sensor that is today's "in time order", and
reading `imu0`, `imu1`, `imu2` in turn produces it. A failed read
contributes no sample. No health field is added: the core counts a lost
read as a missing sample (section 4).

Rejected: an id from the chip's identity register (PX4's device id
serves hot-plugged buses; our sensors are soldered and named in the board
file); const generics on `Autopilot` (they spread to every user); run-time
capacity only (the F405 would carry the comparison code); a per-sensor
error counter in `Inputs` (a log-format change for what the core can
infer; reconsidered at S2 if bench logs ask for it).

## 4. Decision: selection and health sit in the core

A module `core-autopilot/src/sensors.rs` runs first in the step. Per
sensor of each kind it keeps a health state from evidence in the inputs
only, with time as an argument:

| State | Evidence | Number | From |
|---|---|---|---|
| no data | never delivered a sample | after 1 s from the first step | reference: confidence 0 |
| time-out, IMU | no plausible sample | the one constant of audit package 3 (expected 50 ms; the reference uses 40 ms) | section 6 |
| time-out, barometer, compass | no sample | 300 ms | reference |
| stale, IMU | all six axes bit-equal to the previous sample | 34 samples in a row | reference (its 100 over three axes) |
| stale, barometer, compass | value bit-equal | 100 and 334 samples in a row (to be confirmed against bench logs of the MS5611 and the IST8310 before merge) | reference |
| degraded, IMU | a counter up by one per step without a plausible sample, down by one per step with one, above 10 | of 100 | reference: confidence below 0.9 |

Time-out and stale are **failed**: `SensorTimeout { id, kind }` once per
loss, for every sensor read. `SensorRejected` stays as today.

**The primary.** The order comes from the board file: an optional
`priority` key on `[sensor.*]` (1 to 100, default 50, PX4's scale), carried
by the board image into `Config` and so into the log header (replay needs
no board file). The primary is the sensor with the highest priority that
has not failed, ties to the lowest id; a degraded one is left for a
healthy one. `SENS_IMU_USE` and `SENS_BARO_USE` override the order.

**The primary changes only while disarmed.** On the ground the rule above
runs continuously (a higher-priority sensor that answers late takes over;
a failed primary is replaced). At arming the choice is frozen until
disarm: replacing a primary in flight is S2 and needs a bias hand-over.
Every change raises `SensorPrimary { kind, id }` and restarts the
estimator's alignment (its bias and accelerometer calibration belong to
one sensor; the reference zeroes the bias on a device change too).

**What the estimator sees.** Only the primary's samples. Because the
slices are grouped by id, they are one contiguous run: the core hands the
estimator an `Inputs` whose `imu`, `baro` and `mag` are sub-slices of the
step's own (`Inputs` is `Copy`): no sample is copied and `core-estimator`
does not change. Other sensors' samples never reach `on_imu`; they feed
the health state, section 5's comparison and the log. The core's own loop
over IMU samples (latest specific force, calibrations, `lib.rs:856`) reads
the primary's run; each gyro gets its own boot-time bias. A stale
primary's run is withheld, so the estimator sees silence. An id that
appears in two runs loses the later one to `SensorRejected`; no panic.

Rejected: selection in the firmware (replay and scenarios would see only
the winner); passing the chosen id into the estimator (both filters of
ADR-0041 would filter by id); copying the primary's samples; a median or
a mean into the loop (unlike parts, and two of the Cube's three share a
bus and a board: their common fault would win the vote).

## 5. Decision: consistency is reported and refuses arming

**Quantity.** As the reference: per compared IMU, the low-passed vector
difference between its calibrated reading and the mean of all compared
IMUs, gyro and accelerometer separately; its norm is the inconsistency.
Each sensor's latest sample of the step is used (the IMUs run on their
own clocks; under 1 ms of skew is far below the thresholds). The low-pass
is first order, 0.1 s, computed from the step's `dt` (the reference's
fixed coefficients assume its 200 Hz).

**Who is compared.** A healthy sensor with a measured rotation and its
own accelerometer calibration (section 7). Others are read, logged and
health-checked; the boot text says why not; they refuse nothing.

**Response**, by `SENS_CMP_ACT` (0 off, 1 report, 2 report and refuse
arming; default 2, the reference's behaviour):

| When | Condition | Response |
|---|---|---|
| Disarmed | worst inconsistency above `ARM_IMU_ACC` (0.7 m/s²) or `ARM_IMU_GYR` (0.25 rad/s) | arming refused with `RejectReason::SensorsInconsistent`, the text names the sensor |
| Armed | (inconsistency - 7 deg/s) integrated above 15 deg, or (inconsistency - 1 m/s²) integrated above 2 m/s (the reference's numbers, constants here) | `SensorInconsistent { kind, id }` once, a warning text; **no change of primary, mode or output** |

No latch, as in the reference: the disarmed check reads the current value,
so after an in-flight warning the next arming is refused only while the
disagreement lasts on the ground. Value 1 reports without refusing.

**What two sensors decide.** That they disagree, no more: against a mean
of two each reads half the true difference, so the text names both. Three
name the largest; acting on that name is S3, not this stage.

**Barometers** are not compared (nor does the reference): both are read,
health-checked and logged, and the status text shows their difference.
**Compasses:** one is read in this stage; the reference's angle against
the primary (60 deg) waits for the stage that reads a second.

Rejected: comparing against the primary (the reference's numbers would
not transfer); the arming thresholds in flight (manoeuvres and vibration
exceed them without a fault); a failsafe on an in-flight disagreement
(with one filter nothing says which sensor is right, and the reference's
default does nothing either).

## 6. Relation to audit package 3: one mechanism

Package 3 (plan section A of the core audit, DL260 to DL269, not merged)
makes IMU loss a fault in every mode. Assumed from it:

1. `core-estimator`: `attitude_valid` is false once no IMU sample was
   accepted for a fixed time (a gap over 50 ms also inflates the attitude
   variance; a sample stamped after `t` is refused).
2. `core-autopilot`: `SensorTimeout { kind: Imu }` once per loss; no
   arming special case, the flag carries it.
3. `supervise` checks the attitude flag level-triggered.

This stage adds no second fault path. The consequence of a lost primary
IMU stays package 3's (attitude invalid, failsafe): the sensors module
only decides which samples the estimator gets, so a silent, stale or
withheld primary reaches it as silence. The **raising** of `SensorTimeout`
moves into the sensors module (it knows the id and covers every sensor);
package 3's raise site is replaced, not doubled, and the IMU time-out is
one constant shared by both. For a standby sensor, a barometer or a
compass the event is a report: what a mode needs is already checked
(`MissingSensorForMode`). The implementer checks the three points against
what package 3 merged and states any difference before writing code.

## 7. Rotation and calibration per sensor

**Rotation** stays in the board file per sensor, applied by the firmware.
A sensor without a `rotation` key is "not measured": the image carries
that, the sensor is read but not compared, and it is primary only if it
is the only one. The Cube's three are measured on the bench by the
coordinator: a bench text prints each IMU's chip-frame vectors; three
still poses (level, nose down, right side down) fix each IMU's rotation
code as the one whose rotated readings match gravity, and a hand turn
about each axis confirms the gyro signs. With the keys written, the three
must agree within 0.3 m/s² and each must pass the level check.

**Calibration.** Accelerometer offset and scale are per sensor:
`ACC_OFF_*` and `ACC_SCALE_*` stay sensor 0's, and `multi-sensor` builds
add `ACC1_*`, `ACC2_*` and `ACCn_ID`, a code of the board key and the
driver written by the calibration. A stored set whose code does not match
the image's sensor at that key is ignored and reported (a board revision
with another part must not inherit offsets). The six-pose calibration
collects every read IMU at once; the estimator gets the primary's set.

## 8. Not in this stage

| Left out | Needs first |
|---|---|
| S2: fail-over in flight | this stage's bench logs; the gyro bias hand-over decided; simulator assertions on the switch |
| S3: isolating the faulty sensor | S2; flight logs from the Cube for thresholds; three compared IMUs; a witness for two (gravity, compass) |
| S4: one filter per IMU | ADR-0041 E7; the H7 time of one instance; about 8.5 KB each |
| The IMU heater | a driver for the IO co-processor; until then the compared IMUs drift with temperature and the thresholds carry it |
| The second compass (AK09916) | a driver for the ICM-20948's auxiliary bus; then the 60 deg angle check |
| Two GNSS receivers; `SCALED_IMU2/3`, `SCALED_PRESSURE2/3` | a second receiver; a ground station that shows them |

## 9. Cost (estimates until measured in R0 and R4)

- **Cube, step time.** Measured with one IMU read: about 31 µs at most,
  about 257 µs in a step that also reads the barometer (ADR-0033,
  corrected figures). Two more IMU bursts in sequence (two share SPI4):
  about 15 to 20 µs each; core work for three IMUs under 5 µs. The two
  barometers are never read in the same step. Expected worst step about
  300 µs of 1000; the bench check fails above 400 µs.
- **Log.** Two more IMU samples per recorded step, about 40 B each; the
  log's pacing was not read, R4 measures the ring. Standby samples may
  not be dropped from the log (replay re-runs the selection on them).
- **F405.** Feature off. Added to the step: a six-value compare per IMU
  sample, three counters, a time-out for barometer and compass: a few
  hundred bytes and one `hotpath` baseline change, this ADR the reason.
  The rest is today's code because it is not built: the primary is the
  constant id 0 and the sub-slice is the slice.

## 10. Log and ground station

- **Log:** every sensor's samples (the slices are written as they are),
  the priorities in the header, the events. New events `SensorPrimary` and
  `SensorInconsistent`, new reject reason `SensorsInconsistent`: appended,
  one log schema step.
- **Texts** (`firmware/src/notices.rs`; an event not listed there is
  silent): at boot a line per sensor (key, driver, bus, priority, primary
  or standby, compared or why not); "imu1 timeout", "baro0 stale"; "imu0
  imu2 disagree: gyro 0.31 rad/s"; the arming refusal with its parameter.
- **`SYS_STATUS`:** the sensor bits describe the primary; a failed
  standby is a text, not a bit. No new MAVLink message in this stage.

## 11. Tests

**Simulator, missing today:** several instances of a model per kind, each
with its own seed, bias, noise and mounting; fault modes `stuck`,
`bias_step`, `scale` and `rotation` beside `off`, `dropout`, `corrupt`; a
`group` target (the SPI4 set); targets `imu1`, `imu2`, `baro1`; assertions
"event within t", "arming refused with reason", "primary is id".

| Fault | Scenario asserts |
|---|---|
| standby IMU off or stuck in flight | `SensorTimeout` for its id, flight unchanged |
| primary IMU off or stuck in flight | `SensorTimeout`, package 3's failsafe, no change of primary; after disarm the standby is primary |
| primary off at boot | the next priority is primary, arming allowed |
| bias step on one of three, on the ground | arming refused, that id named; `SENS_CMP_ACT` 1 arms with a text |
| bias step on one of two, in flight | one `SensorInconsistent`, flight unchanged, next arming refused while it persists |
| vibration on one IMU, below the accumulation | no event |
| SPI4 group off | `imu2` and `baro1` carry the next flight |
| wrong rotation on a compared IMU | arming refused once the vehicle is tilted |

**Unit tests:** each health rule at its boundary (33 and 34 repeats, the
time-out, the density at 10 and 11); an interleaved slice is rejected
without a panic; one sensor gives bit-identical outputs in both builds;
the refusal clears with the disagreement. **Bench, on the Cube (coordinator):** the rotations; the step
time with three reads; the inconsistencies at rest and shaken by hand; a
standby with its chip select held shows the time-out text; the recorded
log replays with the same events.

## 12. Parameters

All exist only in `multi-sensor` builds: a one-IMU board's table, saved
values and behaviour stay as today, apart from section 4's reports.

| Name | Range | Default | Meaning (PX4's name where the effect is the same) |
|---|---|---|---|
| `SENS_IMU_USE` | -1 .. 2 | -1 | Primary IMU: -1 the board's priority order; n prefers `imu`n while it is healthy. Disarmed only |
| `SENS_BARO_USE` | -1 .. 1 | -1 | The same for the barometer |
| `SENS_CMP_ACT` | 0 .. 2 | 2 | Response to disagreeing IMUs (section 5); 0 and 1 never refuse arming |
| `ARM_IMU_ACC` | 0.1 .. 1.0 m/s² | 0.7 | Accelerometer inconsistency that refuses arming (`COM_ARM_IMU_ACC`) |
| `ARM_IMU_GYR` | 0.02 .. 0.3 rad/s | 0.25 | Gyro inconsistency that refuses arming (`COM_ARM_IMU_GYR`) |
| `ACC1_*`, `ACC2_*`, `ACCn_ID` | as `ACC_*` | 0, 1, 0 | Per-sensor calibration (section 7) |

Time-outs, stale counts and the in-flight numbers are constants here.

## 13. Plan

Every package also runs `bicim`, `lint`, `test`, `docs`, updates its
book page and adds its decision rows.

| # | Package | Area | Files | Gates | Waits for |
|---|---|---|---|---|---|
| R0 | Measure the Cube's rotations and the step time with three reads (bench build, not merged) | coordinator, hardware | `boards/cube-orange.toml` | `boardlint` | the cycle-count fix `d97d54b` on `main` |
| R1 | `priority` and "rotation measured" in the board schema and image | Boards | `crates/board`, `tools/boardlint`, `boards/*.toml`, book `guides/add-board.md` | `boardlint`, `boyut`, `h7` | - |
| R2 | Health, primary, sub-slices, events, `Config` priorities, the feature | Core, Log | new `core-autopilot/src/sensors.rs`, hooks in `lib.rs` (one writer), `core-types/src/{event,io}.rs`, `crates/log`, `tools/logdec` | `nostd`, `hotpath`, `senaryo`, `yasakli` | audit package 3 merged; R1 |
| R3 | Simulator instances, fault modes, targets, assertions; the scenarios of section 11 that need no comparison | Simulation | `sim/sensors`, `sim/runner/src/scenario.rs`, `scenarios/`, `tools/replay` | `senaryo`, `jsbsim` | audit package 5; R2 |
| R4 | The H7 firmware reads every sensor with its id, barometers staggered; boot and health texts; `SYS_STATUS` from the primary | Firmware | `firmware/src/sensors.rs` (after the split), `notices.rs`, `crates/report`, `tasks.toml` | `boyut`, `hotpath`, `h7`, `unsafe`, `boardlint` | audit packages 7 and 10b (`sensors.rs`); R0, R2 |
| R5 | Per-sensor calibration, comparison, arming check, parameters, remaining scenarios | Core, Simulation | `sensors.rs`, `accel_cal`, `params.rs`, `scenarios/`, generated parameter page | `nostd`, `hotpath`, `senaryo`, `yasakli` | R2, R3 |
| R6 | Bench checks of section 11 on the Cube, thresholds confirmed from its logs | coordinator, hardware | book `subsystems/drivers.md`, this ADR's notes | all 17 before the merge | R4, R5 |

For the gate owner (audit package 2): `test` should also run
`core-autopilot` without `multi-sensor`; the workspace build unifies it on.

## 14. Decided

1 and 2 from the reference (the owner's rule); 3 to 5 by the coordinator
under the owner's delegation (DL280). No question is left open.

1. **No latch after an in-flight disagreement.** The reference has none:
   `checks/imuConsistencyCheck.cpp` returns at once while armed and,
   disarmed, compares the current `sensors_status_imu` values; the
   in-flight accumulation in `ekf2/EKF2Selector.cpp` feeds only the
   filter selector, never arming.
2. **Refusing arming is the default.** The reference refuses by default
   (`armingCheckFailure` above `COM_ARM_IMU_ACC` 0.7 m/s² and
   `COM_ARM_IMU_GYR` 0.25 rad/s, `commander/commander_params.yaml`, no
   value disables it); ours keeps `SENS_CMP_ACT` 1 for a hobby board.
3. **Order on the Cube:** `imu0`, then `imu2` (SPI1), then `imu1`;
   `baro1` before `baro0`; R0's noise figures may reorder it.
4. **`Inputs` contract:** grouped by sensor in id order.
5. **F405:** one `hotpath` baseline change for this stage.

## Consequences

- A board with several sensors reads and logs all of them and says when
  they disagree; it still flies on one and loses the flight if that one
  fails in the air (S2's gap).
- Selection, health and comparison are core code; scenarios and replay
  exercise them.
- A one-IMU board gains `SensorTimeout` for a stuck IMU and a silent
  barometer or compass; nothing else changes for it.
