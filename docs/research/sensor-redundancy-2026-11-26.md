# Redundant sensors for Oxipilot — research, 2026-11-26

Research only: nothing here is decided, no code was changed. The reference is
PX4 (DL57); every PX4 file read is logged in `docs/temiz-oda-politikasi.md`.
Statements marked **(not verified)** were not checked in a source; sizes and
times marked *estimate* were not measured. Not part of the developer book.

## Summary

1. **The types are ready, the behaviour is not.** `Inputs` carries a slice of
   IMU samples, each with a `SensorId`, and the log records the slice. But
   every driver is created with `SensorId(0)` and the estimator integrates
   every sample whatever its id: three IMUs passed in today would corrupt
   the estimate, not vote.
2. **Today one sensor of each kind is read, chosen once at boot.** No
   run-time switch, no comparison; the `SensorTimeout` event is never raised.
3. **The reference has two layers.** Its default selects by priority and
   health (time-out, stuck value, error rate) and feeds one filter: that
   protects against lost data, not bad data. Bad data needs low-passed
   differences between sensors accumulated above a threshold (7 deg/s into
   15 deg; 1 m/s² into 2 m/s), and optionally one filter per IMU with a
   selector comparing innovation test ratios.
4. **Two sensors detect, three isolate.** With two, a disagreement cannot be
   attributed without another witness (the filter, gravity, the compass).
5. **The Cube is weaker than "three IMUs" suggests.** Two IMUs and one
   barometer share SPI4 and one board: a fault there takes the majority, so
   a median vote fails where a priority order with a fallback on SPI1 does
   not. The heater for that pair is not driven.
6. **Recommended direction (not decided):** selection inside the core, so
   replay and simulation see every sensor; priority and health first,
   isolation second, several filters only after E7. Capacity per tier at
   compile time, behaviour by parameter: a one-IMU board loses nothing.

## 1. What exists today

**Firmware, H7** (`crates/firmware/src/sensors_h7.rs`). `setup_imu` (:123)
walks the image's IMUs in key order and returns the first whose driver
`init` passes, with its rotation; the probe result of up to three attempts
is kept in `IMU_PROBE` (:48). `setup_baro` (:213) takes the first barometer
of `baro_order`, which puts those off the IMU's bus first; one on the IMU's
SPI bus is read with interrupts held (:168). Both drivers get `SensorId(0)`
(:115, :208). A status text names the chosen IMU, its bus, rotation, sample
count and each probe result, and the chosen barometer with its error count
(:241). On the Cube that means ICM-20602 on SPI4 and the MS5611 on SPI1;
ICM-20948, ICM-20649 and the SPI4 MS5611 are powered and never read.

**Firmware, F4** (`crates/firmware/src/main.rs`). `setup_imu` (:608) and
`setup_baro` (:652) take the first `imu` and `baro` entry of the image. The
step reads the one IMU (:807), rotates it, and counts a read error in
`IMU_ERRORS` (:819). One compass (`mag.rs:64`), one GNSS receiver
(`gnss.rs:57`), all `SensorId(0)`.

**Core types.** `SensorId(pub u8)` (`core-types/src/sensor.rs:27`) is on
every sample. `ImuSample` (:35) carries time, id, rate, specific force,
temperature and the two clip flags set by the driver (:55, :64).
`Inputs` (`io.rs:52`) holds slices: `imu`, `mag`, `baro`, `gnss`. So the
contract can already carry several sensors per step; `newest_imu` (:161)
even says ordering across IMUs is not trusted.

**What the core does with them.**
- `core-autopilot/src/lib.rs:856`: every IMU sample, whatever its id,
  updates the latest specific force and feeds the gyro and accelerometer
  calibration (:864); an implausible one (not finite, 4000 deg/s or
  400 m/s² and above, `sensor.rs:79`) raises `SensorRejected` (:872).
- `core-estimator/src/lib.rs:621`: every sample goes to `on_imu` (:768),
  which drops implausible or gyro-clipped samples (:769) and samples not
  newer than the last (:784), ignores a gap above 50 ms (:804),
  down-weights an accelerometer-clipped one (:809), and applies one stored
  accelerometer calibration to all (:773). Two interleaved IMUs would be
  integrated as one sensor with alternating biases.
- Barometer and compass: the latest of the slice (:566..:574), one compass
  calibration; GNSS: the last fix with a horizontal solution (:596).
- Inside the filter: every scalar passes a 5 sigma gate (:213, :955);
  `healthy` (:1342) checks finiteness and variance limits and reports
  `EstimatorDiverged`. The new filter (`ekf/`, not in use until E7) has its
  own gates, variance, clip, bad-vertical-acceleration and GNSS quality
  checks (book `subsystems/estimator.md`).

**Health, time-outs, arming.** The only sensor time-out in the core is the
gyro in Manual: 100 ms without a plausible sample is a failsafe
(`lib.rs:262`, :1083); loss of attitude is one too (:1078).
`Event::SensorTimeout` exists (`event.rs:58`), the log and the scenario
runner know it, nothing raises it. Arming (`arm_reject_reason`, :3636)
asks for a ready estimator and a level vehicle (`NotLevel`, :3678, which
also catches a wrong rotation); no check compares two sensors.

**Reporting.** `SYS_STATUS` bits come from `oxi_report::sys_status`
(`crates/report/src/lib.rs:57`): gyro and accelerometer share one flag,
"no new read error since the last status" (`main.rs:3136`).
`crates/mavlink` has about 30 messages; none carries a second IMU or an
estimator status.

**Log and simulation.** The log writes the step's input slices as they are
(`crates/log/src/lib.rs:193`, :210): a replay sees exactly the sensors the
firmware passed in. The simulator has one model per sensor kind
(`sim/sensors/src/lib.rs:662`) with `enabled` and `dropout_prob` (:234); a
scenario can target `imu0`, `baro0`, `gnss0`, `mag0` with `off`, `dropout`
or `corrupt` (`sim/runner/src/scenario.rs:42`).

**Plan.** ADR-0009 names "Multiple IMUs + voting" (tier 1) and "dual
channel" (tier 2); no ADR or decision-log row designs either.

## 2. What the reference does

### Per-sensor calibration and rotation

Every accelerometer, gyro, compass and barometer instance (up to 4 each)
has its own parameters keyed by a device id (`CAL_ACCn_ID`, `CAL_GYROn_ID`,
offsets, scales), a rotation `CAL_*n_ROT` (-1 internal) and a priority
`CAL_*n_PRIO` (0 disabled, 1 min, 50 default, 100 max): a calibration
follows the chip, not the slot. Temperature compensation exists and is off
by default (`TC_A_ENABLE`, `TC_G_ENABLE` = 0); `SENS_EN_THERMAL` is the
heater control (-1 unavailable).

### Selection by priority and health (the default)

`SENS_IMU_MODE` = 1 (default): the sensor hub selects one gyro and one
accelerometer and one filter runs on them. Each instance has a validator
that gives a confidence from 0 to 1:

| Check | Number | Result |
|---|---|---|
| no data yet | - | confidence 0 |
| no new sample | 40 ms (500 ms in HIL) | confidence 0, "timeout" |
| same value repeated | 100 samples (1000 for a compass) | confidence 0, "stale" |
| driver error count | above 10 000 | confidence 0 |
| error density | window of 100 samples | confidence = 1 - density / 100 |

The best is the one with higher confidence at equal or higher priority, or
higher priority at equal confidence (within 0.01); a current sensor below
0.9 is left for any at or above 0.9. A switch that is not just a late,
higher-priority sensor counts as a failover: an emergency text and a
`sensor_failover` event name the sensor, its index and the reason flags, and
the failed sensor's priority drops to 1 so it is not chosen back. While
armed a priority change by parameter only takes effect if it disables. The
reference's own documentation says this mode "provides protection against
loss of data from the sensor but does not protect against bad sensor data".

On a gyro switch the rate path resets its filters and zeroes the bias, then
takes the estimator's bias only if it is for the same device id.

### Consistency between sensors

The hub keeps, per instance, a low-passed (0.95 / 0.05 per update)
difference between that sensor and the **mean of all enabled sensors**, and
publishes its norm as `accel_inconsistency_m_s_s` and
`gyro_inconsistency_rad_s`, with ids, health and priorities
(`sensors_status_imu`). Uses:

- Arming: refused when the worst exceeds `COM_ARM_IMU_ACC` = 0.7 m/s² or
  `COM_ARM_IMU_GYR` = 0.25 rad/s ("Accel n inconsistent").
- Compasses: the same idea as an angle; arming is refused above
  `COM_ARM_MAG_ANG` = 60 deg (-1 disables).
- In flight (the estimator selector): each sensor's inconsistency above
  `EKF2_SEL_IMU_RAT` = 7 deg/s is integrated, floored at zero; above
  `EKF2_SEL_IMU_ANG` = 15 deg the gyro is faulty. Accelerometers:
  `EKF2_SEL_IMU_ACC` = 1 m/s² into `EKF2_SEL_IMU_VEL` = 2 m/s. With three or
  more sensors the one with the largest accumulated error is the faulty
  one; with two, the code notes that a fault is present but the faulty
  sensor cannot be determined (and against a mean of two, each reads half
  the true difference). A filter on a faulty sensor is unhealthy at once.

### Several filters and a selector

`EKF2_MULTI_IMU` (0..4, default 0; needs `SENS_IMU_MODE` 0) and
`EKF2_MULTI_MAG` (0..4, default 0; needs `SENS_MAG_MODE` 0) run one filter
per IMU times compass. The build allows 2 instances on constrained-memory
boards and 9 otherwise. The selector:

- per instance, combined test ratio = max(mean of velocity and position
  test ratios, height test ratio); 1 or more is a warning; any filter fault
  flag or 50 ms without a status makes it unhealthy;
- a relative score against the primary, limited to ±1, reduced only when an
  instance is better by `EKF2_SEL_ERR_RED` = 0.2;
- switches when the primary is unhealthy or silent, or when another is
  better by 0.5 and has not been primary in the last 10 s; a primary with a
  warning is ridden out for 5 s before falling back; candidates on a
  different IMU are preferred;
- republishes the chosen filter's outputs with reset deltas computed across
  the switch, so consumers see a counted reset, not a jump without notice.

Cost: the documentation says only that four instances ran with acceptable
load and memory margin on an STM32F7 and asks for a ground test before
flight; no per-instance RAM figure was found **(not verified)**.

### Barometers, compasses, GNSS

- Barometer: the same priority-and-health voter; additionally, when the
  estimator flags a barometer fault on the selected instance, that
  instance's priority drops to 1.
- Compass: voter (stale after 1000 equal samples), inconsistency angle,
  `SENS_MAG_MODE` 1 by default; internal compasses rank below external ones
  by priority **(default priorities by bus not read)**.
- GNSS: in the tree read, two receivers are **selected, not blended**
  (`SENS_GPS_PRIME`, default -1). A receiver fails after 2 s without a
  usable sample; a switch needs the other to be clearly better through a
  hold of 10 s armed (doubling up to four times) or 2 s disarmed, because
  every switch resets the filter's GNSS position. A pre-arm check compares
  the two positions with their reported accuracy (thresholds not read).
  Earlier releases blended by reported accuracy **(not verified)**.

### Does it suit our boards

| Mechanism | F405, one IMU | H743, three IMUs |
|---|---|---|
| Validator (timeout, stale, error density) | yes: gives `SensorTimeout` a meaning with one sensor | yes |
| Priority selection, failover | nothing to select | yes, cheap |
| Inconsistency vs mean, arming check | no | yes, cheap |
| Accumulated-error isolation | no | yes (three sensors) |
| One filter per IMU | no (RAM, step time) | possible; needs E7 and a measurement |
| GNSS selection, second compass | only with a second unit on a port | same |

## 3. Fault classes

"Today" = what the current single-sensor path does about it.

| Fault | How it shows | What detects it | Today |
|---|---|---|---|
| Dead sensor, no samples | no new data; driver errors | time-out; error count | Manual only (100 ms); status bit |
| Stuck output | identical samples; zero noise | equal-value counter; variance floor | not detected |
| Bus errors, intermittent | read errors, gaps, garbage frames | error density; plausibility; gap | counted, plausibility, 50 ms gap |
| Bias jump | step in rate or force at rest and in flight | difference to other sensors; filter innovations after a delay | attitude error, then innovations |
| Slow drift | bias wanders | a single filter absorbs it into its bias states; only cross-sensor difference or a bias limit sees it | absorbed |
| Clipping under vibration | full-scale counts; mean shifts | driver clip flag; clip rate | flags handled (HL1, HL2) |
| Aliasing | vibration folded to low frequency, looks like bias | differs between unlike sensors (rate, filter); spectrum on the ground | not detected |
| Temperature | bias follows temperature | per-sensor temperature in the sample; difference between heated and unheated parts | temperature carried, unused |
| Wrong rotation or scale | disagreement that grows with motion, none at rest (rotation by 180 deg shows at rest on the accelerometer) | level check; cross-sensor difference during motion; calibration residual | `NotLevel` at arming |
| Time-stamp fault | lag between sensors, dt errors | sample interval statistics; cross-correlation in motion | out-of-order drop, gap |
| Common mode (bus, rail, clock, board) | several sensors fail together or agree on a wrong value | diversity only: another bus, another chip type, analytic redundancy | - |
| Compass disturbed by current | field changes with throttle | field strength and inclination against the model; second compass; yaw innovation | gate; magnetic model (strength) |
| Barometer disturbed by airflow or light | height steps with speed, thrust, sun | second barometer in another place; GNSS or range height; vertical-acceleration consistency | gate, ground-effect dead zone |

Notes for the Cube: `imu0`, `imu1` and `baro0` share SPI4 and the isolated
board; `imu2` and `baro1` are on SPI1. The three IMUs are different parts
(all set to ±2000 deg/s and ±16 g by our drivers): good against a common
design fault, bad for plain averaging. The isolated pair sees less
vibration than `imu2`, so they will disagree under vibration with no fault.

## 4. Methods

**Priority with health checks.** One sensor is used; others wait. Catches
dead, stuck, and bus faults within the time-out; blind to plausible wrong
data. No false switch from noise; a false "stuck" is possible on a
quantised, very quiet sensor (hence a count of 100 or more, summed over
axes). Cost: a few counters per sensor.

**Median (mid-value select) of three.** Per axis, take the middle value. It
masks one arbitrary fault with no threshold and no delay (the usual choice
in triplex flight controls, **not verified against a source**). Costs: the
output hops between sensors, so differences in bias, scale, delay and noise
become noise unless the inputs are equalised first; it reports nothing by
itself; two sensors failing the same way defeat it. With two sensors there
is no median: the mean halves a fault, it does not remove it.

**Weighted averaging.** For like sensors with independent noise the mean of
N lowers noise by √N. Unlike sensors need weights by variance and matched
delay and bandwidth, or the average is wrong in every manoeuvre. An average
never isolates: a faulty member contributes 1/N of its error until
something else removes it. The reference does not average IMUs.

**Parity space and residuals.** With m scalar measurements of an
n-dimensional quantity, m - n independent combinations cancel the true
value and leave only errors (the parity vector). Detection needs
m - n ≥ 1, isolation of one fault m - n ≥ 2; with Gaussian noise the test
statistic is chi-square with m - n degrees of freedom (Sturza 1988; Daly,
Gai and Harrison 1979 and Potter and Suman 1977, both **not verified**).
Three parallel triads give two redundant measurements per axis, the
isolation minimum; "difference to the mean, largest is faulty" is the
simplest member of this family. False alarms come less from noise than from
what the model leaves out (bias, scale, misalignment, timing), all growing
with manoeuvres: hence thresholds far above the noise and accumulation over
time (7 deg/s must persist about 2 s to reach 15 deg), trading delay for
quiet.

**Innovation tests inside one filter.** A gate on each measurement (ours:
5 sigma) rejects outliers of the aiding sensors well. It is poor at IMU
faults: the IMU drives the prediction, so its fault appears late, in every
aiding sensor's innovation at once, and a slow one is absorbed by the bias
states. A persistent failure of all innovations says "the filter or its IMU
is wrong" but not which (Willsky 1976 surveys innovation-based detection).

**Several filters with a selector.** One filter per IMU; the one with the
most consistent innovations is used (multiple-model estimation, Magill
1965, **not verified**). It isolates soft IMU faults too, but only while
aiding sensors give informative innovations (without GNSS, mostly height).
Cost is N times the filter. Ours, from ADR-0041: 24-state filter state
4056 B, about 8.5 KB with buffers (estimate), prediction 134 µs every
10 ms and 94 µs per scalar fusion on the F405. Three instances are out of
reach there; on the H743 plausible but unmeasured.

**Analytic redundancy.** A different kind of sensor checks the same
quantity through the model: gyro integral against the attitude change seen
by accelerometer (gravity, at low acceleration) and compass; specific-force
norm near 1 g when not accelerating; barometer against GNSS or range
height; compass against the world magnetic model's strength and
inclination, which the tree already has. It is the only tie-breaker with
two sensors and the only defence against common-mode faults. It is slow
(seconds), and valid only in the conditions its model assumes.

## 5. What it means for this code base (options)

### Where the selection sits

| | A. In the firmware | B. In the core (recommended) | C. Split |
|---|---|---|---|
| What the step gets | one IMU, as today | all samples, ids distinct | all samples plus per-sensor bus health |
| Replay and simulation | see only the winner; a switch is invisible | re-run selection on every sensor | as B |
| Core change | none | a selection stage before the estimator | as B, plus a health input |
| Step code on F405 | unchanged | changes (`hotpath` baseline) unless compiled out | as B |
| Fits the rules | selection logic outside tests and scenarios | deterministic, time as an argument | as B |

B follows from what is already there: `Inputs` carries slices, the log
writes them. What B needs before any logic: distinct `SensorId`s from the
firmware, and the estimator and the calibrations reading **only the
selected id** (today they take every sample, section 1). Bus-level facts
the core cannot see (read errors, a probe that failed at boot) need a small
input, for example a per-sensor error counter beside the samples (C);
without it the core still sees the result as missing or repeated samples.

### What `Inputs` carries and what it costs

- No type change for B: `imu: &[ImuSample]` with three entries per step,
  about 40 B each (estimate); the log grows by two samples per recorded
  step (its pacing was not read).
- Step time: two more SPI bursts per step on the H7 (tens of µs each,
  estimate) plus a few dozen operations. The IMUs run on their own clocks,
  so comparisons must be on low-passed values, as the reference does.
- F405: with a capacity of one the stage reduces to the health checks: a
  few hundred bytes (estimate), and a field the step reads moves the
  `hotpath` baseline.

### Switching without a step in the loop

- **Gyro.** The filter's bias state belongs to the current primary; a raw
  switch puts the bias difference into the rate loop and its D term.
  Option 1: while both are healthy keep a low-passed "standby minus
  primary" per standby sensor, subtract it at the switch, then let the
  filter re-learn (bias variance raised); it must not learn while the pair
  disagrees. Option 2, the reference's: reset the rate filters and zero the
  bias until the filter has one for the new device.
- **Accelerometer.** Offset and scale per sensor: today one set
  (`accel_cal`), and the calibration takes samples of any id. One set per
  sensor is needed before a standby accelerometer is usable.
- **Rotation.** Already per sensor in the board file and applied by the
  firmware; the Cube's three are still unmeasured.
- **Barometer.** Two barometers differ by a constant: the same offset
  trick, or the new filter's height-source bias (`ekf/hgt_bias.rs`).
- **Estimator.** A switch should be a counted reset, which the control
  side already follows (`follow_estimator_reset`), not a silent one.

### Logging and reporting

- Events: `SensorTimeout` and `SensorRejected` exist with id and kind. New:
  "inconsistent" (id, kind, magnitude) and "primary changed" (from, to,
  reason). Events not listed in `firmware/src/notices.rs` are silent.
- MAVLink, in the common dialect and not in `crates/mavlink` (ids from
  memory, **not verified**): `SCALED_IMU2` (116), `SCALED_IMU3` (129),
  `SCALED_PRESSURE2` (137), `SCALED_PRESSURE3` (143), `ESTIMATOR_STATUS`
  (230). `SYS_STATUS` has one gyro and one accelerometer bit: it could mean
  the primary, with a text for a degraded standby. I know no common message
  for "which instance is primary"; the reference uses a text and an event.
- Arming: a reject reason for inconsistent sensors (reference thresholds
  0.7 m/s², 0.25 rad/s, 60 deg), with a parameter value that switches it
  off, so a noisy third IMU does not leave a hobby user on the ground.

### Simulation

`sim-sensors` needs N instances of a model, each with its own seed, bias,
noise, rate and mounting, and fault modes beyond `off`, `dropout`,
`corrupt`: `stuck` (hold the last value), `bias_step` and `ramp`, `scale`
and `rotation`, `clip` at a range, `delay` and `jitter`, a `group` that
fails several targets at once (the SPI4 set), a compass offset proportional
to thrust, a barometer offset proportional to speed or thrust. Scenario
targets become `imu1`, `imu2`, `baro1`; assertions such as "no attitude
step above x at the switch" and "primary changed within y ms" make the
hand-over a gate.

### Staying optional

A compile-time capacity per tier (ADR-0009: one IMU at tier 0, three or
four at tier 1) and run-time parameters for the mode (off, report only,
fail over, isolate), the priorities and the thresholds. A one-IMU board
runs the health checks only.

### Staged paths

| Stage | Does | Rough size (estimate) | Needs first |
|---|---|---|---|
| S0 | Firmware reads every IMU and barometer that answers, distinct ids; core uses only the primary id; time-out and stale checks raise `SensorTimeout` | firmware 150 lines (H7 only), core 150, tests | Cube rotations measured; H7 step time measured with three reads |
| S1 "report" | Low-passed inconsistency per sensor, events, status text, arming check, log of all sensors; simulator instances | core 300, sim 300, two parameters | S0; per-sensor accelerometer and gyro offsets (parameters keyed by sensor) |
| S2 "fail over" | Primary changes on hard faults (dead, stuck, error density, clip rate) with bias hand-over for gyro and barometer | core 300, scenarios 6 to 8 | S1; decision on hand-over option |
| S3 "isolate" | Accumulated-error isolation with three sensors; with two, tie-break by analytic redundancy; barometer against GNSS height | core 300 to 400, scenarios | S2; flight logs from the Cube to set thresholds |
| S4 "several filters" | One filter per IMU and a selector | large; RAM about 8.5 KB per instance | E7; H7 timing of one instance |

Three paths: **minimal** S0 + S1 (know when sensors disagree, never switch
in flight); **middle** to S2 (survive a dead or stuck sensor); **full** to
S3, with S4 a separate decision. Each stage is useful alone.

## 6. Open questions for the owner

1. **Selection in the core or in the firmware?** Recommendation: the core
   (option B, with C's health input when needed): replay and scenarios then
   test it.
2. **May the F405 step change for this?** Recommendation: capacity as a
   tier constant so comparison code is not built at tier 0; accept one
   `hotpath` baseline change for the time-out and stale checks.
3. **How far now?** Recommendation: S0 and S1 on the Cube first; S2 after
   bench logs; S3 only with flight data; S4 decided after E7.
4. **Vote or prioritise?** Recommendation: priority plus health; no
   averaging or mid-value into the control loop (unlike sensors, shared bus).
5. **Two sensors disagree in flight and nothing breaks the tie?**
   Recommendation: stay on the primary, warn, refuse the next arming;
   stricter behaviour by parameter.
6. **Primary and fallback on the Cube.** Recommendation: an isolated-board
   IMU as primary, the SPI1 IMU as first fallback, the barometer on the
   other bus than the primary IMU; confirm with bench noise figures.
7. **Calibration per sensor, keyed by what?** Recommendation: the board
   file's sensor key plus the driver name.
8. **The Cube's heater and second compass** need new drivers (IO
   co-processor; the ICM-20948's auxiliary bus). Recommendation: neither
   before S2; the internal compass only as a consistency witness.
9. **Reporting:** `SCALED_IMU2/3` and `SCALED_PRESSURE2/3`, or texts only?
   Recommendation: texts and events first.

## Not verified

- Per-instance RAM and CPU of the reference's filter; its default compass
  priorities by bus; the thresholds of its two-receiver check; GNSS
  blending in earlier releases; the MAVLink ids in section 5.
- Potter and Suman 1977, Daly, Gai and Harrison 1979, Magill 1965: from
  memory, not opened. Willsky 1976, Sturza 1988: record and abstract only.
  Mid-value selection in triplex flight controls: no source opened.
- Every size and time marked estimate; the H7 step time with three IMU
  reads; the log's pacing; the Cube's rotations and per-sensor noise.

## Sources

Public papers (record and abstract only): A. S. Willsky, "A survey of
design methods for failure detection in dynamic systems", Automatica 12
(1976) 601-611, doi:10.1016/0005-1098(76)90041-8. M. A. Sturza, "Navigation
system integrity monitoring using redundant measurements", Navigation 35(4)
(1988) 483-501, doi:10.1002/j.2161-4296.1988.tb00975.x.

Reference files read (PX4, BSD-3-Clause; behaviour, names and numbers
only; the exact files and line ranges are the 2026-11-26 "sensor redundancy
research" rows of the reading log in `docs/temiz-oda-politikasi.md`): the
sensor hub (voter, validator, per-kind selection modules, parameters), the
estimator selector, the commander's consistency checks and parameters, two
status messages, and the multi-instance part of the estimator tuning page.
