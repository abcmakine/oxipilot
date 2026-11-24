<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0041: The estimator follows EKF2 - comparison, cost and staged replacement

**Status:** Proposed (2026-11-24). Carries out the first point of DL59;
nothing is built yet. The numbers in part 4 are estimates until package
E1 has measured them.

## 1. Context

- DL57 makes PX4 the single reference; DL58 draws the line at Embassy:
  above it the application works as PX4 does. DL59 (1) settles the
  estimator: it follows PX4's EKF2 in its states, its fusion and reset
  behaviour, its parameters and what it reports. Today's estimator, the
  right-invariant EKF on SE2(3) with the two IMU biases in
  `crates/core-estimator` (about 2800 lines with tests), is **replaced,
  not tuned towards EKF2**.
- What "follows EKF2" means here:
  - **States:** the same error-state vector (part 2), in the same frames
    and units, with the same states held or released under the same
    conditions.
  - **Fusion:** the same measurements, with the same models, gates
    (in standard deviations), noise floors and the same fusion time
    horizon with an output predictor in front of it.
  - **Resets and faults:** the same timeouts, the same reset targets, the
    same numerical safeguards, and the deltas a reset hands to the
    controllers.
  - **Reports:** the same information as EKF2's status and status flags
    (what is fused, what is faulty, accuracies, test ratios, reset
    counters), so that a ground station and the log see the same story.
- What it does not mean: our names stay our own (DL68) - parameters,
  types, crates and flags carry Oxipilot names, with
  `docs/px4-parity.md` as the map; a parameter takes its meaning, unit
  and default from its EKF2 counterpart (DL69). The vehicle never names
  PX4 (DL67). The clean-room rule holds: equations, behaviour, names and
  numbers are read from PX4's documentation and derivation sources; its
  code, the generated covariance code included, is not copied (every
  read is logged in `docs/temiz-oda-politikasi.md`).
- The binding rules of the core stay: no allocation (EKF2's ring
  buffers become fixed-size arrays), no `f64` (EKF2 is single precision
  already), no global state, no panics, time as an argument.
- Targets: STM32F405 (single-precision FPU, 168 MHz; the control step is
  2000 us, of which 956 to 1135 us are used on the Crazyflie today; flash
  328 KB of 1 MB used) and later the STM32H743.

## 2. EKF2 as read

Read from PX4's EKF2 documentation, the state definition and the list
of fused measurements in its derivation script, its parameter
definitions and its status messages (read log 2026-11-24).

**State vector.** 25 stored values, **24 error states** (the attitude
is a quaternion of four values whose error is a three-element rotation
vector):

| State | Size | Unit, frame |
|---|---|---|
| attitude (quaternion, NED to body) | 3 (4 stored) | rad |
| velocity | 3 | m/s, NED |
| position | 3 | m, local NED (published also as latitude, longitude, altitude) |
| gyro bias | 3 | rad/s, body |
| accelerometer bias | 3 | m/s^2, body |
| Earth magnetic field | 3 | gauss, NED |
| body magnetic field bias | 3 | gauss, body |
| wind velocity | 2 | m/s, north and east |
| terrain height | 1 | m |

The derivation can be generated without the six magnetic states, without
the two wind states, or without both: 18, 22 or 16 error states. Heading
fusion remains without the magnetic states; drag, airspeed and sideslip
fusion need the wind states. The terrain state is always present.

**Measurements fused** (each as a scalar or per axis, Joseph form):

| Source | Model | Rate needed or used |
|---|---|---|
| IMU | prediction input only (delta angle and delta velocity), never an observation | sensor rate, down-sampled to the filter period `EKF2_PREDICT_US` = 10 000 us (100 Hz) |
| GNSS position and velocity | horizontal position, height, 3D velocity; quality checks before use (`GNSS_CHECK`, `GNSS_REQ_*`, 10 s healthy at start) | receiver rate, typically 5 to 10 Hz |
| GNSS yaw (dual antenna) | yaw | receiver rate |
| barometer | height, with ground-effect dead zone and optional static-pressure position-error correction | at least 5 Hz for any height source |
| magnetometer | 3-axis field (attitude, field and bias states) or heading only; declination as a synthetic measurement | at least 5 Hz |
| range finder | height above terrain, conditionally (`EKF2_RNG_CTRL` 1: below a speed and height) or always | sensor rate |
| optical flow | flow rate against terrain | sensor rate |
| airspeed, synthetic sideslip | fixed wing: wind states | sensor rate |
| drag specific force | multirotor: wind states (`EKF2_DRAG_CTRL`, `EKF2_MCOEF`, `EKF2_BCOEF_*`) | IMU |
| gravity vector | accelerometer as tilt observation (`EKF2_IMU_CTRL`) | IMU |
| external vision, auxiliary velocity, auxiliary global position, ranging beacon | position, velocity, yaw, height | sensor rate |
| fake position / held height | when nothing else aids (`EKF2_NOAID_NOISE` 10 m) | filter period |

At most one sample per sensor enters each filter period (the observation
buffers are spaced so).

**Fusion time horizon and output predictor.** The filter runs on a
delayed horizon so that every measurement is fused at the time it was
taken: each sensor's samples wait in a FIFO buffer and are taken out when
the horizon reaches them. Buffer length is `EKF2_DELAY_MAX` (200 ms)
divided by the filter period, at least two (IMU buffer 20 entries at the
defaults); the observation buffers are sized from the largest configured
`EKF2_*_DELAY`. Delays: barometer 0 ms, magnetometer 0 ms, range finder
5 ms, airspeed 100 ms. A complementary filter, the output predictor,
carries the states from the horizon to the current time on every IMU
sample and pulls itself towards the delayed solution with time constants
`EKF2_TAU_VEL` and `EKF2_TAU_POS` (0.25 s each); its tracking errors are
reported (`output_tracking_error`).

**Resets and faults.**

- Horizontal dead reckoning is allowed for 7 s (`reset_timeout_max`)
  before a reset to the measurement or a change of what is fused; height
  fusion may fail for 5 s (`hgt_fusion_timeout_max`) before a reset; the
  horizontal solution is reported valid for `EKF2_NOAID_TOUT` (5 s)
  without aiding. Today's ADR-0037 already follows the 7 s and the 5 s
  of horizontal dead reckoning.
- `EKF2_GPS_MODE` 0 (automatic) resets to GNSS on a fusion timeout when
  no other position source fuses; 1 (dead reckoning) avoids resets while
  other position or velocity sources fuse and marks a drifting receiver
  faulty. The height follows `EKF2_HGT_REF` (default barometer).
- `EKF2_MAG_TYPE`: automatic (heading only before arming, the full
  attitude after), heading only, none, init only. A magnetometer that
  fails its checks (`EKF2_MAG_CHECK`, strength and inclination
  tolerances) is declared faulty and left out.
- Numerical safeguards on every update: an innovation variance below the
  observation variance or an update that would make a variance negative
  skips the update and resets the affected rows and columns; variances
  are kept non-negative and below an upper limit; symmetry is forced; the
  fault is reported in `filter_fault_flags`.
- Every reset is counted (horizontal and vertical position and velocity,
  attitude) and its delta is published with the local position, so the
  controllers can shift their setpoints (today's `Report` does the
  latter for position and heading).

**What it reports.** `estimator_status`: horizontal and vertical
accuracy, innovation test ratios per source, GNSS check failure bits,
the control-status bitmask, filter fault flags, solution-status flags,
reset counters, time slip, magnetic field strength and inclination, and
pre-flight innovation failures. `estimator_status_flags`: about 50
booleans for what is being fused or is faulty (tilt and yaw aligned,
GNSS position and velocity, baro height, magnetic heading or 3D, in air,
wind, at rest, inertial dead reckoning, ground effect, fake position, and
the bad-sensor flags such as accelerometer clipping).

**Main parameters** (default, unit):

| Group | Parameters |
|---|---|
| filter | `EKF2_PREDICT_US` 10000 us; `EKF2_DELAY_MAX` 200 ms; `EKF2_TAU_VEL` 0.25 s; `EKF2_TAU_POS` 0.25 s; `EKF2_VEL_LIM` 100 m/s; `EKF2_NOAID_TOUT` 5000000 us; `EKF2_NOAID_NOISE` 10 m; `EKF2_ANGERR_INIT` 0.1 rad; `EKF2_HGT_REF` 1 (barometer); `EKF2_IMU_POS_X/Y/Z` 0 m |
| IMU | `EKF2_GYR_NOISE` 0.015 rad/s; `EKF2_ACC_NOISE` 0.35 m/s^2; `EKF2_GYR_B_NOISE` 0.001 rad/s^2; `EKF2_ACC_B_NOISE` 0.003 m/s^3; `EKF2_GBIAS_INIT` 0.1 rad/s; `EKF2_ABIAS_INIT` 0.2 m/s^2; `EKF2_GYR_B_LIM` 0.15 rad/s; `EKF2_ABL_LIM` 0.4 m/s^2; `EKF2_ABL_ACCLIM` 25 m/s^2; `EKF2_ABL_GYRLIM` 3 rad/s; `EKF2_ABL_TAU` 0.5 s; `EKF2_IMU_CTRL` 7; `EKF2_GRAV_NOISE` 1 g0 |
| GNSS | `EKF2_GPS_CTRL` 7; `EKF2_GPS_MODE` 0; `EKF2_GPS_P_NOISE` 0.5 m; `EKF2_GPS_V_NOISE` 0.3 m/s; `EKF2_GPS_P_GATE` 5 SD; `EKF2_GPS_V_GATE` 5 SD; `EKF2_GPS_YAW_RST` 10 s |
| barometer | `EKF2_BARO_CTRL` 1; `EKF2_BARO_NOISE` 3.5 m; `EKF2_BARO_GATE` 5 SD; `EKF2_BARO_DELAY` 0 ms; `EKF2_GND_EFF_DZ` 4 m; `EKF2_GND_MAX_HGT` 0.5 m; `EKF2_PCOEF_*` 0 |
| magnetometer | `EKF2_MAG_TYPE` 0; `EKF2_MAG_NOISE` 0.05 gauss; `EKF2_MAG_GATE` 3 SD; `EKF2_MAG_DELAY` 0 ms; `EKF2_MAG_B_NOISE` 0.0001 gauss/s; `EKF2_MAG_E_NOISE` 0.001 gauss/s; `EKF2_DECL_TYPE` 3; `EKF2_MAG_ACCLIM` 0.5 m/s^2; `EKF2_MAG_CHECK` 1; `EKF2_MAG_CHK_STR` 0.2 gauss; `EKF2_MAG_CHK_INC` 20 deg; `EKF2_HDG_GATE` 2.6 SD; `EKF2_HEAD_NOISE` 0.3 rad |
| wind, drag | `EKF2_WIND_NSD` 0.05 m/s^2/sqrt(Hz); `EKF2_DRAG_CTRL` 0; `EKF2_DRAG_NOISE` 2.5 (m/s^2)^2; `EKF2_MCOEF` 0.15 1/s; `EKF2_BCOEF_X/Y` 100 kg/m^2 |
| terrain, range | `EKF2_TERR_NOISE` 5 m/s; `EKF2_TERR_GRAD` 0.5 m/m; `EKF2_RNG_CTRL` 1; `EKF2_RNG_NOISE` 0.1 m; `EKF2_RNG_GATE` 5 SD; `EKF2_RNG_DELAY` 5 ms |

## 3. Today's estimator set against it

| Topic | Today (`core-estimator`) | EKF2 | Verdict |
|---|---|---|---|
| filter | right-invariant EKF on SE2(3), error `x = exp(xi) x_hat` | multiplicative error-state EKF, quaternion | differs: replaced |
| states | 15: attitude, velocity, position, gyro bias, accel bias | 24: the same 15 plus Earth field 3, body field bias 3, wind 2, terrain 1 | missing 9 |
| prediction | nominal state every IMU sample (1 kHz); covariance every 4th sample (250 Hz, ADR-0012) | state and covariance at the filter period (100 Hz) on down-sampled increments; output predictor every IMU sample | differs |
| time horizon | none: fused when it arrives, at most a few ms late | delayed horizon, per-sensor delay, output predictor | missing |
| barometer | height, 0.5 m noise, gate 5 SD, ground-effect dead zone with the ArduPilot-style held sigma | height, 3.5 m, gate 5 SD, dead zone from zero (`EKF2_GND_EFF_DZ`, `EKF2_GND_MAX_HGT`) | differs (part 8, Q6) |
| GNSS | position and velocity, noise floors 0.3 m and 0.05 m/s, reset after 7 s, no quality checks | position, height and velocity, floors 0.5 m and 0.3 m/s, `GNSS_REQ_*` checks, `EKF2_GPS_MODE` | partly; checks missing |
| magnetometer | heading only, 0.05 rad, reset after 5 s, no declination (roadmap D11) | 3-axis field with field and bias states, or heading; `EKF2_MAG_TYPE`; field checks; declination | mostly missing |
| pseudo-measurements | zero velocity on the ground, loose fixed position in the air (10 m), drag | at-rest detection, fake position (10 m), held height, drag into the wind states | similar, differs in detail |
| gravity / tilt | through the pseudo-measurements | gravity vector fusion (`EKF2_IMU_CTRL`) | missing |
| clipping | gyro clip: not integrated; accel clip: velocity variance grown by 4.9 m/s^2 (already EKF2's number) | the same accel rule, bias learning inhibited on a clipped axis, bad-accelerometer state | partly |
| bias learning limits | gyro bias limited to 0.2 rad/s | `EKF2_GYR_B_LIM` 0.15 rad/s; accel bias learning gated by `EKF2_ABL_*` | differs |
| dead reckoning | ADR-0037: aiding, 5 s, `eph` 3 m with 2.5 hysteresis | the source of those numbers | same |
| resets | position to GNSS, heading to the compass; deltas in `Report` | the same plus velocity, height and attitude resets with counters | partly |
| numerical safeguards | Joseph form, gate, reset on divergence | the safeguards in part 2 with fault flags | partly |
| reports | `StateFlags`: six booleans; `Report`: diverged, two resets | status, status flags, accuracies, test ratios, counters | mostly missing |
| configuration | `EstimatorConfig`, constants; one parameter (`EKF_DRAG`) | about 100 parameters | missing |

**Callers that depend on today's interface:**

- `crates/core-autopilot/src/lib.rs`: builds `Estimator::new(EstimatorConfig
  { drag_coeff_per_s, ..multirotor_default() })`; every step calls
  `set_ground_hint`, `set_ground_effect`, `set_mag_cal`, `set_accel_cal`,
  `update(t, input)` and `state(t)`; `set_gyro_bias` after a gyro
  calibration; `is_initialized` for arming; `follow_estimator_reset`
  reads `Report` (`pos_reset_ned_m`, `heading_reset`,
  `heading_delta_rad`, `diverged`); about 25 reads of `state(t)` and its
  `flags` in the modes, failsafe and arming code.
- `crates/core-autopilot/src/tests*.rs` (four files), the on-board cost
  bench `crates/firmware/src/bench.rs`, and the host timing test
  `sim/runner/src/tests_timing.rs` (which reaches into `nav`).
- Everything else reads `core_types::State` and `StateFlags` from the
  step's output (modes, MAVLink, log). Keeping that contract keeps those
  untouched; EKF2's richer report is added beside it, not into it.

## 4. Cost on the F405 (estimates)

All numbers in this part are **estimates**, scaled from today's
measurements on the GEPRC F405 with the flash accelerator on (ADR-0012:
15-state covariance prediction 155 us, one scalar fusion about 90 us,
the estimator about 1.1 KB) and from operation counts. Package E1
replaces them with measurements.

**RAM** (`f32`, fixed-size arrays, defaults of part 2):

| Item | 24 states | 18 states (no magnetic states) |
|---|---|---|
| covariance, full matrix | 2304 B | 1296 B |
| a second matrix as scratch for the prediction (if not done in place) | 2304 B | 1296 B |
| state (25 values) and its delayed copy | 200 B | 150 B |
| IMU buffer, 20 entries of about 40 B | 800 B | 800 B |
| output predictor buffer, 20 entries of about 48 B | 960 B | 960 B |
| observation buffers (GNSS, barometer, magnetometer, range), up to 20 each | about 2 KB | about 1.8 KB |
| **total** | **about 8.5 KB** (6 KB without scratch) | **about 6.3 KB** |

Today: about 1.1 KB. The F405 has 128 KB SRAM and 64 KB CCM; the amount
fits, but the scratch must not sit on the stack (2.3 KB), and the
observation buffers shrink with `EKF2_DELAY_MAX` set to the largest real
delay.

**Arithmetic of one prediction** (24 error states):

- Dense `F P F^T + Q`: about 2 x 24^3 = 28 000 multiply-adds; at 2 to 3
  cycles each about 55 000 to 85 000 cycles, **330 to 500 us**.
- Block-sparse, as today: the transition has identity blocks for the
  magnetic, wind and terrain states and the same seven non-trivial 3x3
  blocks as today; the cost grows with the number of rows the blocks
  touch (24 against 15, x1.6) to x2.6 if the cross terms are not
  exploited: **250 to 400 us**.
- Written out with symmetry (the upper triangle, 300 entries, each a short
  sum of products) as a symbolic derivation produces: estimated
  **100 to 250 us**.
- At 100 Hz instead of 250 Hz, the prediction's share of the CPU stays
  near today's (1.5 to 4 % against 3.9 %).

**Arithmetic of one scalar fusion:** `K = P h^T / s` costs N times the
non-zeros of `h` (usually 1 to 7); the update `P -= K (h P)` with
symmetry about N^2/2 = 300 multiply-adds, the Joseph form about three
times that. **15 to 40 us per scalar**, if written O(N^2). Today's 90 us
for 15 states shows today's update is not written that way; scaled
unchanged it would be about 230 us, so E1 measures the O(N^2) form
first. A GNSS sample (6 scalars) costs 90 to 240 us, a 3-axis
magnetometer sample 45 to 120 us.

**Output predictor**, every IMU sample: a quaternion, velocity and
position update plus the correction, about today's `nav::propagate`:
**5 to 15 us**.

**What it suggests for the step.** With the rate split of part 6, the
worst step carries the per-sample work plus the larger of one prediction
or one fusion source. Today's estimator share of the worst step is one
source (up to three scalars, about 265 us) or one prediction (155 us).
Estimated change of the worst step: **-50 to +150 us** with a symbolic or
symmetric prediction and an O(N^2) update; **up to +350 us** with a dense
prediction. On the Crazyflie the margin is 865 to 1044 us, so even the
dense case fits, but not with the margin the owner has kept so far.

**Flash.** Today's estimator is not measured on its own. Estimated for
the first EKF2 subset (prediction, GNSS, barometer, magnetometer,
drag/wind, control logic, reports): **25 to 50 KB**, of which an unrolled
covariance prediction is 8 to 20 KB. 328 KB of 1 MB are used: it fits.

**States switched off on a small board.** Three ways, all inside EKF2's
behaviour:

1. **Build time:** EKF2's derivation itself offers the variants without
   the magnetic states, without wind, or without both (18, 22, 16
   states). A board file or a cargo feature picks the variant; a vehicle
   without a compass, or a multirotor without drag fusion, loses nothing
   it would have used. Saves RAM and time roughly with N^2 to N^3.
2. **Run time, inhibited:** EKF2 keeps a state in the vector but holds it
   (no prediction noise, zeroed cross-covariances) while it is not
   observable or not enabled (`EKF2_MAG_TYPE` none, `EKF2_DRAG_CTRL` 0,
   no range finder for the terrain state). Same RAM, a little less time
   if the inhibited block is skipped.
3. **Not offered:** the terrain state cannot be removed by EKF2's
   derivation; one state is cheap and it stays.

Recommendation: the full 24 states by default on every board; the
18-state variant only if E1's numbers do not fit the F405 (part 8, Q3).

**Measurement package (E1).** What it builds: the new filter's state
layout and covariance, the covariance prediction in the form part 5
recommends (and, for comparison, a dense generic one), the scalar
O(N^2) Joseph update, and the output predictor step, in the 24- and
18-state variants. How it is timed on the host: a timing test beside
`sim/runner/src/tests_timing.rs` that runs each part 10 000 times on
recorded inputs and prints the median and the worst in ns (reported, not
gated), together with today's prediction and fusion for the same build.
What the coordinator runs on a board: the boot bench in
`crates/firmware/src/bench.rs` gets one entry per part (DWT cycle
counter, the existing output); the coordinator flashes the GEPRC F405,
reads the numbers with the accelerator on, notes the flash delta from
the `boyut` gate's report and the RAM from the map file, and the result
replaces part 4's estimates in this ADR.

## 5. How the covariance equations are obtained

The prediction Jacobian, the process noise mapping and each measurement
Jacobian have to be written without copying PX4's generated code. The
models themselves (part 2) are public: PX4's documentation of its
process and observation models and the standard error-state kinematics.

| Option | For | Against |
|---|---|---|
| **A. Our own symbolic script** in the repository (Python with SymPy, BSD licence), written from the models, generating Rust with common subexpressions and only the upper triangle | the fastest code; a new state or measurement is a few lines of model; the variants of part 4 come from one script | a Python toolchain beside cargo; generated code is long and must be checked against the script (a regeneration diff); its shape invites comparison with PX4's generated file, which nobody may open while writing it |
| **B. By hand**, block by block, as today's `nav::transition_blocks` | the transition is mostly identity; the non-trivial blocks are the same seven as today; most measurement Jacobians have one to seven non-zeros; readable; no tooling; today's practice of checking analytic Jacobians against numeric ones in tests carries over | the 3-axis magnetometer, drag and flow Jacobians are longer and easy to get wrong; symmetry and sparsity are exploited by hand |
| **C. Numerically**, Jacobians by finite differences or forward-mode dual numbers at run time | no derivation; any `h(x)` works | the dense cost of part 4 every time; finite differences in `f32` lose digits; dual numbers multiply the cost of `f` by the state count |

**Recommendation: B for the filter, C only in the tests.** The
transition is block-sparse with identity rows for nine of the 24
states, so a hand-written block form gets most of what a symbolic script
would (part 4: 250 to 400 us before exploiting symmetry), stays readable,
and needs no toolchain outside cargo; it also keeps clear of any
resemblance to PX4's generated file. Every analytic Jacobian is checked
against a numeric one in a host test, as today. If E1 measures the hand
form above budget on the F405, A is the fallback, decided then with
numbers.

## 6. Where it runs

| | **In the control step, split by rate** (ADR-0012 today) | **In a task of its own**, the step reads its output (PX4's placement) |
|---|---|---|
| what runs in the step | per IMU sample: down-sampling and the output predictor; once per filter period one prediction; in the other steps at most one fusion source | per IMU sample: the output predictor (it must stay current); the delayed filter runs in a lower-priority task and publishes its correction |
| ADR-0002 | unchanged (no async in control) | the task is not async either, but it is a second scheduled context in the core path |
| replay (ADR-0013, `tools/replay`) | bit-exact, as today | bit-exact only if the correction is applied at a fixed step index and the task always meets that deadline; an overrun changes the result |
| `hotpath` (ADR-0026) | the filter is in the step's machine code: one new baseline when it arrives, then guarded as today | the filter leaves the step; the step gets cheaper and the filter needs its own guard (timing budget per period), which does not exist yet |
| more than one core (ADR-0031) | the step and the filter share the control core | the task can be placed on a second core through the board file, the correction crossing over the bus |
| single-core F405, H743 | deterministic worst step = per-sample work + max(prediction, one source) | only preemption is gained; the worst step falls by the prediction's cost, the filter's latency becomes variable |

**Recommendation: in the control step, split by rate.** It keeps
bit-exact replay, the one comparison tool part 7 depends on; it keeps
`hotpath` meaningful; it works the same on every board, one core or
several. The filter's interface is shaped so that either placement is
possible later without a rewrite: the per-sample output predictor, the
delayed `predict` and the per-source `fuse` are separate calls on the
filter's own struct, with no hidden time. A board with a second core
(ADR-0031) can then move the delayed half into a task when its numbers
justify it; that move is its own ADR.

## 7. Staged plan

Each package fits one session; `crates/core-autopilot/src/lib.rs` and
`crates/firmware/src/main.rs` have one writer at a time. The new filter
is written beside today's, in `crates/core-estimator/src/ekf/` (our
name for the module; `pub mod ekf;` is the only line of today's
`lib.rs` touched before E9), so that every caller keeps its import until
the switch. Until E6 the filter takes its settings from a config struct
holding EKF2's defaults; parameters arrive in E6 and later.

| # | Package | Files | Tests | Gates | Done when |
|---|---|---|---|---|---|
| E1 | **State layout and cost measurement** | `crates/core-estimator/src/ekf/{mod,state,covariance,fuse}.rs`, `lib.rs` (one line), `sim/runner/src/tests_timing.rs` (or a sibling file), `crates/firmware/src/bench.rs` (firmware writer) | analytic against numeric Jacobians; symmetry and non-negative variance after 10 000 random predictions and fusions; a 24- and an 18-state build | `bicim lint test nostd yasakli`, `boyut` by the coordinator | the coordinator has run the board bench and part 4 holds measured numbers; Q1 and Q3 can be answered |
| E2 | **The delayed filter with IMU and barometer** | `ekf/{buffer,imu,output,init,baro,health}.rs` | tilt and gyro-bias alignment at rest; a delayed barometer step reaches the output through the predictor with `TAU_POS`; a negative variance is caught and the rows reset; ground-effect dead zone; accel clipping; bias limits | `bicim lint test nostd yasakli` | a hover with barometer only holds height on the host like today's filter |
| E3 | **GNSS** | `ekf/{gnss,checks,reset}.rs` | quality checks and the 10 s start; position and velocity gates; reset after 7 s; `GPS_MODE` 0 and 1; dead-reckoning valid for `NOAID_TOUT`, `eph` hysteresis (ADR-0037's tests restated for the new filter) | as E2 | ADR-0037's test list passes against the new filter |
| E4 | **Magnetometer** | `ekf/mag.rs` | `MAG_TYPE` automatic, heading, none, init only; field and inclination checks; heading reset with its delta; the 18-state build without the magnetic states still fuses heading | as E2 | today's compass tests and the heading-reset delta pass |
| E5 | **Wind, drag, fake position, terrain held, status report** | `ekf/{wind,drag,aiding,status}.rs`; `crates/core-types/src/state.rs` (a new status struct beside `StateFlags`, which stays) | drag into wind; fake position at 10 m when nothing aids; status flags and counters; the mapping to `StateFlags` | as E2 | the new filter produces `State`, `StateFlags` and the reset deltas `follow_estimator_reset` needs |
| E6 | **Selection in the core, comparison tools, first parameters** | `crates/core-autopilot/src/lib.rs` (one writer), `core-autopilot/src/params.rs`, `tools/replay`, `sim/runner` (a `--estimator` option), `docs/px4-parity.md`, book `subsystems/estimator.md`, `reference/parameters.md` (paramgen) | every core test passes with each estimator; replay of an `.oxl` log is still bit-exact with the logged estimator | all 15 by the coordinator; `hotpath` asks for a baseline | a build-time choice of estimator (a cargo feature of `core-autopilot`, default today's) works in the simulator, the tests and replay |
| E7 | **Comparison campaign** | `sim/runner` reports, `scenarios/` (only where a scenario encodes today's filter's numbers), the book | every TOML scenario and the JSBSim flight run with both estimators; a table of position, height and attitude error against the simulator's truth; `replay --shadow` on the bench logs | `senaryo jsbsim` and all 15 by the coordinator | the new filter is at least as good in every scenario, or each worse case is explained and accepted by the owner |
| E8 | **Firmware and board** | `crates/firmware/src/main.rs` (one writer), `bench.rs`, `tasks.toml` if a static moves | board bench; step time on the GEPRC F405 and the Crazyflie by the coordinator, IMU only, with barometer, with GNSS where present | `boyut hotpath unsafe boardlint` by the coordinator | worst step and overruns measured on the bench, with motors off, inside the budget |
| E9 | **Default and removal** | `crates/core-estimator/src/{lib,nav,tests}.rs` (today's filter removed; the new one becomes the crate's `Estimator`), `crates/core-autopilot` (feature removed), `sim/runner/src/tests_timing.rs`, the book, ADR-0012 marked superseded | the whole suite | all 15 | one estimator remains; the owner has flown it (coordinator) |

**Comparing old and new before removal.** The simulator has the truth:
from E6 every scenario can run with either estimator, and E7 tabulates
the errors and the pass/fail per scenario side by side. Replay
(`tools/replay`) re-runs a `.oxl` log in the core bit-exactly with the
estimator the log was recorded with; E6 adds a shadow mode that feeds
the same logged sensor samples (the log keeps raw samples) into the new
filter as well and prints the difference of its state from the logged
one per step, with a tolerance, so bench and flight logs from the
Crazyflie and the GEPRC board are compared before any of them flies on
the new filter.

**Parameters by package** (our own names chosen in each package and
mapped in `docs/px4-parity.md`, PX4 meaning, unit and default, DL68 and
DL69):

- E6: the filter and IMU group (`EKF2_PREDICT_US` is a build constant,
  not a parameter, so replay stays exact; `DELAY_MAX`, `TAU_VEL`,
  `TAU_POS`, `NOAID_TOUT`, `NOAID_NOISE`, `GYR_NOISE`, `ACC_NOISE`,
  `GYR_B_NOISE`, `ACC_B_NOISE`, `GYR_B_LIM`, `ABL_*`, `HGT_REF`), the
  barometer group (`BARO_CTRL`, `BARO_NOISE`, `BARO_GATE`, `BARO_DELAY`,
  `GND_EFF_DZ`, `GND_MAX_HGT`), the GNSS group (`GPS_CTRL`, `GPS_MODE`,
  `GPS_P_NOISE`, `GPS_V_NOISE`, `GPS_P_GATE`, `GPS_V_GATE`, and the
  `GNSS_REQ_*` checks), the magnetometer group (`MAG_TYPE`, `MAG_NOISE`,
  `MAG_GATE`, `MAG_DELAY`, `MAG_B_NOISE`, `MAG_E_NOISE`, `MAG_CHECK`,
  `MAG_CHK_STR`, `MAG_CHK_INC`, `HDG_GATE`, `HEAD_NOISE`, a declination),
  and the drag group (today's `EKF_DRAG` becomes `MCOEF` with
  `DRAG_CTRL`, `DRAG_NOISE`, `WIND_NSD`). About 45 parameters; E6 may
  split them over two sessions because each one touches four places in
  `params.rs` (book `guides/add-parameter.md`).
- Later, with their sources: range finder and terrain, optical flow,
  airspeed and sideslip, external vision.
- The Crazyflie's values (where today's 0.5 m barometer noise or 0.05 m/s
  GNSS floor were tuned to it) are written down as that vehicle's
  settings in E6, before E8.

## 8. Open questions for the owner

1. **Where it runs** (part 6). Recommendation: in the control step,
   split by rate; an interface that allows a task later. Keeps
   bit-exact replay and `hotpath` on every board, one core or several,
   and lets a multi-core board move the delayed half later by its own
   ADR.
2. **How the equations are obtained** (part 5). Recommendation: by
   hand, block-sparse, checked numerically in tests; our own SymPy
   script only if E1 shows the hand form does not fit. No toolchain
   outside cargo, and nothing that resembles PX4's generated file.
3. **Which states on a small board** (part 4). Recommendation: all 24
   by default everywhere; the 18-state build (no magnetic states) as an
   option a board file or a feature selects, used only where E1's
   numbers require it. The vehicle classes then share one filter; a
   board without a compass, a rover or a boat can drop states without a
   different estimator.
4. **What the core is told** (part 3). Recommendation: keep `State` and
   `StateFlags` as the contract the modes read, and add EKF2's status
   (fused sources, faults, accuracies, test ratios, reset counters) as a
   separate struct for the log and the ground station. The modes and
   failsafes are untouched by the replacement, and the status can grow
   with new sources.
5. **Declination before roadmap D11.** EKF2's default `EKF2_DECL_TYPE` 3
   takes it from a world magnetic model, which we do not have.
   Recommendation: a stored declination parameter until D11, with the
   magnetic-states fusion otherwise as EKF2; the heading is then true,
   not magnetic, from E4.
6. **Barometer in ground effect.** Today's rule holds the innovation at
   minus one sigma (ArduPilot's); PX4's dead zone starts at zero, which
   lifted the simulated nano's estimate 0.66 m. DL57 retires ArduPilot as
   a reason. Recommendation: EKF2's rule, measured in SITL with the
   wash model in E2; if the lift returns, the difference is kept as a
   documented exception with that measurement as its reason.
7. **Defaults that were tuned to the Crazyflie** (DL69): EKF2's
   barometer noise is 3.5 m against today's 0.5 m, its GNSS velocity
   floor 0.3 m/s against 0.05 m/s. Recommendation: EKF2's defaults, the
   Crazyflie's values as its own settings, written down in E6 before it
   flies on the new filter.
8. **When the old filter goes.** Recommendation: after E7 shows every
   scenario at least as good (or each exception accepted) and E8 fits
   the F405's budget; the build-time choice of E6 is removed in E9 and
   not kept as a permanent option, so only one estimator is maintained.

## 9. Out of scope

- **Yaw from GNSS velocity (EKF-GSF, roadmap D13):** deferred by the
  owner; not planned here.
- **Several filter instances and the selector** (`EKF2_MULTI_*`, the
  selector module): needs several IMUs; the filter's struct allows two
  instances already (no global state), the selection is later.
- **Optical flow, range finder, airspeed and sideslip, external vision,
  auxiliary velocity and global position, ranging beacon, GNSS yaw:**
  each a later package with its sensor; the terrain state is held until
  then.
- **The world magnetic model** (roadmap D11): declination by parameter
  until then (Q5).
- **The MAVLink estimator status messages:** a protocols package once E5's
  status struct exists.
- **ULog and uORB:** DL59 (2) and (3) keep OxiLog and OxiBus.
- **Static-pressure position-error correction** (`EKF2_PCOEF_*`): fixed
  wing; added with airspeed fusion.
- **Tuning for the H743:** the same filter; its numbers are measured
  when that board runs.

## What could not be determined from the reading

- The GNSS measurement delay: no `EKF2_GPS_DELAY` exists among the EKF2
  parameter files of the checkout read; where EKF2 takes it from is to be
  found in E3.
- The frame of the attitude error (body or navigation) in EKF2's current
  derivation: to be read from its process-model documentation in E1.
- The size of today's estimator in flash: measured in E1.
