<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0041: The estimator follows EKF2 - comparison, cost and staged replacement

**Status:** Accepted (2026-11-24, owner, decision-log row DL78: the eight
questions of the proposal answered, see part 8, with a standing
instruction to take PX4's approach on the application side without an
interim of our own). Carries out the first point of DL59; nothing is
built yet. The numbers in part 4 are estimates until package E1 has
measured them.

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
  read is logged in `docs/clean-room-policy.md`).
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
| barometer | height, 0.5 m noise, gate 5 SD, ground-effect dead zone with the ArduPilot-style held sigma | height, 3.5 m, gate 5 SD, dead zone from zero (`EKF2_GND_EFF_DZ`, `EKF2_GND_MAX_HGT`) | differs: EKF2's rule (part 8, decision 6) |
| GNSS | position and velocity, noise floors 0.3 m and 0.05 m/s, reset after 7 s, no quality checks | position, height and velocity, floors 0.5 m and 0.3 m/s, `GNSS_REQ_*` checks, `EKF2_GPS_MODE` | partly; checks missing |
| magnetometer | heading only, 0.05 rad, reset after 5 s, no declination (roadmap D11, now part of this work) | 3-axis field with field and bias states, or heading; `EKF2_MAG_TYPE`; field checks; declination | mostly missing |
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

| Item | 24 states | 16 states |
|---|---|---|
| covariance, full matrix | 2304 B | 1024 B |
| a second matrix as scratch for the prediction (if not done in place) | 2304 B | 1024 B |
| state (25 values) and its delayed copy | 200 B | 136 B |
| IMU buffer, 20 entries of about 40 B | 800 B | 800 B |
| output predictor buffer, 20 entries of about 48 B | 960 B | 960 B |
| observation buffers (GNSS, barometer, magnetometer, range), up to 20 each | about 2 KB | about 1.8 KB |
| **total** | **about 8.5 KB** (6 KB without scratch) | **about 5.7 KB** |

Today: about 1.1 KB. The F405 has 128 KB SRAM and 64 KB CCM; the amount
fits, but the scratch must not sit on the stack (2.3 KB). Because the
core does not allocate (binding rule 4), the buffers have a capacity
fixed at build time (32 entries proposed); `EKF2_DELAY_MAX` divided by
`EKF2_PREDICT_US` beyond that capacity is refused when the parameter is
set, with that reason.

**Arithmetic of one prediction.** With the transition written in the
block form of part 5 (`F = I + E`, four non-zero 3x3 blocks in `E`),
`F P F^T = P + E P + (E P)^T + E P E^T`: `E P` is four 3x3-by-3x24
products (about 860 multiply-adds), its transpose is free by symmetry,
`E P E^T` touches the 9x9 kinematic corner (about 300), and the noise
adds a few dozen. About **1 500 multiply-adds**, under 50 us at 2 to 4
cycles each. Today's block code for 15 states, of the same shape, runs
at 155 us, so the implementation's overhead (copies, generic matrix
code) dominates; the estimate is therefore **50 to 400 us** until E1
measures it. A dense `F P F^T` (28 000 multiply-adds, 330 to 500 us) is
built in E1 only as the reference. At 100 Hz instead of 250 Hz the
prediction's share of the CPU stays at or below today's 3.9 %.

**Arithmetic of one scalar fusion:** `u = P h^T` costs N times the
non-zeros of `h` (usually 1 to 7); the Joseph update written as in
part 5 costs about 3 N^2 / 2 = 860 multiply-adds with symmetry. **15 to
40 us per scalar.** Today's 90 us for 15 states shows today's update is
not written that way; scaled unchanged it would be about 230 us, so E1
measures the O(N^2) form. A GNSS sample (6 scalars) costs 90 to 240 us,
a 3-axis magnetometer sample 45 to 120 us.

**Output predictor**, every IMU sample: a quaternion, velocity and
position update plus the correction, about today's `nav::propagate`:
**5 to 15 us**.

**World magnetic model** (part 8, decision 5): three tables of 19 x 37
16-bit values (declination, inclination, strength on a 10 degree grid,
EKF2's layout) are **4218 bytes of table data** (E4, from the generated table: 3 x 19 x
37 x 2; the lookup code comes on top and is measured with the filter in the
`size` report). Interpolation error of that grid against the model
(`magtable --report`): declination within 2.2 degrees up to 50 degrees of
latitude, 10 degrees near the south magnetic pole (55 to 60 S),
inclination 3.6 degrees, strength 560 nT. A coarser grid saves flash but
keeps no useful bound: 15 degrees (1950 bytes) gives 11.9 degrees of
declination error up to 50 degrees of latitude, 20 degrees (1140 bytes)
5.5, 30 degrees (546 bytes) 28, so no coarser grid is offered. A lookup is a bilinear
interpolation of four corners per table, **under 5 us**, made only when
the GNSS position moves the declination (not per step).

**What it suggests for the step.** With the placement of part 6, the
worst step carries the per-sample work plus one unit of the delayed half
(the prediction or one source). Today's estimator share of the worst
step is one source (up to three scalars, about 265 us) or one prediction
(155 us). Estimated change of the worst step: **-50 to +150 us**. On the
Crazyflie the margin is 865 to 1044 us.

**Flash.** Today's estimator is not measured on its own. Estimated for
the first EKF2 subset (prediction, GNSS, barometer, magnetometer with the
magnetic model, drag and wind, control logic, reports): **30 to 55 KB**,
the table included. 328 KB of 1 MB are used: it fits.

**States switched off on a small board:** the four supported sets and
how a board selects one are decision 3 (part 8). Run time inhibition is
EKF2's own: a state stays in the vector but is held (no process noise,
zeroed cross-covariances, its gain entries zeroed) while it is not
observable or not enabled (`EKF2_MAG_TYPE` none, `EKF2_DRAG_CTRL` 0, no
range finder for the terrain state).

**Measurement package (E1).** What it builds: the state layout and
covariance for the four sets, the block-form covariance prediction of
part 5 and the dense reference, the scalar Joseph update, the output
predictor step, and a magnetic-model lookup on a table of the final
shape (placeholder values; E4 generates the real ones, the size is the
same; since DL170 the lookup timed is E4's generated table). How it is timed on the host: a timing test beside
`sim/runner/src/tests_timing.rs` that runs each part 10 000 times on
recorded inputs and prints the median and the worst in ns (reported, not
gated), together with today's prediction and fusion for the same build.
What the coordinator runs on a board: the boot bench in
`crates/firmware/src/bench.rs` gets one entry per part and per set (DWT
cycle counter, the existing output); the coordinator flashes the GEPRC
F405, reads the numbers with the accelerator on, notes the flash delta
of the filter and of the table from the `size` gate's report and the
RAM from the map file. The numbers replace this part's estimates, and
they decide whether any F405 board needs a reduced set (decision 3).

### Measured in E1

**Host** (x86-64 Windows, release, `cargo test --release -p sim-runner
timing_ekf -- --ignored --nocapture`, `sim/runner/src/tests_timing_ekf.rs`;
mean of 10 000 calls on a recorded-like coning sequence, two runs; the
Windows clock ticks in 100 ns, so the worst case is not meaningful there).
Flops are counted by hand from the loops (`predict_flops`, `fuse_flops`;
each multiply, add or subtract one); the prediction's flops are the
covariance only, its time includes the nominal state.

| Set | Prediction flops | Prediction, ns | Dense reference flops | Dense, ns | Fusion (4 entries) flops | Fusion, ns | RAM of the filter state |
|---|---|---|---|---|---|---|---|
| 24 | 1 946 | 980 to 1 190 | 55 388 | 18 000 to 19 200 | 2 197 | 770 to 790 | 4 056 B |
| 22 | 1 834 | 1 000 to 1 040 | 42 680 | 13 100 to 14 000 | 1 883 | 610 to 650 | 3 680 B |
| 18 | 1 612 | 840 to 910 | 23 410 | 7 500 to 8 000 | 1 327 | 480 to 510 | 3 024 B |
| 16 | 1 500 | 770 | 16 462 | 5 100 to 5 600 | 1 085 | 390 to 400 | 2 744 B |

Magnetic lookup: 56 ns. Today's filter in the same build: an IMU-only
`update` (at 1 kHz it includes its share of the 15-state prediction)
1 650 to 1 940 ns, with a barometer sample 3 700 to 3 900 ns. The block
prediction is 16 to 28 times cheaper than the dense reference. RAM is
the delayed half (state and full covariance) plus the output predictor
(32 entries of 48 B plus its correction, 1 640 B); the IMU and
observation queues (E2) come on top. On the host evidence the 24-state
prediction fits the step budget: at the estimate of part 4 of 2 to 4
cycles per operation it is 2 000 to 8 000 cycles, 12 to 50 us at 168 MHz.

Seen while timing: 100 s of prediction with no fusion (from variances of
0.1) leaves the `f32` covariance indefinite, and the fusion's
negative-variance check refuses the next update. EKF2's variance limits
and row resets (E2) are what prevent this in flight.

**F405 image** (GEPRC default board, release, `llvm-size`; built outside
the worktree by the worker): without the feature `ekf-bench` the image
is byte for byte HEAD's (`.text` 266 536, `.rodata` 33 840, `.data`
28 416, `.bss` 68 528). With it:

| Set | `.text` delta | `.rodata` delta | `.bss` delta |
|---|---|---|---|
| 24 | +4 992 B | +4 280 B | +32 B |
| 22 | +4 952 B | +4 280 B | +32 B |
| 18 | +4 744 B | +4 280 B | +32 B |
| 16 | +4 576 B | +4 280 B | +32 B |

`.text` holds the prediction, the fusion, the lookup and the bench code
itself; `.rodata` is the three tables (4 218 B) and the bench's strings;
`.bss` the eight result slots. The filter's state lives on the boot
stack during the bench.

**Board** (GEPRC F405, flash accelerator on, boot bench,
`ekf<N> us pred min/mean/max fuse min/mean/max mag mean`; measured by the
coordinator on 2026-11-25 over USB, battery out, motors not run, image
338 464 B, crc 42a07292, built from main d6906c0 with `ekf-bench`):

| Set | Prediction min / mean / worst, us | Fusion min / mean / worst, us | Lookup mean, us |
|---|---|---|---|
| 24 | 134 / 134 / 135 | 93 / 94 / 94 | 1 |
| 22 | not measured | | |
| 18 | not measured | | |
| 16 | not measured | | |

What the 24-state numbers say against the estimates above: the
covariance prediction was estimated at 250 to 400 us before exploiting
the block structure and measures 134 us; one scalar fusion was estimated
at 15 to 40 us and measures 94 us, more than twice the upper estimate.
EKF2 predicts the covariance at 100 Hz, so the prediction adds 134 us to
one control step in ten on a 1 kHz loop. A fusion costs 94 us per scalar,
and a GNSS update is six scalars: about 560 us if they were fused in one
step, which with the board's present worst step of 499 us of 1000 would
not fit; the delayed half therefore has to spread scalar fusions over
steps (ADR part 6 allows it) or the fusion has to get cheaper. That is
for E2 and E3 to settle with these numbers; it is not settled here. The
reduced sets were not measured because 24 states fit: the bench is one
build per set. Same board, same day, the normal firmware built from main
d6906c0 (329 176 B, crc 6eef2f30): loop last 231 us, worst 499 us of
1000, no overruns.

## 5. The covariance equations

Decision 2 (part 8): written **by hand, block-sparse, checked
numerically**; a symbolic script of our own only if E1's numbers
require it, kept in the repository and run by hand, not in the build.
This part is the mathematics, so that it can be followed without the
code. It follows EKF2's process and observation models as its
derivation states them; the expressions below are written out here, not
taken from PX4's generated code.

**Notation.** `q` is the attitude, body to NED; `R = R(q)` rotates a
body vector into NED. Per filter period `dt` the down-sampled IMU gives
the delta angle `dtheta_m` and delta velocity `dv_m` (body). `b_g`,
`b_a` are the biases (rad/s, m/s^2), `g_ned = (0, 0, g)`. `[a]x` is the
skew matrix of `a` (`[a]x b = a x b`).

**Nominal prediction** (the first-order form the covariance is derived
from):

- `q+ = q * dq(dtheta_m - b_g dt)`
- `v+ = v + R (dv_m - b_a dt) + g_ned dt`
- `p+ = p + v dt` (the velocity before the update)
- every other state unchanged.

**Error state.** The attitude error `dth` is a small rotation in the
**navigation frame**: true `q = dq(dth) * q_est`, so true
`R = (I + [dth]x) R_est`. Every other error is additive (true = estimate
+ error). The 24-element error vector is ordered as the state table of
part 2.

**Transition `F = I + E`.** Substituting the true state into the
prediction, keeping first-order terms and dropping `dt^2` terms, gives
four non-zero blocks of `E` (row block from column block):

| Block | Value | Origin |
|---|---|---|
| attitude from gyro bias | `-R dt` | a bias error `db_g` turns the body by `-db_g dt`; seen in the navigation frame through `R` |
| velocity from attitude | `-[R (dv_m - b_a dt)]x` | `(I + [dth]x) R u = R u + [dth]x R u = R u - [R u]x dth` with `u` the corrected delta velocity |
| velocity from accel bias | `-R dt` | a bias error `db_a` changes the delta velocity by `-db_a dt`, rotated into NED |
| position from velocity | `I dt` | `p+ = p + v dt` |

All diagonal blocks are `I` (the attitude error does not rotate in the
navigation frame to first order); the magnetic, wind and terrain states
have identity rows and columns. This is why the hand form is cheap
(part 4): only the rows of attitude, velocity and position change.

**Process noise `Q`**, added after `F P F^T`:

| States | Variance added per period | From |
|---|---|---|
| attitude | `(EKF2_GYR_NOISE dt)^2` on each axis | gyro noise through `-R dt`; isotropic, so `R` drops out |
| velocity | `R diag(sa_x^2, sa_y^2, sa_z^2) R^T dt^2`, `sa = EKF2_ACC_NOISE` | accel noise through `-R dt`; per axis because a clipped axis is inflated to 4.9 m/s^2 (part 3) |
| gyro bias | `(EKF2_GYR_B_NOISE dt)^2` | random walk, rad/s^2 |
| accel bias | `(EKF2_ACC_B_NOISE dt)^2` | random walk, m/s^3 |
| Earth field | `(EKF2_MAG_E_NOISE dt)^2` | random walk, gauss/s |
| body field | `(EKF2_MAG_B_NOISE dt)^2` | random walk, gauss/s |
| wind | `EKF2_WIND_NSD^2 dt` | spectral density, m/s^2/sqrt(Hz) |
| terrain | from `EKF2_TERR_NOISE` and `EKF2_TERR_GRAD` with the horizontal speed | form read in the package that releases the state |

The form of the bias, field and wind rows follows from each parameter's
unit; E2 confirms it against EKF2's documentation, and an inhibited
state gets no noise.

**Measurement models** (non-zero columns of `h` only):

| Measurement | Predicted value | Jacobian |
|---|---|---|
| barometer height | `-p_D` (the barometer's offset is EKF2's separate bias estimator, outside the 24 states) | `p_D: -1` |
| GNSS position, antenna at `r` (body) | `p + R r` | `p: I`, `attitude: -[R r]x` |
| GNSS velocity | `v + R (w x r)`, `w` the corrected rate | `v: I`, `attitude: -[R (w x r)]x` |
| magnetometer, 3 axes | `R^T m_I + m_B` | `attitude: R^T [m_I]x`, `m_I: R^T`, `m_B: I` |
| heading (yaw, 321 sequence) | `psi(R)` | `attitude: (tan(theta) cos(psi), tan(theta) sin(psi), 1)`; near 90 degrees of pitch EKF2 changes the rotation sequence (read in E5) |
| declination | `atan2(m_I_E, m_I_N)` | `m_I: (-m_I_E, m_I_N, 0) / (m_I_N^2 + m_I_E^2)` |
| drag, momentum form, body x and y | `-k (R^T (v - w))_xy`, `k = EKF2_MCOEF`, `w = (w_N, w_E, 0)` | `v: -k (R^T)_xy`, `wind: +k (R^T)_xy` (north and east columns), `attitude: -k (R^T [v - w]x)_xy`; the ballistic term (`EKF2_BCOEF_*`) in E6 |
| gravity | `-R^T g_ned` | `attitude: -R^T [g_ned]x` |
| zero velocity, fake position, fake height | `v`, `p_NE`, `p_D` | `I` on those states |

Each line follows from `R_true = (I + [dth]x) R` and
`R_true^T = R^T (I - [dth]x)`, keeping first-order terms.

**Update.** For a scalar with Jacobian `h`, observation variance `r`:
`u = P h^T`, `s = h u + r`, `K = u / s`;
`P+ = (I - K h) P (I - K h)^T + K r K^T`, which expands to
`P+ = P - K u^T - u K^T + s K K^T`, O(N^2), computed on the upper
triangle and mirrored. The Joseph form is kept, as in EKF2, because the
gain is not always the optimal one: the entries of inhibited states are
zeroed (EKF2's conditional update), and the Joseph form stays a valid
covariance for any gain. EKF2's safeguards of part 2 apply to every
update.

**How the numerical tests confirm it** (host tests, `f32`, seeded
random states including tilts up to 80 degrees and large rates):

1. **Each transition block:** the nonlinear true-state prediction is run
   from the estimate with one error component injected the way the
   filter defines it (attitude by left-multiplying `dq(eps e_i)`, the
   others by adding `eps e_i`), by central differences; the resulting
   error after the step, column by column, is compared with `F`
   (relative 1e-3, absolute 1e-5; `eps` scaled per state).
2. **Each measurement Jacobian:** the same injection into the predicted
   measurement, compared with `h`.
3. **The block product:** `F P F^T + Q` from the block code against a
   dense product of the full `F` assembled from the same blocks, on
   random symmetric positive `P` (catches index and transpose
   mistakes, exact to rounding).
4. **The update:** the O(N^2) Joseph form against the matrix form, and
   symmetry and non-negative variances after 10 000 random predictions
   and fusions.
5. **Consistency over time** (simulator): the normalized estimation
   error squared against the simulator's truth stays within its
   chi-square bounds over the scenarios of E8.

### As implemented in E1

Code: `crates/core-estimator/src/ekf/` (not called by the core yet). The
arithmetic is generic over the number of error states `N`; the set a
build uses is `ekf::STATES`, chosen by the crate feature `ekf-22`,
`ekf-18` or `ekf-16` (none: 24). Tests: `ekf/tests.rs`, every one run
for `N` = 24, 22, 18 and 16.

**Layout** (`ekf/state.rs`): attitude 0..3, velocity 3..6, position 6..9,
gyro bias 9..12, accelerometer bias 12..15; then the Earth field and the
body field bias (15..21, sets 24 and 22), the wind (21..23 in 24, 15..17
in 18), and the terrain last (23, 21, 17, 15). The nominal state is the
quaternion plus an array of `N` values at the error-state indices
(entries 0..3 unused, DL91). Injection: `q <- dq(dth) q` (navigation
frame), every other state added. Confirmed by
`only_the_four_sets_have_a_layout` and
`the_attitude_error_is_a_navigation_frame_rotation`.

**Transition ingredients** (`covariance::transition`), at the state
before the step: `R = R(q)`, `R dt`, `u = dv_m - b_a dt`, `a = R u`.

| Block of `F = I + E` | As implemented | Confirmed by |
|---|---|---|
| attitude <- attitude | identity | test 1 |
| attitude <- gyro bias | `-R dt` | test 1, within the ADR tolerance plus `abs(dtheta)/2` of the block: the block is exact to first order in the period's rotation (the exact one is `-R J(dtheta) dt`, `J = I + [dtheta]x/2 + ...`), DL93 |
| velocity <- attitude | `-[a]x`, applied as `-(a x column)` | test 1 |
| velocity <- accel bias | `-R dt` | test 1 |
| position <- velocity | `I dt` | test 1 |
| every other entry | identity rows and columns (magnetic, wind, terrain), zero otherwise | test 1 |

Test 1 (`test1_transition_blocks_match_the_nonlinear_prediction_in_every_set`):
200 random estimates per set (tilts to 80 degrees, rates to 10 rad/s,
specific force to 20 m/s^2, 10 ms periods); every column of `F` against
the central difference of `predict_state`, the error injected and read
back with `inject` and `error_from`; tolerance relative 1e-3, absolute
1e-5; `eps` 0.02 rad for the attitude, 0.01 for velocity, position and
the magnetic, wind and terrain states, 0.05 for the biases.

**Covariance prediction** (`covariance::predict`), in place, no scratch
matrix (DL94):

1. `A = F P`: in every column `j`, rows 0..9 become
   `pos += dt vel`, then `vel -= a x att + R dt b_a`, then
   `att -= R dt b_g` (each reads the old values it needs; the bias
   entries are rows 9..15, unchanged).
2. `P+ = A F^T`: the same map on each row of the 9x9 corner (`F^T`
   changes only columns 0..9; the columns 9.. of rows 0..9 are final).
3. Rows 9.. of columns 0..9 are mirrored from rows 0..9; the 9x9 corner
   is averaged with its transpose, so `P+` is exactly symmetric.
4. `Q` as the table above: attitude `(GYR_NOISE dt)^2`, velocity
   `R diag(acc_noise^2) R^T dt^2` (full 3x3), the biases and fields
   `(noise dt)^2`, the wind `WIND_NSD^2 dt`; an inhibited magnetic or
   wind group gets none; the terrain is held (no noise) until its
   package.

Work: `54 N + 486 + 72` flops plus the noise (`covariance::predict_flops`);
the transition's ingredients add about 55. Test 3
(`test3_block_prediction_equals_the_dense_product_in_every_set`): 100
random symmetric positive `P` per set, with the magnetic and wind
inhibitions varied, against `predict_dense` (the full `F` from
`transition_matrix`, two dense products, the same `Q`): equal within
1e-5 of the largest entry, and the block result exactly symmetric.

**Scalar fusion** (`fuse::fuse_scalar`): `u = P h^T` over the non-zero
entries of `h` (at most 8); `s = h u + r`; a fault (no update) when `s`
is not finite or `s < r`; the test ratio `innov^2 / (gate^2 s)`, rejected
above one; `K = u / s` with the entries of held states zeroed (a mask);
a fault (no update) when any `P_ii - 2 K_i u_i + s K_i^2` would be
negative; then `P_ij += -K_i u_j - u_i K_j + s K_i K_j` on the upper
triangle, mirrored; `dx = -K innov` (EKF2's sign: innovation = predicted
less measured, DL96). Work: `fuse::fuse_flops`. Test 4
(`test4_joseph_update_equals_matrix_form_in_every_set`): 200 random
`P`, rows of 1 to 8 entries, half with two states masked, against
`(I - K h) P (I - K h)^T + K r K^T` built densely with the same gain:
equal within 1e-5 of the largest entry, `dx` equal, `P+` exactly
symmetric. Test 4, second half
(`test4_ten_thousand_steps_keep_the_covariance_valid_in_every_set`):
10 000 random predictions with 0 to 2 random fusions each; after every
step the variances are finite and non-negative and `P` is exactly
symmetric; no fault, more than 5 000 updates applied. Behaviour tests
of the checks: an innovation outside the gate leaves `P` unchanged; a
negative innovation variance is a fault; an index outside the set is
refused; a held state is not corrected and keeps its variance.

### Changed in E2

- **Process noise caps** (`covariance::add_process_noise`, EKF2's
  `predictCovariance`): the gyro bias gets `(GYR_B_NOISE dt)^2` only
  while its variance is below `GYR_NOISE^2`; an accelerometer bias axis
  `(ACC_B_NOISE dt)^2` only below that axis's accelerometer noise
  variance (4.9^2 while it clips); the fields `(noise dt)^2` only below
  `MAG_NOISE^2`; the wind `WIND_NSD^2 dt` only below 1 (m/s)^2. EKF2
  does not inhibit the field or wind noise; the filter passes no
  inhibition (`Inhibit` stays for the tests and the bench).
- **Terrain**: `(dt TERR_NOISE)^2 + (dt TERR_GRAD)^2 (vn^2 + ve^2)` per
  period, while the height reference is not the range finder.
- **Barometer row**: `h = e_D` (the down position alone), innovation
  `x_D + (h_baro - h0)`, `R = BARO_NOISE^2`.

## 6. Where it runs

Decision 1 (part 8): **in the control step, split by rate, behind a
boundary that lets the delayed half move to a task later.**

**The boundary.** The filter has two halves, each a struct with its own
data, and four kinds of call:

| Call | Half | Data it touches | When |
|---|---|---|---|
| `on_imu(sample)` | current | down-sampler accumulator; output predictor state; appends one entry to the IMU queue when a filter period's increment is complete | every IMU sample, in the step |
| `push(source, sample)` | current | appends to that source's observation queue (at most one sample per source per period, EKF2's spacing) | when a sample arrives, in the step |
| `run_delayed_unit()` | delayed | reads the IMU and observation queues up to the fusion horizon; owns the delayed state and the covariance; does one unit: the prediction, or one source's fusion, in EKF2's order (magnetometer, optical flow, GNSS, ranging beacon, air data, sideslip, drag, height, gravity, external vision, auxiliary velocity, terrain, fake position, fake height, dead-reckoning status); after the period's last unit it writes the **correction**: the delayed state and its time | at most once per step |
| `output()` / `status()` | current | the output predictor applies the latest correction and returns `State`, `StateFlags`, the reset deltas and the status of part 7 | every step |

Only three things cross between the halves: the **IMU queue** and the
**observation queues** (current to delayed), and the **correction**
(delayed to current). Neither half reads the other's fields.

**The arithmetic is EKF2's, the schedule is ours.** EKF2 does a period's
prediction and fusions in one call; here they are spread over the steps
of the period, in the same order, all at the same horizon time, and the
correction is published only after the last of them. The delayed state
therefore goes through exactly the same sequence of operations as in
EKF2; only the moment the output predictor sees it moves by at most one
period (10 ms), which the output predictor's time constants (0.25 s)
absorb. A period has 10 steps at 1 kHz and 5 at 500 Hz (Crazyflie): one
prediction plus up to 4 or 9 sources. If a period has more units than
steps, the rest run in the next period's steps before its prediction,
and the delay is counted and reported as EKF2's `time_slip`.

**On a one-core board** (F405, H743) everything above runs in the
control step. The worst step is the per-sample work plus the dearest
single unit (part 4); nothing is preemptive, nothing depends on timing.

**On a multi-core board** (ADR-0031) the same placement is the default:
the filter runs in the step on the control core. The board file can
place other tasks on the other core as today; the filter does not move
until a board's measurement shows the step needs the room, and that move
is its own ADR (below).

**Bit-exact replay.** The unit run in a step is a function of the step
index and the inputs only (the queues' contents), never of elapsed
time; the filter period (`EKF2_PREDICT_US`) and the delays are
parameters, in the log's header or as logged parameter changes (the
`.oxl` format already records both). The same log therefore gives the
same sequence of units and the same output, bit for bit.

**The `hotpath` gate.** The filter is part of the step's machine code.
It arrives with one accepted baseline (`HOTPATH_WRITE=1`, reason: the
estimator replacement) in E7 and is guarded from then on as today; its
per-step code follows ADR-0026 (plain index loops, out-of-line driver
code, no machine outliner).

**What a later move to a task would change.** The queues become
single-producer single-consumer queues across tasks and the correction
an OxiBus topic (ADR-0031's cells across cores); the correction is
applied at a fixed step index (for example the first step of the period
after next) so replay stays exact, and a task that misses that deadline
is a reported fault, not a silent change; the filter needs a timing
guard of its own because `hotpath` covers only the step; ADR-0002 gets a
note, since the delayed half then runs in a second scheduled context.
The filter's code and arithmetic do not change.

### As built in E2

`ekf::filter::Ekf<N>` owns the four parts of the table above: `Current`
(down-sampler, output predictor), `Queues` (the IMU queue, the barometer
and system-flag queues, with the newest IMU time and the last
barometer push time that the start conditions read), `DelayedHalf<N>`
(state, covariance, alignment, barometer control, health) and
`Correction` (the delayed state with its horizon time, the average
filter period, the reset counters with their summed deltas, and the
delayed half's status). `on_imu` writes the IMU queue and the output
history, `push_baro` and `push_flags` the observation queues,
`run_delayed_unit` reads the queues and writes the correction,
`output` and `status` apply and read it. A period is two units in E2,
`Predict` and `Control` (system flags, the tilt monitor, the height);
a correction is written after `Control`. The output predictor applies a
correction the next time `on_imu` or `output` runs: the alignment
first, then any reset deltas not yet applied (from the summed deltas,
so none is lost if two corrections are written between), then the
correction itself.

## 7. Staged plan

Each package fits one session; `crates/core-autopilot/src/lib.rs` and
`crates/firmware/src/main.rs` have one writer at a time. The new filter
is written beside today's, in `crates/core-estimator/src/ekf/` (`pub mod
ekf;` is the only line of today's `lib.rs` touched before E10), so that
every caller keeps its import until the switch. Until E7 the filter
takes its settings from a config struct holding EKF2's defaults (DL69);
parameters arrive in E7. Every behaviour is EKF2's from the start;
where a package finds that its measurement shows a problem, the numbers
go to the owner (standing instruction, part 8).

| # | Package | Files | Tests | Gates | Done when |
|---|---|---|---|---|---|
| E1 | **State layout and cost measurement** | `crates/core-estimator/src/ekf/{mod,state,covariance,fuse,output}.rs`, `lib.rs` (one line), a placeholder magnetic table of the final shape, `sim/runner/src/tests_timing.rs` (or a sibling file), `crates/firmware/src/bench.rs` (firmware writer) | tests 1, 3 and 4 of part 5 for the four sets | `fmt lint test nostd forbidden`; `size` by the coordinator | the coordinator has run the board bench; part 4 holds measured numbers for the four sets and the table |
| E2 | **The delayed filter with IMU and barometer** (**done 2026-11-25**, E2 notes below) | `ekf/{buffer,imu,init,baro,health}.rs`, and `ekf/filter.rs` for the assembly | EKF2's tilt alignment and initial bias variances; a delayed barometer step reaches the output through the predictor with `TAU_POS`; `time_slip` when units overflow a period; a negative variance is caught and the rows reset; EKF2's ground-effect dead zone; accelerometer clipping as EKF2 (bias learning inhibited on the axis, bad-accelerometer state); bias limits | `fmt lint test nostd forbidden` | a hover with barometer only holds height on the host |
| E3 | **GNSS** (**done 2026-11-25**, E3 notes below; fake position came forward from E6, DL144) | `ekf/{gnss,checks,reset}.rs`, `ekf/aiding.rs` (fake position, dead reckoning) | EKF2's quality checks and the 10 s start; position and velocity gates; reset after 7 s; `GPS_MODE` 0 and 1; dead reckoning valid for `NOAID_TOUT` with EKF2's accuracy test (ADR-0037's tests restated) | as E2 | ADR-0037's test list passes against the new filter |
| E3b | **GNSS height and the height reference** (added 2026-11-25, DL181; **done 2026-11-25**, E3b notes below) | `ekf/{gnss_hgt,hgt_bias}.rs`, `ekf/{baro,gnss,health,filter}.rs` | barometer-to-GNSS fallback and back; a height reset on a source refused for long; `GPS_MODE` 1 marks the receiver's height faulty instead; a delayed GNSS height sample fused at the horizon; the spread scalars equal to fusing them together, bit for bit | as E2, and `scenarios` | EKF2's `EKF2_HGT_REF` (default GNSS) with its fallback, the height bias estimator for every source not the reference, GNSS height's gate and reset; the hover in the simulator holds the height on GNSS, on the barometer when the receiver is lost, and on GNSS again |
| E4 | **World magnetic model** (**done**, 6afd582, DL95; E4 notes below; roadmap D11 stays open until E5 applies the declination) | `tools/magtable/` (a host tool of our own, run by hand, not in the build), the public WMM coefficient file it reads (`tools/magtable/data/`, recorded in `docs/licensing.md` and DL95), the generated `magmodel/table.rs` and the lookup `magmodel/mod.rs`. **Deviation (DL95):** the module is the crate's top-level `core-estimator/src/magmodel/`, not `ekf/magtable.rs` and `ekf/magmodel.rs`, because `ekf/` was being created by package E1 at the same time; E5 uses it from there | the lookup against the model's published test values within the table's resolution; the tool's output equals the committed table; the tool's model reproduces all 112 published test values | `fmt lint test nostd licence` | declination, inclination and strength at any latitude and longitude; independent of E2 and E3, so it can run beside them. **Done (2026-11-24):** WMM2025 at 2027.5, 10-degree grid, 4218 bytes of table data |
| E5 | **Magnetometer and declination** | `ekf/mag.rs` | `MAG_TYPE` automatic, heading, none, init only; field strength and inclination checks against the model; the declination source order of part 8 (decision 5), including indoor flight without GNSS; heading reset with its delta; the 18- and 16-state sets fuse heading only | as E2 | today's compass tests and the heading-reset delta pass; the heading is true, not magnetic |
| E6 | **Wind, drag, fake position, terrain held, status report** (fake position done in E3, DL144; fake height stays here) | `ekf/{wind,drag,aiding,status}.rs`; `crates/core-types/src/state.rs` (the status struct of part 8, decision 4, beside `StateFlags`) | drag into wind (momentum and ballistic); fake position at 10 m when nothing aids; the status bits and counters; the mapping to `StateFlags` | as E2 | the new filter produces `State`, `StateFlags`, the reset deltas and the status |
| E7 | **Selection in the core, comparison tools, parameters** | `crates/core-autopilot/src/lib.rs` (one writer), `core-autopilot/src/params.rs`, `tools/replay` (shadow mode), `sim/runner` (`--estimator`), board file field and its table for the state set (decision 3), `docs/px4-parity.md`, book `subsystems/estimator.md`, `reference/parameters.md` (paramgen) | every core test passes with each estimator; replay of an `.oxl` log stays bit-exact with the logged estimator | all 15 by the coordinator; `hotpath` baseline | a temporary build-time choice of estimator (default today's) works in the simulator, the tests and replay |
| E8 | **Comparison campaign** | `sim/runner` reports, `scenarios/` (only where a scenario encodes today's filter's numbers), the book | every TOML scenario and the JSBSim flight with both estimators; errors against the simulator's truth and test 5 of part 5; the barometer in ground effect with the wash model (decision 6); `replay --shadow` on the bench logs, including any with clipped gyro samples | `scenarios jsbsim` and all 15 by the coordinator | each scenario at least as good with the new filter, or the numbers that are not are with the owner |
| E9 | **Firmware and board** | `crates/firmware/src/main.rs` (one writer), `bench.rs`, `tasks.toml` if a static moves | board bench; step time on the GEPRC F405 and the Crazyflie by the coordinator, IMU only, with barometer, with GNSS where present | `size hotpath unsafe boardlint` by the coordinator | worst step and overruns measured on the bench, motors off, inside the budget |
| E10 | **Default and removal** | `crates/core-estimator/src/{lib,nav,tests}.rs` (today's filter removed; the new one becomes the crate's `Estimator`), `crates/core-autopilot` (the choice removed), `sim/runner/src/tests_timing.rs`, the book, ADR-0012 marked superseded | the whole suite | all 15 | one estimator remains; the owner has flown it (coordinator) |

**Comparing old and new before removal.** The simulator has the truth:
from E7 every scenario can run with either estimator, and E8 tabulates
the errors and the pass/fail per scenario side by side. Replay
(`tools/replay`) re-runs a `.oxl` log in the core bit-exactly with the
estimator the log was recorded with; E7 adds a shadow mode that feeds the
same logged sensor samples (the log keeps raw samples) into the new
filter as well and prints the difference of its state from the logged
one per step, with a tolerance, so bench and flight logs from the
Crazyflie and the GEPRC board are compared before any of them flies on
the new filter.

**Parameters**, all in E7, possibly over two sessions because each one
touches four places in `params.rs` (book `guides/add-parameter.md`).
Our own names, chosen there and mapped in `docs/px4-parity.md`; PX4's
meaning, unit and default (DL68, DL69):

- filter and IMU: `PREDICT_US`, `DELAY_MAX` (both limited by the buffer
  capacity of part 4), `TAU_VEL`, `TAU_POS`, `NOAID_TOUT`, `NOAID_NOISE`,
  `GYR_NOISE`, `ACC_NOISE`, `GYR_B_NOISE`, `ACC_B_NOISE`, `GBIAS_INIT`,
  `ABIAS_INIT`, `ANGERR_INIT`, `GYR_B_LIM`, `ABL_*`, `HGT_REF`,
  `IMU_CTRL`, `GRAV_NOISE`;
- barometer: `BARO_CTRL`, `BARO_NOISE`, `BARO_GATE`, `BARO_DELAY`,
  `GND_EFF_DZ`, `GND_MAX_HGT`;
- GNSS: `GPS_CTRL`, `GPS_MODE`, `GPS_P_NOISE`, `GPS_V_NOISE`,
  `GPS_P_GATE`, `GPS_V_GATE`, and the `GNSS_CHECK` / `GNSS_REQ_*` set;
- magnetometer: `MAG_TYPE`, `MAG_NOISE`, `MAG_GATE`, `MAG_DELAY`,
  `MAG_B_NOISE`, `MAG_E_NOISE`, `MAG_CHECK`, `MAG_CHK_STR`,
  `MAG_CHK_INC`, `MAG_ACCLIM`, `HDG_GATE`, `HEAD_NOISE`, `DECL_TYPE`,
  and the saved declination `MAG_DECL` (EKF2 writes it on disarm);
- wind and drag: today's `EKF_DRAG` becomes `MCOEF` with `DRAG_CTRL`,
  `DRAG_NOISE`, `BCOEF_X`, `BCOEF_Y`, `WIND_NSD`.

About 50 parameters. A parameter of a state the build's set leaves out
does not exist in the table (decision 3), as DL71 does for classes.
Later, with their sources: range finder and terrain, optical flow,
airspeed and sideslip, external vision. The Crazyflie's values are
written down as that vehicle's own settings in E7, before E9
(decision 7).

### E2 notes (2026-11-25)

Package E2 built the delayed filter with the IMU and the barometer,
behind the boundary of part 6. Code: `crates/core-estimator/src/ekf/`
(`buffer`, `imu`, `init`, `baro`, `health`, `filter`, and the output
predictor in `output`); still not called by the core (E7). Tests:
`ekf/tests_e2.rs`, and the end point in
`sim/runner/src/tests_estimator.rs`. Everything below was read from
PX4's EKF2 (hand-written files and parameter definitions, read log
2026-11-25); no generated code was read.

**What each behaviour is and where its number comes from.**

| Behaviour | As built | From EKF2 |
|---|---|---|
| ring buffers | one fixed type, storage 32; IMU queue storage 32 (the horizon of 20 plus room for late periods), barometer and system-flag queues 20 (`round(1.5 DELAY_MAX / PREDICT_US)`, at most the IMU length); a full ring overwrites its oldest | the ring's overwrite; `max(2, ceil(DELAY_MAX / PREDICT_US))` and the observation length |
| taking an observation | the newest entry at or before the horizon and less than 100 ms before it; it and every older entry leave the queue | the ring's "first older than" |
| observation spacing | a sample enters only if at least `(t_imu - t_oldest) / (obs_len - 1)` after the newest | `_min_obs_interval_us` |
| barometer time | the sample's time less `BARO_DELAY` and half the average filter period | `setBaroData` |
| down-sampling | quaternion accumulation of the delta angle (coning), delta velocity rotated into the newest frame and the new sample added at the mean of the two frames (sculling to first order), `round(T / dt_avg)` samples with the time above `max(dt_avg (n - 1), dt_avg / 2)` or the time above the target, `dt_avg` filtered `0.9 / 0.1` from 5 ms, target constrained to 1..100 ms, the period's times constrained to `[T/2, 2T]`, clipping OR-ed | the IMU down-sampler and `setIMUData` |
| filter period average | `0.99 / 0.01` of the period constrained to `[T/2, 2T]` | `update` |
| tilt alignment | accelerometer and rate low-passed (0.09 s, alpha 0.1), aligned within 0.8..1.2 g and below 15 deg/s, the shortest rotation of the specific force onto up | `initialiseTilt` |
| initial variances | tilt `ANGERR_INIT^2` = 0.01, yaw 0, velocity N/E `GPS_V_NOISE^2` = 0.09 and D 1.5^2 of that, position N/E `GPS_P_NOISE^2` = 0.25 and D `BARO_NOISE^2` = 12.25, gyro bias `GBIAS_INIT^2` = 0.01, accelerometer bias `ABIAS_INIT^2` = 0.04, fields `MAG_NOISE^2`, wind 1, terrain `MIN_RNG^2` = 1e-4; uncorrelated | `initialiseCovariance` and the per-group resets |
| tilt aligned flag | tilt variance (sum of the two axes) below (3 deg)^2 | `controlFusionModes` |
| prediction | E1's block prediction; accelerometer noise of a clipped axis, or of every axis with bad vertical acceleration, 4.9 m/s^2; bias, field and wind process noise only below a cap (part 5, "Changed in E2"); terrain noise `(dt TERR_NOISE)^2 + (dt TERR_GRAD)^2 (vn^2 + ve^2)`; velocity limited to `VEL_LIM` | `predictCovariance`, `predictState` |
| variance limits | after every prediction and update: attitude 1e-9..1, velocity and position 1e-6..1e6, biases 1e-9..1 with a ratio of at most 1e6, terrain 0..1e4; above the ceiling a zero innovation with ten times the variance; while the heading is not observable the yaw row uncorrelated and at most `HEAD_NOISE^2` | `constrainStateVariances`, `uncorrelateAndLimitHeadingCovariance` |
| state limits | after an update: velocity +-1000 m/s, gyro bias +-`GYR_B_LIM` (0.15 rad/s), accelerometer bias +-`ABL_LIM` (0.4 m/s^2), per axis | `fuse` |
| held states | gains zeroed for yaw while the heading is not observable, inhibited bias axes, the magnetic states while not fused | `clearInhibitedStateKalmanGains` |
| bias inhibition | rate and specific force peak-held with decay `1 - dt / ABL_TAU`; above `ABL_GYRLIM` (3 rad/s) or `ABL_ACCLIM` (25 m/s^2), with bad vertical acceleration, or with the accelerometer-bias value (2) of `IMU_CTRL` clear: every accelerometer axis; a clipped axis alone; gyro axes only by the gyro-bias value (1) | `updateIMUBiasInhibit` |
| bad accelerometer | per-axis clip counter to `1 / dt_ekf_avg`; warning at half, critical at full; `bad_acc_clipping` = all warning or any critical; the falling likelihood from the height innovations (fail above 3 SD, minimum above 1 SD); bad vertical acceleration held for 3 s | `checkVerticalAccelerationHealth`, `estimateInertialNavFallingLikelihood` |
| barometer | ISA height, low-pass 0.09 s; observation `-(h - h0)`, variance `BARO_NOISE^2`; gate `max(BARO_GATE, 1)`, decided before the dead zone; with bad vertical acceleration a rejected innovation clipped to the gate and fused; start after more samples than the observation queue and a push within 0.4 s, resetting the height; reset of height (to the low-passed height) and vertical velocity (to 0, variance 10) when bad vertical acceleration lasts 0.5 s or no height fused for 5 s; stop after 5 s without a fusion or 0.4 s without a sample | `controlBaroHeightFusion`, `isHeightResetRequired`, `resetAltitudeTo`, `resetVerticalVelocityTo` |
| ground effect | while set and `GND_EFF_DZ` (4 m) > 0, a negative innovation (the barometer reads low: rotor wash raises the static pressure) between 0 and -4 m becomes 0, below it is shifted up by 4 m; set by the land detector through the system flags at the horizon; cleared on the ground and 10 s after it was last set | `controlBaroHeightFusion`, `updateGroundEffect`, `GNDEFFECT_TIMEOUT` |
| output predictor | as part 2; every sample: bias-corrected increments plus the NED attitude correction, gravity, trapezoidal position, sample period averaged `0.8 / 0.2` from 5 ms; every correction: attitude error `2 imag(q q_out^-1)` times `0.5 dt_avg / delay`, velocity and position gains `dt_c / clamp(tau, dt_c, 10)` plus a tenth of the gain squared on the summed error, applied to the whole history; `dt_c` averaged `0.8 / 0.2` from 10 ms; alignment and resets shift the history by the delta | `calculateOutputStates`, `correctOutputStates`, `alignOutputFilter`, `reset*` |

**Deviations, and why.**

- *The horizon starts with a full queue* (DL111). EKF2's ring returns
  its first sample as the oldest until it has filled, so in the first
  200 ms EKF2 aligns and predicts with that one sample repeatedly; here
  the delayed half waits until the queue holds the horizon's 20 entries.
  The difference is confined to the start, at rest, before the
  barometer starts.
- *The output history is written by the current half* (DL111). EKF2
  pushes the output when it corrects, in the same call as the IMU push;
  here a period's output is pushed when its IMU entry is queued and the
  correction finds its entry by time, because the correction arrives a
  few steps later (part 6).
- *Time slip* (DL111) is the number of IMU entries past the horizon when
  a period starts, times the period, and a count of late periods; EKF2's
  `time_slip` compares IMU time with the scheduler's clock, which this
  single-step design does not have.
- *Clipping per axis from one flag* (DL110): `ImuSample` carries one
  accelerometer clip flag; the clipped axes are those at the largest
  magnitude (a clipped axis reads its full scale). EKF2 gets one flag
  per axis from its driver.
- *The numerical-fault reset* (DL112): in the PX4 tree read the Joseph
  update has no negative-variance check (the expanded form keeps the
  covariance positive in exact arithmetic); E1's check and the reset of
  the affected rows follow this ADR's part 2 reading. A refused update
  resets the group of the state with the negative variance (or of every
  state of the row for a bad innovation variance) to its initial
  variance, uncorrelated, and is counted.
- *Not carried over* (DL114): the barometer bias estimator (inactive for
  the height reference, the only case E2 has), the height-above-ground
  route of the ground-effect flag (needs a terrain estimate), the
  fallback to a second height reference, the output's vertical
  derivative filter, its unaided yaw and IMU-offset velocity, Earth rate
  and transport rate (no origin until E3), WGS-84 gravity (E3). System
  flags are not time-shifted (EKF2's exact shift not checked).

**Measured.**

- RAM (host build; on the F405 each ring's three indices take 12 B
  less): the whole filter 7 256 B (24 states), 6 880 B (22), 6 224 B
  (18), 5 944 B (16); of it the IMU queue 1 304 B, the barometer and
  the system-flag queues 536 B each, the output predictor with its
  history 1 704 B, the delayed half 2 752 B (24) and 1 440 B (16). Part
  4 estimated 6 KB without scratch for 24 states; the observation
  queues are 32 entries of storage each (20 in use).
- Hover with IMU and barometer only (simulator, open-loop motors,
  10..40 s after start): height error worst 0.42 m, rms 0.32 m (mostly
  the start offset of one noisy barometer sample), vertical speed error
  below 0.05 m/s; no numerical fault, no time slip, one height reset
  (the start).

**Scalars per step** (the coordinator's bench of 2026-11-25 on the
GEPRC F405, 24 states: one scalar fusion 94 us, a prediction 134 us,
the control step 231 us typical and 499 us worst). The delayed half
runs at most one unit per step (`Ekf::run_delayed_unit`), so a step
carries the prediction or one source's unit, never both. In E2 the
`Control` unit fuses one scalar (the barometer height). The bound
beyond that is the variance-ceiling rule (`health.rs`): after the
prediction and after every applied fusion, each variance above its
ceiling is reduced by one zero-innovation scalar, at most 16 in one
pass for 24 states (attitude 3, velocity 3, position 3, biases 6,
terrain 1). The ceilings (1 rad^2, 1e6 m^2, 1 for the biases, 1e4 for
the terrain) are far from normal running. In the 40 s hover the
terrain variance, the fastest-growing one, reaches about 10 m^2 of its
1e4 m^2 (estimated from its growth per period; the reductions were not
counted). So the
ordinary worst is one scalar per step, about 94 us. A unit is one
entry of the period's list, and the list can be split as finely as
needed: in E3 the GNSS position and velocity (six scalars) can be six
units, or two of three, at the same horizon and in EKF2's order. The
arithmetic stays EKF2's (part 6). A period has 10 steps at 1 kHz: one
prediction plus up to 9 units. More units than steps move the rest into
the next period's steps, and the delay shows as time slip.

**For E3: cost in `fuse.rs`** (noted, not changed). The covariance
update does 6 flops per entry of the upper triangle,
`P_ij - K_i u_j - u_i K_j + s K_i K_j`. Where neither state is held,
`K = u / s` makes the last two terms cancel, so the entry is
`P_ij - K_i u_j` (2 flops). With held states,
`P_ij - K_i u_j - K_j w_i` with `w_i = u_i - s K_i`, which is zero
except on held rows (4 flops, or 2 where `w_i` is zero). That is about
a third of today's triangle work, and the triangle is about 80 % of
`fuse_flops(24, 4)` = 2 197 flops. The variance pre-check pass could
also be folded into the diagonal of the same loop. The measured 94 us
is also far above what 2 197 flops cost at one flop per cycle at
168 MHz (about 13 us). That points to overhead beyond the arithmetic,
for example bounds checks on the sparse `h.idx` indexing and the
column-strided mirror writes `p[j][i]`. Worth a look with the map file
and the bench before E3 adds GNSS. Not measured here.

**Found, for the owner** (numbers, no exception defined):

- *No package carries EKF2's gravity fusion* (value 4 of
  `EKF2_IMU_CTRL`, on by default). With the IMU and the barometer only, nothing observes
  the tilt: its variance stays at least at its initial 0.02 rad^2, above the
  (3 deg)^2 = 0.0027 rad^2 of EKF2's tilt-aligned flag, so the flag is
  never set, and the horizontal velocity drifts with the tilt error
  (the output predictor's position tracking error reached 0.84 m in the
  40 s hover). GNSS (E3) or fake position (E6) level the tilt in EKF2
  too; gravity fusion is what EKF2 uses without them. It needs a row in
  part 7. *E3:* fake position now aligns the tilt (DL144), so the flag
  is set; EKF2's gravity fusion itself waits for that flag and is still
  not carried by any package.
- *E1's position prediction is rectangular* (`p + v dt`), EKF2's is
  trapezoidal (`p + (v + v+) dt / 2`); E1's test 1 is written against
  its own form. Left as E1 built it.
- *A constantly clipped axis alternates* between critical and not every
  period: EKF2's counter rises only below its limit and otherwise falls,
  so it oscillates at the limit. Kept as EKF2 has it; the z-axis warning
  (half the limit) is stable and drives the bad vertical acceleration.

### E3 notes (2026-11-25)

Package E3 added GNSS to the delayed filter: `ekf/checks.rs` (PX4's
GNSS quality checks), `ekf/gnss.rs` (position and velocity fusion,
`GPS_MODE`, the queued scalar operations), `ekf/reset.rs` (horizontal
and yaw resets with their deltas, the local origin) and `ekf/aiding.rs`
(fake position, dead reckoning, the valid flags), wired into
`ekf/filter.rs`. Still not called by the core (E7); today's estimator
stays the default everywhere. Tests: `ekf/tests_e3.rs` (ADR-0037's list
restated, the checks, the gates, the resets, both modes, the schedule)
and `sim/runner/src/tests_estimator.rs` (a hover with GNSS). Read from
PX4's hand-written EKF2 files, the GNSS checks library, the sensors
module's receiver parameters and the commander's position check (read
log 2026-11-25); no generated code was read.

**What each behaviour is and where its number comes from.**

| Behaviour | As built | From PX4 |
|---|---|---|
| quality checks | strict: fix below `GNSS_REQ_FIX` (3), fewer than `GNSS_REQ_NSATS` (6) satellites, PDOP above 2.5, `hacc` above `GNSS_REQ_EPH` (3 m), `vacc` above `GNSS_REQ_EPV` (5 m), `sacc` above `GNSS_REQ_SACC` (0.5 m/s), spoofing, jamming; on the ground at rest the position drift and the speed, low-passed with 10 s, above `GNSS_REQ_HDRIFT` (0.1 m/s) or `GNSS_REQ_VDRIFT` (0.2 m/s); cleared in the air. Relaxed: no 3D fix, accuracies above 50 m, `sacc` above 10 m/s, spoofing, jamming. Each check behind its bit of `GNSS_CHECK` (2047) | `lib/gnss/gnss_checks`, `sensors/vehicle_gps_position` parameters |
| the 10 s start | usable once the strict set passed for `GNSS_REQ_TIME` (10 s) since its last failure (the first sample counts as one); once passed, in flight a strict failure is decided by the relaxed set, which must pass a tenth of the time (at least 1 s); disarmed on the ground the strict set decides again; 7 s without a usable sample start the checks over | `GnssChecks::run` |
| receiver delay | the sample's time less `SENS_GNSS0_DELAY` (110 ms) and half the average filter period; spaced as the other observations | `VehicleGPSPosition`, `setGpsData` |
| accepted sample | checks passed and every velocity component within `VEL_LIM`; while GNSS is used, 7 s without one, or 7 s without a push, stop all GNSS fusion | `controlGpsFusion` |
| velocity | variance `max(sacc, GPS_V_NOISE, 0.01)^2`, down `1.5^2` that; gate `max(GPS_V_GATE, 1)` (5 SD), the sample rejected if any axis fails; with bad vertical acceleration a down-only rejection is accepted when `sacc` passes its strict check | `updateGnssVel`, `fuseVelocity` |
| position | the receiver's position in the local frame; variance `max(hacc, GPS_P_NOISE)^2` (0.5 m), the noise capped at `NOAID_NOISE` (10 m) without other horizontal aiding; gate `max(GPS_P_GATE, 1)` (5 SD) | `updateGnssPos`, `fuseHorizontalPosition` |
| control | each needs its `GPS_CTRL` bit (7), tilt and yaw aligned, no receiver fault (velocity); running: fused when it passes, reset after `reset_timeout_max` (7 s) without a fusion if allowed, otherwise stopped (a position also marks the receiver faulty); starting: fused when both horizontal test ratios pass and the yaw was aligned the period before, otherwise reset if allowed; without an origin the position is always reset | `controlGnssVelFusion`, `controlGnssPosFusion` |
| `GPS_MODE` | 0: a reset allowed unless another source of the same kind fuses; 1: only if no other horizontal source fuses, so a refused position beside a fusing velocity marks the receiver faulty, which stops the velocity too; the fault clears when the position starts again by fusing | `isGnssVelResetAllowed`, `isGnssPosResetAllowed` |
| resets | velocity (its rows and the horizontal position's uncorrelated), horizontal position (one variance for both axes: the sum of the two observation variances for GNSS), yaw (the 3-2-1 yaw replaced, the horizontal velocity turned with it); each counted with its last and summed delta, followed by the output predictor; a reset counts as a fusion for the aiding timers | `resetHorizontalVelocityTo`, `resetHorizontalPositionTo`, `resetLatLonTo`, `resetQuatStateYaw`, the output predictor's resets |
| origin | the first GNSS position reset; with a valid position the origin is placed so that the estimate does not move | `resetLatLonTo` |
| fake position | while nothing aids, every 0.2 s, gate 3 SD, variance `max(NOAID_NOISE, 1)^2` in the air with the tilt aligned, `0.01^2` at rest on the ground, `0.5^2` otherwise; valid fake position at rest, fake position while the tilt variance is above (3 deg)^2 and the dead-reckoning time is exceeded; a start or 0.4 s without fusion resets the position (variance `NOAID_NOISE^2`) and the horizontal velocity to zero (variance 25) | `controlFakePosFusion`, `runFakePosStateMachine` |
| dead reckoning | inertial dead reckoning unless the GNSS velocity or position fused within 1 s (`no_aid_timeout_max`); the time of the last aiding held 1 s back while aided; exceeded `NOAID_TOUT` (5 s) after it; the local horizontal position valid while not exceeded | `updateHorizontalDeadReckoningstatus`, `isLocalHorizontalPositionValid` |
| accuracy | `eph` the root of the north and east position variances, at least the GNSS position innovation once the dead-reckoning time is exceeded; `evh` likewise with the velocity variances and the GNSS innovations | `get_ekf_lpos_accuracy`, `get_ekf_vel_accuracy` |
| valid flags | valid after 1 s of the accuracy below the threshold, kept up to 2.5 times it, lost at once beyond; position 3 m (ADR-0037), velocity 1 m/s | the commander's `checkPosVelValidity`, `COM_VEL_FS_EVH` |
| heading observable | north-east aiding while not at rest (yaw aiding is E5's) | `controlFusionModes` |

**Deviations, and why.**

- *Fake position comes forward from E6* (DL144). EKF2 starts GNSS
  fusion only with the tilt aligned, and its gravity fusion waits for
  the tilt too: before take-off the tilt is aligned by fake position.
  Without it GNSS would never start (the E2 notes found the tilt flag
  never set). It is `ekf/aiding.rs`, the file E6 names; E6 keeps fake
  height and the rest.
- *The heading comes from the caller until E5* (DL146): EKF2 needs the
  yaw aligned for GNSS and aligns it from the magnetometer or the
  EKF-GSF; `Ekf::align_yaw` takes a yaw and its variance at the next
  period as EKF2's `resetQuatStateYaw`.
- *The checks run in the filter's current half* (DL141), where PX4 runs
  them in its sensors module before EKF2; the core's fix carries no
  PDOP, spoofing or jamming report, so those pass until it does
  (`GnssInput` has the fields); a missing accuracy fails here, where
  PX4's comparison lets a `NaN` pass.
- *Not carried over* (DL142): GNSS height (`GPS_CTRL` bit 1; with the
  barometer as the reference EKF2 fuses it through a height bias
  estimator, which no package builds; **it needs a row in part 7**),
  the antenna lever arm (zero by default), receiver changes and a
  second receiver, GNSS yaw, the EKF-GSF yaw estimator and its
  emergency reset (part 9).
- *The origin's height* (DL143) is the receiver's height less the local
  height when the origin is fixed; EKF2 sets its origin altitude only
  with GNSS height fusion or from outside, and works in latitude and
  longitude where this filter keeps a local frame (no `f64`).
- *ADR-0037 restated* (DL145): the accuracy test keeps ADR-0037's 3 m
  (PX4's `COM_POS_FS_EPH` is 5 m) and gains PX4's second of passing
  before it becomes valid again; the velocity's summed-variance check is
  replaced by PX4's 1 m/s on `evh`; the one-second rule for a receiver
  whose position and velocity are both refused is replaced by EKF2's
  handling: dead reckoning for `NOAID_TOUT`, then the reset after 7 s
  (`GPS_MODE` 0) or the receiver fault (1).

**The GNSS scalars and the step** (what is measured and what is
estimated). Measured on the GEPRC F405 (part 4, 24 states): a
prediction 134 us, one scalar fusion 94 us; the control step with
today's estimator 231 us typical and 499 us worst of 1000. Nothing was
measured on a board in E3.

Decided: **the fusions are spread, the fuse is not changed.** The GNSS
control decides in one unit (`Control`), as EKF2 does, and queues its
work as operations in EKF2's order (velocity north, east, down, then
position north, east, or a reset in place of a source's fusion); the
fake position does the same in the `Height` unit, after the barometer.
The operations run in order at the same horizon, at most
`fusions_per_unit` scalars per unit (default 1; resets do not count),
before the period's next stage. Each fusion recomputes its innovation
from the state, as EKF2's loop does, so the delayed state goes through
the same operations whatever the split: the test
`spreading_the_scalars_over_units_gives_the_same_estimate_as_fusing_them_together`
compares one scalar per unit with eight, bit for bit.

Units of a period (counted by the tests at 1 kHz):

| Period | Units | Scalars |
|---|---|---|
| no sample | Predict, Control, Height | the barometer's 1 (when a sample is due) |
| GNSS sample | Predict, Control (velocity north), 4 x Fuse, Height | 5 + 1 |
| fake position (before GNSS, 5 Hz) | Predict, Control, Height, 2 x Fuse | 2 + 1 |
| GNSS, two scalars per unit (a 500 Hz loop) | Predict, Control, 2 x Fuse, Height | 5 + 1 |

Seven units fit the ten steps of a 1 kHz period; with two scalars per
unit five fit a 500 Hz period. No time slip in any test run.

**Worst step, estimated.** The dearest unit is still the prediction,
134 us (measured). A fusion unit is one scalar, 94 us (measured), plus
the queue handling (a few comparisons, not measured). The `Control`
unit adds to its first scalar the decisions: the two aid-status updates
(about 50 flops), the checks of the timers, the yaw request (a
quaternion product when one is pending); estimated well under 10 us at
168 MHz, so about 100 us. The `Height` unit is E2's barometer (one
scalar) plus the fake-position decision (about 20 flops). As in E2, an
applied fusion can be followed by the variance-ceiling scalars, which
the hover runs do not reach. So the filter's share of the worst step is
the prediction's 134 us, or about 100 us in a fusion unit, plus the
current half (the output predictor's sample and the push calls, small;
not measured on the board); at 500 Hz with two scalars per unit, about
190 us (estimated). Today's estimator's share of the measured 499 us is
not known on the board, so the new worst step cannot be given as a
number: it is today's worst step less today's estimator, plus about
134 us. E9 measures it.

*The cheaper fuse is not done.* The E2 notes' observation stands: the
triangle can drop from 6 to 2 flops per entry where no state is held,
and the measured 94 us is about seven times what the flops cost at one
per cycle, which points at bounds checks and strided writes. Spreading
already keeps one scalar per step; the cheaper form changes the
rounding of every update, and is for a package that can measure it on
the board.

**Measured on the host.**

- RAM (host build): the whole filter 9 640 B (24 states), 9 264 B (22),
  8 608 B (18), 8 328 B (16); of the growth over E2's 7 256 B, the GNSS
  queue is 1 560 B (32 entries of 48 B), the checks 96 B, the delayed
  half grew by 472 B (aid statuses, fake position, the operation queue,
  timers).
- Hover in the simulator with IMU, barometer and GNSS (10 Hz, its
  receiver model, open-loop motors, 20..40 s after the start, heading
  given once): horizontal position error worst 0.21 m, rms 0.12 m;
  velocity error worst 0.09 m/s; no numerical fault, no time slip, no
  receiver fault. The E2 hover with the barometer only: height worst
  0.39 m (0.42 m before fake position).
- At rest on the test rig: fake position aligns the tilt within 9 s,
  GNSS starts when the 10 s of checks have passed.

### E3b notes (2026-11-25)

Package E3b closes the two items E3 left open: GNSS height (DL142 asked
for a row in this part; it is the row E3b, DL181) and the position
validity threshold (DL180). New files `ekf/gnss_hgt.rs` (GNSS height
fusion, the height reference and its fallback, the height origin, the
height resets) and `ekf/hgt_bias.rs` (EKF2's height bias estimator);
`ekf/baro.rs` now fuses through the same bias and reference scheme;
`ekf/health.rs` counts the new vertical sources; `ekf/gnss.rs` hands
the accepted sample to the height unit. Still not called by the core
(E7); today's estimator stays the default everywhere, so the firmware
and the control step are untouched. Tests: `ekf/tests_e3b.rs` and
`sim/runner/src/tests_estimator.rs` (a hover with the receiver lost for
6 s). Read from PX4's hand-written EKF2 files (reading log 2026-11-25);
no generated code was read.

**What each behaviour is and where its number comes from.**

| Behaviour | As built | From PX4 |
|---|---|---|
| height reference | `Config::hgt_ref`: GNSS (default) or barometer; the reference in use is held apart from the configured one; when it stops, the first source fusing in the fallback order (GNSS, barometer for a GNSS reference; barometer, GNSS for a barometer reference) becomes the reference at the end of the height unit | `EKF2_HGT_REF` (default 1, GNSS), `checkHeightSensorRefFallback` |
| height bias | per source, the reading less the filter's height; predicted and fused only while the source fuses and is not the reference; process noise 0.13 m/s/sqrt(Hz), its variance kept within `[1e-8, R]`, gate 3 SD, the variance growth times 1000 while an offset is detected (the low-passed signed test ratio above 0.2, or 10 s of one sign) | `HeightBiasEstimator`, `BiasEstimator`; `baro_bias_nsd`, `gps_hgt_bias_nsd` (fixed, not parameters) |
| barometer | the bias set from the low-passed height until the observation queue is full; observation `-(h - b)`, variance `BARO_NOISE^2` plus the bias's; the bias fused before the height; start: as the configured reference the height initialised to the reading and the bias zeroed, otherwise the bias set so the innovation is zero; the reset on all height sources failing only as the reference, the vertical velocity zeroed only without a vertical velocity source | `controlBaroHeightFusion` |
| GNSS height | the accepted sample of the period; observation `-(h - b)`, variance `max(vacc, 1.5 GPS_P_NOISE)^2` (the noise capped at `NOAID_NOISE` without another height source) plus the bias's; gate `max(GPS_P_GATE, 1)` (5 SD); bad vertical acceleration clips instead of rejecting; needs `GPS_CTRL` bit 1 (value 2), the local origin, no receiver fault; a push within 1 s to start; no push for 1 s stops it, as does every stop of GNSS fusion | `controlGnssHeightFusion`, `updateVerticalPositionAidStatus`, `GNSS_MAX_INTERVAL`, `stopGnssFusion` |
| GNSS height start | with a fault, only after 5 s without a refused sample; as the configured reference fused if the test ratio passes, otherwise reset to if allowed, either making it the reference; otherwise the bias set so the innovation is zero | as above |
| GNSS height running | the bias fused, then the height; all height sources failing with GNSS the reference: the height reset to the reading (after the fusion) and the bias zeroed; otherwise 5 s without a fusion stop it, and if a reset is not allowed the receiver's height is marked faulty | as above, `isGnssHgtResetAllowed` |
| reset allowed | unless `GPS_MODE` 1 and another height source fuses; always without a height origin | `isGnssHgtResetAllowed` |
| height origin | EKF2's origin altitude, set once by the configured reference's start: with the vertical position valid so the height does not move, otherwise at the reading (the height reset to zero) | `initialiseAltitudeTo`, `_local_origin_alt` |
| height reset | the down position set and uncorrelated, counted with its delta; the bias of every fusing height source moved by the delta | `resetAltitudeTo` |
| vertical dead reckoning | the vertical position valid while a height source fused within `NOAID_TOUT` (initially not valid) | `updateVerticalDeadReckoningStatus`, `isLocalVerticalPositionValid` |
| falling likelihood | the barometer, the GNSS height and the GNSS down velocity in the bad-vertical-acceleration check (E2 had the barometer only) | `estimateInertialNavFallingLikelihood` |
| position valid flag | 5 m, kept to 12.5 m (DL180; ADR-0037's 3 m before) | `COM_POS_FS_EPH` |

**Deviations, and why.**

- *The local frame* (DL182). EKF2 keeps the altitude as its state; this
  filter keeps the local down position (E3, no `f64`). The bias here is
  the reading less the local height, which is EKF2's bias plus the
  height origin; EKF2's zero bias is the origin's height. The status
  reports EKF2's (`baro_bias_m`, `gnss_hgt_bias_m`). A reset that only
  moves EKF2's altitude onto a new origin moves nothing here, and is
  still counted, with a zero delta.
- *Two origin heights* (DL182). EKF2's origin altitude (`hgt_origin_m`,
  in the reference's scale) decides the GNSS altitude initialisation and
  the reset rule; the published origin keeps DL143's receiver height at
  the horizontal origin. With GNSS as the reference both are the
  receiver's height at that moment.
- *The bias monitor's low-pass* (DL183). EKF2 sets the filter constant
  of its signed-test-ratio low-pass only when the filter period differs
  from 10 ms by more than 1 ms, so at its default period the low-pass
  never moves and only the 10 s sign rule detects an offset; here the
  low-pass always runs with the period (alpha `dt / (10 s + dt)`), as
  its documented purpose says. A question for the owner.
- *E2's reading corrected* (DL181). E2 wrote that the barometer is
  EKF2's default reference with `EKF2_HGT_REF` 1; 1 is GNSS (the
  default) and 0 the barometer. With GNSS the configured reference, a
  barometer that starts before the receiver is the reference by
  fallback and starts through its bias, without a height reset: E2's
  barometer-only hover now holds the height within 0.08 m (0.39 m with
  the barometer as the configured reference, which resets the height to
  its first reading and gives E2's number again).
- *The GNSS control runs with any `GPS_CTRL` bit* (DL184), so that the
  height bit alone takes samples, as EKF2's `controlGpsFusion`; E3
  returned unless the position or velocity bit was set.
- *Not carried over:* a receiver change resetting the height or moving
  the offset into the bias (one receiver), the antenna lever arm (zero),
  the range finder and vision as height sources, fake height (E6).

**The schedule** (DL184). The GNSS height is decided in the `Height`
unit after the barometer, as EKF2 orders them; its scalar and, when
needed, its reset are queued as operations (`Op::FuseGnssHgt`,
`Op::ResetGnssHgt`) before fake position's. The GNSS control's
operations ran before the height unit, so the height scalar is first in
the queue and nothing changes the state between its decision and its
fusion: the innovation is fused as it was decided (clipped under bad
vertical acceleration), as EKF2's `fuseVerticalPosition`. The bias is
fused at the decision, before the height, as in EKF2. Units of a GNSS
period at 1 kHz: Predict, Control (velocity north), 4 x Fuse, Height
(barometer), Fuse (GNSS height): eight of the ten steps; with two
scalars per unit five, as before. The test
`spreading_the_height_scalars_over_units_gives_the_same_estimate_as_fusing_them_together`
compares one scalar per unit with eight, bit for bit, for both
references, through a height reset, the loss of the receiver and its
return. No time slip in any test run. The worst step is unchanged: the
new unit is one 94 us scalar (measured), the bias's arithmetic in the
height unit about 30 flops (not measured).

**Measured on the host.**

- RAM (host build): the whole filter 9 840 B (24 states), 9 464 B (22),
  8 808 B (18), 8 528 B (16); 200 B over E3 (the GNSS height control
  88 B with its bias, the barometer's bias 40 B, the reference and
  timers).
- Hover in the simulator with IMU, barometer and GNSS (10 Hz, open-loop
  motors, 20..45 s after the start): height error worst 0.21 m on GNSS,
  0.15 m on the barometer while the receiver was silent (30..36 s), and
  0.18 m after GNSS took the reference back; no height reset, no
  numerical fault, no time slip. E3's horizontal numbers are unchanged
  (0.21 m, 0.09 m/s).
- On the test rig (barometer 0 m, receiver 100 m): GNSS becomes the
  reference at its start with the origin at 100 m and the barometer's
  bias at -100 m; a 30 m GNSS height step is refused for 5 s, then the
  height is reset to it and the barometer's bias moves by the same 30 m.
### E4 notes (2026-11-25)

- *Two tables until now.* E4 (DL95) put the generated table and its
  lookup in the crate's top-level `magmodel/` while E1 was writing
  `ekf/`, so E1's placeholder `ekf/magtable.rs` and `ekf/magmodel.rs`
  stayed beside it. They are removed (DL170): `ekf::magmodel` is now a
  re-export of `crate::magmodel`, so the filter, E5 and the firmware's
  `ekf-bench` timing all see the one generated table. The size is the
  same (4218 bytes); the field is now `strength_gauss`, and a position
  off the Earth gives the neutral value (strength 0) where the
  placeholder clamped to the edge.
- *Roadmap D11 is not closed by E4.* The model gives declination,
  inclination and strength at a position; applying the declination to
  the heading (`mag_declination_rad` is still 0 in today's estimator,
  `core-estimator/src/lib.rs`) is E5's, as decision 5 says.
- *Not verified here:* the firmware with `ekf-bench` was not built (the
  firmware cannot be built inside a worktree); its call
  `magmodel::lookup(lat_1e7, lon_1e7)` has the same signature. The
  default firmware does not link the table (only `ekf-bench` calls it),
  so its size does not change.

### E3b note: the live filter's barometer (interim, 2026-12-15)

The PX4 comparison's finding 005 (a drifting barometer took the height,
both height sources ended refused, the vehicle fell) was fixed in today's
filter, not by porting E3b's height bias: the barometer is fused less an
offset that only resets set (`core-estimator/src/height_aid.rs`,
DL484). A slow drift is still followed for up to 7 s past the GNSS
height's refusal; tracking it continuously, with the GNSS height as the
reference as `EKF2_HGT_REF` does, stays with the port.
A third reset (DL-new-agree, 2026-12-16): a refused barometer that
agrees with refused GNSS heights resets the height at once, before the
1 s validity window lapses. In EKF2 this case does not arise the same
way (the barometer's bias tracks the GNSS reference); the port replaces
it.

### E5 notes (interim, 2026-12-15)

E5 has not started; an interim step ahead of it applies the declination
in today's estimator (DL481, the PX4 comparison's finding 001: the
heading was magnetic, 3.3 degrees off the truth at the SIH origin).
`core-estimator/src/declination.rs` follows decision 5's order as far as
today's filter can: it has no Earth field states, so the model's value
at the GNSS position comes first, then the parameter `EKF_MAG_DECL`
(standing for EKF2's saved `EKF2_MAG_DECL`), then zero. A model value is
applied when it differs from the one in use by more than a degree; the
first one also turns the yaw by the change. What E5 still has to do
here: write the filter's declination to the parameter on disarm, fuse
the declination as an observation while the compass is the only heading
aid (indoor flight), and the field checks against the model in the
fusion itself (the interim uses the model's strength and inclination only
to gate a heading reset in a GNSS-aided hover). E5's `ekf/mag.rs` takes
the lookup from `declination.rs` or replaces it; the parameter keeps its
name.

## 8. Decisions of the owner (2026-11-24, DL78)

The owner answered the eight questions of the proposal and added a
standing instruction for the rest of the work: **where PX4 has an
approach on the application side, it is taken without an interim of our
own, confirmed by measurement, and a question comes back only when a
measurement shows a problem.**

1. **Where it runs:** in the control step, split by rate, behind a
   boundary that lets the delayed half move to a task later. Documented
   in part 6: the boundary's calls and data, one-core and multi-core
   boards, replay, `hotpath`, and what a move would change.
2. **The equations:** by hand, block-sparse, checked numerically; our
   own symbolic script only if E1's numbers require it, then kept in the
   repository and run by hand, not in the build. Documented in part 5:
   every block, its origin and its test.
3. **The states:** 24 by default everywhere; a reduced set is a build
   option, used only where E1's numbers require it. Only these four sets
   are supported, no free combination:

   | Set | Drops | Chosen by | Why |
   |---|---|---|---|
   | **24** | nothing | every board by default: multirotor, plane, VTOL, rover and boat on any board that fits it (F405 if E1 allows, H743) | EKF2 as a whole; every source and every `MAG_TYPE` |
   | **22** | wind (2) | a board too small for 24 carrying only classes that do not estimate wind: a rover or boat, or a multirotor that keeps drag fusion off (`EKF2_DRAG_CTRL` 0 is EKF2's default) | without drag, airspeed or sideslip fusion the wind states are never observed, so nothing is lost; not allowed for a board listing plane or VTOL |
   | **18** | Earth field and body field bias (6) | a board too small for 24 whose vehicle has no compass or one that cannot be trusted near high current | heading fusion remains (`MAG_TYPE` heading, none or init only); 3-axis fusion and the in-flight field and bias learning are gone |
   | **16** | both (8) | the smallest boards, for example a micro multirotor indoors on an F405, if E1 shows the step needs it | both of the above; the smallest covariance (1 KB) |

   The terrain state is in every set (EKF2's derivation always keeps
   it). The set reaches the build from the board file the way the
   vehicle classes do (DL71, ADR-0016 "Amendment (2026-11-24)"): a field
   of the board file, carried as a `cfg` from a table as the MCU family
   is since BC7c (ADR-0033); `boardlint` checks it is one of the four and
   compatible with the board's classes (no 22 or 16 with plane or VTOL);
   the firmware refuses at boot a board image that asks for a set it was
   not built with; a parameter of a dropped state does not exist, and a
   `MAG_TYPE` that needs the dropped states is refused when set.
4. **The interface:** two layers.

   *Filtered layer* — the contract the modes, failsafes and arming
   read; it stays `core_types::State` and `StateFlags`, plus today's
   reset report. Its source in the new filter (EKF2 publishes the same
   kind of layer as its local position, attitude and global position):

   | Field | Meaning, from EKF2 | Read by |
   |---|---|---|
   | `t` | time of the output (current, not the horizon) | everything |
   | `pos_ned_m`, `vel_ned_mps`, `att` | the output predictor's position, velocity and attitude | modes, controllers, fence, MAVLink, log |
   | `gyro_rps` | the gyro reading less the estimated bias | rate controller |
   | `gyro_bias_rps`, `accel_bias_mps2` | the bias states | log, ground station, gyro calibration |
   | `wind_ned_mps` | the wind states, down component 0; zero in the 22 and 16 sets | modes that use wind, log |
   | `origin_lat_1e7`, `origin_lon_1e7`, `origin_alt_mm` | the local origin | navigation, MAVLink |
   | `flags.initialized` | tilt and yaw alignment complete | arming |
   | `flags.attitude_valid` | tilt aligned and the attitude solution good | every mode |
   | `flags.heading_valid` | yaw aligned and the heading good for control | position modes |
   | `flags.horizontal_velocity_valid` | EKF2's horizontal velocity valid | position modes |
   | `flags.horizontal_position_valid` | EKF2's horizontal position valid (aiding, `NOAID_TOUT`, accuracy test) | position modes, Return, mission |
   | `flags.vertical_valid` | EKF2's height and vertical velocity valid | altitude modes, land |
   | reset report: position, height, velocity and heading deltas | EKF2's reset deltas, one per reset (today: position and heading) | `follow_estimator_reset` |

   *Status layer* — a separate struct for the log and the ground
   station, not read by the modes: the fused-source and mode bits
   (EKF2's control status: aligned, which sources fuse, in air, at rest,
   wind, ground effect, fake position, inertial and wind dead
   reckoning, magnetometer modes, faults per source), the fault bits
   (bad magnetometer axes, heading, declination, vertical acceleration,
   clipping) and the numerical filter faults, the GNSS check failure
   bits, the accuracies (horizontal and vertical position, horizontal
   and vertical velocity), the innovation test ratios per source, the
   reset counters, the output predictor's tracking errors, the time
   slip, the measured and the model's field strength and inclination,
   and the pre-flight innovation failures. Read by the log and by the
   MAVLink estimator status (a later protocols package).

   A mode or check that needs a detailed flag gets it added to the
   filtered layer, with the reason written down; it does not read the
   status struct. PX4's pre-arm estimator checks (innovation failures,
   GNSS checks) are expected to be the first such addition, when the
   arming checks follow PX4.
5. **Declination:** PX4's logic directly, no stored-declination interim;
   roadmap D11 becomes part of this work (packages E4 and E5). As EKF2
   does by default (`EKF2_DECL_TYPE` 3, both bits): when a GNSS position
   is available, declination, inclination and strength come from the
   world magnetic model at that position, and are applied again when the
   declination changes by more than a degree; the model's field also
   resets the magnetic states and serves the field checks. The
   declination the filter uses is, in order: the one the Earth field
   states imply while they are estimated; the model's; the saved
   `EKF2_MAG_DECL` (EKF2 writes the filter's value to it on disarm);
   otherwise zero. **Without a GNSS position (indoor flight)** the model
   is not available, so the saved value from the last flight with a
   position is used; and while the 3-axis magnetometer is fused without
   any north-east aiding, the declination is fused as an observation
   (even zero when nothing is known) so that the heading does not drift.
   The table is generated by our own host tool (`tools/magtable`) from
   the public WMM coefficient file, on EKF2's grid (10 degrees, 19 x 37,
   bilinear interpolation); PX4's table file is not used, and PX4's own
   script, which asks NOAA's web calculator, is not followed: our tool
   evaluates the model itself. The table's flash cost is measured in E1.
6. **Barometer in ground effect:** EKF2's rule (dead zone from zero,
   `EKF2_GND_EFF_DZ`, `EKF2_GND_MAX_HGT`), measured in SITL with the wash
   model in E8. If the lift seen before (0.66 m on the simulated nano)
   returns, the numbers go to the owner; no exception is defined
   beforehand.
7. **Defaults:** EKF2's (DL69), for example a barometer noise of 3.5 m
   and a GNSS velocity floor of 0.3 m/s; the Crazyflie's values are its
   own settings, written down in E7 before it flies the new filter.
8. **Removal of the old filter:** after E8 shows every scenario at least
   as good and E9 shows the F405's budget holds; the build-time choice
   of E7 is removed in E10, not kept.

**Adjusted under the standing instruction** (places where the proposal
had a variant of our own):

- the filter period was a build constant; it is now EKF2's parameter
  (`EKF2_PREDICT_US`), which the log records, so replay stays exact;
- the rate split's own schedule (one source per step, round-robin, from
  ADR-0012) is replaced by EKF2's order within a period, so the
  arithmetic is EKF2's (part 6);
- gyro clipping: today a clipped gyro sample is not integrated; EKF2
  has no such rule (it handles accelerometer clipping only), so the new
  filter integrates it as EKF2 does, and E8 measures it on any bench log
  with clipped samples (the simulator never clips);
- the start: today's still-window average for the gyro bias is replaced
  by EKF2's alignment with its initial variances (`GBIAS_INIT`,
  `ABIAS_INIT`, `ANGERR_INIT`);
- accelerometer clipping: EKF2's rule in full (bias learning inhibited
  on the axis, the bad-accelerometer state), not only the variance
  inflation;
- the ground effect and the declination, as decisions 5 and 6.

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
- **The MAVLink estimator status messages:** a protocols package once
  E6's status struct exists.
- **ULog and uORB:** DL59 (2) and (3) keep OxiLog and OxiBus.
- **Static-pressure position-error correction** (`EKF2_PCOEF_*`): fixed
  wing; added with airspeed fusion.
- **Where the sensor calibrations are applied** (today in the estimator,
  `set_accel_cal`, `set_mag_cal`, and the gyro calibration command; PX4
  applies them in its sensor layer): unchanged by this ADR, a decision
  of its own.
- **Tuning for the H743:** the same filter; its numbers are measured
  when that board runs.

## What could not be determined from the reading

- The GNSS measurement delay: no `EKF2_GPS_DELAY` exists among the EKF2
  parameter files of the checkout read. **Found in E3:** PX4's sensors
  module removes `SENS_GNSS0_DELAY` (110 ms) from the sample's time
  before EKF2, which removes half a filter period more (DL147).
- The exact process noise of the terrain state and the yaw rotation
  sequence switch near 90 degrees of pitch: read in the packages that
  build them (E6, E5).
- Whether `EKF2_PREDICT_US` needs a reboot in PX4: not marked in the
  lines read; here it takes effect when the filter starts, as the
  buffers are sized then.
- The size of today's estimator in flash: measured in E1.
