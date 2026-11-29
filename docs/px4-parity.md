# Parameters and flight modes compared with PX4

Written 2026-11-24, as the measurement DL58 asks for before anything above
the Embassy line is renamed. Nothing is renamed by this file; the decisions
that follow from it are the coordinator's and get their own decision-log
rows.

Sources. Oxipilot: `core_autopilot::params::DEFS` (through the generated
page `docs/book/src/reference/parameters.md`, 97 parameters),
`core_types::FlightMode`, `oxi_mavlink::custom_mode` and the firmware's
HEARTBEAT. PX4: the parameter definition files (`*.yaml`) of the modules
listed in the read log of `docs/clean-room-policy.md` (row of
2026-11-24) and `src/modules/commander/px4_custom_mode.h`, in the shallow
clone under `Desktop/referans`. Only names, units, defaults, ranges and
enum values were read; no PX4 code or description text is copied. PX4
defaults below are those of that clone; PX4 changes some defaults between
releases, so a row is checked again when its package is done.

## 1. Counts

| Verdict | Parameters |
|---|---|
| `same meaning` | 46 |
| `same meaning, different unit or default` | 19 |
| `no PX4 counterpart, platform side` (stays ours) | 30 |
| `no PX4 counterpart, application side` (needs a decision) | 3 |
| `estimator, replaced with EKF2 (DL59)` | 1 |
| **Total** | **100** |

Counts as of 2026-11-24 after the default changes of DL69 and the two
code items of DL70 (`STAB_YAW_HOLD` removed, `TKO_ALT_MAX` given PX4's
meaning) and `ARM_POS_REQ` in PX4's encoding (DL84); before them 24, 37, 30, 5, 1 of 97. On 2026-11-25 `LAND_SLOW_ALT` and
`LAND_FINAL_ALT` were added and `RTL_RETURN_ALT` took PX4's default (DL120),
then `POS_ACC_HOR` and `POS_JERK_MAX` (DL121); `POS_VEL_MAX` and
`POS_TILT_MAX` took PX4's defaults (DL122).

The verdict is about meaning, not the name. Of the 97 names only
`RTL_RETURN_ALT`, `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_YAW` are already
PX4's name for the same thing (and `VTX_POWER`, `VTX_BAND`, `VTX_CHANNEL`
share a name with PX4's VTX driver, which is platform side). Every other
`same meaning` row keeps our name (DL68); the table maps it to PX4's. Of the 30 platform rows, 24 have a PX4
analogue on PX4's own platform side (driver or output configuration),
named in the table for reference only.

## 2. Parameter table

Abbreviations in the verdict column: **S** same meaning; **D** same
meaning, different unit or default; **P** no PX4 counterpart, platform
side; **A** no PX4 counterpart, application side; **E** estimator,
replaced with EKF2 (DL59). PX4 names with `n` stand for PX4's per-instance
index (`1` for the first battery, `0` for the first sensor).

### Manual and assisted flight

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `STAB_TILT_MAX` | deg | 35 | `MPC_MAN_TILT_MAX` | deg | 35 | S (range 5..60 vs 1..70); default changed 2026-11-24 (DL69) |
| `STAB_YAW_RATE` | deg/s | 150 | `MPC_MAN_Y_MAX` | deg/s | 150 | S; default changed (DL69) |
| `ALT_VEL_UP` | m/s | 3 | `MPC_Z_VEL_MAX_UP` | m/s | 3.0 | S; default changed (DL69) |
| `ALT_VEL_DOWN` | m/s | 1.5 | `MPC_Z_VEL_MAX_DN` | m/s | 1.5 | S (range 0.3..5 vs 0.5..4); also an automatic landing's rate above `LAND_SLOW_ALT`, as PX4's landing stage uses it (DL120) |
| `POS_VEL_MAX` | m/s | 10 | `MPC_VEL_MANUAL` | m/s | 10 | S (range 0.5..15 vs 3..20); PX4's default since the fence brakes (DL121) and the stick is shaped as PX4's (DL122) |
| `POS_TILT_MAX` | deg | 45 | `MPC_TILTMAX_AIR` | deg | 45 | S: PX4's default since the position loop is PX4's in structure (DL122); PX4's is the limit in every mode, ours PositionHold/Return only |
| `ACRO_RATE` | deg/s | 100 | `MC_ACRO_R_MAX`, `MC_ACRO_P_MAX` | deg/s | 100 each | S (one value for both); default changed (DL69) |
| `ACRO_YAW_RATE` | deg/s | 100 | `MC_ACRO_Y_MAX` | deg/s | 100 | S; default changed (DL69) |
| `ACRO_EXPO` | - | 0 | `MC_ACRO_EXPO` | - | 0.0 | S; default changed (DL69) |
| `ACRO_EXPO_Y` | - | 0 | `MC_ACRO_EXPO_Y` | - | 0.0 | S; default changed (DL69) |

### Rate control, filters, allocation, motors

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `RATE_RP_P` | - | 0.15 | `MC_ROLLRATE_P`, `MC_PITCHRATE_P` | - | 0.15 | S (one value for both; PX4 ranges 0.01..0.5 roll, 0.01..0.6 pitch) |
| `RATE_RP_I` | - | 0.2 | `MC_ROLLRATE_I`, `MC_PITCHRATE_I` | - | 0.2 | S (one value for both) |
| `RATE_RP_D` | - | 0.003 | `MC_ROLLRATE_D`, `MC_PITCHRATE_D` | - | 0.003 | S (one value for both; our range to 0.03, PX4 roll to 0.01) |
| `RATE_Y_P` | - | 0.2 | `MC_YAWRATE_P` | - | 0.2 | S |
| `RATE_Y_I` | - | 0.1 | `MC_YAWRATE_I` | - | 0.1 | S |
| `GYRO_LPF_HZ` | Hz | 40 | `IMU_GYRO_CUTOFF` | Hz | 40 | S; default changed (DL69) |
| `GYRO_DLPF_HZ` | Hz | 20 | `IMU_DGYRO_CUTOFF` | Hz | 20 | S; default changed (DL69) |
| `AIRMODE` | enum | 0 | `MC_AIRMODE` | enum | 0 | S (same three values: off, roll/pitch, roll/pitch/yaw); default changed (DL69) |
| `THR_HOVER` | - | 0.5 | `MPC_THR_HOVER` | norm | 0.5 | S (range 0.1..0.8 vs 0.1..0.9) |
| `FRAME_TYPE` | enum | 0 | `CA_AIRFRAME`, `CA_ROTOR_COUNT`, rotor geometry | | 0 | A: PX4 describes the frame by rotor count and positions, not by a frame enum |
| `MOT_IDLE` | - | 0.055 | `DSHOT_MIN` | norm | 0.055 | S (PX4 keeps it in the DShot driver); default changed (DL69) |
| `MOT_REV` | bits | 0 | none (`CA_R_REV` is reversible 3D motors, a different thing) | | | P |
| `MOT_BIDIR` | - | 0 | PX4 selects it with the output protocol; exact parameter not determined | | | P |
| `MOT_POLES` | - | 14 | not found in the files read | | | P |
| `OUT1_FUNC` .. `OUT8_FUNC` (8) | enum | -1 | output function per channel (PX4's `<output>_FUNCn`, motors 101..) | | | P (8 rows) |

### Failsafe, arming, landing, Return

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `FS_HOLD_T` | s | 5 | `COM_FAIL_ACT_T` | s | 5.0 | S (range 0..30 vs 0..25) |
| `FS_DESCENT_VEL` | m/s | 0.7 | `MPC_LAND_SPEED` | m/s | 0.7 | S: below `LAND_FINAL_ALT` (DL120) |
| `DISARM_IDLE_T` | s | 2 | `COM_DISARM_LAND` | s | 2.0 | S; default changed (DL69). PX4 also has `COM_DISARM_PRFLT` (10 s) for "armed, never took off", which ours covers with the same timer |
| `RC_TIMEOUT_T` | s | 0.5 | `COM_RC_LOSS_T` | s | 0.5 | S (range 0.1..5 vs 0..35) |
| `RC_NEED` | enum | 1 | `COM_RC_IN_MODE` | enum | 3 | D: encoding (ours 1 RC / 0 ground station; PX4 0 RC only, 1 MAVLink only, 2 RC or MAVLink with fallback, 3 keep the first until reboot, 4 none, 5-6 priorities). Our fixed 3 s ground-station timeout is PX4's `COM_DL_LOSS_T` (10 s) |
| `ARM_POS_REQ` | enum | 1 | `COM_ARM_WO_GPS` | enum | 1 | S since 2026-11-24: PX4's values (0 deny, 1 allow with warning, 2 allow silently); a table saved in the old encoding (0 allow, 1 deny) is converted on load (DL84) |
| `LAND_SLOW_ALT` | m | 10 | `MPC_LAND_ALT1` | m | 10 | S: an automatic landing slows from `ALT_VEL_DOWN` below it (DL120) |
| `LAND_FINAL_ALT` | m | 5 | `MPC_LAND_ALT2` | m | 5 | S: an automatic landing descends at `FS_DESCENT_VEL` below it (DL120) |
| `POS_ACC_HOR` | m/s^2 | 3 | `MPC_ACC_HOR` | m/s^2 | 3 | S (range 2..15): the braking acceleration of the fence's speed limit (DL121) |
| `POS_JERK_MAX` | m/s^3 | 8 | `MPC_JERK_MAX` | m/s^3 | 8 | S (range 0.5..500): the braking jerk of the fence's speed limit (DL121) |
| `RID_REQUIRED` | bool | true | `COM_ARM_ODID` | enum | 0 | D: default (PX4 off) and encoding (PX4 0 off, 1 warn, 2 error, 3-5 in-flight action) |
| `TKO_ALT_MAX` | m | 2.5 | `MIS_TAKEOFF_ALT` | m | 2.5 | S since DL70: the height a take-off without a height climbs to (no longer a ceiling) |
| `RTL_RETURN_ALT` | m | 60 | `RTL_RETURN_ALT` | m | 60 | S (range 2..120 vs 0..); PX4's default since the staged landing descent (`LAND_SLOW_ALT`, `LAND_FINAL_ALT`, DL120): 45 s down from 60 m |
| `RTL_LOITER_T` | s | 0 | `RTL_LAND_DELAY` | s | 0.0 | S (PX4 -1 means loiter without landing, ours has no -1); default changed (DL69) |
| `RTL_CLIMB_VEL` | m/s | 3 | `MPC_Z_V_AUTO_UP` | m/s | 3.0 | S (PX4's applies to every autonomous mode); default changed (DL69) |
| `BENCH_PROFILE` | bool | false | none | | | A: a bundle (no Remote ID, 50 % motor cap, 60 s arm, arm on USB) with no PX4 counterpart |

### Battery

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `BAT_CELLS` | - | 0 | `BATn_N_CELLS` | - | 0 | D: our 0 counts the cells from the voltage, PX4's 0 is "unknown" |
| `BAT_WARN_V` | V/cell | 3.5 | `BAT_LOW_THR` | norm | 0.15 | D: unit; PX4 thresholds are state of charge, from `BATn_V_EMPTY` 3.6 and `BATn_V_CHARGED` 4.2 V/cell |
| `BAT_CRIT_V` | V/cell | 3.3 | `BAT_CRIT_THR` | norm | 0.07 | D: unit, as above |
| `BAT_CRIT_ACT` | enum | 1 | `COM_LOW_BAT_ACT` | enum | 0 | D: default and encoding (ours 0 warn, 1 Land, 2 Return; PX4 0 warn, 2 Land, 3-6 Return/Land/terminate by level) |
| `BAT_DET_V` | V | 4.25 | nearest `BATn_V_CHARGED` | V | 4.2 | A: drives our automatic cell count, which PX4 does not do |
| `BAT_V_SCALE` | - | 11 | `BATn_V_DIV` (module `battery_status`) | | | P |

### Calibration

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `ACC_OFF_X`, `_Y`, `_Z` (3) | m/s^2 | 0 | `CAL_ACC0_XOFF`, `YOFF`, `ZOFF` | m/s^2 | 0.0 | S (3 rows) |
| `ACC_SCALE_X`, `_Y`, `_Z` (3) | - | 1 | `CAL_ACC0_XSCALE`, `YSCALE`, `ZSCALE` | - | 1.0 | S (3 rows; range 0.8..1.2 vs 0.1..3.0) |
| `MAG_OFF_X`, `_Y`, `_Z` (3) | G | 0 | `CAL_MAG0_XOFF`, `YOFF`, `ZOFF` | gauss | 0.0 | S (3 rows) |
| `MAG_SCALE_X`, `_Y`, `_Z` (3) | - | 1 | `CAL_MAG0_XSCALE`, `YSCALE`, `ZSCALE` | - | 1.0 | S (3 rows; range 0.8..1.25 vs 0.1..3.0) |
| `MAG_ROT` | enum | -1 | `CAL_MAG0_ROT` | enum | -1 | D: encoding (ours 0..7 in Betaflight's naming; PX4 -1..100, its own rotation table) |

### RC input and mode switch

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `RC_MAP_ROLL` | ch | 1 | `RC_MAP_ROLL` | ch | 0 | D: default (PX4 0 = unassigned until RC calibration). Kept with the next five rows (DL81): PX4's 0 waits for its ground station's RC calibration, which OxiDeck does not have; at 0 a new board has no sticks and no arm switch |
| `RC_MAP_PITCH` | ch | 2 | `RC_MAP_PITCH` | ch | 0 | D: default |
| `RC_MAP_THR` | ch | 3 | `RC_MAP_THROTTLE` | ch | 0 | D: default |
| `RC_MAP_YAW` | ch | 4 | `RC_MAP_YAW` | ch | 0 | D: default |
| `RC_ARM_CH` | ch | 5 | `RC_MAP_ARM_SW` | ch | 0 | D: default |
| `RC_MODE_CH` | ch | 6 | `RC_MAP_FLTMODE` | ch | 0 | D: default |
| `RC_MODE1` .. `RC_MODE6` (6) | enum | 2,2,3,3,4,4 | `COM_FLTMODE1` .. `COM_FLTMODE6` | enum | -1 | D (6 rows): encoding (ours 1..7; PX4 -1 unassigned, 0 Manual, 1 Altitude, 2 Position, 3 Mission, 4 Hold, 5 Return, 6 Acro, 8 Stabilized, 11 Land, more) and default |
| `RC_RTL_CH` | ch | 0 | `RC_MAP_RETURN_SW` | ch | 0 | S |
| `RC_KILL_CH` | ch | 0 | `RC_MAP_KILL_SW` | ch | 0 | S; the switch's position: ours `RC_KILL_LO` .. `RC_KILL_HI` (us band, default 1700..2100, 2100 open above; DL-new), PX4 `RC_KILLSWITCH_TH` (normalised threshold 0.75, the sign inverts); the return switch likewise `RC_RTL_LO` .. `RC_RTL_HI` against `RC_RETURN_TH` |
| `RC_PROTO` | enum | 0 | `RC_INPUT_PROTO` (driver) | enum | | P |

### Ports, log, video transmitter, parameter store

| Oxipilot | Unit | Default | PX4 | Verdict |
|---|---|---|---|---|
| `SER1_FUNC` .. `SER6_FUNC` (6) | enum | -1 | PX4 sets a port per function (`*_CONFIG` of each module) | P (6 rows) |
| `LOG_MODE` | enum | 1 | `SDLOG_PROFILE`, `SDLOG_MODE` | P: OxiLog stays ours (DL59) |
| `LOG_DEST` | enum | 0 | `SDLOG_BACKEND` | P: OxiLog stays ours (DL59) |
| `THR_HOVER_SAVE` | enum | 0 | none | P: how our flash store is written (ADR-0022, ADR-0034) |
| `VTX_POWER`, `VTX_LOW_DISARM`, `VTX_BAND`, `VTX_CHANNEL`, `VTX_PROTO`, `VTX_FREQ`, `VTX_LEVEL`, `VTX_PIT` (8) | | | PX4's VTX driver has `VTX_BAND`, `VTX_CHANNEL`, `VTX_FREQUENCY`, `VTX_POWER`, `VTX_PIT_MODE`, `VTX_PROTOCOL` (names only read, not units or defaults) | P (8 rows) |

### Estimator

| Oxipilot | Unit | Default | PX4 | Unit | Default | Verdict |
|---|---|---|---|---|---|---|
| `EKF_DRAG` | 1/s | 0 (off) | `EKF2_MCOEF` with `EKF2_DRAG_CTRL` | 1/s | 0.15, off | E |

## 3. PX4 multicopter parameters with no Oxipilot counterpart

Limited to the modules above and to behaviour Oxipilot already has or its
roadmap names. "Fixed" means one of our parameter descriptions shows the
behaviour exists with a value written into the code; where the core was
not read, the row says "not checked".

| PX4 | Unit | Default | What Oxipilot has |
|---|---|---|---|
| `MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P` | - | 4.0, 4.0, 2.8 | attitude loop gains, not checked |
| `MC_ROLLRATE_MAX`, `MC_PITCHRATE_MAX`, `MC_YAWRATE_MAX` | deg/s | 220, 220, 200 | not checked |
| `MC_YAWRATE_D` | - | 0.0 | no yaw D parameter |
| `MC_RR_INT_LIM` (and pitch, yaw) | - | 0.3 | fixed 0.3 (`RATE_RP_I` description) |
| `MPC_XY_P`, `MPC_Z_P`, `MPC_XY_VEL_P_ACC`, `MPC_Z_VEL_P_ACC` | - | 0.95, 1.0, 1.8, 4.0 | position and velocity gains, not checked |
| `MPC_XY_VEL_MAX` | m/s | 12 | not checked |
| `MPC_ACC_HOR_MAX`, `MPC_ACC_UP_MAX`, `MPC_ACC_DOWN_MAX`, `MPC_JERK_AUTO` | m/s^2, m/s^3 | 5, 4, 3, 4 | not checked (`MPC_ACC_HOR` and `MPC_JERK_MAX` are `POS_ACC_HOR`, `POS_JERK_MAX`) |
| `MPC_Z_V_AUTO_DN` | m/s | 1.5 | not needed yet: PX4 uses it for a Return's descent to `RTL_DESCEND_ALT`, which we do not have; PX4's landing stage itself uses `MPC_Z_VEL_MAX_DN` (ours `ALT_VEL_DOWN`), as ours does (DL120) |
| `MPC_TKO_SPEED`, `MPC_TKO_RAMP_T` | m/s, s | 1.5, 3.0 | commanded take-off exists (`TKO_ALT_MAX`), its climb rate not checked |
| `MPC_LAND_ALT3`, `MPC_LAND_CRWL` | m, m/s | 1, 0.3 | no crawl stage: PX4 uses it only with a distance sensor |
| `MPC_THR_MIN`, `MPC_MANTHR_MIN` | norm | 0.12, 0.08 | nearest is `MOT_IDLE` |
| `MPC_MAN_Y_TAU` | s | 0.08 | not checked |
| `MPC_HOLD_MAX_XY`, `MPC_HOLD_MAX_Z` | m/s | 0.8, 0.6 | not checked |
| `MPC_YAW_MODE`, `MPC_YAWRAUTO_MAX` | enum, deg/s | 0, 60 | autonomous modes hold the heading (`STAB_YAW_HOLD` description) |
| `MPC_POS_MODE` | enum | 4 | one PositionHold behaviour |
| `HTE_THR_RANGE` | norm | 0.2 | fixed 0.2 (`THR_HOVER` description) |
| `LNDMC_Z_VEL_MAX` | m/s | 0.25 | land detector thresholds, not checked |
| `COM_DISARM_PRFLT` | s | 10 | covered by `DISARM_IDLE_T` |
| `COM_DL_LOSS_T`, `NAV_DLL_ACT` | s, enum | 10, 0 | fixed 3 s and a fixed action (`RC_NEED` description) |
| `NAV_RCL_ACT` | enum | 2 | fixed action after `FS_HOLD_T` |
| `GF_ACTION`, `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST` | enum, m, m | 2, 0, 0 | a geofence exists (ADR-0035), no parameter in `DEFS` |
| `NAV_ACC_RAD` | m | 10 | missions exist, acceptance radius not checked |
| `RTL_DESCEND_ALT`, `RTL_TYPE` | m, enum | 30, 0 | one Return behaviour |
| `BATn_V_EMPTY`, `BATn_V_CHARGED`, `BAT_EMERGEN_THR` | V, V, norm | 3.6, 4.2, 0.05 | voltage thresholds instead (section 2) |
| `COM_ARM_BAT_MIN` | norm | -1 | arming refused under `BAT_WARN_V` |
| `MAN_ARM_GESTURE` | bool | 1 | arming by switch only |
| `COM_FLTMODE_BOOT` | enum | 4 | not checked |

## 4. Flight modes

PX4 puts its mode in `custom_mode` as a `main_mode` byte (bits 16..23) and
a `sub_mode` byte (bits 24..31); the low 16 bits are zero. Armed or not is
the `SAFETY_ARMED` flag of `base_mode`, not a mode. A PX4 vehicle sends
`autopilot` = 12 (`MAV_AUTOPILOT_PX4`), and ground stations decode
`custom_mode` the PX4 way only then.

Today Oxipilot sends `autopilot` = 0 (generic), `mav_type` = 2, the
`CUSTOM_MODE_ENABLED` and `SAFETY_ARMED` flags, and `custom_mode` as a
plain index 0..8 (`oxi_mavlink::custom_mode`, the same numbers as the log
schema's tags). A generic ground station shows that number; only OxiDeck
names it.

| Oxipilot mode | Oxipilot `custom_mode` | PX4 mode | PX4 main / sub | PX4 `custom_mode` |
|---|---|---|---|---|
| `Disarmed` | 0 | none: the last selected mode with `SAFETY_ARMED` clear | - | - |
| `Manual` (rate) | 1 | Acro | 5 / 0 | 327680 (0x0005_0000) |
| `Stabilize` | 2 | Stabilized | 7 / 0 | 458752 (0x0007_0000) |
| `AltHold` | 3 | Altitude | 2 / 0 | 131072 (0x0002_0000) |
| `PositionHold` | 4 | Position | 3 / 0 | 196608 (0x0003_0000) |
| `Mission` | 5 | Mission | 4 / 4 | 67371008 (0x0404_0000) |
| `ReturnToLaunch` | 6 | Return | 4 / 5 | 84148224 (0x0504_0000) |
| `Land` | 7 | Land | 4 / 6 | 100925440 (0x0604_0000) |
| `SafetyOverride` | 8 | none: PX4 reports the failsafe's action as the mode, for example Hold (4 / 3, 50593792), Return, Land, Descend (4 / 20, 335806464) or Termination (10 / 0, 655360) | | |

PX4 modes Oxipilot does not have: Manual (1 / 0; for a multicopter an
attitude mode like Stabilized), Position Slow (3 / 2), Orbit (3 / 1),
Hold (4 / 3), Takeoff (4 / 2; our commanded take-off has no mode of its
own), Offboard (6 / 0), Follow Me, Precision Land, Altitude Cruise,
Manual Parking and the external modes. Whether our `Stabilize` is PX4's
Stabilized or PX4's Manual in its yaw and throttle behaviour is not
determined here: it needs PX4's flight task code, which this comparison
does not read.

## 5. Proposed order of change

**Status 2026-11-24.** Packages 0 and 2 to 7 are withdrawn by DL68
(parameter names stay Oxipilot's own, nothing is renamed, so no alias
table is needed either) and package 1 by DL67 (the vehicle does not
present itself as PX4, PX4's `custom_mode` encoding is not adopted). What
is left of them is DL69: where a row's meaning is the same, its unit and
default become PX4's, under our name. The table of section 2 stays as the
map between the two parameter sets. The package table below is kept as it
was proposed, for the record.

Each package fits one session. Every package that renames a parameter
touches: `crates/core-autopilot/src/params.rs` in its four places (book
`guides/add-parameter.md`), the generated page through `paramgen`, the
`hotpath` baseline, the book pages and ADRs that name the parameter, the
scenarios that set it (`scenarios/gcs/*.toml`), and OxiDeck (separate
repository). The parameter store keeps names with the values
(`crates/params/src/lib.rs`): a renamed parameter loads as unknown and
silently returns to its default on every board, so package 0 comes first.

| # | Package | Files | Depends on |
|---|---|---|---|
| 0 | **Withdrawn (DL68).** Old-name aliases in the parameter load, so a board's saved table keeps its values across a rename; one test per alias | `crates/params/src/lib.rs`, `crates/params/src/tests.rs`, book `subsystems/parameters.md` | - |
| 1 | **Withdrawn (DL67).** PX4 mode reporting: `autopilot` 12 and PX4's `custom_mode` encoding in HEARTBEAT and in `SET_MODE` / `DO_SET_MODE`; the log's mode tags stay ours (DL59) | `crates/mavlink/src/lib.rs` (`custom_mode`), `crates/mavlink/src/tests.rs`, `crates/firmware/src/main.rs` (`mode_to_custom`, heartbeat, mode command; one writer), book `reference/mavlink.md`; OxiDeck's mode decoding in the same release | owner decision on `autopilot` 12: it makes QGroundControl treat the vehicle as PX4 and expect PX4's parameters |
| 2 | **Withdrawn (DL68).** Renames with the same meaning, rate loop and filters: `RATE_*` split into `MC_ROLLRATE_*`, `MC_PITCHRATE_*`, `MC_YAWRATE_*`; `GYRO_LPF_HZ`, `GYRO_DLPF_HZ` to `IMU_*`; `AIRMODE` to `MC_AIRMODE` | `params.rs`, `crates/core-allocation/src/lib.rs`, the rate controller's reader in `crates/core-autopilot/src/lib.rs` (one writer), firmware gyro filter setup in `crates/firmware/src/main.rs` (one writer) | 0 |
| 3 | **Withdrawn (DL68).** Renames with the same meaning, calibration: `ACC_*`, `MAG_OFF_*`, `MAG_SCALE_*` to `CAL_ACC0_*`, `CAL_MAG0_*`; `MAG_ROT` with PX4's rotation table needs an encoding map | `params.rs`, the calibration code (where it reads them; not located here), `crates/firmware/src/main.rs` | 0 |
| 4 | **Withdrawn (DL68).** Renames, manual flight and RC: `STAB_*`, `ALT_VEL_*`, `POS_*`, `ACRO_*` (split roll and pitch), `RC_MAP_THR`, `RC_ARM_CH`, `RC_RTL_CH`, `RC_KILL_CH`, `RC_MODE_CH` | `params.rs`, `crates/core-autopilot/src/lib.rs` (one writer), `tests*.rs`, stick bridge docs | 0 |
| 5 | **Withdrawn (DL68).** Mode slots: `RC_MODE1..6` to `COM_FLTMODE1..6` with PX4's values | `params.rs`, mode selection in `crates/core-autopilot/src/lib.rs`, book `subsystems/modes-and-failsafe.md`, ADR-0015 | 0, 1 |
| 6 | **Withdrawn (DL68).** Failsafe and arming: `FS_HOLD_T`, `FS_DESCENT_VEL`, `DISARM_IDLE_T`, `RC_TIMEOUT_T`, `RTL_LOITER_T`, `RTL_CLIMB_VEL` renamed; `RC_NEED` to `COM_RC_IN_MODE` with its encoding; `COM_DL_LOSS_T`, `NAV_DLL_ACT`, `NAV_RCL_ACT` from today's fixed values; `ARM_POS_REQ` to `COM_ARM_WO_GPS`; `RID_REQUIRED` to `COM_ARM_ODID` | `params.rs`, `crates/core-autopilot/src/lib.rs` (one writer), `tests_gcs.rs`, `tests_fence.rs`, `crates/firmware/src/main.rs` (ground-station heartbeat check), `scenarios/gcs/*.toml` | 0 |
| 7 | **Withdrawn (DL68).** Battery: thresholds as state of charge (`BAT_LOW_THR`, `BAT_CRIT_THR`, `BATn_V_EMPTY`, `BATn_V_CHARGED`), `BAT_CRIT_ACT` to `COM_LOW_BAT_ACT` values, `BAT_CELLS` to `BATn_N_CELLS` | `params.rs`, `crates/core-autopilot/src/battery.rs`, `crates/firmware/src/battery.rs`, ADR-0023, book `subsystems/battery.md` | 0; owner decision on the cell count |
| 8 | Defaults: the D rows whose only difference is a default (tilt, rates, expo, `RTL_RETURN_ALT` 10 vs 60 m, `MC_AIRMODE`, filter cutoffs, `MOT_IDLE`) | `params.rs` only, then `scenarios` and `jsbsim`: scenarios tuned to today's defaults may move | owner decision per row; a hobby-sized default can stay with a decision-log row |
| 9 | The five application-side rows: `BENCH_PROFILE`, `FRAME_TYPE` (against `CA_*` geometry), `STAB_YAW_HOLD`, `BAT_DET_V`, `TKO_ALT_MAX` (against `MIS_TAKEOFF_ALT`) | a decision first, no code | - |
| 10 | Estimator to EKF2, with `EKF_DRAG` to `EKF2_MCOEF` / `EKF2_DRAG_CTRL` | its own package line (DL59) | - |

Status 2026-11-25: package 8 is done for 14 rows (DL69) and for
`RTL_RETURN_ALT`, `POS_VEL_MAX` and `POS_TILT_MAX` (DL120 to DL123, after
the PX4 pieces DL80 named); the six `RC_MAP_*`, `RC_ARM_CH`, `RC_MODE_CH` rows keep ours
too (DL81). Package 9: `STAB_YAW_HOLD` is removed and `TKO_ALT_MAX` has
PX4's meaning (DL70). Of the unit and encoding rows only `ARM_POS_REQ` is
done (DL84); the others wait as DL85 says. The Crazyflie's own values are in
`docs/vehicles/crazyflie-2-1.md`.

Platform-side rows (section 2, verdict P) do not change.
