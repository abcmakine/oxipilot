<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Work packages board

> **Frozen as of 2026-11-21 (DL293).** This file is the record of the
> packages up to that date and is no longer written. Nothing was moved out
> of it, so every reference to it still lands. Later work is recorded
> elsewhere: package notes in the bench pages and the ADRs (DL-new-pkgnotes), the forward
> plan in [`roadmap.md`](roadmap.md), the staged plans inside ADR-0033,
> ADR-0041, ADR-0042 and ADR-0043, what ran on which board in
> [`hardware-status.md`](hardware-status.md), and every decision in the
> [decision log](decision-log.md). Where the text below says "single source
> of truth" or "status is updated here", read it as of 2026-11-21.

**How to read this file.** The two status tables (Phase 0, Phase 1) list every
work package with its state and output. The "Size history" section holds the
F405 flash/RAM measurement after each package. After it come the per-package
notes (what was decided, measured, and what is still open), then the road to
first flight, the packages that belong to the project owner, and the open
questions carried into Phase 1. Open items are marked "Open" in the tables
and notes.

The Phase 0 items of the plan (`docs/plan/project-plan.md`) are split
into work packages that can be carried out. **This file is the single source
of truth for the project:** a package is not counted as closed until its
status is updated here.

The package order is binding (plan section 7): infrastructure first,
algorithms after. If the order is reversed, the infrastructure is never
written back later.

## Phase 0 - Foundation

| # | Package | Status | Output |
|---|---|---|---|
| A0 | Repository skeleton, licence layers, ADRs | **done** | 26-crate workspace, ADR-0001..0009, SPDX policy, empty firmware that builds on the F405 (flash 1148 B / RAM 0 B) |
| A1 | `core-types`: time, units, `Inputs`/`Outputs` | **done** | 14 modules, 54 tests, `no_std` + thumbv7em verified |
| A2 | `Autopilot::step()` contract (skeleton) | **done** | New `core-autopilot` crate, 13 tests; linked into the firmware, flash 3284 B / static RAM 0 B |
| A3 | HAL trait surface | **done** | `oxi-hal`: 8 groups, ~25 required functions; embedded-hal/io reused (ADR-0010); mocks; 15 tests |
| A4 | Static message bus | **done** | `oxi-bus`: topic = struct field, ring buffer, per-subscriber cursor, loss counter; 10 tests; linked into the firmware |
| A5 | `sim/physics` + `sim/runner` | **done** | 6DOF physics, X-quad model, IMU/baro/GNSS/mag models, lockstep runner (~1800x real time); 31 tests |
| A6 | Input-complete log schema + `logdec` + `replay` | **done** (`logdec` postponed) | `oxi-log`: hand-written binary schema, CRC-checked frames, recovery from a damaged section; `sim-runner --log`; `replay` (comparison with tolerance bands); 15 tests |
| A7 | Scenario format + runner + fault injection | **done** | TOML scenario schema (`[scenario]`/`[[events]]`/`[[assert]]`), `sim-runner --scenario`, sensor shutdown/dropout/corruption, 4 regression scenarios, `senaryo` CI gate; 13 tests |
| A8 | Board definition + `mcu/stm32f405.toml` + `boardlint` | **done** (MCU table not verified) | `oxi-board` schema (`no_std` value types + `std` parsing/lint), ADR-0008 levels 1-2, timer/DMA constraint search, `boards/ornek-f405.toml`, `boardlint` CI gate; 23 tests |
| A9 | Driver manifest + `build.rs` enum generator | **done** (no real driver yet) | `oxi-drivers`: `Imu` trait, `manifest.toml` → `ImuDevice` enum + `create()` + match blocks, `tier0`/`tier1` filter, bus transaction trace player (`TraceSpi`), mock IMU; 14 tests; in the `nostd` gate |
| A10 | CI gates | **partial** | `tools/ci/kapilar.sh` + GitHub Actions: format, clippy, test, no_std, dependency direction, licence, banned patterns, F405 size; the scenario and boardlint gates were added with A7/A8. The golden log gate comes when the first real flight logs exist |
| A11 | `core-math` + InEKF (on the host, SITL-verified) | **done** | `core-math` (Mat, SO(3), SE₂(3), 22 tests); `core-estimator`: right-invariant EKF on SE₂(3) + gyro/accel bias, GNSS/baro/mag fusion, divergence detection (12 tests); wired into `step()`; 5 tests against true state in SITL, replay bit-exact with no tolerance |

**Phase 0 gate:** empty firmware that builds on the F405 ✔, measured baseline
budget ✔, working size budget gate ✔ (A10; the threshold is the physical limit
for now), InEKF verified in SITL ✔ (A11), first linted board definition ✔ (A8;
the MCU table is not yet verified against ST documents).

## Phase 1 - First flight

Items that need hardware (STM32F4 port, drivers, flight) wait for the project
owner's bench; what can be done in SITL comes first.

| # | Package | Status | Output |
|---|---|---|---|
| F1 | Stabilize: vehicle + allocation + INDI + arm/RC failsafe (SITL) | **done** | `core-vehicle` (QuadX, motor model, safe state), `core-allocation` (prioritised saturation), `core-control` (attitude P + INDI + vertical-speed PI), arming conditions, controlled landing on RC loss + automatic disarm; 4 flight tests against true state in SITL; log schema v2 |
| F2 | AltHold + common landing detection + automatic disarm | **done** | AltHold (stick centred holds altitude, 2.5/1.5 m/s speed outside), landing detection shared by Stabilize/AltHold/failsafe, moment cut on the ground, disarm after 5 s at idle; 3 new SITL tests |
| F3 | External simulator bridge (`oxi-simlink`) + JSBSim | **done** (Gazebo pending) | Lockstep UDP protocol (Apache), `sim-runner --external` + built-in AltHold profile, reference adapter (CI), JSBSim quad model + Python adapter; full profile flown in JSBSim, log replay tolerance 0; `jsbsim` CI gate |
| F4 | Model error and gust robustness (SITL) | **done** | Seeded Gauss-Markov gust (`SimConfig.gust`) and per-motor thrust multiplier (`QuadParams.thrust_scale`) in the sim; tests with a faulty vehicle, hard gust, weak motor and RC loss; the core knows the nominal vehicle |
| F5 | PositionHold + failsafe landing on the spot | **done** | Position P → horizontal-speed PI → acceleration → tilt cascade, 5 m/s speed with the stick, fall back to AltHold on GNSS loss, land in place on RC loss; 4 SITL tests; JSBSim profile moved to PositionHold |
| F6 | Attitude without GNSS: pseudo-measurements when there is no aiding measurement | **done** | Zero velocity (ZUPT) when still on the ground, loose fixed position in flight; horizontal flags depend only on real GNSS; arming + AltHold flight without GNSS; 2 SITL tests |
| F7 | Behaviour parity with PX4: failsafe chain and loss transitions | **done** (SITL) | On RC loss 5 s Hold (mode restored if RC returns) → Land → Descend; on position loss Altitude/Stabilized, on height loss Stabilized; 3 SITL tests. The two items left open here were done later: drag fusion in F8, Return in F10 |
| F8 | Multicopter drag fusion (velocity information without GNSS) | **done** | Horizontal specific force = -k·(Rᵀv)ₓᵧ + b_a; numerical Jacobian (tested against the analytic one); tilt error after a long GNSS loss 8.4° → 0.26°; 2 SITL tests |
| F9 | Magnetometer recovery + gyro saturation (x-io Fusion ideas) | **done** | Yaw reset + `HeadingReset` event after 5 s of continuous magnetometer rejection; attitude uncertainty is inflated when the gyro is saturated; 2 unit tests; log schema v4 |
| F10 | Return (RTL) + Return in the RC-loss chain | **done** | Home position (at arming, or first valid position on the ground), climb → return home → wait → descend → disarm; on RC loss Hold → Return → (if not possible) Land/Descend; on position loss during the return, descend in place; 4 new SITL tests |
| F11 | MAVLink 2 layer + SITL ground station link | **done** | `oxi-mavlink` (Apache, no_std): frame, CRC, parser with recovery, 7 messages; QGC/GCS link with `sim-runner --mavlink` (arm, mode, joystick, telemetry); 11 tests. Not tried with a real QGC |
| F12 | Drivers: ICM-42688-P, DPS310, BMP280, UBX, CRSF, SBUS, DShot | **done** (4 of 7 run on hardware) | Four manifest families (imu, baro, gnss, rc) generated by build.rs; trace player gained I2C and delay steps; boardlint checks sensor types and UART functions against the manifest; 55 driver tests + 1 boardlint test. The firmware now runs ICM-42688-P (F15b), DShot (F15c), DPS310 (F15f) and CRSF (F15k) on the GEPRC F405; BMP280 is selectable from the board image but not tried on hardware; UBX and SBUS have no firmware task yet (a port set to them is reported as `-`, no task) |
| F13 | Compliance v1: geofence that prevents breaches + Remote ID gate | **done** (SITL) | `core-compliance`: cylinder around home (zone 0 radius, zone 1 ceiling), buffer zone, speed/climb limits in AltHold/PositionHold/Return, forced Return (else Land) on breach with manual modes refused while outside, Remote ID Pending/Broadcasting/Failed gating arming; log schema v5; 13 unit + 4 SITL tests |
| F14a | Parameter table + MAVLink parameter protocol | **done** (SITL) | `oxi-params` (typed table, range/type/armed checks, CRC-checked storage image); 13 autopilot parameters (tilt, speeds, Return, failsafe, RC timeout) replacing constants; changes go through `Inputs::params` (logged); log schema v6 carries start-up values; PARAM_REQUEST_LIST/READ, PARAM_SET, PARAM_VALUE in `oxi-mavlink` and the SITL bridge; 10 + 3 unit, 5 SITL/bridge tests |
| F14b | Mission upload (MISSION_*) + Mission mode | **done** (SITL) | `core-mission` (atomic, validated store of up to 64 items: Takeoff, Waypoint, Land, Return); Mission mode in the core (PX4 rules: take-off first on the ground, RC loss -> failsafe, position loss -> land, hold at the end); shared global->local projection (`core_types::geo`); log schema v7; MAVLink upload/download/clear, MISSION_START, MISSION_CURRENT; 4 unit, 4 SITL, 3 bridge tests |
| B1 | Bench: real GEPRC F405 board (Betaflight) feeding the host core over MSP | **in progress** | Board identified (STM32F405, ICM-42688-P, DPS310, 16 MB flash, MAX7456); Betaflight config backed up to `Desktop/betaflight-yedek`; `boards/geprc-f405-hd.toml` passes boardlint; `tools/msp-bench` runs the estimator on the board's sensors over MSP (~46 Hz; Betaflight 2025 sends raw counts: 2048 per g, 16.4 per deg/s). Hand tilt: roll and pitch agree with Betaflight within 0.5 deg at rest (28.1 vs 28.0, 30.5 vs 30.5); logs replay bit-exact. Open: on-board probe of each pin, then F15 |
| F15a | Board image (ADR-0008 runtime board definition) | **done** | `oxi_board::image`: the host turns a linted board TOML into a CRC-checked binary image carrying every pin's alternate function and each motor's timer, channel and DMA slot from the boardlint solver; `no_std` decoder for the firmware; `boardlint --image-dir` writes one per board (CI builds them every PR). GEPRC image 173 B |
| F15b | Firmware on Embassy: boot reads the board image, IMU + 1 kHz loop + USB MAVLink, motors off | **done, flashed on GEPRC F405** | Boots from the board image (8 MHz crystal confirmed by USB working), ICM-42688-P created from the manifest and WHO_AM_I-checked, TIM6 1 kHz `step()` without async, USB CDC MAVLink (heartbeat, attitude 25 Hz, STATUSTEXT boot status + loop timing), reboot-to-DFU over MAVLink works. Measured step: 632 us typical, 869 us worst, 0 overruns (control crates at opt-level 3). Baro I2C and parameter storage, open at the time, were done in F15f and F15g |
| F15c | DShot600 to the ESCs | **done, on the bench** (2026-11-13) | CPU-timed DShot600 on the board image's motor pins from the control interrupt (~27 us per frame); `esc_frames` (host-tested): throttle only while armed, else stop; ESC beep on `COMMAND_LONG` 31010; worst step ~750 us, 0 overruns |
| F15d | Watchdog and reset cause | **done, on GEPRC F405** (2026-11-13) | IWDG 50 ms nominal, fed after every completed step; reset cause from RCC_CSR into the core and the log header (schema 8); arming refused after a watchdog or brown-out reset (`UnexpectedReset`); simulated in `sim-runner` (`Sim::hang_core`). Open: in-air restart policy |
| F15e | Estimator rate split (ADR-0012) | **done** | State and control at 1 kHz, covariance every 4th sample; typical step 405 → 181 us on the F405 |
| F15f | Barometer over I2C | **done, on GEPRC F405** (2026-11-13) | Register-level F4 I2C master (400 kHz, bounded waits), DPS310/BMP280 drivers, DPS310 read at 32 Hz in an I/O task and handed to the loop through a `Topic`; 99.4 kPa, 0 errors. Open (owner-level): the DPS310's low temperature reading on this chip |
| F15g | Parameters on the board | **done, on GEPRC F405** (2026-11-13) | MAVLink parameter protocol as in SITL; storage in flash sector 10, saved across a reset (`MAV_CMD_PREFLIGHT_STORAGE`, refused while armed) because a sector erase stalls code fetch |
| F15h | Firmware integrity stamp and boot CRC | **done, on GEPRC F405** (2026-11-13) | `oxi_board::fwstamp` + `fwstamp <bin>` after objcopy; the board checks its flash at boot (~20 ms); mismatch → CRITICAL STATUSTEXT and heartbeat; unstamped development flash reported as such |
| F15i | Worst-case step | **done, on GEPRC F405** | A fusion never forces a prediction and never shares a step with one; worst step 837 → 697 us with baro, 800 → 584 us without |
| F15j | Bench profile (owner's choices) | **done, on GEPRC F405** (2026-11-13) | `BENCH_PROFILE` (disarmed, next boot): regulated geofence, Remote ID not required, motors limited to 30 % (scaled since 2026-11-16, see the last row), disarm after 60 s armed, WARNING STATUSTEXT; log schema 9 |
| F15k | RC link: register-level USART with circular DMA, CRSF | **done, on GEPRC F405** (2026-11-14) | CRSF on USART2 at 420 kbaud by circular DMA (an interrupt receiver lost bytes); device ping/info answered by the ExpressLRS 4.0.0 receiver, 0 bad frames; RC link telemetry (`RC_CHANNELS`) to the ground station. Channels into the core: ADR-0015 row |
| F15l | VTX over SmartAudio | **done, on GEPRC F405** (2026-11-14) | USART1 one-wire half-duplex, 4800 baud, 2 stop bits, pull-down, DMA receive; lowest listed power at boot (29 → 14 dBm, confirmed by the VTX's LEDs) |
| F15m | VTX power parameters | **done, on GEPRC F405** (2026-11-14) | `VTX_POWER` (mW, rounded down to a VTX level) and `VTX_LOW_DISARM`; live change 14 → 23 → 14 dBm verified |
| F15n | On-board flight log (ADR-0013) | **done, on GEPRC F405** (2026-11-14) | Lossless `BLOCK` frames (schema 10), writer policy `oxi_log::store` over the HAL `Storage`, W25Q driver on SPI2, writer in thread mode, I/O tasks on an interrupt executor; ~40 KB/s, 0 drops. Open: download over MAVLink, `logdec` |
| ADR-0014 | Serial port roles | **done, on GEPRC F405** (2026-11-14) | Board file states each UART's pins and inversion; `oxi_board::ports::check` is the one rule; `SERn_FUNC` is a role, receiver protocol in `RC_PROTO`, capability `SERn_ALLOW` (read-only); board image v2; refused choices reported at boot |
| Review 11-14 | Pre-flight review of firmware, platform, core, drivers | **done** (fixes) | Armed refusals for DFU and the watchdog test, heartbeat with armed flag and mode, position modes need a heading, failsafe without height, panic stops the loop. Still open as the review listed them (not re-checked since): mission waypoint skipped after an RC hold, home in the old frame after an estimator reset, unsynchronised IMU and loop clocks, telemetry rates by loop count, `Uart::write` timeout at 4800 baud, two devices on one SPI bus not refused by boardlint |
| Vehicle model | No vehicle questions: learned thrust gain | **done** (SITL) | `VEH_MASS`/`VEH_ARM`/`VEH_THRUST_MAX` removed; thrust gain learned in flight (`learn_thrust_gain`), touchdown detection survives a thrust ramp (`update_landed`); thrust-to-weight 1.6-6.5, 0.25-4 kg hold height within 0.1 m. Open: gain not stored across boots |
| ADR-0015 | Motor outputs, motor test, RC arm and modes | **done, on GEPRC F405** (2026-11-14) | `OUTn_FUNC`, `MOT_REV`, `MAV_CMD_DO_MOTOR_TEST`, `RC_MAP_*`, `RC_ARM_CH`, `RC_MODE_CH` + `RC_MODE1..6`; arm refusals and mode changes as STATUSTEXT; armed with RC on the bench: loop max 845 us, 0 overruns. `MOT_REV` not verified on hardware |
| LOG_MODE | Log encoding out of the control interrupt (ADR-0013 amendment) | **done, on GEPRC F405** (2026-11-15) | `LOG_MODE` normal (default, PX4-like rates) or replay (every input); log feed 331 → 20 us, ~13 KB/s |
| ADR-0016 | One firmware for every multirotor frame | **done** (SITL) | `FRAME_TYPE` quad X/+, hexa X/+, octo X/+; least-squares allocation; `OUTn_FUNC` defaults per frame; log schema 11. Frames other than quad X not flown on hardware; tricopter, coaxial and other vehicle classes not done |
| Audit 11-15 | Code against plan and book | **done** (fixes) | GCS arm/disarm/mode on the board (`COMMANDS`), parameter store 1024 → 2048 B with a build-time check, arm-switch disarm only on the ground, RC channel clash refuses arming, `VTX_BAND`/`VTX_CHANNEL`. Not verified on hardware: RC-loss failsafe while armed, VTX channel change |
| ADR-0017 | PX4-style switches, VTX for any transmitter, all UARTs, status LED | **done** (host-tested; flashed on GEPRC F405, 2026-11-16) | `RC_RTL_CH`, `RC_KILL_CH`; SmartAudio 1/2/2.1 and Tramp (`VTX_PROTO`, `VTX_LEVEL`, `VTX_FREQ`, `VTX_PIT`); UART4/5 driven; `[board] led`, board image v3. Tramp, SmartAudio 1/2, frequency, pit, Return and Kill switches host-tested only |
| IMU frame | IMU axes to FRD, level check for arming, Manual mode | **done, on GEPRC F405** (2026-11-16) | Chip z-up frame turned into FRD (`platform_embassy::board::rotate`); `NotLevel` arm refusal; bench limit scales into idle..30 %; `SERVO_OUTPUT_RAW`; Manual (rate) mode with `ACRO_RATE`, `ACRO_YAW_RATE`, `ACRO_EXPO`, `ACRO_EXPO_Y`. Every earlier board test ran on an upside-down estimate |
| Audit 2 | Cross-cutting audit of core, firmware and docs | **done** (host and SITL only; not flashed, 2026-11-16) | Platform faults block arming (`PlatformFault`, log schema 12), ground-station disarm refused in the air unless forced (`NotLanded`, param2 21196), manual-throttle landing rule, Betaflight `cw*` rotation names, exact MAVLink values, log off on a shared IMU bus, SmartAudio 2.1 power list. Nothing of it verified on the board yet |
| E14 (ADR-0018) | ESC link: one-wire bootloader link and ESC identification, read-only | **done, verified on the board** (2026-11-17, four Bluejay 0.19 ESCs; see E14 notes) | `oxi-esc` (Apache-2.0: CRC-16/ARC, requests without erase/write, sans-I/O client, identification, simulated bootloader, 22 tests); `platform_embassy::onewire` (TIM7 software UART at 96 kHz, priority 0); firmware `escid.rs` (`COMMAND_LONG` 31011, interlocks, pin handover in the control interrupt, one STATUSTEXT per ESC, status slot 15); `Inputs::motor_outputs_held` and `OutputsHeld` (wire code 22), log schema 13. Not verified: BLHeli_S and AM32 on real ESCs, a cable pulled by hand during a session |
| B9 | Load rule: 1 s average step load refuses arming at 80 % | **done, average measured on the board** (2026-11-17; the refusal itself is host-tested only, see B9 notes) | `oxi_board::load::LoadWindow`, `Inputs::system_overloaded`, `RejectReason::SystemOverloaded` (wire code 23), log schema 14, status slot 16 |
| E17 (ADR-0019) | Control allocation from an effectiveness matrix: pseudo-inverse at boot, sequential desaturation, `ALLOC_AIRMODE` | **done, on GEPRC F405** (2026-11-17; step time, roll, pitch and yaw response measured props-off, roll direction confirmed by eye, rear-motor order not checked, see E17 notes) | `core_vehicle::Effectiveness`, `core_allocation::Mixer` / `allocate_multirotor`, old mixer kept as test oracle; equal to the old mixer in the default airmode within 6e-6 N |
| B3 | Log download over MAVLink and decoding: `logdec`, `logget` | **Open: host side done and tested end to end; download seen on the GEPRC over USB** (2026-11-17, again 2026-11-18: 208884 B in 1.2 s, 3.0 MB in 17.7 s, 0 dropped; see B3 notes and the bench notes). Open: QGroundControl's log page, `replay` of a downloaded `LOG_MODE` 2 log | `oxi_log::download` (catalog and server, ids and sizes fixed per session), `LOG_REQUEST_LIST`/`LOG_ENTRY`/`LOG_REQUEST_DATA`/`LOG_DATA`/`LOG_REQUEST_END` in `oxi-mavlink`, firmware writer serves them while disarmed (log paused, current flight frozen), `logget` (Apache-2.0) with retries, `logdec` (GPL) CSV / `--summary` / `--gyro-spectrum`. No `LOG_ERASE` |
| E18 | Yaw as a rate in Stabilize and AltHold: `STAB_YAW_HOLD` (default 0, Betaflight angle mode; 1 holds the heading as before) | **Open: host side written, not yet on the board** (2026-11-17; see E18 notes) | `AttitudeController::update_yaw_rate`, `Autopilot::yaw_rate_only`; 66 parameters; firmware: plain reboot (`PREFLIGHT_REBOOT_SHUTDOWN` param1 1) |
| E19 (ADR-0020) | INDI effectiveness per airframe: vehicle model from `VEH_PROP_IN`, rotor-acceleration yaw term (`INDI_YAW_G2`); simulation with rotor reaction, output delay, a 5-inch and a props-off bench plant | **Superseded by ADR-0030 (2026-11-19): INDI, the vehicle model and `VEH_PROP_IN` / `INDI_YAW_G2` are removed.** Was: host side done, simulation only (2026-11-17; see E19 notes) | `MultirotorParams::for_prop` / `quad_x_5inch` / `rotor_momentum_nms`, `AttitudeController::set_yaw_g2`, `params::vehicle`; 68 parameters; `sim_vehicles` rotor reaction, `SimConfig::controller_prop_in`, `sim/runner/src/tests_airframe.rs` |
| D1 | GNSS on the board: u-blox UBX task on the port with the GPS role | **Open: host side done and tested, board side build-checked only** (2026-11-18; see D1 notes) | `ubx::Driver` (NMEA-tolerant, oversize lengths rejected, `ACK`/`MON-VER`), `ubx::Setup` (baud search 9600..460800, move to 115200, `CFG-VALSET` or legacy configuration, 10/5/1 Hz fallback, restart after 3 s silence), firmware `gnss.rs` → `Inputs::gnss`, `GPS_RAW_INT` in `oxi-mavlink`, status slot 18; 24 UBX tests with a simulated receiver of each generation |
| D2 | Compass driver and task: QMC5883L and IST8310 on the image's `mag0` bus | **Open: host side done and tested, board side build-checked only** (2026-11-18; see D2 notes) | `mag` driver family (trait `Mag`, `MagDevice`), `mag::probe` (board's chip first, then every compass driver), firmware `mag.rs` (probe once a second, 50 Hz, `MAG_ROT`) → `Inputs::mag`, status slot 19; GEPRC board file: `[bus.i2c1]` PB8/PB9 and `[sensor.mag0]`; 70 parameters; estimator tests for a disturbed and a non-finite compass |
| D3 | Compass calibration, core and MAVLink side: rotate-the-vehicle hard iron and diagonal soft iron | **Open: host side done and tested, not on the board** (2026-11-18; see D3 notes) | `core_autopilot::mag_cal` (octant coverage, axis-aligned ellipsoid least squares, fit and range checks), `Command::CalibrateMag` (`PREFLIGHT_CALIBRATION` param2 1, board and SITL), `Event::MagCalProgress` / `MagCalibration` (log tags 27, 28, command 11; schema 18 at the merge with the battery branch, which took 23..26; on its own branch: tags 23, 24, schema version unchanged, as for the accelerometer calibration), `MAG_OFF_*`, `MAG_SCALE_*` (76 parameters), `Estimator::set_mag_cal`, STATUSTEXT contract in the book |
| E20 (ADR-0021) | Gyro filter chain, stage 1: the main low-pass cutoff is the parameter `GYRO_LPF_HZ` (default 60 Hz, was a fixed 30 Hz), same filter on INDI's torque branch | **Partly superseded by ADR-0030 (2026-11-19):** the cut-off stays; INDI's torque branch is gone, the D term has `GYRO_DLPF_HZ`. Was: host side done, simulation only (2026-11-18; see E20 notes) | `AttitudeGains::filter_hz` from `params::GYRO_LPF_HZ` in `Autopilot::new`; 69 parameters; `SimConfig::gyro_lpf_hz`, sweep in `airframe_table` |
| B5 (ADR-0022) | Learned thrust gain kept across a restart: `THR_GAIN`, written by the core at disarm, saved by the board | **Amended by ADR-0030 (2026-11-19): what is stored is the hover thrust (`THR_HOVER`, `THR_HOVER_SAVE`, `HoverThrustLearned`).** Was: host side done (core + SITL), board side build-checked only (2026-11-18; see B5 notes) | `Autopilot::store_thrust_gain`, `Event::ThrustGainLearned` (wire tag 23), log schema 15; firmware `params::gain_save_task` (automatic save across a reset 8 s after disarm when the gain moved 2 % or more); 70 parameters; `SimConfig::params` |
| Battery (roadmap B1 code, B2; ADR-0023) | Battery voltage in `Inputs`, the log and the simulator; cell count, warning and critical levels, arming refusal, critical landing; `SYS_STATUS`; ADC read on the board | **Open: host side done (core, SITL, scenarios); on the GEPRC seen: no battery on USB power, and a 6S pack read 22.26 V against 22.65 V on the meter** (2026-11-18, second bench run). The cell-count fix of that run is not yet seen with a battery; warning and critical levels on a real discharge not verified (see Battery notes). Not to be confused with the MSP bench row B1 above | `core_autopilot::battery`, `BatterySample`, `Inputs::battery` (log schema 16, `BLOCK` bit 13), events `BatteryDetected`/`BatteryWarning`/`BatteryCritical` (tags 24..26), `RejectReason::BatteryLow` (24); 75 parameters (`BAT_CELLS`, `BAT_WARN_V`, `BAT_CRIT_V`, `BAT_CRIT_ACT`, `BAT_V_SCALE`); `sim_vehicles::battery`, `scenarios/battery/`; `oxi_mavlink::SysStatus`; board `[adc]`, image v4, `platform_embassy::adc`, firmware `battery.rs` |
| B8 | Arming checks review: every refusal has a test, a STATUSTEXT and a row in the book's arming table | **done** (host; the board-only refusal is build-checked, 2026-11-18; see B8 notes) | arming table in `subsystems/modes-and-failsafe.md`; `RejectReason::ArmSwitchHigh` (wire 25, log schema 17) for the silent arm-switch-high-at-start case; `arm refused: already armed`; board STATUSTEXT for a malformed `COMPONENT_ARM_DISARM`; three new tests |
| B7a | Vehicle side of OxiDeck's pre-flight card: `SYS_STATUS` sensor, `AHRS` and `PREARM_CHECK` bits, `prearm: <reason>`, the reset cause in every boot line | **Open: host side done; boot line with reset cause, firmware CRC, `prearm:` line, `SYS_STATUS` bits and OxiDeck's card seen on the GEPRC** (2026-11-18, first and second bench run); nothing on the Crazyflie board (see B7a notes) | `Autopilot::arm_refusal` (the arm check itself, read-only), `SysStatus::with_sensor` / `with_load_percent`, firmware `sys_status`, per-task `health()`, `notices::prearm_text` |
| B11 (ADR-0025) | Bidirectional DShot, driver part: inverted frames, ESC eRPM reply captured by DMA and decoded outside the control interrupt, `Inputs::esc_rpm` (log schema 20), status slot, `ESC_STATUS`, arming refused with `MOT_BIDIR` 1 until every ESC answered | **Open: code only, host-tested; firmware builds for both boards. A build with it was flashed on the GEPRC with `MOT_BIDIR` 0 and runs as the plain path (load 25 %, worst step 489 us); nothing bidirectional (`MOT_BIDIR` 1) tried, it needs a battery** (2026-11-18; see B11 notes and the second bench run) | `oxi_drivers::esc::bdshot` (decode, 13 tests), `platform_embassy::bdshot` (capture), `firmware/src/bdshot.rs` (decoder task, status line, `ESC_STATUS`), boardlint capture solve and image record `TAG_BDSHOT_CAPTURE`, `MOT_BIDIR`, `MOT_POLES` (87 parameters), `RejectReason::NoEscRpm` (wire 26), `logdec` `esc_rpm.csv`. Using the speed in INDI (gone since ADR-0030) and an RPM filter are later steps |
| C4/C8 tools | Judging a flight from its log: `logdec --steps`, `--vibration` (with a `GYRO_LPF_HZ` recommendation), `--oscillation`, `--motors`, `--analyse` | **Open: host side done, proven on SITL logs and synthetic signals; no real flight log yet** (2026-11-18; see C4/C8 tools notes) | `tools/logdec/src/analysis/` (steps, vibration, oscillation, motors), `logdec::thin::thin_to_normal` (a replay log as `LOG_MODE` 1 would have it), CSVs `steps.csv`, `step_traces.csv`, `spectrum.csv`, `oscillation.csv`, `motors.csv`; example `sitl_flight`; the two proposed log changes made in schema 19 (see the log additions notes) |
| E21 (ADR-0027) | Analog OSD: MAX7456 driver, `oxi-osd` (settings table, glyphs, layout), `[osd]` board record (`TAG_OSD`), OSD task on the I/O executor, settings as MAVLink component 157 in their own flash record | **Open: chip answers on the board, step cost unchanged; picture and save not verified** (2026-11-18; see E21 notes) | `oxi_drivers::osd::max7456`, `oxi_osd::{settings, screen, render}`, firmware `osd.rs`, `param_flash::OSD_BASE`, ADR-0027, book page *Analog OSD* |

| CF0 (ADR-0024) | Crazyflie as the first-flight vehicle: feasibility study for the brushed 2.1+ (primary) and the 2.1 Brushless; BMI088, BMP388 drivers and the `oxi-crtp` syslink/CRTP crate | **done, host side only** (2026-11-18; see CF0 notes); nothing wired into the firmware, nothing on hardware | ADR-0024 (pin maps from Bitcraze schematics, bootloader and DFU, link over Crazyradio and BLE, gap table with additive/restructuring per change, no-stick take-off, staged plan CF0..CF11, decisions D1..D8); roadmap track CF; `imu::bmi088` (I2C with gyro address search, SPI with dummy byte) and `baro::bmp388` (BMP388/BMP390) in the manifest at tier 0; `oxi-crtp` (Apache-2.0: syslink parser/encoder, CRTP packet, commander setpoint, thrust lock, battery and RSSI); trace player `@addr` and `N` lines; 39 new tests |
| CF2, CF3, CF5 (ADR-0024) | Crazyflie as data: board schema additions, `boards/crazyflie-2-1.toml`, firmware build at the board's `app_offset` (0x08004000), brushed PWM motor output | **Open: host side done and tested, firmware builds for both boards; nothing flashed, nothing on a vehicle** (2026-11-18; see CF2/CF3/CF5 notes) | schema: `brushed` + `pwm_hz`, UART `syslink` + `flow`/`flow_pull_up`/`baud`, `[board] app_offset`/`loop_hz`, `[led.*]`; image records (version 4, GEPRC image byte-identical); `UartFunction::Syslink` (7), `Role::Syslink` (5); MCU table: TIM2/TIM4/I2C3/I2C1 functions on the Crazyflie pins; firmware `build.rs` with `OXI_BOARD`, `link/memory.x`, VTOR, image fit check; `oxi_drivers::esc::brushed`, `platform_embassy::pwm`, `motors.rs` driver by protocol, panic stops PWM; 22 new tests |
| CF4 (ADR-0024) | Syslink task, MAVLink over CRTP (D4), virtual sticks (D2), I2C IMU and barometer | **Open: host side done and tested, firmware builds for both boards; nothing flashed, nothing on a vehicle** (2026-11-18; see CF4 notes) | `oxi_crtp::link::Session` (flow control, autoupdate, `RADIO_READY`, one downlink per uplink, shutdown ack, link alive, battery rate, RSSI), `oxi_crtp::tunnel` (port 10 ch 0, 18-byte pieces, `TxQueue`), `oxi_mavlink::ManualControl::sticks`; firmware `syslink.rs`, `Transport` (USB / radio) in `main.rs`, `rc::virtual_sticks`, I2C arm in `setup_imu`, `platform_embassy::i2c::share_with_interrupt`, `gpio::Pin::input`/`is_high`; 18 new tests |
| CF4 loop rate, CF6 (ADR-0024) | The loop at the board file's `loop_hz` (500 or 1000 Hz), the nano vehicle class (D3), the nano SITL plant and its take-off, hover, landing and link-loss tests at 500 Hz; charging/USB power refuses arming | **Open: host and simulation only; firmware builds for both boards; nothing flashed, nothing on a vehicle** (2026-11-18; see CF6 notes) | `oxi_board::load::{loop_rate, SUPPORTED_LOOP_HZ, steps_in_ms, LoadWindow::for_rate}`, boardlint warning for an unsupported rate; firmware TIM6 reload, `Config::loop_rate_hz`, log header, load window, yaw-oscillation second, table publication, log divisors (`Every`), DShot beep and direction period from the rate; `MultirotorParams::quad_x_nano` and the nano branch of `for_prop` / `rotor_momentum_nms`, `VEH_PROP_IN` down to 1; `sim_vehicles::QuadParams::quad_nano`; `sim/runner/src/tests_nano.rs`; `syslink::power_hold` into `motor_outputs_held`; 13 new tests; GEPRC, Crazyflie and example board images byte-identical, SITL log and scenarios identical to 03f15b3 |
| CF fixes (ADR-0024, B7a) | Seven open issues from B7a, CF4, CF6 and the log additions: `SYS_STATUS` no longer replaces a `GPS_RAW_INT`; the height on USB and the radio; `SET_MODE` on the board; brushed battery compensation; one RC logging rule; SITL pre-arm report; stale battery/drivers pages | **Open: host side done and tested, firmware builds for both boards; nothing on a board** (2026-11-18; see CF fixes notes) | `oxi_report` (new GPL crate: `sys_status`, `reason_text`, `prearm_text`, `boot_text`, `local_position`), `oxi_mavlink::LocalPositionNed`, `CommandLong::from_set_mode`, `oxi_drivers::esc::brushed::{battery_factor, compensate}`, `oxi_log::pace::{log_rc, RcChange}`; firmware frame slots 6 and 7, `height_message`; `sim-runner` report, `LOCAL_POSITION_NED`, SET_MODE through `DO_SET_MODE`; 23 new tests |
| Bench 2026-11-18, first run | Merged main on the GEPRC F405, USB power only, no battery, no RC, no propellers | **done, seen on the board** (see "Bench notes (2026-11-18)") | Boot line and reset cause, `firmware crc ok`, pre-arm report, stream rates, 89 parameters listed (83 + 6 `SERn_ALLOW`; the table has 87 since), parameter save, log pacing stop after 5 minutes, log download, OxiDeck's pre-flight card; found and fixed: a battery read as present on USB power. Not verified there: anything needing a battery, GNSS or a compass |
| Bench 2026-11-18, second run | 6S pack, RC on, propellers off, armed | **done, seen on the board** (see "Bench notes (2026-11-18, second run)") | RC and arming, mode changes, load 39 % / worst step 602 us, 3.0 MB log, RC logged on a change, voltage 22.26 V against 22.65 V; found and fixed: cells counted wrong (2S on a 6S pack), events missing from the normal-mode log; `BAT_DET_V` and `MOT_IDLE` added (`MOT_IDLE` set to 0.055 on this board). Fixes not yet seen with a battery; bidirectional build flashed with `MOT_BIDIR` 0 (see the B11 row) |
| CF6 commanded take-off (ADR-0024 D2 B, 2026-11-19) | Flight from the ground station without RC: `RC_NEED` 0 (the ground station's heartbeat supervises), `Command::Takeoff` / `NAV_TAKEOFF` into AltHold, `TKO_ALT_MAX` | **Open: host and simulation only; firmware builds for both boards; nothing flashed, nothing on a vehicle** (see "Commanded take-off notes") | `Inputs::gcs_heartbeat`, `Event::GroundStationLost` / `GroundStationRestored`, `RejectReason::NoGroundStation` (schema 22); `Autopilot::takeoff`, `link_lost` / `link_restored`, `height_lost`, sticks from fresh frames only; firmware HEARTBEAT counter, `NAV_TAKEOFF`, take-off ACK; SITL bridge and `Sim::set_gcs_link`; scenario `params`, `command`, `gcs_link_*`, `quad_nano`; `scenarios/gcs/` (3); 16 new tests |
| CF7a log destinations (ADR-0028, 2026-11-19) | Where a board can log is a property of the board file: `[log]` / `[log.dest.<name>]` (flash, usb; internal reserved), `TAG_LOG_DEST` image records, `LOG_DEST` picks one at boot, refused or lowered choices said; the USB stream in LOGGING_DATA; `logget --stream`, `--watch`, `--tlog` | **Open: host side done and tested; firmware builds for both boards; not run on a board** (see "Log destinations notes") | `oxi_board::logdest` (choose, numbering), boardlint `check_log_dests`, `oxi_mavlink::LoggingData` and `logging::{Packer, Unpacker}`, firmware `StreamRing` / `StreamTx` and the stream writer, `MAV_CMD_LOGGING_START`/`STOP`, `logget::stream::{Assembler, tlog_logging_data}`; board files: GEPRC flash + usb, Crazyflie and `ornek-f405` usb; 23 new tests; hotpath on the old baseline (36301 -> 36300 instructions) |
| CF9a thrust hop, tilt cut-off (ADR-0024 6.7, 2026-11-19) | The first flight without a height in the loop: `Command::ThrustHop` (MAVLink 31012) inside Stabilize, open-loop ramp/hold/ramp, level by the rate loop without its increment, ends by itself or on Land, link loss, critical battery, attitude loss; the tilt cut-off for every multirotor; bench cap 30 % to 50 % (owner) | **Open: host and simulation only; firmware builds for both boards; nothing flashed, nothing on a vehicle** (see "Thrust hop notes") | `core_autopilot::hop`, `Autopilot::fly_hop`, `supervise_tilt`, `AttitudeController::update_yaw_rate_direct`, `allocate_multirotor_within`; events `ThrustHopStarted`, `ThrustHopEnded`, `TiltCutoff` (log schema 23); scenarios `scenarios/gcs/thrust_hop*.toml`; book `subsystems/modes-and-failsafe.md#thrust-hop` |
| BC1 (ADR-0031, 2026-11-20) | The bus across cores, P1: `Topic<T, N, L: Lane = Local>`; `Local` is today's critical-section ring moved unchanged, `Topic<T, N>` still means it; `Smp` and `Shm` not started (roadmap track BC holds BC2..BC8) | **Open: host side done; hotpath (167 functions, 37085 instructions, 1165 call sites) and size (flash 310092 B, RAM 98848 B) unchanged without a new baseline; firmware builds for both boards** | `oxi_bus::Lane` (sealed, storage as `Lane::Cell<T, N>`), `oxi_bus::Local`; `crates/bus/src/tests_lane.rs`; book `architecture/timing.md#the-bus-between-tasks` |
| BC2 (ADR-0031, 2026-11-20) | The bus across cores, P2: task placement as build-time tables. `crates/firmware/tasks.toml` (16 I/O and thread tasks, `[control]`, 16 topics), MCU `[[core]]` + `[placement_default]`, optional board `[placement]` (no board file carries one), boardlint placement checks, `build.rs` generating the I/O executor, its `swi` handler and the start lists that replaced the hand-written spawns of `io_main` | **Open: host side done; F405 flash image byte-identical to the tree before (flash 310092 B, RAM 98848 B; hotpath 167 functions, 37085 instructions, 118226 bytes, 1165 call sites, no new baseline); firmware builds for all three boards; nothing flashed.** Deviations (task array, `root`/`started_by`/`executor`, placement hash deferred, board image format unchanged) in ADR-0031 "Amendments" | `oxi_board::placement` (`TaskManifest`, `Placement`, `lint`, `Resolved`), `oxi_board::mcu::CoreDef`, `Level::Placement`; boardlint `--tasks`; firmware `build.rs` (`placement.rs`, `executors.rs`), `start!` arms in `main.rs`; 24 + 4 new tests (`crates/board/src/placement/tests.rs`, `tools/boardlint/tests`, fixture `tests/mcu_dual/dual.toml`); book `architecture/timing.md#which-task-runs-where-adr-0031`, `subsystems/board-image.md#task-placement-placement` |
| BC3 (ADR-0031, 2026-11-20) | The bus across cores, P3: the `Smp` lane in safe Rust (design changed 2026-11-20; the owner left it to the lead, who chose it). `oxi-plain` (`Field`, `Plain`, `WordArray`; Apache-2.0, no_std) and `oxi-plain-derive` (`#[derive(Plain)]`, hand-parsed, no dependencies); `Lane<T>` generic over the message; `smp.rs`: single-writer sequence ring over `AtomicU32` words, 64-bit count in three words, `READ_ATTEMPTS = 4`, an overlapping publish refused and counted; `core-types` feature `plain` derives `Outputs` and its 25 types | **Open: host side done, no user in the firmware.** Bus contract tests pass on `Smp` too; loom gate `loom` (new, also a CI step); stress 4 M messages; F405 unchanged (hotpath 167 functions, 37085 instructions, 118226 bytes, 1165 call sites; flash 310092 B, RAM 98848 B; no new baseline). The field-wise conversion is not a word copy: an `Outputs` `Smp` publish is ~540 instructions against ~40 for `Local` (ADR-0031 "Amendments: the safe cell", 5); the way back is ADR-0031 decision 5 | `crates/plain` (`tests/derive.rs`, 12 tests), `crates/plain-derive`, `crates/bus/src/smp.rs`, `tests_smp.rs` (`tests.rs` again on `Smp`, `Outputs`, two stress runs), `tests_loom.rs` (7 models); `kapilar.sh loom`; book `architecture/timing.md` (lanes), `reference/gates.md` |
| BC3b plain cost (ADR-0031, 2026-11-21) | The safe conversion made cheaper, still `forbid(unsafe_code)`: `Field::put/get` write to a `Sink` and read from a `Source` by word index, so `Smp` stores into and loads from its atomics in place (no stack image, no clearing, no copy loop); small fields packed into shared words (`Field::BITS`: `bool` 1, `u8`/`i8` 8, `u16`/`i16` 16, fieldless enum tags in as few bits as needed; small structs, enums, arrays, tuples, `Option`s within 32 bits are small themselves; `Outputs` image 249 -> 140 words, the type is 144); a fieldless enum with index discriminants is written with `as` and read with one range check and a table load. Firmware feature `plain-bench` (off by default): times `Local`/`Smp` publish/latest for `Vec3` and `Outputs` at boot (DWT, like the estimator bench) and adds four STATUSTEXT lines `plain <vec3|outputs> <local|smp> pub <min>/<median> lat <min>/<median>` (cycles) to the rotation | **Open: static numbers done, cycles on a board pending.** Static instructions, `opt-level = "z"`: `Outputs` `Smp` publish 544 -> 460, latest 1707 -> 1014 (`Local` 40 / 43); `Vec3` 68 / 77 -> 59 / 66 (`Local` 33 / 32); `to_words` 464 -> 377, `from_words` 1742 -> 942. F405 unchanged with the feature off: flash image byte-identical, `hotpath` and `boyut` on the old baseline (167 functions, 37085 instructions, 118226 bytes, 1165 call sites; flash 310092 B, RAM 98848 B); stamped bench binary `target/flash/oxipilot-f405-plainbench.bin`, not flashed | `crates/plain` (`tests/derive.rs`, 18 tests), `crates/plain-derive`, `crates/bus/src/smp.rs`, `crates/firmware/src/plainbench.rs`; ADR-0031 "the safe cell" 7; book `architecture/timing.md` (lanes) |
| BC4 (ADR-0031, 2026-11-21) | The bus across cores, P4: the firmware's topic types generated from the placement. `lint` returns each topic with its lane (`TopicPlan`: `Local` on one core, `Smp` across cores of one image, `Shm` across images); `topics_rs` writes per topic a `Topic` alias and a `Subscriber` alias (`topic::GnssFix`, `topic::GnssFixRx<'a>`) with the manifest's type and depth; `build.rs` writes them as `OUT_DIR/topics.rs` (module `topic`); the 16 statics stay in their modules and name the alias. `plain` is the one mark the lint and the generator read; topic names must be lower snake case; `vtx::Status` is `crate::vtx::Status` (`pub(crate)`) | **Open: host side done; an `Smp` topic is not buildable yet** (no topic is `plain`, `build.rs` still refuses two cores in one image, `Shm` refused until BC6). F405 every topic `Local`, unchanged without a new baseline: hotpath 167 functions, 37085 instructions, 118226 bytes, 1165 call sites; flash 310092 B, RAM 98848 B | `crates/board/src/placement.rs` (`TopicPlan`, `TopicLane`, `topics_rs`), `placement/tests.rs` (7 new: F405 all `Local`, a two-core one-image MCU with `Smp` for plain crossing topics, unmarked crossing rejected, cross-image refused, per-image topics, topic names), `crates/firmware/build.rs`, `tasks.toml`; ADR-0031 "P4 as built"; book `architecture/timing.md` ("Topic types from the placement"), `subsystems/board-image.md` |
| BC5 (ADR-0031, 2026-11-21) | The bus across cores, P5: inventory of the shared state outside the bus. `tasks.toml` `[[shared]]` (`statics`, `writes`, `reads`, `share` = `core`/`image`/`const`, `work`): every one of the 191 non-topic statics of `crates/firmware/src` and `crates/platform-embassy/src` with the tasks (or `control`, `boot`) that write and read it. `lint` rejects a `share = "core"` static touched on two cores and any non-constant static touched on two images (each image has its own copy); `check_manifest` checks the declarations (`image`: one writer or all on the control core; `core` without `work`: pinned by the manifest); `scan_statics` + `check_inventory` (boardlint `--statics`, in the `boardlint` gate) reject a static that is neither a topic nor listed, and a listed static that is gone. No static converted, no firmware source changed | **Done on the host.** 207 statics: (a) 16 topics; (b) 34 single-core, pinned by the manifest; (c) 111 shared within an image as they are; (d) 43 single-core until reworked (the input of BC6-BC8; list in the book, `architecture/timing.md` "Shared state outside the bus": state written by both MAVLink links, `log::RING`/`DL_REQ`/`DL_OUT`/`STREAM`, the four `embassy-sync` statics, the hover-save, ESC-session and motor-test handshakes, `battery::PACK_MV`, `rc::CH`, the I2C interrupt-mask guard); 3 constant. The ADR-0031 two-image example is refused for 15 entries. F405 unchanged without a new baseline: hotpath 167 functions, 37085 instructions, 118226 bytes, 1165 call sites; flash 310092 B, RAM 98848 B. Touch sets read from the code by hand (call graph from each task's entry), not verified by a tool | `crates/firmware/tasks.toml` (`[[shared]]`), `crates/board/src/placement.rs` (`SharedDef`, `SharedClass`, `check_shared`, `scan_statics`, `check_inventory`), `placement/tests.rs` (9 new), `tools/boardlint` (`--statics`; fixtures `tests/mcu_smp`, `placement_boards/smp_hover_save.toml`, `smp_vtx.toml`; 5 new tests, one renamed and split from the two-image test), `tools/ci/kapilar.sh` (`boardlint`); ADR-0031 "P5 as built"; book `architecture/timing.md`, `subsystems/board-image.md`, `guides/add-board.md`, `reference/gates.md` |
| BC6 (ADR-0031, 2026-11-21) | The bus across cores, P6: the `Shm` lane between images. `crates/bus/src/shm.rs`: the `Smp` protocol over a borrowed region of `AtomicU32` words (one-publisher flag and `refused` in the image's view, the region only loaded and stored); `shm::Region::format` / `attach` check an 8-word header (magic, protocol, 64-bit layout hash, words used) and refuse a mismatch with an `ShmError`; `Topic::<T, N, Shm>::attach(&region, offset)` makes a live view, `Topic::new()` a detached one. MCU `[shared]` (`region`, `origin`, `length`, `cacheable`), manifest `words` per cross-image topic; the placement lays the topics out (`ShmPlan`), hashes the manifest (`shm_hash`), lints the fit (un-deferred from BC2) and `[shared]`; `topics_rs` writes the `Shm` aliases and a module `shm` (`LAYOUT`, `ORIGIN`, `LENGTH`, `FORMATS`, offsets, compile-time checks of the protocol constants and each type's word count); `shared_memory_x` writes the memory.x fragment (not linked). `oxi_plain::Field::SCHEMA`, a shape fingerprint from the derive, folded into the hash so a moved field is refused. Owner decisions recorded (2026-11-21): RP2350 deferred, `share = "image"` accepted | **Done on the host.** No `unsafe` added (the fixed-address borrow is BC8's platform layer, signature only). F405 unchanged without a new baseline: hotpath 167 functions, 37085 instructions, 118226 bytes, 1165 call sites; flash 310092 B, RAM 98848 B. loom: 3 new models, under a second together (gate 115 s of tests, about 2 min with the build). Not done: boot order between images, the MPU, the doorbell, embassy's `SharedData` in the region (BC8) | `crates/bus/src/shm.rs`, `tests_shm.rs`, `shm_fixture/` (generated, checked by `oxi-board`), `tests_loom.rs` (3 models), `smp.rs` (`CountRef`), `lib.rs`; `crates/plain` (`schema`, `Field::SCHEMA`), `crates/plain-derive`, `crates/plain/tests/derive.rs`; `crates/board/src/mcu.rs` (`SharedRegion`), `placement.rs` (`ShmPlan`, `shm_hash`, `check_shared_region`, `shm_rs`, `shared_memory_x`), `placement/tests.rs` (9 new, 1 replaced); `tools/boardlint` (`-v` layout, fixture `[shared]`, 1 new test); ADR-0031 "P6 as built" and "Decided by the owner (2026-11-21)"; book `architecture/timing.md`, `subsystems/board-image.md`, `guides/add-board.md`, `reference/gates.md` |
| UG1 (ADR-0032, 2026-11-21) | The unsafe policy and its gate. Owner's decision: `unsafe` is allowed where the language cannot express it or a measurement calls for it, with precautions. Gate `unsafe` (`tools/ci/unsafe.awk`, baseline `tools/ci/unsafe-baseline.txt`): per-file count of lines that use `unsafe` or declare a `static mut`, the list of crate roots with `#![forbid(unsafe_code)]`, and a `SAFETY` note within ten lines above every use. State when accepted: 98 lines in 16 files (`platform-embassy` 77 in 11, firmware 20 in 4, one test fixture), 18 crate roots forbid; no line was missing a note. The two `static mut` (`dfu::REQUEST`, `param_flash::PENDING`) reviewed and kept. No code change: flash, RAM and hotpath unchanged. | done |
| DRV1 common FC drivers (2026-11-21) | Drivers for the chips most flight controllers carry, written from the manufacturers' datasheets; **none tried on hardware**. IMU: MPU-6000, ICM-20602 (shared map `imu::mpu_map`), ICM-20948, ICM-20649 (shared map `imu::icm_bank_map`), all SPI. Barometer: MS5611 (I2C; PROM CRC as identity). Compass: LIS3MDL, HMC5883L, AK09916 (plain I2C), RM3100; the probe tries them in host builds. Manifest `verified` flag (absent = host tests only; set for icm42688p, dps310, crsf, w25q) and a boardlint warning for a board that uses an unverified driver | **Done on the host, not verified on hardware.** Only the MS5611 is in the F405 image (+1320 B flash); the IMUs are tier 1 because a new IMU variant grows the control step (`hotpath` refused the MPU-6000 in tier 0: `TIM6_DAC` 2397 -> 2472 instructions), the compasses because the probe would try their addresses on the existing boards. Flash 311516 B (baseline 310092 B: +1424 B, of which +104 B are the new ids in the generated `MANIFEST_IDS`), RAM 98848 B (unchanged); hotpath 167 functions, 37085 instructions, 1165 call sites (bytes 118226 -> 118230), no new baseline. boardlint now warns on all three existing boards (GEPRC: `qmc5883l`, `ubx`; ornek: `bmp280`; Crazyflie: `bmi088`, `bmp388`). Skipped: BMI270 (Bosch's 8 KB configuration blob is a licence decision), SPL06 (no public datasheet), iBUS (no manufacturer document). Uncertain per driver: book `subsystems/drivers.md` | `crates/drivers/src/imu/{mpu_map,mpu6000,icm20602,icm_bank_map,icm20948,icm20649}.rs`, `baro/ms5611.rs`, `mag/{lis3mdl,hmc5883l,ak09916,rm3100}.rs`, `mag/mod.rs` (probe), `manifest.toml`, `build/gen.rs`; `crates/board/src/{drivers,lint}.rs`; 54 new driver tests, 2 new board tests; book `subsystems/drivers.md`, `guides/add-board.md`; reading log `docs/temiz-oda-politikasi.md` |
| BC7a (ADR-0033, 2026-11-21) | The H7 port, step 1 (ADR-0031 P7): design and data only. Survey of every F405 assumption in `platform-embassy`, `firmware` (src, `build.rs`, `link/memory.x`, `.cargo`), `crates/board` and `tools/*`, grouped by peripheral (shared with addresses as data: GPIO, timers, DMA streams, IWDG, reset flags, USB, DWT; per family: USART v4, I2C v2, SPI v4, ADC v4, H7 flash, clock and direct-SMPS power, caches/MPU, `init_primary`). ADR-0033: one cargo feature per MCU table chooses the embassy chip and the platform family, `build.rs` checks it against the board's MCU; F4 files untouched, H7 files behind `#[path]` in the same modules (F405 symbols and bytes unchanged); a hotpath baseline per MCU; memory plan (stack and step state in DTCM, `.data/.bss` in AXI SRAM, DMA buffers in a non-cacheable D2 section, SRAM4 shared); the Cube's bootloader kept (app at `0x08020000`, board image after the firmware in the same upload, parameters in the FRAM, M4 park stub at `0x08100000`); staged plan BC7b..BC7f to "boots on the Cube, MAVLink over USB, sensors read", then P8. `mcu/stm32h757.toml` (cores, default placement on the M7, `[shared]` SRAM4, the Cube's pins from `stm32-metapac`'s chip metadata, all unverified, no DMA entries) and a partial `boards/cube-orange-plus.toml` (I2C buses, UARTs, ADC, LED, app offset, USB log) | **Done (design, data).** No code changed: the F405 build is the one of main. Left out of the board file because the schema cannot carry them (schema stage S1, BC7b): every SPI bus (the lint asks fixed DMA slots, the H7 has DMAMUX), so both ICM-42688-P; power switches (PE3, PA8), idle chip selects, the MS5611s, AK09916, FRAM, microSD, outputs. Not verified: every table entry (DS12930/RM0399 not opened), the bootloader facts (read in ArduPilot's sources, to be confirmed on the board), the chip's package | `docs/adr/0033-second-mcu-family.md`; `mcu/stm32h757.toml`; `boards/cube-orange-plus.toml`; reading log in `docs/temiz-oda-politikasi.md`; book `contributing/decisions.md`, `contributing/support-levels.md`, `reference/crates.md` |
| BC7b (ADR-0033, 2026-11-21) | Schema S1, host only. MCU table: `family`, `embassy_chip`, `vector_table_align`, `[[memory]]`, `[periph.<name>]` (base, stride/count, RCC enable bit, IP), `[reset]` flag bits, `[dma_mux]` stream pool and `[dma.*] request` numbers, `[power] supplies`, `[mcu] extends` (one family file, `mcu/family/stm32h7.toml`, shared by `mcu/stm32h743.toml` and `mcu/stm32h757.toml`; read by `oxi_board::mcu::load`). Board file: `supply`, `[[power]]` switches, `[bus.spiN] idle_cs`, `[storage.<use>] kind = "fram"`, `[heater]`, `[sensor.*] alternatives` (ADR-0033 question 8: chips tried by WHO_AM_I at the same select). Driver manifest: `other_buses` (MS5611 also SPI). Lint for every field (table checks prefixed with the table's file); the solver hands DMAMUX pool streams to SPI and UART receive (`dmaD.sS.rR`). Board image: a separate `OXS1` block after the base image (`BoardSetup::decode`, no_std), so `BoardImage::decode` and the F405 firmware are unchanged. The owner's bench board turned out to be a **Cube Orange (STM32H743)** (read over USB the same day): `boards/cube-orange.toml` completed (SPI1/2/4, ICM-20602, ICM-20948, ICM-20649, two MS5611 on SPI, power switches PA8/PE3, idle selects, FRAM, heater on the IO co-processor, six AUX outputs, LDO supply); `boards/cube-orange-plus.toml` completed under S1 but no longer the target | **Done (host).** F405 unchanged: the three board images byte-identical (test against `crates/board/tests/golden/`), the F405 firmware `.bin` byte-identical (sha256 `a3b4da0c...` before and after). Open: every new table entry `verified = false` (ST documents not opened; values from stm32-metapac, checked against today's F4 constants); the H743 package; no firmware reads the S1 block yet (BC7c/BC7f); the MS5611 SPI path, AK09916, FRAM and ICM-45686 drivers; DShot on the AUX outputs | `crates/board` (`mcu.rs`, `board.rs`, `lint.rs`, `image.rs`, `drivers.rs`), `tools/boardlint`, `crates/drivers/build/gen.rs` + `manifest.toml`; `mcu/family/stm32h7.toml`, `mcu/stm32h743.toml`, `mcu/stm32h757.toml`, `mcu/stm32f405.toml`; `boards/cube-orange.toml`, `boards/cube-orange-plus.toml`; ADR-0033 note and BC7b notes; reading log; book `guides/add-board.md`, `getting-started/board.md`, `subsystems/board-image.md`, `contributing/support-levels.md`, `reference/glossary.md` |
| HL1 hop landing (2026-11-21) | After three tip-overs of three at 70 % on the Crazyflie (study branch `fix/hop-rampdown-study`), the hop's end and ground handling compared with PX4, ArduPilot, Betaflight and INAV and the agreeing parts applied. (1) A hop that left the ground (level at 90 % of hover) ends through **Land** when the attitude and a vertical estimate are valid (descent at `FS_DESCENT_VEL`, touchdown confirm and thrust ramp, idle with no torque and the rate integrator cleared, disarm); without a vertical estimate the hop's ramp down from the thrust that sinks at 0.3 m/s² (PX4's `FlightTaskDescend` without a vertical speed), hover to idle in at least 5 s; a hop still on the ground ramps down as before. (2) The rate integrator is cleared at the start and held at zero until the 90 % level (ArduPilot's take-off resets its rate I terms while still landed; PX4 only freezes at idle + 0.01 in Stabilize). (3) Gyro clipping: `ImuSample::gyro_clipped`, set by every 16-bit IMU driver from the raw count at 99.9 % of full scale (PX4's margin and per-sample flag); the estimator's saturation path takes it; `EstimatorConfig::gyro_range_rps` and the study's 2000 °/s constant gone; the core's plausibility bound is ±4000 °/s (`GYRO_PLAUSIBLE_RPS`); log schema 25; ADR-0010 update, ADR-0024 6.7 note | **Done on the host, not on the vehicle.** SITL nano, 0.72 with OxiDeck's defaults: peak 0.39 → 0.29 m, touchdown 2.04 → 0.70 m/s, disarmed 2.7 s after the hold; 0.65 stays on the floor but is counted off the ground (its level is above 0.9 × 0.7), so it ends through Land, which disarms it within 3 s; without a barometer 2.04 → 1.46 m/s (the slow ramp: softer, not soft); `thrust_hop` 0.60 → 0.40 m/s; bench-error plant tilt 2.9 → 1.9 degrees, drift 0.21 → 0.07 m. The tip-over itself cannot be reproduced (the simulated floor does not tip a vehicle). (4) **Barometer ground effect** (follow-up in the same package): this puts the barometer back in the loop at the end of a hop, which ADR-0024 6.7 avoided (prop-wash error 0.8..1.2 m on 2026-11-19, a desk Land that did not end). `Estimator::set_ground_effect`, set by the core each step (armed and a hop, a commanded take-off, or a landing descent: Land, the failsafe's descent, Return's descent, a mission's Land), held 10 s after (PX4); while it holds a baro innovation below -0.5 m (one baro sigma, ArduPilot's floor) fuses as zero down to 4 m (PX4 and ArduPilot dead zone) and beyond that is shifted by 4 m. No parameter (two free slots left in the table; both references default to 4 m). SITL barometer wash model `[scenario.plant] baro_wash_pa` (off by default; 44 Pa per unit motor command on the floor, fading to zero at 0.5 m; fitted to the one bench observation, the fade not measured). With it, before: take-off to 0.3 m climbed to 1.75 m, Land never ended (estimate 3.5 m under the floor, hover thrust on the floor at 22 s), the 0.72 hop's Land still on the floor at hover thrust at 16 s; after: take-off peak 0.77 m, Land disarmed 2.8 s after the command, the hop disarmed 2.7 s after its hold (`land_low_baro_wash.toml`, `thrust_hop_baro_wash.toml`). PX4's zero-edge dead zone was tried first and kept the simulated nano on the floor in a commanded take-off (only the upward half of the baro noise fused: +0.66 m in 5 s); ArduPilot's held floor kept Land from ending under a constant wash. Not applied: PX4's immediate thrust cut at ground contact (our touchdown confirm + ramp stay), Betaflight's PID-off on gyro overflow, ArduPilot's landed gain reduction. STATUSTEXT lines unchanged ("..., ramping down" also when Land takes over). Flash 311284 B (main 311508 B: −224), RAM 98592 B (main 98848 B: −256); hotpath baseline rewritten: 167 -> 168 functions, 37085 -> 37115 instructions, 118226 -> 118278 B, 1165 call sites; `end_hop` 95 -> 266 insns (now holds the Land handover and the slow-ramp choice), new `oxi_drivers::imu::gyro_clipped` 19 insns (2 call sites from TIM6_DAC), `step` 9987 -> 9781 (the ends moved into `end_hop`). With the ground-effect follow-up: flash 311892 B (+608 over the first HL1 commit, +384 over main), RAM 98608 B (+16; −240 against main); hotpath 168 functions, 37115 -> 37177 instructions, 118278 -> 118518 B, 1165 -> 1167 call sites: `Estimator::fuse_baro` 79 -> 125 insns (the dead zone and the 10 s hold), one more `Mission::get` call from `step` (whether a mission's Land item is a landing descent), one cold-path call from `fuse_baro` | `crates/core-autopilot/src/{hop,lib}.rs`, `tests_hop.rs`; `crates/core-types/src/sensor.rs`; `crates/core-estimator/src/{lib,tests}.rs`; `crates/drivers/src/imu/*`; `crates/log` (schema 25); scenarios `thrust_hop{,_hard_touchdown,_link_loss,_no_liftoff,_no_height}.toml`; book `subsystems/{control,modes-and-failsafe,estimator,drivers,log-and-replay}.md`, `reference/mavlink.md`, `introduction.md`, modes diagram; ADR-0010, ADR-0024; reading log `docs/temiz-oda-politikasi.md` |
| E1 (ADR-0034, 2026-11-21) | Power-safe parameter store: two slots (sector 10 = slot 0, sector 9 = slot 1 on the F405), each the single-slot payload (core table at 0, OSD record at 2048) plus a 16-byte trailer (sequence, length, CRC-32, magic `OXS1` programmed last); Save erases and writes the slot that is not current, boot takes the newest valid slot, a store of the old format in sector 10 is read when no slot is valid (migration). Sector numbers and addresses from the MCU table (`[flash]`, `[param_store]` in `mcu/stm32f405.toml`, written into `layout.rs` by `build.rs`, which refuses a firmware region that reaches a store sector); firmware region 768 -> 640 KB. Logic in `oxi_params::store` behind a `Flash` trait; fake flash with a power cut at every erase and every word (word half or partly programmed, sector partly erased or randomly set) from every starting state; boot outcomes "loaded (old format)" and "loaded, last Save did not complete" | **Open: host side done and tested; firmware builds; not flashed.** Not verified on the board: the erase of sector 9, the migration of a real F15g store, the erase and program times, a power cut during a Save | `oxi_params::store` (`select`, `save`, 20 tests), `oxi_params::image_len`, `crc32_update`; `oxi_board::mcu::{FlashDef, ParamStoreDef, StoreSlot}`, `McuDef::param_slots` (3 tests); `platform_embassy::param_flash` (F4 `Flash`, `open`), firmware `params::boot`; ADR-0034; book *Parameters and storage* |
| E1b (ADR-0034 revised, 2026-11-21) | Parameter store format closes review gaps P1, P2, P5 and half of P4 (`docs/reference-comparison-2026-11-21.md`) before any board wrote the two-slot format: a 48-byte trailer at the end of the erase unit (length from the MCU table) records format version 2, payload length, the place and room of the core and OSD records, slot 0's fingerprint and its own length; open mark `OPEN` programmed first, magic `OXPS` last; readers take the record places from the trailer (P1); a slot of an unknown version is reported ("newer format in flash", arming refused) and erased only by the operator's Save, numbered past it; an old-format store in slot 0 that differs from the fingerprint the newest slot recorded is the newest state (a Save under older firmware after a downgrade, P2); records checked before the erase, the carry-over buffer (`store::Carry`) with a CRC, `select` falls back when the chosen slot's core record does not decode (P5); the boot reports how many stored values were not applied (P4, no rename table). New boot outcomes "loaded (saved by older firmware)", "newest slot unreadable, older loaded", "newer format in flash, not loaded"; the automatic hover-thrust save is marked as not deliberate | **Open: host side done and tested; firmware builds; not flashed.** Not verified on the board: everything E1 lists, plus the trailer at the sector's end, the skipped-count text, a real downgrade-save-upgrade with F15g firmware | `oxi_params::store` (`select`, `save`, `Carry`, `F15G_LAYOUT`, 48 tests in the crate, 9 mutations of the store logic each caught); `platform_embassy::param_flash` (`request_save(.., deliberate)`, `commit_pending`, `open`, records read where the trailer places them); firmware `params::boot`, `boot_status`; ADR-0034 "Revision E1b"; book *Parameters and storage*; unsafe baseline `param_flash.rs` 12 -> 9 lines (the buffer is one `&mut` now, sector reads share one helper) |
| D5-D7 SITL (ADR-0035, 2026-11-21) | Position flight proven in SITL: PositionHold in light wind on simulated GNSS and compass, Return and Land, the geofence in the air. PositionHold (F5), Return (F10), Land and the fence (F13) existed and had Rust SITL tests, but had never been flown together with wind, gusts, a draggy frame and a realistic GNSS; the scenario format could not express a transmitter, a mode change, a Return, gusts, a fence or a check against home or the estimate | **Done in simulation only; nothing flown, firmware not built** (see D5-D7 notes). One core change (ADR-0035): a Return asked for during a forced fence landing is refused (`ComplianceDenied`); before it a Return command, `SetMode(ReturnToLaunch)` or the RC Return switch replaced the landing. And the forced fence landing now brakes and lands outside where it stopped (PX4), without the fence limiter pulling it back inside (`brake_to_stop`, `BRAKE_DONE_MPS` in `position_attitude_setpoint`). Both are in the step: `hotpath` may move; `boyut` and `hotpath` not run here (nested worktree) | `sim_sensors::GnssConfig::drift_sigma_m` / `drift_tau_s` (Gauss-Markov wander, own generator, reported in `h_acc_m`); scenario header `gust`, `geofence`, plant `drag_ns_per_m`, `gnss_drift_m`, `gnss_drift_tau_s`; events `rc`, `rc_off`, commands `set_mode` (`flight_mode`), `return`; checks `max_home_dist_m`, `touchdown_home_dist_m`, `max_pos_error_m`, `max_heading_error_deg`; `scenarios/position/` (6); 1 sensor, 5 scenario, 1 SITL compliance test, 1 core test extended; ADR-0035; book `contributing/testing.md`, `subsystems/modes-and-failsafe.md`, `subsystems/compliance.md`, `subsystems/estimator.md` (declination open), `guides/add-flight-mode.md` |
| D7b fence gaps (ADR-0035 amendment, 2026-11-21) | Review items F1, F3, F4, F5 (`docs/reference-comparison-2026-11-21.md`) closed, the owner's hobby-to-industry rule kept (a pilot with no computer arms, flies and lands; strict behaviour by a parameter). **F1:** arming without a horizontal position stays allowed in Stabilize, AltHold, Manual and says `no position: horizontal fence and Return off` (`Event::ArmedWithoutPosition`); the ceiling needs only the vertical estimate (height above the arming point), so it works without home; a position in the air sets home there (`Event::HomeSetInAir`, `home set in the air, not the take-off point`), the vertical reference stays the arming point; `ARM_POS_REQ` 1 refuses (`RejectReason::NoPosition`); the OSD warning line shows `no position` while a GNSS receiver is fitted and there is none. **F3:** the estimator reports a reset's delta (`Report::pos_reset_ned_m`, `heading_delta_rad`); the core shifts the PositionHold, Land, failsafe and Return-climb points, the hold heights and the yaw setpoint (`follow_estimator_reset`); home and waypoints stay. **F4:** `Compliance::evaluate` keeps a breached zone while it cannot be evaluated; restore when that zone is inside again; cleared at the disarm. **F5:** during a forced action the sticks nudge sideways and inward (`limit_outward_ne`), sideways only in a forced Return's cruise (`sideways_only_ne`), and any Return's descent is nudged; the nudge yields to a suspected touchdown; mode changes still refused | **Done in simulation only; nothing flown, firmware build-checked only (`cargo check`), not measured** (see D7b notes). Log schema 26; 96 parameters (one free slot left). Control step changed (`evaluate`, `position_attitude_setpoint`, `follow_estimator_reset`, two nudge predicates): the `hotpath` baseline will move; `boyut` and `hotpath` not run (nested worktree) | `crates/core-compliance/src/{lib,tests}.rs`; `crates/core-autopilot/src/{lib,params,tests_fence}.rs`; `crates/core-estimator/src/{lib,tests}.rs`; `crates/core-types/src/event.rs`; `crates/log` (schema 26); `crates/report`; `crates/firmware/src/{notices,osd}.rs`; `sim_sensors` GNSS `offset_m`, compass `heading_offset_rad`; scenario fault mode `offset` (`offset_m`, `heading_deg`); 8 new scenarios in `scenarios/position/`, two adjusted (`geofence_breach_land`, `geofence_breach_return`: the pilot lets go of the stick); ADR-0035 amended; book `subsystems/{modes-and-failsafe,compliance,estimator,osd,log-and-replay}.md`, `reference/{mavlink,parameters}.md`; reading log |
| D7c position validity and fence escalation (ADR-0037, ADR-0035 amendment D7c, 2026-11-21) | Review items F13, F2 and most of F6 (`docs/reference-comparison-2026-11-21.md`), the way the references do it (owner: "if the other flight controllers work this way, we do the same"). **F13 (ADR-0037, PX4 EKF2):** the horizontal position and velocity stay valid while a GNSS position or horizontal velocity (north and east both through the gate) fused within 5 s (`noaid_timeout_us`, PX4 `EKF2_NOAID_TOUT`); a receiver whose position and velocity are both refused ends it after 1 s; `eph` under 3 m to become valid, 7.5 m to stay (PX4's 2.5); the reset to GNSS 7 s after the last position fused (`gnss_reset_after_us`, PX4 `reset_timeout_max`), at once after a longer outage; fallbacks unchanged (PX4's). **F2:** ArduPilot's backup fence 20 m beyond the breach (`FENCE_BACKUP_M`, set again at each crossing): the first crossing of a forced action gives the forced landing, the next its level descent (`level_landing`), never a motor cut (`Event::GeofenceEscalated`); a breach during a landing does not start Return (PX4); Betaflight's progress check in every Return (`supervise_return`: 10 s of no climb, 20 s of no approach to home, counted up and down once a second) lands where it is (`Event::ReturnStalled`), Land or the forced landing. The heading against the GNSS velocity (EKF-GSF) left open | **Done in simulation only; nothing flown, firmware build-checked only (`cargo check`), not measured** (see D7c notes). Log schema 27; 96 parameters (no new one; the free slot is kept). Control step changed (`Estimator::update` and `flags`, `Compliance::evaluate`, `supervise_fence`, `supervise_return`, one flag in the failsafe branch): the `hotpath` baseline will move; `boyut` and `hotpath` not run (nested worktree) | `crates/core-estimator/src/{lib,tests}.rs`; `crates/core-compliance/src/{lib,tests}.rs`; `crates/core-autopilot/src/{lib,tests,tests_fence}.rs`; `crates/core-types/src/event.rs`; `crates/log` (schema 27); `crates/report`; `crates/firmware/src/notices.rs`; `sim_sensors` GNSS `offset_rate_mps`, scenario field `rate_mps`; `sim/runner/src/tests_dead_reckoning.rs`; 13 new scenarios in `scenarios/position/`, three adjusted (`gnss_jump_poshold`, `gnss_jump_land`, `geofence_dropout_outside`); ADR-0037, ADR-0035 amended; book `subsystems/{estimator,modes-and-failsafe,compliance,log-and-replay}.md`, `contributing/{testing,decisions}.md`, `reference/mavlink.md`, `diagrams/modes-failsafe.svg`; reading log |
| HL2 touchdown handling (ADR-0036, 2026-11-21) | H1-H4 of `docs/reference-comparison-2026-11-21.md`, the way PX4 and ArduPilot do it. (H1) From the touchdown suspicion on (the 0.3 s confirm passed, the thrust ramp starting; PX4's ground contact holds 0.35 s) in every landing with an automatic throttle (Land and the hop's Land, the failsafe's, Return's, a mission's, a stick landing in AltHold/PositionHold): level attitude target at the held heading, horizontal velocity integrators cleared and the position target on the vehicle every step (PX4 empty set point and integrator reset; ArduPilot soften-for-landing), the rate integrator frozen (PX4 maybe landed), the mixer's airmode off (ArduPilot's throttle mix at minimum in a landing; PX4 `MC_AIRMODE` 0); a suspicion that was not one resumes from where the vehicle is; 12 degrees of tilt (PX4 `MPC_TILTMAX_LND`) within 1 m of the arming height in a landing descent and through a commanded take-off's ramp. F10 decided: no horizontal-speed or rotation gate in the land detector (it would keep the lean and torque on when the feet are held; no horizontal velocity on the first vehicle; rotation left to H5). (H4) Every landing without a vertical estimate (or attitude), the link-loss failsafe included, is the **blind descent** (`blind.rs`; the first version's slow ramp to idle landed harder from height and was not accepted): a sink thrust from just under hover holding `FS_DESCENT_VEL` on the estimator's dead-reckoned vertical speed (P 3/s), within 2 sigma of a valid hover estimate (0.032) below and above it; a ground cue (an impact above 1.5 g, or the specific force settled at 1 g with the rotation quiet for 1 s) starts a thrust probe to idle in 0.5 s that the floor answers (1 g stays: landed, disarm 1 s later) and the air does not (0.6 m/s² under 1 g calls it off); a time bound of 1.5 x the last height over `FS_DESCENT_VEL` + 5 s, at most 60 s (60 s with no height ever), then hover to idle in 5 s and the disarm; a height that comes back hands it to the closed-loop descent; the hop's own end keeps HL1's ramp. (H3) Ground effect expected whenever armed and landed (any mode) and in a slow stick landing near the arming height in AltHold/PositionHold (ArduPilot `AP_GroundEffect`: at most 1 m/s asked or 0.6 m/s measured). (H2) `ImuSample::accel_clipped`, set by every 16-bit IMU driver by the gyro's rule (`oxi_drivers::imu::clipped`, `CLIP_COUNTS`; `gyro_clipped`/`GYRO_CLIP_COUNTS` renamed); the estimator adds (4.9 m/s^2 dt)^2 velocity variance per clipped sample (PX4 `BADACC_BIAS_PNOISE`) and leaves it out of the still detector and the drag sum; the land detector does not act on the vertical speed for 0.3 s after a clip. Log schema 25 -> 26: `STEP` IMU sample `... temp_c f32, gyro_clipped u8, accel_clipped u8`; `BLOCK` IMU item a flags byte after `temp_c` (bit 0 gyro, bit 1 accel, others zero), which in 25 carried no flag at all (the board's block log lost `gyro_clipped`); logdec's `imu.csv` gains both columns. Simulation: `AttitudeController::attitude_setpoint` and `Autopilot::attitude_setpoint` (diagnostic), `StepRecord::{att_sp,wrench}`, scenario checks `max_tilt_sp_deg`, `max_lateral_thrust`, `max_tilt_torque_nm` and the window field `after_touchdown_s`. No parameter (constants with their origin) | **Done on the host, not on the vehicle; not proven to prevent the Crazyflie's tip-over** (the simulated floor holds a vehicle still and cannot tip it; measured is the precondition). SITL before -> after: 2 kg Land in 3 m/s wind, commanded tilt from contact + 0.35 s 11.0 -> 0.0 degrees, lateral thrust share 0.078 -> 0, at the contact itself 11.0 -> 9.9 degrees (the confirm), roll/pitch torque on the floor 0.23 -> 0.67 N·m (levelling a vehicle held 10 degrees tilted), touchdown 0.73 -> 0.72 m/s (`land_touchdown_in_wind`); stick landing then stick up during the ramp: tilt while suspected 5.6 -> 0.0 degrees, after leaving 6.9 -> 8.5 degrees and drift 0.22 -> 0.44 m (the wind's share learned again; `poshold_touch_and_go`); nano hop through Land with bench errors: target level before and after, torque on the floor 2.47e-4 -> 2.26e-4 N·m (`thrust_hop_touchdown_torque`); H4 main -> first version -> blind descent (touchdown, time from the loss to the disarm): barometer lost at 2.5 m 2.51 m/s never -> 4.09 m/s 4.8 s -> 0.63 m/s 6.3 s, at 10 m 4.33 never -> 9.40 4.8 s -> 0.54 18.8 s; no barometer, RC lost at 2.5 m 2.68 never -> 4.38 4.8 s -> 0.67 6.5 s; hover estimate +1 sigma 2.01 -> 4.50 -> 0.31 m/s (rises 0.4 m first), -1 sigma 3.21 -> 4.39 -> 0.84 m/s; armed on the floor, never lifted: main lifted it to 3.85 m at 0.9 of hover and never disarmed -> 4.8 s -> 2.5 s; gusts 2.45 -> 3.40 -> 0.72 m/s, no gust taken for the ground (`baro_loss_at_{2m5,10m}`, `rc_loss_no_height{,_hover_high,_hover_low,_on_the_ground,_gusts}`); H1's levelling torque on the floor peaks at 0.67 N·m and is gone 0.65 s later with the thrust ramp (a bench check: set down on one leg it must sit down); nano AltHold stick take-off in the barometer wash peak 1.25 -> 0.89 m, the stick landing not ended by 22 s -> disarmed (`althold_stick_baro_wash`). `logdec`'s normal-mode RC test now allows a stick change 20 ms after a frame (the firmware's rule; the take-off's stick change moved). Size and hotpath not measured (the gates do not run in a nested worktree); expected: `step` a few dozen instructions more, `gyro_clipped` -> `clipped` with four call sites, `AttitudeController::update` stores its target | `crates/core-autopilot/src/{lib,tests_touchdown}.rs`; `crates/core-control/src/lib.rs`; `crates/core-estimator/src/{lib,tests}.rs`; `crates/core-types/src/sensor.rs`; `crates/drivers/src/imu/*`; `crates/log` (schema 26); `tools/logdec`; `sim/runner` (checks); `crates/core-autopilot/src/blind.rs`; scenarios `land_touchdown_in_wind`, `poshold_touch_and_go`, `thrust_hop_touchdown_torque`, `rc_loss_no_height{,_hover_high,_hover_low,_on_the_ground,_gusts}`, `baro_loss_at_{2m5,10m}`, `althold_stick_baro_wash`; book `subsystems/{control,modes-and-failsafe,estimator,drivers,log-and-replay}.md`, modes diagram; ADR-0036, ADR-0010 note; reading log `docs/temiz-oda-politikasi.md`; review status in `docs/reference-comparison-2026-11-21.md` |
| HL3 landing on the floor (ADR-0036 amended, 2026-11-21) | The Crazyflie bench of 2026-11-21 (main 94cb832): Land after a 65 % hop on the floor took 11.7 s to disarm (bench notes below). Mechanism, reproduced in SITL: an accelerometer shift that exists only with the motors running (vibration rectification on an uncalibrated sensor) biases the vertical speed (0.2 to 0.7 m/s of false sink, -0.3 m/s after the disarm), so the estimate-based "|vz| < 0.15 m/s for 0.3 s" never holds; the barometer wash and the ground-effect dead zone's edge alone give 0.3 to 0.45 m and a 2 s Land, so the dead zone is unchanged. Fix: a second, independent way to the touchdown suspicion (`ground.rs`, `GroundCue`; ArduPilot's land detector reads no EKF height, PX4 has a ground-contact path and a minimum-thrust time): in a landing with an automatic throttle, with the estimate 0.2 m or more under the arming height or after 2 s of low thrust in a landing descent, the accelerometer's cue (an impact, or a steady reading within 1.5 m/s^2 of 1 g with the rotation quiet for 1 s) starts the touchdown ramp at once as a probe; the floor keeps the reading (landed, not un-landed by a vertical speed: `landed_by_imu`), the air drops it (a 0.05 s filter 0.6 m/s^2 under the start calls it off within about 0.1 s, 2 s back-off). The blind descent keeps its own tighter tuning. SITL plant: `baro_wash_tau_s` (the wash's lag behind the motors), `accel_vib_bias_mps2` and `accel_vib_noise_mps2` (per unit mean motor command). No parameter. | **Done on the host, not on the vehicle.** SITL main -> HL3, Land to disarm: the bench case (`thrust_hop_bench_floor_land`: +0.35 m/s^2 per unit command, 10 Pa wash lagging 1 s, fitted to the trace: estimate 1.6 m under the floor) 21.3 -> 1.7 s; vibration shift only (`thrust_hop_floor_vibration`, +0.3) 8.7 -> 1.7 s; the shift the other way, estimate above the floor (`thrust_hop_floor_estimate_up`) 22.4 -> 5.5 s (the low-thrust bound); in the air with the bench plant (`land_vibration_bias_from_height`) and in gusts with vibration noise (`land_gusts_vibration`) unchanged (0.61 and 0.78 m/s); the 45 scenarios of main unchanged (touchdown speed equal, disarm within 4 ms). 50 scenarios pass. Not measured on the vehicle: the vibration shift itself. Size and hotpath not measured (nested worktree); expected: `step` grows by the cue's three filters and the probe test, `update_landed` by the IMU branch | `crates/core-autopilot/src/{lib,ground,tests_touchdown}.rs`; `sim/runner/src/{lib,scenario}.rs`; scenarios `gcs/thrust_hop_bench_floor_land`, `gcs/thrust_hop_floor_vibration`, `gcs/thrust_hop_floor_estimate_up`, `gcs/land_vibration_bias_from_height`, `gcs/land_gusts_vibration`; book `subsystems/{modes-and-failsafe,estimator,control}.md`; ADR-0036 amendment; bench notes 2026-11-21 below |

## Size history (F405, release, `opt-level = "z"`, LTO)

| Package | Flash | Static RAM | Note |
|---|---|---|---|
| A0 | 1148 B | 0 B | Empty firmware (vector table 1024 + text 124) |
| A2 | 3284 B | 0 B | `Autopilot::step()` linked (text 2244 + rodata 16); `Autopilot` on the stack |
| A4 | 4516 B | 1136 B | + `static Topic<Outputs, 2>` (text 2340, data 1136); `Outputs` ≈ 568 B |
| A10 | 4968 B | 1136 B | + handling of stop commands on clock regression (text 2792) |
| A11 | 27820 B | 1136 B | + InEKF + `core-math` + `libm` (text 23964 + rodata 1696); the firmware input was put through `black_box`, otherwise the estimator was treated as dead code and not measured. The estimator sits on the stack inside `Autopilot` (~1.2 KB) |
| F1 | 36584 B | 1136 B | + vehicle, allocation, INDI/vertical-speed controllers, Butterworth filters |
| F2 | 37640 B | 1136 B | + AltHold, landing detection |
| F5 | 39256 B | 1136 B | + PositionHold (horizontal-speed PI, tilt from acceleration) |
| F6 | 39960 B | 1136 B | + pseudo-measurements when there is no GNSS (ZUPT, fixed position) |
| F7 | 40224 B | 1136 B | + failsafe Hold stage and mode restore |
| F8 | 40936 B | 1136 B | + drag fusion, numerical Jacobian |
| F9 | 41296 B | 1136 B | + magnetometer recovery, gyro saturation |
| F10 | 42376 B | 1136 B | + Return (RTL), home position |
| F13 | 43928 B | 1136 B | + compliance module (geofence, Remote ID); drivers not linked yet |
| F14a | 48708 B | 1136 B | + parameter table (names and descriptions are in flash), parameter checks |
| F14b | 50988 B | 1136 B | + mission store and Mission mode |
| F15b | 101204 B | 10352 B | real firmware: Embassy, USB, platform layer, drivers; control crates at opt-level 3 for speed (the earlier rows measured the core alone at "z") |
| F15n | 135492 B | 35252 B | + on-board flight log (W25Q, writer in thread mode, I/O executor, 16 KB ring) |
| F15l | 120448 B | 13844 B | + SmartAudio VTX control, UART half-duplex options |
| F15k | 117616 B | 13412 B | + register-level USART with circular DMA, CRSF device ping/info, RC link telemetry |
| F15c | 114700 B | 12572 B | + DShot600 output (bitbang), ESC beep command, on-board bench and step timing |
| F15h | 110920 B | 12136 B | + firmware integrity stamp and boot CRC check |
| F15g | 110140 B | 12136 B | + parameter protocol and flash storage (RAM incl. 1 KB reset-surviving save buffer) |
| F15f | 105996 B | 10760 B | + I2C master, DPS310/BMP280 drivers, baro I/O task |
| F15e | 100996 B | 10436 B | estimator rate split (ADR-0012) |
| F15d | 99812 B | 10364 B | + IWDG watchdog and reset cause (after the block-sparse covariance, which shrank the step) |
| ADR-0014/0015 (2026-11-14) | 131540 B text + 11420 B rodata | - | ports, motor outputs, motor test, RC arm and modes |
| LOG_MODE (2026-11-15) | 132940 B + 11672 B | 27568 B bss | log encoding out of the control interrupt |
| ADR-0016 (2026-11-15) | 135500 B + 12252 B | 28600 B bss | frames |
| ADR-0017 (2026-11-16) | 141444 B + 13656 B | 28824 B bss | Tramp, SmartAudio 1/2, VTX levels, Return/Kill switches, UART4/5, LED |
| IMU frame, Manual (2026-11-16) | 144700 B + 14360 B | 29144 B bss | IMU FRD fix, NotLevel, Manual + expo, SERVO_OUTPUT_RAW, bench scaling |
| Audit 2 (2026-11-16) | 146476 B + 14464 B | 29144 B bss | platform-fault arming block, in-air disarm rule, audit fixes (not flashed) |
| Gyro calibration (2026-11-16) | 147596 B + 14536 B | 29144 B bss | calibration command, event and notices (not flashed) |
| Accel calibration (2026-11-16) | 150644 B + 15784 B | 29192 B bss | six-side calibration, 6 parameters (64) |
| Audit 3 (2026-11-16) | 151964 B + 15896 B | 29224 B bss | operator Land, notice queue, ACK verdicts, audit fixes |
| Step timing (2026-11-16) | 151516 B + 15936 B | 29248 B bss | slowest step taken apart (slot 14), flash accelerator on |
| Fusion turns (2026-11-16) | 153472 B + 16080 B | 29248 B bss | one fusion source a step (ADR-0012 point 4) |
| DShot edges (2026-11-17) | 154248 B + 16156 B | 30208 B bss | DShot edge table (960 B), cache warm-up pass, edge-spread self-check (3/8 duty: ESCs rejected it) |
| Known-good DShot (2026-11-17) | 153456 B + 16080 B | 29248 B bss | old DShot loop back, flash accelerator off (superseded the same day) |
| DShot duty (2026-11-17) | 154248 B + 16156 B | 30208 B bss | edge table with Betaflight's 7/20 / 14/20 duty, flash accelerator on |
| E14 ESC identification (2026-11-17) | 162224 B + 16924 B | 31968 B bss | flash total 199180 B, RAM 53668 B; `oxi-esc` client and decoding, one-wire TIM7 link, session task (pool 456 B), notice store (1 KB) |
| B9 load rule (2026-11-17) | 163632 B + 17076 B | 32008 B bss | flash total 200772 B, RAM 53740 B; 1 s load window, status slot 16, `SystemOverloaded` text |
| E17 allocation (2026-11-17) | flash total 207952 B | RAM 54132 B | effectiveness-matrix mixer (ADR-0019); before it on the same branch: 200108 B / 53700 B, so +7844 B flash, +432 B RAM (B and M, 384 B, in the autopilot) |
| E17 bench rules (2026-11-17) | flash total 207984 B | RAM 54132 B | bench profile: no gain learning, landed keeps the torque in the stick modes; +32 B flash |
| E18 yaw option, plain reboot (2026-11-17) | flash total 209180 B | RAM 54204 B | `STAB_YAW_HOLD` (66 parameters), `update_yaw_rate`, `PREFLIGHT_REBOOT_SHUTDOWN` param1 1; +1196 B flash, +72 B RAM against the row above (not flashed) |
| E18 yaw-rate oscillation line (2026-11-17, commit aa73efd) | flash total 209676 B | RAM 54220 B | status slot 17 (`YawOsc`); measured afterwards for the E19 delta; +496 B flash, +16 B RAM against the row above |
| E19 INDI effectiveness (2026-11-17) | flash total 212548 B | RAM 54292 B | `VEH_PROP_IN` model (`for_prop`, power laws with `powf`/`log2f`), G2 yaw term, 68 parameters; +2872 B flash, +72 B RAM against aa73efd (not flashed) |
| B3 log download (2026-11-17) | flash total 217492 B | RAM 61340 B | MAVLink `LOG_*` download in the log writer (catalog of 256 units 4 KB, reply queue 0.8 KB in `.data`); against the base branch built the same way (209668 B / 54220 B): +7824 B flash, +7120 B RAM (not flashed) |
| E19 + B3 merged (2026-11-17) | flash total 220260 B | RAM 61412 B | both rows above in one image; flashed on the GEPRC over USB, no battery: load 23 %, worst step 470 us, 0 overruns, log download works |
| B3 log pacing (2026-11-17) | flash total 220612 B | RAM 61436 B | normal-mode log follows the arm state (`oxi_log::pace`); +352 B flash, +24 B RAM; flashed: load and worst step unchanged (472 us), log feed 11 us |
| E20 gyro filter parameter (2026-11-18) | flash total 220960 B | RAM 61468 B | `GYRO_LPF_HZ` (69 parameters); +348 B flash, +32 B RAM (not flashed) |
| B5 stored thrust gain (2026-11-18) | flash total 222580 B | RAM 61564 B | `THR_GAIN` (70 parameters), store at disarm, notice, automatic-save task; +1620 B flash, +96 B RAM (not flashed) |
| Battery B1/B2 (2026-11-18) | flash total 229408 B | RAM 63004 B | battery monitor in the core, 5 parameters (75), ADC1 driver and battery task, `SYS_STATUS`, battery in the normal-mode log (every queued raw step grew by a sample), board image v4; +6828 B flash, +1440 B RAM (not flashed) |
| B8 arming review (2026-11-18) | flash total 229696 B | RAM 63020 B | `ArmSwitchHigh` notice, `already armed` text, malformed-arm STATUSTEXT; +288 B flash, +16 B RAM (not flashed) |
| D1 GNSS task (2026-11-18) | flash total 229808 B | RAM 63508 B | UBX parser and setup, GNSS task, `GPS_RAW_INT`, slot 18; against origin/main 4b89a6b built the same way (221000 B / 61468 B): +8808 B flash, +2040 B RAM (1 KB DMA buffer) (not flashed) |
| D2 compass task (2026-11-18) | flash total 233332 B | RAM 63948 B | QMC5883L and IST8310 drivers, probe, compass task, slot 19, `MAG_ROT` (70 parameters); +3524 B flash, +440 B RAM against the D1 row (not flashed) |
| D3 compass calibration (2026-11-18) | flash total 241020 B | RAM 64996 B | ellipsoid fit, `CalibrateMag`, notices, 6 parameters (76); +7688 B flash, +1048 B RAM against the D2 row (not flashed). Against origin/main 4b89a6b (221000 B / 61468 B) the three packages add 20020 B flash and 3528 B RAM; left in the 768 KB firmware region 545412 B, in the 128 KB RAM 66076 B (the gate's limits are 1 MB / 128 KB) |
| CF0 Crazyflie drivers (2026-11-18) | flash total 221944 B | RAM 61468 B | BMI088 and BMP388 at tier 0 in the driver enums (not created by the GEPRC image); against the same branch before them (220968 B / 61468 B): +976 B flash, +0 B RAM; `oxi-crtp` not linked yet (not flashed) |
| Integration of B5/B1/B2/B8, D1-D3, CF0 and the log tools (2026-11-18) | flash total 251760 B | RAM 66316 B | branch `feat/integration`: the four branches in one image, `THR_GAIN_SAVE` added (83 parameters); not flashed |
| CF2/CF3/CF5 Crazyflie board, link offset, brushed PWM (2026-11-18) | flash total 255360 B (GEPRC, default build) / 255344 B (`OXI_BOARD=boards/crazyflie-2-1.toml`, linked at 0x08004000) | RAM 67140 B (both) | against the integration row: +3600 B flash, +824 B RAM (PWM driver and statics, the larger `BoardImage` copies in the main task's future); the Crazyflie build's firmware region is 752 KB (0xBC000), 514704 B left; not flashed |
| CF4 syslink, MAVLink over CRTP, I2C IMU (2026-11-18) | flash total 262016 B (GEPRC, default build) / 262048 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 72412 B (both) | against the CF2/CF3/CF5 row: +6656 B / +6704 B flash, +5272 B RAM (the radio MAVLink task's future 2968 B, the syslink DMA buffer 1 KB, tunnel queue 528 B and pipe; `oxi-crtp` linked); the Crazyflie build's 752 KB region has 508000 B left; not flashed |
| CF4 loop rate + CF6 nano class (2026-11-18) | flash total 263848 B (GEPRC, default build) / 263888 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 72460 B (both) | against 03f15b3 rebuilt now (GEPRC 262056 B / 72412 B): +1792 B flash, +48 B RAM (rate-aware divisors held as fields, the nano branch of the vehicle model, the power hold); llvm-size: .text 215976 / 216016, .rodata 23984, .data 23496, .bss 46904, .uninit 2060, .vector_table 392; the Crazyflie build's 752 KB region has 506160 B left; not flashed |
| B7a pre-arm report (2026-11-18) | flash total 264856 B (GEPRC, default build) / 264896 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 72468 B (both) | against 07e2bf8 (263848 B / 263888 B, 72460 B): +1008 B flash, +8 B RAM (`sys_status`, the per-task health answers, the pre-arm atomics and line); llvm-size: .text 217000 / 217040, .rodata 23968, .data 23496, .bss 46912, .uninit 2060, .vector_table 392; not flashed |
| Log RC on a change + rate setpoint (2026-11-18) | flash total 265208 B (GEPRC, default build) / 265256 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 72564 B (both) | against the B7a row: +352 B / +360 B flash, +96 B RAM (.data; the log feed's last logged RC frame, the 512 B outputs buffer is on the stack); llvm-size: .text 217256 / 217304, .rodata 23968, .data 23592, .bss 46912, .uninit 2060, .vector_table 392; not flashed |
| CF fixes (2026-11-18) | flash total 266428 B (GEPRC, default build) / 266468 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 73668 B (both) | against the "Log RC on a change" row (265208 B / 265256 B, 72564 B): +1220 B / +1212 B flash, +1104 B RAM (two more 280-byte frame slots in each of the two MAVLink tasks' futures, USB and radio); llvm-size: .text 218408 / 218448, .rodata 24036, .data 23592, .bss 48016, .uninit 2060, .vector_table 392; not flashed |
| Bench fixes (2026-11-18) | flash total 267844 B (GEPRC, default build) | RAM 73748 B | against the "CF fixes" row: +1416 B flash, +80 B RAM (battery settle and recount, `BAT_DET_V`, `MOT_IDLE`, no battery bit on USB power); llvm-size: text 244188, data 23656, bss 50092; flashed on the GEPRC F405 |
| Events in the log (2026-11-18) | flash total 271164 B (GEPRC, default build) | RAM 76060 B | against the "Bench fixes" row: +3320 B flash, +2312 B RAM (a four-slot topic of outputs for the steps that raised an event; its initial value sits in .data); llvm-size: text 245220, data 25944, bss 50116; flashed on the GEPRC F405 |
| B11 bidirectional DShot (2026-11-18) | flash total 280172 B (GEPRC, default build) / 280188 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 82652 B (both) | against 2ba381a rebuilt the same way (271220 B / 76060 B): +8952 B flash, +6592 B RAM (two capture buffers 4 KB, the capture state in `Dshot`, the reply topic, every queued normal-mode raw step grew by an `EscRpmSample`); not flashed |
| B11 plain path restored (2026-11-18) | flash total 279996 B (GEPRC, default build) | RAM 82652 B | `feat/bdshot` at 385a178, measured with llvm-size (.text 226408, .rodata 25748, .data 27448, .bss 53144, .uninit 2060): -176 B flash, +0 B RAM against the B11 row above; the Crazyflie build was not re-measured; a build with the driver ran on the GEPRC with `MOT_BIDIR` 0 (load 25 %, worst step 489 us) |
| B13 step-cost guard (2026-11-18) | flash total 282900 B (GEPRC, default build) / 282908 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 82652 B (both) | against a68897c rebuilt the same way (280092 B): +2808 B flash, +0 B RAM (no machine outliner +2992 B, out-of-line per-step drivers with index loops -184 B); llvm-size: .text 229216 / 229224, .rodata 25844, .data 27448, .bss 53144, .uninit 2060, .vector_table 392; not flashed |
| E21 analog OSD (2026-11-18) | flash total 294312 B (GEPRC, default build) / 294320 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 85272 B (both) | against the 282904 B / 82652 B of the tree before (`feat/hot-path-guard` 00a11d8): +11408 B flash (the task with the renderer and the driver inlined about 4.9 KB, the MAVLink parameter routing for two components about 1.8 KB, the settings definitions and their texts about 1 KB, the boot setup 0.8 KB, the save of two records 0.4 KB), +2620 B RAM (task state with two 480 B screens 1.9 KB, the reset-surviving save buffer +516 B, the settings topic 160 B); llvm-size: .text 238792 / 238800, .rodata 27520, .data 27608, .bss 55088, .uninit 2576, .vector_table 392; `hotpath` passes on the unchanged baseline; not flashed |
| BC2 task placement (2026-11-20) | flash 310092 B (GEPRC, default build) | RAM 98848 B | unchanged: the flash image (`llvm-objcopy -O binary`) is byte-identical to the one before (8c2cb6f), also when built with the GEPRC board plus the explicit `[placement]` of ADR-0031; `hotpath` passes on the unchanged baseline |

| CF6 commanded take-off (2026-11-19) | flash total 298524 B (GEPRC, default build) / 298540 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 85448 B (both) | against the 295432 B of the Crazyflie build at f22fdf4: +3108 B flash (the take-off and link supervision in the core, the HEARTBEAT counter, `NAV_TAKEOFF` and its ACK, two parameter definitions with their texts); llvm-size: .text 241776 / 241792, .rodata 28612, .data 27744, .bss 55128, .uninit 2576, .vector_table 392; `hotpath` baseline rewritten (35623 -> 36280 instructions); not flashed |
| CF7a log destinations (2026-11-19) | flash total 303872 B (GEPRC, default build) / 303912 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 96160 B (both) | against d45ad5c rebuilt the same way (298532 B / 298548 B, RAM 85448 B): +5340 / +5364 B flash (the stream writer, its ring and packer, the LOGGING_DATA sender, the destination choice and its texts, `LOG_DEST`), +10712 B RAM (the 8 KB stream ring, the header kept for restarts, the larger writer future); llvm-size: .text 246184 / 246224, .rodata 29520, .data 27776, .bss 65808, .uninit 2576, .vector_table 392; `hotpath` passes on the old baseline; not flashed |
| CF9a thrust hop, tilt cut-off, bench cap 50 % (2026-11-19) | flash total 312008 B (GEPRC, default build) / 312040 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 96512 B (both) | against the CF7a row (303872 B / 303912 B, 96160 B): +8136 / +8128 B flash (the hop and its command handling, the tilt cut-off, the direct rate law, the capped allocation as its own function, three event texts formatted in `oxi_report`, the bench line written from the constants, the 31012 command), +352 B RAM (the hop and tilt state in the autopilot and its copies); llvm-size: .text 253456 / 253488, .rodata 30032, .data 28128, .bss 65808, .uninit 2576, .vector_table 392; `hotpath` baseline rewritten (36280 -> 38007 instructions, 1121 -> 1227 call sites); not flashed |
| ADR-0030 PX4 rate loop, board motor layout (2026-11-19) | flash total 310092 B (GEPRC, default build) / 310068 B (`OXI_BOARD=boards/crazyflie-2-1.toml`) | RAM 98848 B (both) | against the CF9a row (312008 / 312040 B, 96512 B; the tree in between also lost the hop's capped allocation): -1916 / -1972 B flash (INDI, its motor model and the rotor term out; the PID, the hover EKF, the take-off ramp and the motor-layout record in), +2336 B RAM (the log frame buffers 2048 -> 3072 B, `oxi_log::MAX_FIRMWARE_FRAME`, and the larger parameter table); llvm-size: .text 250440 / 250416, .rodata 30924, .data 28336, .bss 67936, .uninit 2576, .vector_table 392; `hotpath` baseline rewritten (37538 -> 37085 instructions, 1186 -> 1165 call sites); not flashed |
| DRV1 common FC drivers (2026-11-21) | flash 311516 B (GEPRC, default build) | RAM 98848 B | against 2a8e45b (310092 B, 98848 B): +1424 B flash (MS5611 in tier 0 +1320 B; the tier-1 ids in the generated `MANIFEST_IDS` +104 B), +0 B RAM; hotpath unchanged (167 functions, 37085 instructions, 1165 call sites; 118230 B against 118226 B) |
| HL1 hop landing (2026-11-21) | flash 311892 B (GEPRC, default build) | RAM 98608 B | against main b846b39 (311508 B, 98848 B): +384 B flash, -240 B RAM (first commit 311284 B / 98592 B, then +608 / +16 for the barometer ground-effect dead zone) (the hop's end moved into `end_hop` and `step` shrank by 206 instructions; `EstimatorConfig::gyro_range_rps` gone; one `bool` per `ImuSample`); hotpath baseline rewritten (167 -> 168 functions, 37085 -> 37115 instructions) |
| E1 two-slot parameter store (2026-11-21) | flash 312268 B (GEPRC, default build) | RAM 98852 B | against origin/main b846b39 rebuilt the same way (311516 B, 98848 B): +752 B flash (the slot selection, trailer CRC and save order, the F4 flash behind the trait), +4 B RAM (the chosen slot, +8 B .bss; the reset-surviving buffer 2576 -> 2572 B); llvm-size: .text 252416, .rodata 31124, .data 28336, .bss 67944, .uninit 2572, .vector_table 392; the firmware region is now 640 KB (327 KB left); after the merge with main (HL1 in): flash 312660 B, RAM 98612 B (main 311892 B / 98608 B: +768 B, +4 B), all 15 gates passed, `hotpath` baseline unchanged; not flashed |
| D5-D7 position flight in SITL (ADR-0035, 2026-11-21) | flash 312828 B (GEPRC, default build) | RAM 98612 B | against main 584c5bb (312660 B, 98612 B): +168 B flash, +0 B RAM (Return refused during a forced fence action; the forced fence landing takes its point where the vehicle stops and the fence speed limiter stays out of it); `hotpath` baseline rewritten on purpose: 168 functions, 37177 -> 37228 instructions, 118518 -> 118686 B, 1167 -> 1168 call sites, all of it in `Autopilot::position_attitude_setpoint` (501 -> 531 instructions, one more `sqrtf` call for the speed that decides the landing point); all 15 gates passed; not flashed |
| E1b parameter store format (2026-11-21) | flash 315132 B (GEPRC, default build) | RAM 98652 B | against origin/main 6380ac3 (312828 B / 98612 B by the gate): +2304 B flash (self-describing trailer, fingerprint, fallback and newer-format handling in `select`, the carry CRC, the skipped-count text), +40 B RAM (.uninit 2572 -> 2596: the carry header; .bss +16: the chosen slot's record places, the skipped count); llvm-size: .text 255280, .rodata 31364, .data 28096, .bss 67960, .uninit 2596, .vector_table 392; built with an empty `[workspace]` table added for the build only (nested worktree); `hotpath` and `boyut` not run here; not flashed |
| D7b fence gaps F1, F3, F4, F5 (ADR-0035 amended, 2026-11-21) | flash 317732 B (GEPRC, default build) | RAM 98692 B | against main efb2eac (315124 B, 98652 B): +2608 B flash, +40 B RAM (the ceiling without home, home set in the air, `ARM_POS_REQ`, setpoints that follow an estimator reset, the fence's zone memory, the nudge that cannot go outward, two notices); `hotpath` baseline rewritten on purpose: 168 -> 170 functions, 37228 -> 37823 instructions (+1.5 %), 118686 -> 120544 B, 1168 -> 1177 call sites: new `Autopilot::forced_landing_nudge` (119) and `Compliance::outward_unit` (40), `step` 9823 -> 10043, `position_attitude_setpoint` 531 -> 596, `arm_reject_reason` 211 -> 249, `Estimator::update` 1780 -> 1826; not flashed |
| HL2 touchdown handling H1-H4 (ADR-0036, 2026-11-21) | flash 320604 B (GEPRC, default build) | RAM 98852 B | against main e818842 (317732 B, 98692 B): +2872 B flash, +160 B RAM (the ground-contact setpoint, the blind descent with its probe, `accel_clipped`, the wider ground-effect expectation, the stored attitude target); `hotpath` baseline rewritten on purpose: 170 -> 172 functions, 37823 -> 38683 instructions (+2.2 %), 120544 -> 123616 B, 1177 -> 1213 call sites: `step` 10043 -> 10696, `update_landed` now its own function (150), `stick_attitude_setpoint` 188 -> 241, `position_attitude_setpoint` 596 -> 640, `Estimator::on_imu` 427 -> 455, `imu::clipped` (19) replaces `gyro_clipped`, and a 64-bit division (`__aeabi_ldivmod`, 47 instructions) reached from `step` in the blind descent only; not flashed, the step's time on the board not measured |
| D7c position validity and fence escalation (ADR-0037, 2026-11-21) | flash 322308 B (GEPRC, default build) | RAM 98908 B | against main 94cb832 (320604 B, 98852 B): +1704 B flash, +56 B RAM (the dead-reckoning validity with its uncertainty check, the backup fence, Return's progress check, two events). Control step 38683 to 39089 instructions (+406, 1.05 %; 1213 to 1228 call sites): the position uncertainty is two 15x15 quadratic forms per estimator update; hotpath baseline accepted. |
| USB receive task and parser cut (2026-11-21) | flash 325388 B (GEPRC, default build) | RAM 99460 B | against main e0882c5 (322308 B, 98908 B), by the gate: +3080 B flash, +552 B RAM (the `usb_rx` task and its future, the 512 B pipe, the receive counters and their four lines, the re-arm check). The control step is not touched (39089 instructions, as the baseline). Flashed on the Crazyflie 2.1 and checked, see the bench notes. |
| HL3 landing on the floor (ADR-0036 amended, 2026-11-21) | flash 326892 B (GEPRC, default build) | RAM 99540 B | against main with the USB fix (325388 B, 99460 B), by the gate: +1504 B flash, +80 B RAM (the IMU ground cue with its filters and the probe in every automatic landing). Control step 39089 to 39552 instructions (+463, 1.18 %; 172 to 173 functions, 1228 to 1246 call sites): the cue's four filters run every step; hotpath baseline accepted. |

Budget: 1 MB flash / 128 KB SRAM. The measurement is taken on every PR with
`tools/ci/kapilar.sh boyut` and written into the work summary. The threshold
is the physical limit for now (`FLASH_BUTCE_B`, `RAM_BUTCE_B`); tightening it
is a budget decision.

## A2 notes

- `Autopilot::step()` behaves honestly without an estimator: arm and flight
  commands are rejected with `EstimatorNotReady`, and the actuators are always
  in the safe state. As layers are added, only the condition of this
  rejection narrows.
- There is no parameter table: changes produce `ParamRejected` (they are not
  swallowed silently). The table will come with the A6 log schema.
- The artificial time in the firmware loop is **temporary** (it moves to the
  timer interrupt in Phase 1, ADR-0002); as it stands, the firmware does
  nothing meaningful on the board.

## A3 notes

- `oxi-hal` is Apache-2.0 and cannot depend on a GPL crate; this is why time is
  `u64` µs (ADR-0010). Dependency tree: only `embedded-hal` 1.0 +
  `embedded-io` 0.6.
- The DShot ESC command range 1..=47 is rejected on the throttle path; an
  invalid write is not applied partially. This rule is in the trait contract
  and is tested in the mock.
- `hal-conformance` (the conformance suite that runs on the target) does not
  exist yet: it needs a real MCU port and will come with the Phase 1 STM32F4
  port.

## A4 notes

- The bus is outside the core: the core sees `Inputs`/`Outputs`, and the bus
  connects the platform tasks (driver → control interrupt → `Inputs`;
  `Outputs` → telemetry/log).
- Concurrency uses `critical-section`; there is no `unsafe`. The critical
  section lasts as long as one message copy — for `Outputs` (~568 B) this time
  will be measured in SIH.
- The concurrent publish/read test is stable in 30 runs in release mode: every
  message is either received or counted as lost, and the order is not broken.
- **Finding handed to A10:** `static` topics land in `.data` (the initial
  value `None` is not an all-zero bit pattern), so they cost flash as well as
  RAM (1136 B now). The fix is to put them in `.bss` with `MaybeUninit`, which
  needs `unsafe`; it will be decided with a measurement when the size gate is
  set up.

## A5 notes

- The verification is analytic: a 10 m free fall takes 1.444 s / 13.67 m/s
  (analytic without drag 1.428 s / 14.0 m/s); in the fall the IMU reads
  weightlessness, on the ground it reads -9.81; the hover command holds
  altitude within ±5 cm at 5 s; the roll/pitch/yaw signs are tested.
- Speed (release, with the skeleton core): a 10 min flight takes 0.33 s,
  ~1800x. It will drop as the estimator and controller arrive; it will be
  measured again with every package.
- Determinism: same seed → the same IMU, `Outputs` and true state, step by
  step. Each sensor has its own generator; switching one sensor off does not
  change the noise sequence of the others (tested).
- The fault injection hook is ready: `enabled` and `dropout_prob` on every
  sensor can be changed at run time (the A7 scenarios will use this).
- **Open:** the motor layout is in the `sim-vehicles::QUAD_X_*` table; when
  the `core-vehicle` allocation geometry is written, a consistency test that
  links the two must be added.
- **Not modelled yet:** GNSS delay, scale error, quantisation, temperature
  bias, bounce/tip-over/friction on the ground. Physics and control run 1:1
  (no sub-steps).
- SIH: the physics builds for `no_std` and thumbv7em, but has not been run on
  an MCU yet (it needs a real board).

## A6 notes

- The encoding is hand-written (project owner's decision, 2026-10-31): no
  external dependency. Little-endian, with the `f32` bit pattern (NaN included,
  bit for bit). Enum tags are part of the schema; the `match`es in the encoder
  have no wildcard arm, so every variant added to `core-types` fails to build
  until the log schema is updated.
- Frame: `A5 4C | kind | length u16 | payload | CRC-32`. A damaged frame is
  skipped, the next sync is searched for, and the skipped bytes are reported.
  Records: header (schema version, loop frequency, RNG seed, DofSpec), step
  (`t` + `Inputs`), `Outputs` (can be thinned; for comparison only).
- The encoding is `no_std` and allocation-free; decoding a step into vectors
  (`LoggedStep`) is behind the `alloc` feature, which the firmware does not
  enable.
- `replay FILE [--tol X]`: exit 0 same, 1 difference, 2 damaged/unreadable.
  `step_duration` is not compared (a platform measurement, not
  deterministic). The SITL→replay end-to-end test runs inside `cargo test`; a
  separate CI gate was not needed.
- **Bandwidth:** in SITL ~330 B per step (mostly `Outputs`), ~330 KB/s at
  1 kHz. Too much for Tier 0: in Phase 1 `Outputs` will be thinned, and
  delta/variable-length encoding will be evaluated in schema v2.
- **`logdec` postponed:** an Apache-2.0 tool cannot read the GPL `core-types`
  schema (ADR-0004). Moving it to GPL or splitting the schema is the project
  owner's decision.
- `EventQueue::add_dropped` was added so the decoder can rebuild the overflow
  counter exactly.

## A10 notes

- The logic of the gates is in `tools/ci/kapilar.sh`; GitHub Actions only
  calls them in order. Locally: `bash tools/ci/kapilar.sh [gate...]`.
- The dependency gate enforces three rules: `core-*` has no
  `oxi-hal`/`platform-*`/`embassy*`; `core-compliance` depends only on
  `core-types`; there is no GPL in the tree of the Apache crates. Each rule
  was tried by breaking it on purpose and was caught (indirect dependencies
  included).
- The licence gate looks at the `cargo tree` licence field (GPL/MPL/SSPL/BUSL/
  EUPL/CDDL and unlicensed packages are rejected). `cargo-deny` is more
  detailed; we can switch to it when the number of dependencies grows.
- No-alloc verification has two layers for now: the core builds on `thumbv7em`
  without a global allocator, and the use of `alloc` is a banned pattern.
- **Safety fix (A2 skeleton):** when the clock went backwards, `step()`
  returned early and processed no command, including disarm/emergency stop.
  Now stop commands (with authority and confirmation checks) are processed,
  other commands are rejected with `RejectReason::ClockFault`, parameter
  changes with `ParamRejected`; the state still does not advance. 3 tests were
  added.

## A7 notes

- The runner is not a separate crate; it is the `scenario` module of
  `sim-runner` and the `--scenario FILE|DIR` flag. Reasons: the licence is the
  same (GPL, it runs the core), the fault hooks reach the internal fields of
  `Sim`, and a separate binary would copy the same setup code. Dependencies:
  `toml` + `serde` (already defined in the workspace, MIT/Apache); `toml` is
  only in the host tool.
- The schema follows the plan section 6.5 example, with two deliberate
  deviations: the time fields carry the unit (`t_s`, `from_s`, `to_s`), and
  the assertions are structured fields (`check`, `min`/`max`, `equals`,
  `sensor`, `severity`, `event`, window) rather than free-text expressions.
  An unknown key or an unrelated field is an error: a typo cannot turn into an
  "always passing" assertion. Mode/event names are the variant names in the
  core; the mapping has no wildcard arm, so a variant added to the core fails
  to build until it is named in the scenario schema.
- Assertions: `mode`, `events`, `dropped_events`, `samples`, `max_alt_m`,
  `min_alt_m`, `touchdown_time_s`, `touchdown_speed_mps`, `no_touchdown`,
  `max_motor_cmd`. Because the core does not arm yet, flight assertions such as
  tilt/position error will be added together with the controller.
- Faults: `off`, `dropout` (`prob`), `corrupt` (`imu0` only: the sample goes
  to the core as NaN, `Sim::set_imu_corrupt`), `sensor_restore`. Wind is
  constant; gusts (`gust`) are not modelled yet.
- The exit code follows the same pattern as `replay`: 0 passed, 1 an assertion
  failed, 2 invalid or unreadable scenario. `--log` writes an input-complete
  log for a single-file scenario.
- Scenarios (`scenarios/regression/`): free fall (analytic landing), IMU 50 %
  dropout (~500/1000 samples in the window), IMU corruption (500
  `SensorRejected`), GNSS shutdown (0 fixes in the window, other sensors not
  affected). The four scenarios take ~0.05 s in release.
- **Open:** the core does not yet produce `SensorTimeout` when a sensor goes
  silent; for this reason the IMU dropout scenario only checks the sample
  count. When the estimator arrives (after A11), an event assertion must be
  added to the scenario.
- A per-step sample flag (`sampled`) was added to `StepRecord`; summary
  accumulation was split out as `Summary::record` (free run and scenario use
  the same code).

## A9 notes

- Manifest schema (`crates/drivers/manifest.toml`): `id`, `module`, `bus`
  (`spi`|`i2c`), `tier` (0|1) or `test_only = true`. An unknown field or kind
  key, an invalid `id`, or a repeated `id` is a build error. The `id` is
  stable (lower case, digits, single hyphen), unique across all kinds, and the
  sensor `type` field in the board TOML refers to it (A8 boardlint).
- The generator is in `build/gen.rs`; `build.rs` calls it, and the same file is
  included in the lib tests (the schema rules are exercised by `cargo test`).
  Module contract: the `module` path provides `pub struct Driver<B>` and
  `Driver::new(bus, sensor)` (I2C: `new(bus, addr, sensor)`).
- The tier filter is additive cargo features: `tier1` ⊃ `tier0`, the default is
  `tier1`. The firmware will link with `default-features = false, features =
  ["tier0"]`. For an id outside the filter, `create()` returns `NotCompiled`;
  for one not in the manifest it returns `UnknownDriver` (plan section 6.6
  start-up check: a readable error); the error gives the bus back.
- Deviation from plan section 6.6: the trait does not take `init(&mut self,
  bus)`; the driver owns its bus (`SpiDevice`, or `I2c` + address). The enum
  variant carries the bus type (`ImuDevice<S, I>`); CS and the shared bus are
  in the platform layer. A configuration with no variant also builds (a hidden
  `Infallible` variant).
- Trace format: `> W reg b...`, `> R reg -> b...`, `#` comment. The register
  is written without flags; the read flag is given with
  `TraceSpi::new(trace, 0x80)`. The first deviation is recorded, the bus
  returns an error, and `finish()` returns `Err` with the line number; missing
  and extra operations are also caught. No allocation, behind the `mock`
  feature.
- No real sensor driver was written: there was no datasheet access (clean
  room). `mock-imu` uses an invented register map. The first real driver
  (ICM-42688-P etc.) must come with the datasheet and a trace recorded from
  hardware.
- Open: the board rotation is not yet wired into the driver layer (the
  `sensor.rs` doc); baro/mag/GNSS kinds come by adding one `Kind` each to
  `gen.rs`. Phase 1: an instrumented `SpiDevice` wrapper that records the trace
  from a real bus.

## A8 notes

- **Layer decision:** `oxi-board` offers `no_std`, allocation-free value types
  by default (`Pin`, `Rotation`, `MotorProtocol`, `DmaSlot`); the firmware
  will use them in the level 3 start-up check. The TOML schema and lint are
  behind the `std` feature (`serde` + `toml`, both already defined in the
  workspace): the board file is written by people, the error message must show
  the names back, and parsing TOML on the MCU needs allocation. The compiled
  constant table format that goes to the firmware is Phase 1 work. `oxi-board`
  was added to the no_std gate.
- **Resource assignment:** choosing the timer channel + DMA stream for SPI
  rx/tx and DShot outputs is a small constraint search (a stream and a timer
  channel have a single owner; the channels of one timer share the same
  protocol). The search is deterministic; `-v` prints the assignment found. If
  there is no solution, the shortest unsolvable prefix is found, and for every
  option of the last request the request holding the resource is shown.
- **Exit code:** 0 passed (there may be warnings), 1 board rejected (TOML/schema
  errors included), 2 usage error, unreadable file, missing/damaged MCU table.
  An unknown field is rejected (`deny_unknown_fields`).
- **`mcu/stm32f405.toml` is NOT VERIFIED:** ST documents (DS8626, RM0090) could
  not be reached in this package. The table is limited to the 13 pins and 10
  DMA requests used by the example board, and every entry is `verified =
  false`; boardlint prints this as a warning on every board. Comparing it with
  the documents line by line and setting `verified = true` is open work; it is
  required before trying on hardware.
- **Tied to A9:** the sensor `type` field is checked against the
  `lint::KNOWN_SENSOR_TYPES` list for now. When the A9 manifest is merged, the
  list will be removed and replaced with the `id` in the manifest (the last
  item of ADR-0008 level 1).
- **Out of scope:** UART/I2C DMA (assumed interrupt-driven), EXTI line clashes
  (two `int` pins with the same number), reserving a timer for other uses
  (e.g. LED, PPM), ADC pins. They will be added when a real need arises.
- **Environment note:** when the worktree is inside the main repository
  (`.claude/worktrees`), `crates/firmware` takes itself to be in the root
  `Cargo.toml` workspace and the size gate does not build. It was measured in
  a copy outside the repository: flash 4968 B / RAM 1136 B (same as A10; the
  firmware does not use `oxi-board`).

## A11 notes

- **Matrix type:** `nalgebra` was not added; `core-math::Mat<R, C>` (const
  generic, on the stack) was enough: multiply, transpose, block,
  symmetrisation, Cholesky. Public indexing is through `get`, out of range is
  `None`.
- **Right-invariant choice:** in the core block without bias, the error
  dynamics depend only on `g` (independent of the trajectory); the unobservable
  yaw separates cleanly on the world z axis; the flags are read directly from
  the covariance. The cost is that the GNSS Jacobians depend on the state
  through `p̂^`/`v̂^`. The derivation is in the `core-estimator` module doc; the
  Jacobians are tested against numerical derivatives.
- Corrections are sequential scalars (no matrix inverse), Joseph form, a 5σ χ²
  gate on every scalar. The magnetometer corrects only yaw (the tilt coupling
  is deliberately zero: magnetic disturbance must not corrupt roll/pitch).
- **Divergence:** state/covariance not finite, a negative diagonal, or outside
  physical limits → `Event::EstimatorDiverged` + the filter restarts from
  scratch. If the GNSS position is rejected continuously for 5 s,
  position/velocity are reset to GNSS (same event). Restarting from scratch in
  flight needs the vehicle to be still, so there is **no** restart in the air:
  a Phase 1 failsafe decision.
- **Arming is still rejected.** If the estimate is good enough for attitude
  control the reason is `ModeUnsupportedForVehicle` (no control layer),
  otherwise `EstimatorNotReady`. No new `RejectReason` was added (so the log
  schema does not change).
- **SITL verification** (sim-runner `tests_estimator`, worst values excluding
  the first 10 s of convergence): on the ground for 60 s tilt ≈0.5°, yaw
  ≈0.4°, velocity 0.07 m/s, position 0.46 m, gyro bias <1.5e-3 rad/s, vertical
  accel bias <0.03 m/s²; hover with a fixed motor and free fall from hover
  (attitude ≈1°, velocity 0.1 m/s, position 0.23 m). Tilt floor ~0.3° per
  axis: when still, a horizontal accel bias cannot be told apart from tilt
  (unobservable), it is not a filter error.
- Because there is no controller, `Sim::set_motor_override` was added for the
  hover scenario; it does not change the input/output of the core, so
  log/replay is not affected. `true_accel_bias()` was added to `sim-sensors`.
- Determinism: same seed → same estimate (bit for bit); the SITL log with the
  estimator is **tolerance 0**, exact in `replay`.
- **Speed:** SITL 10 min flight takes 5.6 s (~107x; ~1800x in A5). The 15×15
  covariance prediction per step dominates. Whether it fits 1 kHz on the F405
  must be measured in SIH; if needed, the sparsity of Φ is used fully (the left
  multiply already skips zeros) or the covariance prediction is sub-sampled.
- **Open:** magnetic declination is not a parameter in the core (default 0).
  The sim's default field has ~4.4° declination; the accuracy tests use a
  field without declination, and the effect of declination on yaw is
  documented in a separate test. It closes in Phase 1 with the parameter table
  (or WMM). There is no baro bias/drift in the state; GNSS delay is not
  compensated (the sim does not model it either); there is no wind state
  (`wind_ned_mps` is zero).
- **Environment:** in a worktree under `.claude/worktrees` the size gate does
  not build (the firmware takes the outer root `Cargo.toml` as its workspace);
  the measurement was taken in a copy outside the repository, and the other
  gates are green in the worktree.

## F1 notes

- **Chain:** InEKF → attitude P (`att_p` 7/7/3) → angular-rate INDI (`rate_k`
  25/25/12, a 30 Hz 2nd-order Butterworth, the **same** filter for the gyro and
  for the moment estimate) → X-quad allocation. The moment estimate comes from
  the motor lag model of the previous command (`core-vehicle::MotorModel`),
  because there is no ESC speed feedback. The gains are code constants; they
  will move to the parameter table.
- **Allocation priority:** roll/pitch (scaled down while keeping direction) →
  collective shift → yaw. Every sacrifice is reported with `SaturationFlags`;
  on moment saturation there is an `ActuatorSaturated` event.
- **Arming conditions** in order: the estimate is good enough for attitude,
  the compliance decision allows it, RC is connected, throttle is at the
  bottom. New rejection reasons: `RcMissing`, `ThrottleNotLow`, `NotArmed`
  (log schema tags 11–13).
- **No compliance module:** `Config::compliance_placeholder` is written to the
  output at every step. `Config::multirotor_default` (firmware) does **not
  allow** arming; only `Config::sitl` does. A real board cannot fly until
  `core-compliance` arrives — deliberate.
- **RC loss** (0.5 s or the receiver failsafe flag): `SafetyOverride`, level
  attitude, 0.7 m/s descent; landing is detected with "vertical speed ~0 while
  landing is requested" in 0.3 s (moment is cut, motors go to idle), disarm
  after 1 s. Thrust is not looked at: on the ground INDI accumulates moment
  and the allocation raises thrust.
- **Disarm output** is now "4 motors, all 0" (`Vehicle::safe_state`): an
  output with a channel count of 0 could leave a motor at its last value on a
  platform that writes only the active channels. At a step where the clock goes
  back while armed, the last actuator command is kept (before, there was a 1 ms
  motor cut).
- **Log schema v2:** the header carries the vehicle parameters and the fixed
  compliance decision instead of `DofSpec`; replay rebuilds the core exactly.
  A closed-loop flight log is exact in replay with **tolerance 0**.
- **SITL results** (`sim-runner` `tests_flight`, against true state): in hover
  for 10 s the largest tilt is < 2°, yaw drift < 3°; roll stick at half gives
  15° ± 1.5°; on RC loss from 5+ m the descent is < 1.5 m/s and the vehicle
  disarms; the vehicle parameters/sign tables of the core and the simulation
  are identical (consistency test; the open item of A5 is closed).
- **Simulation fix:** ground impact zeroed the speed instantly but this was not
  reflected in the IMU; the estimator learned that it had touched down seconds
  later. The lost speed is now spread over a few ms at up to 150 m/s² and
  appears in the acceleration (`BodyState::contact_impulse_ned_mps`).
- **Open:** Stabilize has no altitude hold (AltHold is next). While throttle is
  above idle on the ground, INDI accumulates; the landing detector (land
  detector) must be applied to Stabilize as well. If the attitude estimate is
  lost in flight, there is only angular-rate damping + 90 % hover thrust; the
  full failsafe matrix is at the end of Phase 1. INDI performance under
  wind/gust has not been measured (the sim does not model gusts).

## F2 notes

- **AltHold:** the altitude P loop (1.5 1/s, speed target ±1 m/s) works in the
  ±10 % dead band of the throttle stick; outside it the stick gives vertical
  speed (full stick 2.5 m/s up, 1.5 m/s down) and the altitude target follows
  the current altitude. Roll/pitch/yaw are the same as Stabilize. Selection
  needs arming, RC and a vertical estimate (`MissingSensorForMode`); if the
  vertical estimate is lost in AltHold, failsafe.
- **Landing/take-off detection** is now shared by three modes
  (`update_landed`): while landing is requested (in Stabilize thrust < 0.6
  hover, in AltHold speed target < -0.3 m/s, in failsafe always), the vehicle
  counts as on the ground if the vertical speed stays < 0.15 m/s for 0.3 s.
  Take-off: a request (thrust ≥ 0.9 hover or speed target > 0.3) or a clear
  climb. At arming the vehicle starts on the ground.
- **On the ground** the moment is zero and INDI is reset: the open item of F1
  (INDI accumulating on the ground with throttle above idle) is closed. In
  AltHold, without a take-off request the motors are at idle.
- **Automatic disarm:** on the ground at low thrust, 5 s in operator modes, 1 s
  in controlled landing.
- **SITL** (against true state): in AltHold the 10 s altitude deviation is
  < 0.3 m; at full stick the climb is 2.5 ± 0.4 m/s, and after release the
  vertical speed is < 0.2 m/s; at full stick down the descent is < 1.9 m/s and
  the vehicle disarms; on the ground, with throttle below take-off and the stick
  tilted, the moment is exactly zero for 5 s and the tilt is < 0.5°.
- **About the simulation:** the tests run in the project's own SITL; the
  vehicle model is identical to the core's parameters, and there is no gust,
  vibration, propeller aerodynamics or sensor delay. The results verify the
  control logic, not the performance of a real vehicle. The external simulator
  bridge (Gazebo) is the next package.

## F3 notes

- **Protocol** (`sim/simlink`, Apache-2.0, `no_std`): fixed-length
  little-endian frames (sensor 148 B, actuator 104 B), with a `MAGIC` +
  version + kind header. The simulator sends `SensorFrame(seq, t_us)` and waits
  for the `ActuatorFrame` with the same `seq`; time flows only in the
  simulator. Frames are NED world / FRD body; the ENU/FLU conversion is the
  adapter's job. An actuator command that is not finite or is beyond capacity
  is not decoded (it does not reach the motor).
- **Autopilot side** (`sim-runner --external ADDRESS`): the same `step()`, the
  same input-complete log. Since there is no RC in an external simulator, the
  built-in profile (5 s on the ground → arm → AltHold 5 m → hold 15 s →
  descend → disarm) advances by the core's estimate; verification is done with
  the simulator's true state. A resend with the same timestamp does not run the
  core twice. Packets that cannot be decoded are counted and the first cause is
  reported.
- **Reference adapter** (`external::reference_client`): drives the project's
  own physics over the protocol; it tests the protocol in CI without an
  external tool.
- **JSBSim** (`sim/jsbsim`): `oxiquad.xml` (rotors and the yaw force pair are
  external forces, four spring-damper legs), `oxi_jsbsim.py` (motor model,
  sensor generation and noise, lockstep). The model was verified on its own:
  on the ground the specific force is -9.80, at 1.2x thrust -11.77 m/s², and
  the roll/yaw signs are correct.
- **Result (JSBSim, Windows):** the 40 s profile ran in 21 s of wall clock;
  highest point 5.34 m, hold deviation 0.08 m (from 3 s after the stick was
  released), tilt 0.20°, touchdown at 1.56 m/s, disarm. The log is exact with
  `replay --tol 0`.
- **Windows trap:** sending to a closed/not-yet-listening UDP port makes the
  next read return `ConnectionReset` (10054); also a newly built `.exe` can
  start late on its first launch. Both sides treat this as "try again", and the
  retries depend on time (first frame 15 s).
- **Licence:** JSBSim is LGPL-2.1; it is a separate process, not a crate
  dependency.
- **Open:** the Gazebo Harmonic plugin (once WSL2 is installed; the ENU/FLU
  conversion is in the plugin). The rotor model and vehicle parameters in
  JSBSim are the same as the core's; a robustness trial with deviated
  parameters and gusts is next.

## F4 notes

- **Method:** the vehicle and environment in the simulation are deliberately
  corrupted, and the core keeps knowing the nominal 2 kg X-quad
  (`Config::sitl`). Take-off from the ground is done directly in AltHold: in a
  faulty vehicle the hover throttle moves away from a fixed value, and the
  vertical-speed integrator closes the difference.
- **Gust model** (`sim-runner`, `GustConfig`): first-order Gauss-Markov per
  axis, stationary σ and correlation time τ; the vertical axis has half the
  horizontal σ. It is derived from the run seed and is deterministic (tested).
- **Motor imbalance** (`sim-vehicles`, `QuadParams::thrust_scale`): a thrust
  multiplier per motor; in the simulation only, the core does not know it.
- **Measurements** (AltHold 5 m, 20 s, excluding the first 4 s of settling,
  seed 23):

  | Case | Altitude deviation | Largest tilt |
  |---|---|---|
  | Nominal | 0.090 m | 0.46° |
  | Faulty vehicle (+20 % mass, +30 % inertia, -15 % thrust, +50 % motor τ) | 0.131 m | 0.54° |
  | Hard gust (drag 0.5 N/(m/s), 8 m/s mean, σ 3 m/s) | 0.246 m | 1.54° |
  | Faulty vehicle + hard gust | 0.266 m | 1.44° |
  | Front right motor 15 % weak | 0.103 m | 0.48° |

  Test thresholds: deviation < 0.4 m (< 0.6 m in gusts), tilt < 2–5°. The
  faulty vehicle in a hard gust descends at < 2 m/s on RC loss and disarms.
- **Finding: the default sim drag is too low.** With 0.1 N/(m/s), a 3 m/s wind
  applies ~0.3 N to the vehicle; in a gusty run the tilt could not be told
  apart from nominal (0.56°). The gust tests therefore use 0.5 N/(m/s). The
  default was not changed: the reference values of the earlier packages (A5,
  F1, F2) were measured against this model. Moving the default to a realistic
  value is a separate decision and a re-measurement job.
- **Limits:** rotor aerodynamics (ground effect, vortex ring, rotor drag),
  vibration and sensor delay are not modelled. The model error was tried only
  in our own SITL; adding `--thrust-scale` / `--drag` flags to the JSBSim
  adapter is a possible next step.

## F5 notes

- **Cascade:** position error × 1.0 1/s (speed target ±3 m/s) → horizontal
  speed PI (kp 2.0, ki 0.6, acceleration ≤ 5 m/s²) → acceleration turned into
  the yaw frame and into tilt (`core-control::tilt_from_accel`, ≤ 25°) → the
  existing INDI. When the tilt limit is reached, the speed integrator does not
  grow. The vertical axis is the same as AltHold.
- **Sticks:** outside the dead band, roll/pitch command speed relative to the
  vehicle's yaw direction (full stick 5 m/s), and the position target follows
  the vehicle; on release it stops and holds the new point.
- **Transitions:** selection needs arming + RC + `supports_position_control`
  (`MissingSensorForMode`). If the horizontal position estimate drops in
  flight, fall to AltHold (failsafe if there is no vertical either). On RC
  loss, `SafetyOverride` lands **on the spot** if there is a position estimate
  (before, it drifted with the wind).
- **SITL** (against true state; drag 0.5 N/(m/s), 8 m/s wind + σ3 gust):
  PositionHold largest horizontal deviation in 20 s **0.92 m**; in the same
  case AltHold drifted **137 m**. At full forward stick 5 ± 0.8 m/s, after
  release < 0.3 m/s and hold within 0.5 m. On RC loss the landing point is
  0.06 m from the loss point, touchdown at 0.74 m/s. When GNSS is cut in
  flight, the switch to AltHold takes ~1.2 s and altitude is kept.
- **JSBSim:** the external simulator profile now flies PositionHold and
  measures the horizontal deviation (criterion < 1 m): altitude deviation
  0.054 m, horizontal 0.18 m, tilt 1.3°. The gate does not start the adapter
  until the autopilot writes "waiting"; the autopilot waits 60 s for the first
  frame (on Windows the first launch of a new .exe can be late).
- **Constraint found (candidate for the next package):** without GNSS the
  InEKF never counts the attitude as "valid" (`attitude_valid` never rises):
  without a velocity/position measurement the roll/pitch uncertainty does not
  shrink. Result: arming and Stabilize without GNSS (indoors) are impossible.
  Candidate fix: a low-confidence zero-velocity/fixed-position pseudo-
  measurement when there is no other velocity/position source (on the ground
  and still); it should be handled as an estimator package.

## F6 notes

- **Problem (found in F5):** without GNSS position/velocity, the roll/pitch
  uncertainty in the InEKF did not shrink; because `attitude_valid` never
  rose, arming and Stabilize without GNSS (indoors) were impossible.
- **Approach of other controllers** (documents only, code not read): PX4 EKF2
  falls back to a "static position" mode with the last known position on GNSS
  loss, and when still on the ground applies a synthetic measurement at the
  last position ("constant position fusion"); ArduPilot EKF3 estimates attitude
  in "constant position mode" (`CONST_POS_MODE`/`AID_NONE`) when started
  without GNSS, and does not raise the horizontal position flag.
  Betaflight/INAV use a complementary filter and need no velocity measurement.
- **Solution** (`core-estimator::fuse_pseudo`, 10 Hz): when there is no real
  GNSS position/velocity, (a) if the core gave an "on the ground" hint and the
  IMU has been still for 0.5 s, zero velocity (3 axes, σ 0.2 m/s), (b)
  otherwise a horizontal fixed position at the last position (σ 10 m; if the
  gate rejects it, the reference is moved). The "on the ground" hint comes from
  the core (disarm or landing detection): hover also looks still to the IMU,
  and a vehicle drifting with the wind must not be told "the speed is zero".
  The horizontal position/velocity flags stay tied only to a real GNSS
  measurement (as they already were): PositionHold does not fly on a made-up
  position.
- **Measurement** (SITL, against true state; largest tilt error):

  | | On the ground | In flight | AltHold 20 s horizontal drift |
  |---|---|---|---|
  | GNSS present | 0.32° | 0.42° | 7.5 m |
  | No GNSS | 0.14° | 1.38° | 17.9 m |

  The larger tilt error and the drift in flight without GNSS are the natural
  cost of velocity not being observed; the vehicle arms, holds altitude within
  0.5 m in AltHold, lands and disarms. With GNSS the behaviour did not change
  (the pseudo-measurement path does not run when a real measurement exists).
- **Open:** ZUPT on the ground converges the tilt even better than the GNSS
  case (0.14° / 0.32°); applying it on the ground with GNSS too could be
  evaluated (a separate decision, because the A11 reference values would
  change). Non-GNSS velocity sources such as optical flow / visual odometry are
  Phase 2.

## F7 notes — behaviour parity with PX4

Principle (project owner's decision, 2026-11-10): the internal implementation
is ours, but the **cause → effect relation is the same as PX4's**. The only
source is the PX4 documentation (docs.px4.io "Safety (Failsafe)
Configuration"); the code was not read.

| Trigger | PX4 (documented) | Oxipilot |
|---|---|---|
| Position loss in PositionHold | Altitude, Stabilized if there is no height | same ✔ |
| Height loss in AltHold | Stabilized | same ✔ |
| RC loss | Hold (`COM_FAIL_ACT_T`, mode restored if RC returns) → `NAV_RCL_ACT` (Return) → Land → Descend | Hold 5 s + restore ✔ → Return ✔ (F10) → Land (in place) ✔ → Descend ✔ |
| RC returns during the action | the stick does not take control; the mode is changed from RC/GCS | same ✔ |
| Arming without GNSS | allowed | same ✔ (F6) |
| Attitude loss | — (no separate row in the documents) | Descend without waiting |
| Data link (GCS) loss, low battery, geofence | separate failsafes | **none** (when MAVLink, battery and the compliance module arrive) |

- **Defaults that could not be verified:** `COM_FAIL_ACT_T` (Hold time; ours is
  5 s), `COM_DISARM_LAND` (disarm on landing; ours is 5 s in operator modes,
  1 s in failsafe), the `NAV_RCL_ACT` default (Return in a third-party list).
  They must be confirmed from the official parameter reference.
- **SITL:** on RC loss, hold within < 0.5 m horizontal and < 0.4 m vertical for
  4 s; if RC returns during Hold, PositionHold is restored; if RC returns after
  Hold the landing continues, and control passes to the operator when a mode is
  selected explicitly; in AltHold without GNSS, when the barometer is cut,
  switch to Stabilize.
- **Closed (F8) — tilt error in a long GNSS loss (safety):** when GNSS is cut
  in flight for 2 min the tilt error grows to ~8° while the attitude flag stays
  valid (over-confidence); in AltHold the vehicle accelerates to 13 m/s and
  drifts 233 m. Without the fixed-position pseudo-measurement in flight it is
  similar (6°, 710 m, failsafe at the end): the problem existed before F6 too
  and was not visible in the 30 s test. Root cause: without a velocity
  measurement, the roll/pitch component of the gyro bias is unobservable
  (~0.05°/s). The equivalent fix in PX4 is **multicopter drag fusion**
  (`EKF2_DRAG_CTRL`): horizontal acceleration is proportional to the airspeed
  through rotor drag, which gives velocity information without GNSS. It was the
  next estimator package. Closed with drag fusion in F8; the test is enabled
  again.
- **Closed (F10):** Return (RTL) mode — the default RC-loss action in PX4; it
  needs a home position and navigation.

## F8 notes — drag fusion

- **Physics:** in a multicopter, thrust is along the body z; the horizontal
  components of the accelerometer measure only drag: `f_xy ≈ -k·(Rᵀ·v_air)_xy
  + b_a`, `k = c/m`. Without GNSS this is the velocity (and so tilt)
  information. The equivalent mechanism in PX4 is `EKF2_DRAG_CTRL` (from the
  documents only; the code was not read).
- **Implementation:** only when there is no real GNSS position/velocity and the
  vehicle is in the air, the IMU samples are averaged in a 10 Hz window (σ 0.02
  m/s²). With GNSS the behaviour does not change (the A11 references are
  kept). `k` comes from the vehicle plugin: `QuadXParams::drag_ns_per_m` (0.1,
  consistency with the simulation is tested). Log schema v3 (a field was added
  to the vehicle parameters).
- **Numerical Jacobian:** `numeric_rows` perturbs the measurement function with
  the filter's own `correct` operation; there is no sign risk of a hand
  derivation. Equality with the analytic velocity row is tested.
- **Measurement** (2 min GNSS loss in flight, AltHold, against true state):

  | | Tilt error | True speed | Horizontal drift |
  |---|---|---|---|
  | F7 (fixed position) | 8.41° | 13 m/s | 233 m |
  | no pseudo-measurement | 6.09° (failsafe) | 15.5 m/s | 711 m |
  | **F8 drag** | **0.26°** | **0.7 m/s** | **45 m** |

  Model error: real drag 5x → 0.33°; 5 m/s wind → 1.48°; both → 1.56° (the final
  speed is the wind speed: the vehicle drifts with the wind, as expected). The
  attitude never became invalid in any case.
- **Open:** the wind state is not estimated (drag measures speed relative to
  the air); drag fusion can also be used with GNSS for wind estimation (PX4
  does this) — a separate decision, because it would change the A11
  references.

## F9 notes — ideas from x-io Fusion (README only; MIT; code not read)

- **Recovery on magnetometer rejection:** a magnetometer rejected for a long
  time (90 %+ in 5 s) is accepted again. We have only the 5σ gate; if yaw drifts
  far once, the magnetometer may be rejected forever and heading may never
  correct.
- **Gyro saturation:** when 98 % of the measurement range is exceeded, the
  attitude should be counted as unreliable; we drop the saturated sample but do
  not inflate the covariance.
- **Implementation — magnetometer:** 5 s of continuous rejection (the same
  logic as the GNSS position reset; duration instead of Fusion's rate-based
  trigger) → yaw is rotated about the world z to the measured magnetic
  direction, roll/pitch, velocity and position are kept, the yaw covariance is
  rebuilt, `Event::HeadingReset` (Warning). In the test a heading shifted by
  90° came back within 0.1 rad after 5 s.
- **Implementation — gyro saturation:** a finite sample above `gyro_range_rps`
  (35 rad/s; since HL1 a sample its driver flags `gyro_clipped`, or one
  beyond `GYRO_PLAUSIBLE_RPS`) is not integrated; the link of the attitude to the other states is
  cut, and its variance is inflated by σ 0.3 rad at every sample (tilt ≤ 0.25
  rad², yaw ≤ 1 rad²: below the `healthy()` limit, the filter is not reset). The
  attitude becomes invalid and the core goes to failsafe; it converges again
  with GNSS (tested). In the same case Fusion restarts the algorithm; we keep
  the rest of the estimate.
- The scenario schema also failed to build until it named the new event (the
  no-wildcard mapping of A7): `heading_reset`.

## F10 notes — Return (RTL)

- **Flow:** climb in place to the return altitude (home altitude + 10 m; if the
  vehicle is already higher, the current altitude, it does not descend) → go
  home (position cascade, at most 3 m/s, arrival: < 1 m and < 0.5 m/s) → wait 2
  s over home → descend at 0.7 m/s → disarm 1 s after landing. The vertical
  speed integrator is not reset on entry (hover thrust is kept).
- **Home position:** saved at arming if the horizontal position is valid;
  otherwise when the position is first valid while the vehicle is on the
  ground. If the vehicle is armed without GNSS and GNSS arrives in the air,
  there is **no** home (better not to return than to return to the wrong place).
- **Entry:** `Command::ReturnToLaunch` or `SetMode(ReturnToLaunch)`; arming,
  attitude, home and horizontal position are needed (otherwise `NotArmed` /
  `EstimatorNotReady` / `MissingSensorForMode`). If selected on the ground the
  vehicle stays on the ground and disarms.
- **RC-loss chain (same order as PX4):** Hold 5 s (restore if RC returns) →
  Return → if Return cannot be done, Land in place → if there is no position
  either, Descend. If RC returns during Return the action continues; the
  operator takes control by explicitly selecting a mode. If position is lost
  during Return, descend in place without waiting; if attitude is lost,
  Descend.
- **Log schema did not change:** there is no new event or rejection reason (the
  `FlightMode::ReturnToLaunch` tag already existed).
- **SITL** (against true state): on a commanded return the return altitude is
  > 9.3 m (starting from 5 m), landing < 1.5 m from home, touchdown < 1.5 m/s,
  disarm; a return from 14 m goes home without descending (≤ 0.8 m loss); on RC
  loss, 5 s of Hold in place, then Return and landing at home; RTL without GNSS
  is rejected.
- **Deliberate behaviour change:** on RC loss the vehicle now lands at home, not
  in place. Three old tests were updated for this: the F4 faulty-vehicle test
  (observation time 90 s), F5 "lands in place in wind" → "returns home in wind,
  lands within < 2 m of home", F7 "lands after Hold" → "Return after Hold,
  continues even if RC returns".
- **Open:** return altitude, speed and wait time are code constants (waiting
  for the parameter table); no obstacle/terrain awareness; battery and
  geofence failsafes do not trigger Return yet.

## F11 notes — MAVLink 2

- **`crates/mavlink` (`oxi-mavlink`, Apache-2.0, `no_std`, allocation-free):**
  written from the specification (mavlink.io packet serialisation +
  `common.xml`, MIT); no generated code and no other autopilot's MAVLink layer
  was used. v2 unsigned frame, CRC-16/MCRF4XX + CRC_EXTRA, trailing zero
  truncation. The `CRC_EXTRA` constants were computed from the field
  definitions, not from memory, and verified by a test (7/7). Messages:
  HEARTBEAT, SET_MODE, ATTITUDE, GLOBAL_POSITION_INT, MANUAL_CONTROL,
  COMMAND_LONG, COMMAND_ACK.
- **Parser:** recovers from garbage and from a damaged frame, and counts the
  dropped bytes. If a false `0xFD` in the garbage claims a large length, the
  stream parser waits for that many bytes; on UDP the datagram boundary cuts
  this wait with `end_of_datagram()` (a frame is not split across datagrams).
- **`custom_mode` contract:** the flight mode order (the same as the tags in
  the log schema); `oxi_mavlink::custom_mode`. HEARTBEAT `MAV_TYPE` is
  quadrotor, `MAV_AUTOPILOT_GENERIC`; it shows as "generic" in QGC.
- **`sim-runner --mavlink GCS_ADDRESS`** (QGC: `127.0.0.1:14550`): real time
  (`--fast` to speed up). Incoming: COMPONENT_ARM_DISARM, NAV_LAND,
  NAV_RETURN_TO_LAUNCH, DO_SET_MODE, SET_MODE, MANUAL_CONTROL (joystick → RC;
  if silent for 0.5 s the RC is cut → failsafe; in PX4 loss of manual control is
  also RC loss). Outgoing: HEARTBEAT 1 Hz, ATTITUDE 50 Hz, GLOBAL_POSITION_INT
  10 Hz, a COMMAND_ACK for every command (ACCEPTED / DENIED according to the
  core's rejection event; UNSUPPORTED for an unrecognised command).
- **Tests:** a fake GCS arms + AltHold + joystick and climbs above 3 m, with
  the telemetry altitude within 0.5 m of the true state; arming with throttle
  up is DENIED; SafetyOverride when the joystick goes silent; heartbeat on a
  real UDP socket.
- **Open:** not tried with a real QGroundControl (not on this machine). The
  parameter protocol (PARAM_*), mission upload (MISSION_*), SYS_STATUS, signed
  frames and the firmware-side UART link are later packages. The ground station
  OxiDeck is in a separate repository (`abcmakine/oxideck`, ADR-0011) and can
  depend directly on this crate (Apache).

## F12 notes — drivers

- **Layout (plan §6.6, ADR-0007):** one directory per family, one file per
  chip/protocol: `imu/icm42688p.rs`, `baro/{dps310,bmp280}.rs`,
  `gnss/ubx.rs`, `rc/{crsf,sbus}.rs`, `esc/dshot.rs`. Each family has a
  trait (`Imu`, `Baro`, `Gnss`, `Rc`) and a generated enum
  (`ImuDevice`, `BaroDevice`, `GnssDevice`, `RcDevice`). New driver =
  module + manifest entry; new family = trait module + one `Kind` in
  `build/gen.rs` + manifest table.
- **Two attachment kinds:** register chips (`spi`/`i2c`, `create(id, bus,
  sensor)`) and UART stream protocols (`uart`, `create(id, sensor)`, the
  platform feeds bytes with `push(byte, t)` and reports the idle line with
  `idle()`). ESC encoding is not a family: there is nothing to dispatch on.
- **Linkage:** `oxi-board::drivers::DriverCatalog` reads
  `crates/drivers/manifest.toml` as data (Apache crate, GPL driver crate:
  no linking). boardlint rejects a sensor whose `type` is not a driver of
  the family named by its key (`imu0` -> `imu`), a test-only driver, a
  driver on the wrong bus kind, an unknown family, and an unknown UART
  `default`. The old hard-coded `KNOWN_SENSOR_TYPES` list is gone.
- **Sources:** public datasheets / interface descriptions only (clean
  room). Test vectors: BMP280 datasheet worked example (25.08 C,
  100653.27 Pa), CRC-8/DVB-S2 catalogue check value, hand-computed DShot
  and UBX checksums. ICM-42688-P and DPS310 traces are written from the
  datasheets and must be replaced by recordings from hardware.
- **Choices:** ICM-42688-P ±2000 °/s, ±16 g, 1 kHz, data-ready polled;
  DPS310 32 Hz 8x pressure / 1x temperature; BMP280 normal mode 16x/2x,
  IIR 16 (~26 Hz); UBX NAV-PVT at 10 Hz, configured with both CFG-VALSET
  (M9/M10) and legacy CFG-MSG/CFG-RATE (M8); SBUS 18 channels with
  failsafe/frame-lost; CRSF 16 channels + link statistics (RSSI, LQ,
  LQ 0 = failsafe).
- **Open:** DPS310 temperature erratum, BMP280 soft reset (needs a delay
  on I2C), UART baud configuration of the GNSS, CRSF telemetry, DShot
  telemetry decoding, the F405 MCU table lacks USART2/3 pins (so the
  sample board cannot show CRSF/UBX ports yet), sensor behaviour models in
  `sim/sensors` per driver (plan acceptance rule), firmware integration
  and size measurement (F15).

## F13 notes — compliance v1

- **Crate:** `core-compliance` depends on `core-types` (+ `libm`) only, so it
  can be analysed on its own (plan §6.4; enforced by the `bagimlilik` gate).
  Configuration types (`ComplianceConfig`, `GeofenceConfig`, `FenceAction`,
  `RemoteIdReport`) live in `core-types` next to the verdict types.
- **Order in `step`:** estimator -> compliance -> commands -> supervise ->
  control. Arming therefore sees this step's verdict.
- **Geofence:** cylinder around home: `max_radius_m` (zone 0), `max_alt_m`
  above home (zone 1), `margin_m` buffer. Defaults 300 m / 120 m / 5 m,
  action Return. `Unknown` (no home or no position) is never "inside".
- **Prevention, not warning (SHT-İHA):** in AltHold, PositionHold and Return
  the outward speed and the climb rate are capped by `1/s x (distance to a
  stop line half a margin inside)`, so the vehicle comes to rest inside.
  SITL: full stick for 25 s stops between 34 and 40 m on a 40 m fence; full
  climb stops under a 20 m ceiling. Return never climbs above the ceiling
  minus the buffer.
- **Breach (Stabilize, wind, overshoot):** `GeofenceBreach{zone}`, then the
  forced action: Return if home and position exist, else Land in place.
  While outside, Stabilize/AltHold/PositionHold requests are refused with
  `ComplianceDenied`; back inside, `GeofenceRestored` and the operator may
  take over. On the ground only the event is raised.
- **PX4 / ArduPilot parity (from their public documentation, no code
  read):** PX4 `GF_ACTION` + "outside geofence" pre-arm check; ArduPilot
  `FENCE_ACTION` with fence avoidance in position modes. Stricter than both:
  no operator override while outside (regulation).
- **Remote ID:** `remote_id_required` (firmware default yes, SITL no). The
  platform delivers `Inputs.remote_id` (transmitter health). `Pending` until
  the first healthy report; `Failed` on an error report or 3 s of silence
  after broadcasting (`RemoteIdFailed` once). Arming needs `Broadcasting`;
  in flight a failure is an alarm only.
- **Log schema v5:** header carries `ComplianceConfig`, each step the
  Remote ID report; events 14 `RemoteIdFailed`, 15 `GeofenceRestored`.
- **Open:** polygons and exclusion zones (`MAX_GEOFENCE_ZONES`), minimum
  altitude, MAVLink `FENCE_*` / `OPEN_DRONE_ID_*` messages, the İHATTYS
  adapter, a Remote ID transmitter on the firmware side (until then the
  firmware still cannot arm).

## F14a notes — parameters

- **`oxi-params`:** a table is `&'static [ParamDef; N]` (name <= 16 ASCII,
  default fixes the type, min/max, `disarmed_only`, unit, description) plus
  a value array; `Copy`, no allocation. A change is applied only if the name
  is known, the type matches exactly (no silent int/float conversion), the
  value is finite and in range, and the parameter may change while armed.
- **Storage image** (`encode` / `load`): magic `OXP1`, count, `(name, type,
  value)` entries, CRC-32. Names are stored, so a newer or older table loads
  what it recognises and skips the rest (invalid values keep the default).
  The platform writes it to flash (F15).
- **Autopilot table** (`core_autopilot::params`): `STAB_TILT_MAX`,
  `STAB_YAW_RATE`, `ALT_VEL_UP`, `ALT_VEL_DOWN`, `POS_VEL_MAX`,
  `POS_TILT_MAX`, `RTL_RETURN_ALT`, `RTL_LOITER_T`, `RTL_CLIMB_VEL`,
  `FS_HOLD_T`, `FS_DESCENT_VEL`, `DISARM_IDLE_T`, `RC_TIMEOUT_T`
  (disarmed only). Defaults equal the former constants, so behaviour is
  unchanged. PX4 equivalents are named in each description. Order is the
  MAVLink `param_index`; append only.
- **Determinism:** start-up values are in the log header (schema v6, as
  `(name, value)` pairs); in-flight changes are `Inputs::params` and thus in
  every step record. Replay reproduces both.
- **MAVLink:** `PARAM_REQUEST_LIST` sends all values, `PARAM_REQUEST_READ`
  one (index or name), `PARAM_SET` is applied by the core and answered after
  the step with the value in effect (a refused change reads back the old
  value; unknown names get no answer). Integers would be sent C-cast as
  `MAV_PARAM_TYPE_INT32`; all current parameters are `REAL32`. CRC_EXTRA of
  the four messages computed from their field definitions in a test.
- **Not parameters (on purpose):** geofence limits stay in
  `ComplianceConfig` (the fence will be set through the MAVLink fence
  protocol, not as loose parameters), controller gains (need tuning
  guidance first).
- **Open:** flash persistence on the board (F15), OxiDeck parameter editor,
  gains as parameters, QGC parameter metadata file.

## F14b notes — missions

- **Items** (`core_types::MissionItem`): `Takeoff{alt_m}`, `Waypoint{lat_1e7,
  lon_1e7, alt_m, hold_s, accept_radius_m}`, `Land`, `ReturnToLaunch`.
  Heights are above home (MAVLink `GLOBAL_RELATIVE_ALT[_INT]`); other frames
  are refused with `UNSUPPORTED_FRAME`.
- **Upload is atomic:** the bridge runs the MAVLink handshake and gives the
  core the whole list in one step (`Inputs::mission`, logged); `core-mission`
  stores it only if every item is valid, else the old mission stays
  (`MissionRejected`). No replacement while Mission is active (`Busy`).
- **Projection:** waypoints are converted with the estimator's own origin
  through `core_types::geo::LocalOrigin`, now shared by both, so targets
  and estimate cannot drift apart.
- **Mission mode (PX4 cause and effect):** needs armed, home and position,
  geofence `allows_autonomous`; on the ground the first item must be a
  take-off. Take-off done within 0.5 m of the height; a waypoint is reached
  inside its acceptance radius and 1 m vertically, then holds `hold_s`.
  `ReturnToLaunch` hands over to Return; after the last item the vehicle
  holds there (`MissionFinished`). RC loss -> failsafe (Hold then Return),
  attitude loss -> descend, position loss -> land in place. Mode switch to
  Mission resumes at the current item; `MissionPause` -> PositionHold.
  Geofence limits and the ceiling apply as in the other position modes.
- **SITL:** take-off to 8 m, two waypoints 20 m apart passed within 2.5 m,
  Return, landed within 1.5 m of home and disarmed.
- **Open:** cruise speed is the PositionHold hold limit (3 m/s) - a
  `MIS_SPEED` parameter; yaw along the track; loiter/spline/DO_* items;
  mission persistence across reboot; geofence and rally items over the
  mission protocol (`mission_type`); a real QGC test.

## F15 notes — firmware, checked against the plan

- **Plan check (2026-11-11):** core purity, enum dispatch, tiers, async-free
  control loop (ADR-0002) hold. ADR-0008 says **one binary, board behaviour
  from a runtime definition**: the firmware must not hard-code a board's
  pins. F15 therefore starts with the board image (F15a); F15b configures
  peripherals from it at boot. Plan §6.6 boot check (driver compiled in,
  WHO_AM_I, readable error on the GCS) is part of F15b.
- **Board image** (`OXB1`, version 1): uid, MCU, buses (kind, instance,
  pins with AF, SPI DMA), UARTs (pins with AF, boot function), sensors
  (family, driver id, bus, cs/int, I2C address, rotation), outputs (group,
  protocol, pin with AF, timer, channel, DMA). The firmware needs neither
  the MCU table nor the solver: boardlint already decided everything. The
  image goes to its own flash sector, so a new board needs no rebuild.
- **Embassy version:** the plan says "pin to a git revision" (pre-1.0);
  crates.io releases (embassy-stm32 0.6, embassy-executor 0.10) with the
  committed `crates/firmware/Cargo.lock` give the same reproducibility.
- **Order:** F15b motors stay off (first flash is sensors and telemetry
  only); DShot output is F15c after a props-off bench check.

## F15b notes — first flash and WCET

- **First flash (2026-11-12, GEPRC GEP-F405-HD v1):** dfu-util 0.11 outside
  the repository, WinUSB on the STM32 bootloader (installed by the owner
  with Zadig). Board image to `0x080E0000`, firmware to `0x08000000`.
- **Bug found on hardware:** the control interrupt ran `step()` inside a
  global critical section, blocking USB for the whole step; Windows saw
  the CDC port vanish. Fixed: the control state is owned by the TIM6
  handler alone (handed over once before the timer starts), no critical
  section; TIM6 priority above USB (ADR-0002).
- **WCET (plan Phase 1 open question 1), measured with the DWT cycle
  counter, board at rest, IMU only:**

  | Build | typical | worst | overruns |
  |---|---|---|---|
  | all `opt-level = "z"` | 2031 us | 3115 us | many |
  | control crates `opt-level = 3` | 632 us | 869 us (1025 after ~1 h) | 0 at first |
  | + block-sparse covariance prediction | 403 us | 789 us | 0 |

  Host profiling (sim-runner `timing` test) showed `Φ·P·Φᵀ` taking about
  two thirds of a step: two dense 15x15 products although Φ has only 7
  non-zero 3x3 blocks besides the identity. `nav::propagate_cov` multiplies
  those blocks (`M = P + A·P`, `M + M·Aᵀ`) and `nav::add_process_noise`
  adds Q in place; both are tested equal to the dense forms. The worst
  case (about twice the typical step) likely comes from the 100 ms pseudo
  updates with numeric Jacobians; next candidate.

  The control path now fits the 1 ms period with ~20 % margin at worst
  and ~60 % typical.
  Margin will shrink with baro/GNSS/mag updates; next: profile the
  estimator update and consider a lower estimator rate or fewer numeric
  Jacobians before adding sensors.
- **Overrun guard:** a step that outlasts its period drops the missed
  period and leaves the next one empty, so I/O always runs and the
  overrun count reaches the ground station.
- **Reboot to DFU** over MAVLink (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`,
  param1 3) works: later flashes need no BOOT button.

## E14 notes — ESC identification (ADR-0018)

- **Plan check:** ADR-0011 holds (MAVLink 2 stays the OxiDeck contract;
  MSP comes only with E15, for third-party tools); ADR-0002 holds (the
  link is an interrupt, not async; the session task only feeds bytes);
  ADR-0003 holds (`oxi-esc` has no HAL; the core gets one boolean input).
  Naming: the brief's "E1" is roadmap **E14** (E1..E13 were taken); its
  "E2" is E15, the OxiDeck card E16.
- **Arming block, how it reaches the core:** `Config::platform_fault` is
  fixed at boot, so it cannot carry a state that comes and goes. A new
  input `Inputs::motor_outputs_held` (set by the control interrupt every
  step from `escid::held`) and a reject reason `OutputsHeld` (checked after
  `PlatformFault`, before `MotorOutputs`) refuse the RC switch and the
  ground station alike, and the log carries it (schema 13: end of the
  `STEP` record; `BLOCK` mask bit 11 without payload; normal `LOG_MODE`
  logs it on change), so a replay refuses the same arms. A firmware-only
  refusal would have missed the RC switch, which reaches the core directly.
- **Handover race:** the session sets `REQUEST`; the step that sees it
  already has `motor_outputs_held` set; the grant comes after a step that
  ended disarmed (`escid::after_step`), so an arm in the step before the
  request is caught (the request is denied) and none can happen after.
- **Timer:** TIM7 (basic, no pins). TIM1/3/8 are the motor timers in the
  MCU table (a later DMA DShot), TIM5 is Embassy's time driver, TIM6 the
  loop. Five ticks a bit because 84 MHz / 96 kHz is exact (875) and the
  samples land at 40-60 % of a bit.
- **Desk run (USB only, ESCs unpowered), 2026-11-17:** four `no answer`,
  session 3141 ms, worst step during the session 416 us, 0 overruns, the
  TIM7 tick at most 168 cycles (1 us), DShot frames counting again after.
- **Bench run (battery in, propellers off), 2026-11-17, owner:** all four
  ESCs answer, twice the same: `Bluejay 0.19 L206 EFM8BB51 B_X_30`, session
  2895 ms, 0 overruns. After the session, without cycling the battery, the
  vehicle arms and the motors spin (RUN returns Bluejay to its firmware).
  An arm request during the session is refused (`arm refused: ESC link in
  use, wait 5 s`). After a battery power cycle the result is the same.
  Armed after a session: worst step 577 us, 0 overruns.
- **Link lost during a session:** the host port was closed 150 ms after
  the command; the session ended by itself after 868 ms (`ended early`, no
  ESC asked), telemetry came back when the port reopened, and the motors
  spun on the next arm. Pulling the cable by hand inside the 3 s session
  was tried twice and missed the window both times, so the physical pull
  **during** a session is still not seen.
- **Found on the way: USB silent after a cable pull.** With a battery
  keeping the board alive, pulling the USB cable and plugging it back left
  the link silent until a reboot (port opens, 0 bytes, commands are not
  heard either, so the board cannot even be sent to the bootloader).
  - **Root cause** (read in the driver, embassy-usb-synopsys-otg 0.3.3,
    confirmed by a second read): a packet handed to the USB core stays
    enabled (`DIEPCTL.EPENA`) until the host takes it, and the driver's
    write waits for that bit before the next packet. Software cannot clear
    it; only a finished transfer or an endpoint disable does. The board
    does not sense VBUS, so a pull is only a suspend; at the bus reset
    after the re-plug the driver rewrites the endpoint registers and
    flushes the FIFOs but never disables the endpoint, and the stack does
    not disable endpoints on a reset either. The bit stays set with an
    empty FIFO and every later write waits for ever. Closing the host's
    port does not trigger it: the host takes the waiting packet when the
    port opens again. Upstream fixed this on its main branch (abort on bus
    reset, wake the writers); no released version has it.
  - **First attempt, not enough:** a 100 ms timeout on the packet write
    alone. The link task no longer hung, but the stuck bit was still
    there, so nothing was sent after the re-plug (bench, battery in, real
    cable pull: 0 bytes).
  - **Fix:** `abort_usb_in_transfers` cancels the stale transfer the way
    the core asks for it (NAK, wait for it to hold, disable, wait for the
    core to let go, flush that FIFO; each wait at most 2 ms). It runs at
    every bus reset (`UsbResetHook`, an embassy-usb handler) and, as a
    backstop, when a packet write times out after 100 ms
    (`USB_WRITE_TIMEOUT`). Status slot 7 counts the aborts (`ua N`).
  - **How others do it:** Betaflight bounds every USB write (2 ms / 50 ms)
    and drops the data; ArduPilot writes without blocking; PX4 watches a
    VBUS pin and tears the port down. ST's device library does not wait
    for the bit before a new transfer, so it never hangs there.
  - **Bench tool:** `PREFLIGHT_REBOOT_SHUTDOWN` param1 98 takes the board
    off the bus for two seconds (soft disconnect) and brings it back, with
    a packet waiting: the cable pull without a hand or a battery.
  - **Verified on the board, 2026-11-17:**
    - Soft replug on the desk (no battery), fix in: telemetry back after
      the two seconds (39 kB in 22 s), 0 overruns.
    - The same build with only the abort switched off: 0 bytes after the
      soft replug, the board had to be unplugged. So the stuck transfer
      is the cause, and the soft replug reproduces the fault.
    - Port open for 70 s: the abort counter does not move (805 to 805);
      it only counts while the host is not reading (about 10 a second).
    - Real cable pull with a battery in (owner): telemetry back after the
      re-plug without a reboot (uptime 112 s, RC frames arriving).
  - **Not verified:** a cable pulled by hand during an ESC link session.
- **Not verified:** BLHeli_S and AM32 on real ESCs (simulated bootloader
  only); AM32 128K parts (address shift) and Atmel settings are not read.
  Bench procedure: [ESC link](book/src/subsystems/esc-link.md).

## E21 notes (2026-11-18): analog OSD (ADR-0027)

- **Plan check:** nothing in the plan or the ADRs names an OSD; the step is
  new (roadmap E21). ADR-0002 and ADR-0026 hold: no work moved into the
  control interrupt, the step reads nothing new, `hotpath` passes on the
  unchanged baseline. ADR-0003/0004: the new crate `oxi-osd` is GPL and
  outside the core; the driver is in `oxi-drivers`; the core sees neither.
  ADR-0006: the OSD settings are not core parameters, change nothing the
  core computes, so they are neither logged nor replayed (stated, not a
  deviation). ADR-0008: bus, chip select, clock and presence only in
  `boards/*.toml` and the image record `TAG_OSD`. Roadmap E1 (power-safe
  store) must now cover two records in the sector.
- **Board:** INAV's target for the GEPRC (reading log) puts the MAX7456 on
  SPI1 (PA5/PA6/PA7) with CS PA4, alone on that bus; the board file had it
  in its "not listed" comment. `[bus.spi1]` + `[osd]` added; boardlint's
  picks for every other request are unchanged (motor DMA, both bdshot
  captures on DMA2 streams 1 and 2; SPI1 takes DMA2 streams 0 and 3, which
  the firmware does not use: the SPI is blocking).
- **Settings storage, decided (ADR-0027 options a..e):** a table of the
  platform's own (`ParamSet<17>`, 367 B stored) in a second record of the
  parameter sector, saved with the core's by every Save; served as
  MAVLink component 157. The core's table, its log header and its store
  are untouched; no core parameter was added.
- **Ground-station contract:** ADR-0027, and the MAVLink page of the book.
  OxiDeck today keys `PARAM_VALUE` by index only and takes the first
  heartbeat's component as the vehicle: the OSD component sends no
  heartbeat and answers only requests addressed to 157, so OxiDeck as it
  is sees nothing new; the OSD page must keep component 157's values
  apart.
- **Step code:** two first attempts changed the step and were rewritten,
  not accepted: reading `rc::FRAME.latest()` from the OSD made the
  inlined copy in `TIM6_DAC` an out-of-line call (the OSD now reads the
  RC task's atomics: `rc::link_quality`, `rc::channel_us`), and `libm`'s
  `floorf` plus a `u32` shift in the SPI clock choice made the step's
  `roundf` call a new `Shr::shr` (now hand rounding and a division loop).
  What is left: `TIM6_DAC` 2260 -> 2275 instructions, the same
  instructions with other registers and stack slots (the data layout
  moved); inside the gate's tolerance, the baseline is not rewritten.
- **Cost bound:** one blocking flush call at most 128 bytes (SPI1 at
  5.25 MHz: about 0.2 ms on the wire), at most 4 per 100 ms frame with a
  yield between; a frame with a few changed numbers writes about
  40 bytes. Measured on the board: not yet (the status line shows the
  longest call).
- **Board (GEPRC F405, 2026-11-18, USB power, no battery, no camera
  power):** the chip answers on SPI1 at 5.25 MHz, mode 3: status line
  `osd pal auto no cam frames 434 re 0 spi 682us` (the 682 us is the
  longest flush call as the I/O task saw it, pre-emption by the control
  interrupt included). The step is unchanged: load 25 %, worst 483 us
  (`i43 a373 l2 m49`), no overruns, core parameters loaded from flash.
- **Settings over MAVLink (same board, 2026-11-19, through OxiDeck's
  `feat/osd-page`):** component 157 lists 18 of 18, `OSD_STATUS` 2;
  `OSD_ALT_POS` set to column 10, row 5 answers 1194; 1535 is refused
  and the answer keeps 1194; Save restarts the board (`params: saved and
  loaded`), the OSD value reads 1194 again and the core's table is whole
  (93 listed, `MOT_IDLE` 0.055 kept). The board is left with the height
  element at column 10, row 5.
- **Not verified:** the picture itself (needs the VTX, so a battery), the
  black-level and standard handling with a camera, the brown-out
  recovery, the Betaflight glyph codes on the chip's font. Bench procedure: book page *Analog OSD*.

## B13 notes (2026-11-18): the step's cost does not move with switched-off code (ADR-0026)

- **Why:** the B11 regression (+25 us a step with `MOT_BIDIR` 0, no
  source change to the plain path). Owner's rule: a driver or feature that
  is off must not change the step's cost; if it does, the host finds out.
- **Plan check:** ADR-0002 holds (nothing moves out of the TIM6
  interrupt); ADR-0003 holds (no crate dependency changes; the tool is a
  host tool, Apache-2.0); the DShot edge table, duty, `LEAD` and the WARM
  pass are unchanged, and `dshot::frame` disassembles to the same 52
  instructions as before.
- **Done:** no machine outliner in the firmware build; `Motors::update`,
  `Dshot::send`, `TimerPwm::set` out of line with index loops; the
  warm-up table read through a volatile load in both DShot paths (no
  `black_box`); the interrupt's worst-step record an index loop. New gate
  `hotpath` (`tools/hotpath`, baseline `tools/hotpath/baseline.txt`).
- **Measured (host builds, GEPRC default, flash = vector table + text +
  rodata + data), on a68897c = 280092 B:** `opt-level = 3` for
  `platform-embassy` +4296 B (and `dshot::frame` 52 -> 60 instructions),
  `oxi-drivers` +2620 B, `firmware` +136356 B (`TIM6_DAC` 2810 -> 4082
  instructions), the three +146528 B, every crate on the step path
  +149968 B; no machine outliner +2992 B (210 fragment call sites in the
  step -> 0). Chosen: no outliner + discipline + gate (ADR-0026 table).
- **Gate numbers:** current tree: `TIM6_DAC` reaches 166 functions, 35623
  instructions, 113422 B, 1107 call sites; `TIM6_DAC` itself 2260
  instructions (2810 before), `Motors::update` 463, `Dshot::send` 84,
  `dshot::frame` 52. With 8b2d0f7's `dshot.rs` (temporary worktree): fails,
  35699 instructions (+0.2 % only), `Motors::update` 463 -> 860, new
  `Enumerate::next` (4 sites) and `black_box` (2 sites). The Crazyflie
  build passes against the same baseline (same code, other link
  address).
- **Robustness check:** a copy of the interrupt's `WORST.iter().zip(..)`
  in a telemetry function made the interrupt call `Zip::next` (gate
  failed); with the interrupt's loop as an index loop the same change
  leaves the step's code identical.
- **Board (GEPRC F405, 2026-11-18, no battery, disarmed, `MOT_BIDIR` 0):**
  load 1 s average 25 %, worst step 483 us (`i43 a372 l2 m49`), no
  overruns in 40 s. 385a178 read 25 %, 489 us, `m58`.
- **Still fragile (guarded, not changed):** small generic helpers compiled
  at `z` called from the step (`core::array::index`,
  `RangeInclusive::contains`, `EventQueue::iter`, `Topic::latest`,
  `borrow_ref`); `libm`'s `sinf`/`cosf`/`sincosf`/`cbrtf` and
  `Quat::to_euler` use soft-float `f64` inside the step.

## B9 notes — load rule

- **Plan check:** ADR-0002 holds (the step stays in the 1 kHz TIM6
  interrupt; only an add a step and a division a second are added);
  ADR-0003 holds (the core gets one boolean input, the averaging lives in
  `oxi-board`, no HAL in the core); ADR-0012 point 4 holds (one fusion
  source a step); ADR-0018's path for `motor_outputs_held` is reused.
- **Decision (owner, 2026-11-17):** judge load the INAV and Betaflight way.
  INAV refuses to arm when its average system load is at or above 100 %
  and treats a single late task as jitter. Oxipilot: the control
  interrupt sums the step durations over 1000 steps
  (`oxi_board::load::LoadWindow`); the average, as a percentage of the
  1000 us period, goes out as status slot 16 (`load 1s avg 20% max 23%,
  arm limit 80%`). A window at or above 80 % (`OVERLOAD_PERCENT`, a
  constant, not a parameter) sets `Inputs::system_overloaded`; a window
  below clears it. The core refuses every arm while it is set
  (`RejectReason::SystemOverloaded`, wire code 23, checked after
  `OutputsHeld`; "arm refused: system overloaded"), the RC switch and the
  ground station alike. An armed vehicle is never disarmed by it; a late
  step stays a counted overrun.
- **Log:** schema 14, `system_overloaded` at the end of a `STEP` record
  and as `BLOCK` mask bit 12 without payload; normal `LOG_MODE` logs it on
  change. A replay refuses the same arms (test
  `replay_refuses_the_same_arm_while_the_loop_was_overloaded`).
- **Telemetry:** a new slot (16, the rotation is now 17 s) instead of
  extending the `loop us` line: that line cannot surely hold more within
  50 characters, and OxiDeck parses it (`last (\d+) max (\d+) overruns
  (\d+)(?: imu err (\d+))?`), so it stays as it was. The firmware sends
  no `SYS_STATUS`, so its `load` field is not filled.
- The average-load rule does not replace the principle that heavy work is
  spread so it does not meet in one step (ADR-0012 point 4), and the
  worst-step line stays.
- **Measured on the board, 2026-11-17 (GEPRC F405):** on the desk (USB
  only) the 1 s average is 24 %, worst step 484 us, 0 overruns. Armed
  with a battery, motors spinning, propellers off: the highest window
  since boot is 37 %, worst step 567 us, 0 overruns. B9 is judged
  sufficient for the first flight on these numbers. Re-measure when
  position flight (GNSS position, missions) is added.
- **Not verified on the board:** the refusal itself. Nothing on the bench
  drives the loop to 80 %, so "arm refused: system overloaded" is covered
  by the host tests and the replay test only.

## E17 notes — effectiveness-matrix allocation (ADR-0019)

- **Plan check:** plan §5.6 foresees `effectiveness(...) -> Matrix<CTRL_DIM,
  ACT_DIM>` and `allocate(wrench, sat)`; this is that form. ADR-0016 §2
  (the closed-form mixer) is replaced; ADR-0016's presets stay the only
  geometry source; ADR-0007 holds (`Vehicle::effectiveness` is a match, no
  trait object); ADR-0015 output roles are unchanged. No deviation from the
  owner's brief except: a missing mixer reuses `RejectReason::MotorOutputs`
  (a new reason would have been a log schema change for a case the presets
  cannot reach).
- **What changed:** `core_vehicle::Effectiveness` (6 x 8, metric) and
  `MultirotorParams::effectiveness`; `core_allocation::Mixer` (pseudo-inverse
  once in `Autopilot::new`, dependent rows dropped in PX4's priority order,
  `MixerError` instead of a panic), `Mixer::allocate` (sequential
  desaturation, `Airmode`), `allocate_multirotor`, `Allocation::unallocated`.
  New parameter `ALLOC_AIRMODE` (default 1, disarmed only; 65 parameters).
  `allocate_quad_x` stays as a test oracle (`core-allocation/src/oracle.rs`).
  Log schema unchanged: the allocation is not logged, the logged outputs keep
  their form.
- **Tests:** B against `torque_from_thrusts` and `B · M = I` for every frame;
  degenerate matrices (dead column, all zero, NaN/inf entry, no actuator,
  dependent yaw) give an error; 20 000 seeded demands per frame against the
  old mixer: 82 240 of 120 000 saturate, max thrust difference 2.9e-6 N
  unsaturated and 5.7e-6 N saturated, no saturation flag different; limits
  hold for NaN, infinities and `f32::MAX` in all three airmodes; one
  targeted test per airmode; in the core, a vehicle with no mixer cannot
  arm and `ALLOC_AIRMODE` 0 gives less roll than 1 near idle. All gates
  pass, the JSBSim one included; SITL flight tests and the four scenarios
  pass with no threshold moved; a fresh `sim-runner --alt 10 --duration 8
  --log` replays identically (8000 steps, 0 mismatches).
- **Per-step cost** (estimate, not measured on the board): about 50
  multiply-adds to mix, two two-pass desaturations over 4-8 motors (a
  division per motor out of range), 48 multiply-adds for the achieved
  wrench, the same square roots as before; roughly 150-250 float operations
  against about 60 for the old mixer. The inverse costs nothing per step.
- **Part 0, the bench report "a roll command did not change the motors
  enough":** the allocator is not the cause. Measured on the host (core in
  Stabilize, bench profile, still IMU, baro present as on the GEPRC board,
  full right roll stick):
  - Below about 37 % throttle the vehicle counts as landed (take-off needs
    90 % of the model's hover thrust, a climb or a 0.5 m rise when a
    height estimate exists), and landed means zero torque: all four motors
    equal (0.114 at 1050 us, 0.192 at 1300 us). The roll stick moves
    nothing at all. Without a baro the stick above the bottom counts as
    take-off and the differential appears at once.
  - At 1400 us (not landed) the first step gives 0.163 / 0.249 (about 170
    DShot steps between the sides), which is what the allocator should
    give for INDI's 1.83 N·m (2.59 N per motor). Over 3 s it shrinks to
    0.203 / 0.221 (about 36 DShot steps).
  - Why it shrinks: the motor model and so INDI's torque estimate and the
    thrust-gain learning are fed the bench-scaled commands
    (`last_actuators` after `bench_scale`). The model then sees far less
    thrust than the 1 g the IMU reads, learns a thrust gain towards 5
    (4.78 after 3 s) and the collective grows to 92 N; with limits five
    times wider the same torque is a smaller command difference. Without
    the bench profile INDI winds up instead (no rotation follows) and the
    sides saturate at 0.08 / 1.00 within 0.2 s.
  - So the limits come from the landed rule and from the bench profile's
    interaction with the motor model and gain learning, not from the mixer
    or the square root.
  - **Fixed (owner's approval, 2026-11-17), bench profile only:** the
    thrust gain is not learned, and landed no longer zeroes the torque in
    the stick modes (Manual, Stabilize, AltHold, PositionHold). Left
    side minus right side after a full right roll stick, first step and
    after 3 s (command units, DShot steps at 1999 a unit):
    1050 us 0 -> 0.139 / 0.147 (278 / 294); 1300 us 0 -> 0.102 / 0.115
    (205 / 230); 1400 us 0.086 / 0.018 before, 0.085 / 0.093 now
    (170 / 187); the gain stays 1. Tests:
    `on_the_bench_a_roll_stick_moves_the_motors_at_low_throttle`,
    `on_the_bench_the_roll_difference_does_not_shrink_and_the_gain_stays`,
    `off_the_bench_a_landed_vehicle_keeps_equal_motors_and_the_gain_learns`.
  - **Left as is:** the motor model keeps getting the bench-scaled
    commands. They are what the ESCs get, and they keep INDI's on-desk
    demand proportional (about 2 N·m for a full stick); the allocated
    commands would let INDI wind up to the 30 % cap within 0.2 s, as it
    does with the profile off. Also unchanged: landing detection, the
    idle disarm (stick at the bottom), the climb and velocity resets on
    the ground, the 30 % cap and the 60 s limit; Return, Mission and Land
    still cut the torque when landed. Not run on the board.
  - **Flight unchanged:** an 8 s SITL log (`--alt 10 --duration 8`)
    written by the core before the change replays on the new core with 0
    mismatches in 8000 steps, and the same run with the new core writes a
    byte-identical log; all flight tests and scenarios pass with no
    threshold moved.
- **On the board, GEPRC F405, 2026-11-17** (build with `main` merged in,
  so with the load rule):
  - Desk, USB only: last step 214 us, longest 485 us, 1 s load 24 %,
    0 overruns. The same as before the new mixer (24 %, 484 us).
  - Armed, battery in, motors spinning, propellers off: 1 s load 36 %,
    longest step 603 us (567 us with the old mixer), 0 overruns.
  - Roll stick at the lowest throttle (bench profile, Stabilize then
    Manual), from `SERVO_OUTPUT_RAW`: centred, all four outputs at
    1080 us. Full right: outputs 1 and 2 at 1223 us, 3 and 4 at 1080 us.
    Full left: 3 and 4 at 1223 us, 1 and 2 at 1080 us. The difference of
    143 us matches the host figure (0.139 to 0.147 of the range) and held
    for the three seconds the stick was held. Before the bench rules the
    difference at this throttle was zero.
  - **Bench check, 2026-11-17** (owner on the bench, propellers off,
    bench profile, Stabilize):
    - The owner confirmed by eye that the roll direction is correct: a
      right roll stick speeds up the left-side motors, outputs 1 and 2.
    - Hand tilt at the lowest throttle, `SERVO_OUTPUT_RAW` outputs 1..4
      (idle 1080 us, bench cap 1300 us): level 1108/1100/1094/1080; nose
      up 36 deg 1237/1100/1234/1080; nose up 68 deg 1295/1226/1227/1080;
      nose down 30 deg 1080/1229/1108/1234; 43 deg right side down
      1080/1151/1273/1207; 27 deg left side down 1193/1262/1150/1080.
    - Sticks, airframe level: roll full right / left +143 / -137 us
      between the sides; pitch stick +66..+108 / -61..-114 us between the
      front and rear pairs.
    - **Finding:** after a yaw stick input the yaw term stays on the
      outputs (110..125 us between the diagonal pairs): Stabilize held a
      heading target that the airframe cannot reach on the bench, and at
      steep pitch the heading error also showed up as body roll. This led
      to the `STAB_YAW_HOLD` option (E18 notes). Later the same day the
      steady-looking difference turned out to be a 35..45 Hz yaw limit
      cycle aliased by the 8 Hz telemetry (E18 correction, E19). Also: at the lowest
      throttle the yaw stick moves the motors by only 1..16 us
      (`ALLOC_AIRMODE` 1 lifts the motors for roll and pitch only), 100..200
      us once the throttle is raised.
    - Board parameters changed on the bench: `RC_MODE3` and `RC_MODE4` set
      to 2 (Stabilize on the middle switch position) and saved. A
      `PARAM_SET` alone is not kept across a reset; `PREFLIGHT_STORAGE`
      param1 1 is needed (the parameters page of the book says so).
  - **Not verified:** that outputs 1 and 3 are the rear motors (pitch
    order by eye; roadmap A7 for the motor test and spin direction); a
    throttle above the landed threshold.
- Size: see the size history (E17 row).
- **Not done (by the brief):** motor failure (mask and rebuild), fixed
  wing, PX4's 15 % yaw margin.

## E18 notes — yaw as a rate in Stabilize and AltHold

- **Plan check (deviation recorded):** no ADR fixes heading hold in
  Stabilize. The book's mode table already said "sticks give tilt, yaw rate
  and collective thrust", while the code (F1/F2) held a heading target
  integrated from the yaw stick, as PX4's Stabilized does. The default now
  follows Betaflight and INAV angle mode instead: the yaw stick is a yaw
  rate, nothing holds the heading. This is a deviation from the
  PX4-parity rule of F7 for these two modes only; the PX4 behaviour stays
  available as `STAB_YAW_HOLD` 1. Why: on the bench (2026-11-17, E17
  notes) a heading target the airframe cannot reach left 110..125 us of
  yaw torque on the outputs and distorted the tilt response.
- **What changed:** parameter `STAB_YAW_HOLD` (int, 0..1, default 0, may
  change while armed; 66 parameters). 0: in Stabilize and AltHold the
  heading target `yaw_sp` follows the measured heading every step, and
  `AttitudeController::update_yaw_rate` takes roll and pitch from the
  attitude error and the yaw rate target from the stick alone (clamped to
  the yaw rate limit); a centred stick only damps the yaw rate. 1: as
  before. PositionHold, Mission, Return, Land and the failsafe landing
  always hold the heading; Manual (rate on all axes) is unchanged.
  Because `yaw_sp` follows the heading, entering a heading mode, or
  switching the option to 1 in flight, starts from the current heading.
- **Tests:** `by_default_a_yaw_stick_pulse_leaves_no_yaw_torque_when_the_vehicle_did_not_turn`,
  `with_yaw_hold_the_heading_of_before_the_pulse_is_held`,
  `by_default_a_hand_turned_airframe_gets_no_sustained_yaw_torque`,
  `switching_yaw_hold_on_after_a_hand_turn_holds_the_new_heading_without_a_jump`,
  `position_hold_keeps_its_heading_whatever_the_yaw_hold_option`,
  `a_heading_mode_entered_from_rate_only_stabilize_starts_at_the_current_heading`
  (core-autopilot, bench desk and SITL configuration);
  `with_yaw_as_a_rate_a_heading_error_asks_for_no_yaw_torque`
  (core-control).
- **Firmware, same branch:** `PREFLIGHT_REBOOT_SHUTDOWN` param1 1 is a
  plain reboot (system reset): ACK first, reset about 50 ms later, DENIED
  while armed or during an ESC link session (re-checked before the reset).
- **Not done / not verified:** not flashed, nothing run on the board;
  yaw response with the option at 0 not flown.

- **Correction (2026-11-17, later the same day):** the 110..125 us yaw
  difference of the E17 bench check was **not** (or not only) the held
  heading. It is a yaw **limit cycle** of the rate loop, at about 35..45
  Hz on the board, which the 8 Hz motor telemetry (`SERVO_OUTPUT_RAW`)
  aliased into a steady-looking 100..150 us diagonal difference. Measured
  on the board (props off, Stabilize): yaw-rate standard deviation 0.05
  deg/s with the motors off, 12 deg/s while cycling, 0.4..0.8 deg/s with
  the yaw stick holding the output to one side (the cycle stops while the
  output sits at a limit). A host table refuted bias integration: a 0.2
  deg/s gyro bias gives only 1..9 us. The cause, reproduced on the host
  and then in SITL (E19): the firmware flew the 2 kg reference model,
  whose yaw inertia is about 13 times a 5-inch's; with props off the only
  yaw torque is the rotors' spin-up reaction, and with the motor lag, a
  few ms of delay and the 30 Hz filter the increment loop gain is above 1.
  `STAB_YAW_HOLD` 0 is still right (no heading error on the bench), but it
  did not remove the cycle; the book's "nothing is left on the yaw
  outputs" was wrong and is corrected. **Simulated, not measured:** the
  cause and the fix (E19). **Measured on the board:** the numbers above.
  **Unverified on the board:** the true frequency (status slot 17, `yaw
  osc N Hz P dps`, commit aa73efd, flashed and read only at rest: 0 Hz),
  and that E19 removes the cycle.

## E19 notes — INDI effectiveness per airframe (ADR-0020)

- **Plan check:** no ADR fixed where INDI's effectiveness comes from; the
  vehicle-model package (thrust gain learned, `VEH_*` removed) assumed the
  reference model was good enough for the attitude loop. ADR-0020 records
  the study (Smeur 2016 and 2018, Paparazzi, PX4, ArduPilot, Betaflight,
  INAV) and the staged decision. **Deviation recorded:** one parameter
  the user sets again (`VEH_PROP_IN`), against the "do not ask" rule of
  the vehicle-model package; temporary until stage c (adaptive INDI).
- **Simulation (sim, Apache):** `QuadParams` has rotor inertia, rotor
  speed at full command and an output delay; the reaction torque
  `J_r dΩ/dt` acts on body z with the drag torque's sign. `quad_5inch`
  (0.65 kg, inertia 0.0016 / 0.0018 / 0.0030, arm 0.1125 m, 10 N, 0.009 m,
  20 ms, rotor 6e-6 kg·m² at 3300 rad/s, 2 ms delay) and
  `quad_5inch_props_off` (no thrust, bare rotor 1.5e-6 at 4300 rad/s, 10
  ms) are typical parts, **assumed**. The reference plant `quad_x_2kg` now
  has a 10-inch rotor (5.5e-5 at 1000 rad/s; also the JSBSim bridge);
  `quad_x_2kg_realistic` adds 2 ms delay.
  `Environment::ground_yaw_friction_nms` lets a frame on the ground turn
  in yaw (the bench table, 0.03 N·m·s assumed). Licence layout unchanged.
- **Core:** `VEH_PROP_IN` (inches, 2..30, default 5, next boot; the
  platform builds `params::vehicle`, i.e. `MultirotorParams::for_prop`,
  power laws through the 5-inch class and the reference at 10 inches);
  the yaw increment with G2 (`AttitudeController::set_yaw_g2`, share from
  `rotor_momentum_nms`, the mean estimated motor speed and the drag share,
  times `INDI_YAW_G2`, default 0.5, capped at 0.25 s of spreading). No
  field added to `MultirotorParams`: the log schema is unchanged; a log
  recorded before this replays with different yaw outputs (core
  behaviour change).
- **Simulation results** (release, `airframe_table`; true body rates,
  hover with sticks centred, then a yaw step to 46 deg/s and a roll step
  to 12 deg):

  | Plant, autopilot | Hover yaw | Yaw step | Roll / pitch hover rms |
  |---|---|---|---|
  | 5-inch, reference model, no G2 (the firmware before) | 47.5 deg/s rms | 228 % overshoot | 0.39 / 0.34 deg/s |
  | 5-inch, reference model, G2 0.5 | 27 Hz, 111 deg/s rms | cycles | 0.34 / 0.34 |
  | 5-inch, `VEH_PROP_IN` 5, no G2 | 52 Hz, 88 deg/s peak, 63 rms | cycles | 0.32 / 0.32 |
  | 5-inch, `VEH_PROP_IN` 5, G2 0.5 (new default) | 0.04 deg/s rms | 81 ms to 63 %, 0.5 % | 0.15 / 0.12 |
  | 2 kg reference, reference model, no G2 | 81 Hz, 0.30 deg/s rms | 77 ms, 2.3 % | 0.16 / 0.13 |
  | 2 kg reference, reference model, G2 0.5 | 0.03 deg/s rms | 84 ms, 0.8 % | 0.16 / 0.13 |
  | 2 kg reference + 2 ms delay, `VEH_PROP_IN` 5 (left at default) | 0.02 deg/s rms | 130 ms, 18 % | 0.18 / 0.28 |
  | Props-off bench 1100 / 1200 / 1300 us, reference model, no G2 | 56 Hz, 5.1 / 7.9 / 9.9 deg/s rms | - | (frame cannot roll) |
  | Props-off bench, `VEH_PROP_IN` 5, no G2 | 0.10 / 0.06 / 0.05 deg/s rms | - | - |
  | Props-off bench, `VEH_PROP_IN` 5, G2 0.5 | below 0.01 deg/s rms | - | - |

  Roll and pitch: no cycle in the hover with either model (the mismatch
  left after the thrust gain is learned is about 1.8 in roll); roll steps
  133..158 ms to 63 %, 1 % overshoot with the matched model, 6 % and a
  4.7 deg/s wobble with the reference model; the 5-inch model on the 2 kg
  vehicle leaves a 3.6 deg/s roll-rate wobble after the step. Margin of
  the yaw term on the 5-inch (`VEH_PROP_IN` 5): with 0.5 it is calm for
  rotor inertias 1e-6..1.2e-5 kg·m² (assumed 6e-6); it cycles at 2.4e-5,
  and at 0.2 of the share already at 1.2e-5; a plant without rotor
  inertia (not physical) is slow and overshoots (2..4 Hz) with any share.
  The bench cycle in simulation is 56 Hz and 5..10 deg/s against 35..45 Hz
  and 12 deg/s on the board: the plant's delay, motor lag and table
  friction are guesses.
- **Evaluated, not adopted:** Paparazzi's ground rule in the bench profile
  (increment only, no accumulated base): with the reference model the
  bench cycle stays (5..10 deg/s rms), so it is not the cause, and it was
  taken out again; a per-axis torque limit (yaw tighter): would bound the
  amplitude only, and the allocation already gives yaw the lowest
  priority. Filters unchanged (the INAV-style filter package comes
  later).
- **Tests:** `the_props_off_bench_yaw_cycle_is_reproduced_and_gone_with_the_matched_model`,
  `the_reference_model_on_a_five_inch_cycles_in_yaw_and_the_five_inch_model_does_not`,
  `the_rotor_term_holds_the_five_inch_yaw_over_a_range_of_rotor_inertia`,
  `the_reference_vehicle_flies_as_before` (sim-runner `tests_airframe`);
  `the_rotor_term_spreads_a_yaw_step_but_ends_at_the_same_increment`
  (core-control); `the_rotor_term_ratio_follows_the_vehicle_is_capped_and_scale_zero_turns_it_off`
  (core-autopilot); `the_propeller_size_picks_the_vehicle_model`
  (params); `the_propeller_size_gives_the_anchors_and_grows_in_between`
  (core-vehicle); sim-vehicles: rotor reaction, output delay, 5-inch
  hover; sim-physics: yaw on a table. Changed:
  `vehicles_the_model_does_not_describe_fly_and_land_in_althold` and
  `stabilize_hover_at_a_low_stick_keeps_torque_and_a_real_landing_is_seen`
  now tell the core the propeller size (with rotor reaction in the plant
  the reference model cycles in yaw on the 3- and 5-inch); two desk yaw
  tests wait longer or turn the term off (its spread has no rotor to
  answer it on a desk).
- **What the owner sets for the GEPRC today:** nothing; `VEH_PROP_IN` 5
  and `INDI_YAW_G2` 0.5 are the defaults. Any other vehicle: set
  `VEH_PROP_IN` to its propeller diameter and reboot. Stage c (adaptive
  INDI) will remove the need.
- **Not verified:** everything above is simulation; nothing flashed. The
  5-inch numbers (inertia, rotor inertia, motor time constant, delay) are
  not measured. Board check: roadmap B12 (slot 17 at 0 Hz props off),
  then C1 with propellers.
- Size: see the size history (E19 row).

## E20 notes — gyro filter chain, stage 1 (ADR-0021)

- **What:** `GYRO_LPF_HZ` (10..200 Hz, default 60, read at boot) replaces
  the fixed 30 Hz cutoff of the gyro low-pass; the torque-estimate branch
  of INDI uses the same value. INAV's chain is the agreed plan (owner,
  2026-11-17): main low-pass now, dynamic notch (needs flight logs, C8)
  and RPM filter (needs bidirectional DShot, B11) later.
- **Simulation (not the board):** cutoffs 20, 30, 45, 60, 80, 110 Hz on
  the 5-inch plant (`VEH_PROP_IN` 5) and the 2 kg reference with a 2 ms
  delay: hover rate rms 0.11..0.17 deg/s on roll and pitch, 0.03..0.04
  on yaw; yaw step 77..88 ms to 63 %, overshoot under 1 %; roll step
  132..146 ms. No cutoff in that range cycles. The simulated gyro has
  white noise only, so this shows 60 Hz is safe for the loop, not that
  it is best.
- **The bench cycle is the model's, not the filter's:** the props-off
  bench with the old reference model and no rotor term still cycles in
  yaw at 60 Hz, only faster (77 Hz, 5.9 deg/s rms, against 56 Hz at
  30 Hz); with the matched model it is gone at both. The regression test
  that reproduces the old firmware now pins the filter to 30 Hz.
- **Not done / not verified:** not flashed; no gyro spectrum of the
  GEPRC with motors running yet (next battery session: `logget`, then
  `logdec --gyro-spectrum`); fixed-wing default (20..25 Hz) waits for
  the fixed-wing vehicle.

## C4/C8 tools notes — reading a flight log

- **Why now:** the first flights (C1, C2) come before the tuning (C4) and
  the filter check (C8); the tool that reads their logs has to be there
  and trusted before them, not written after.
- **Plan check:** roadmap C4 ("step responses read from the log") and C8
  ("spectra from a log; filter settings justified"), ADR-0021 stage 2
  (the notch needs flight spectra), ADR-0013 (normal mode). No deviation:
  everything is inside `tools/logdec` (GPL, as B3 decided) and the book;
  no core crate, firmware or log format change. The log format is being
  changed by another package (a battery sample, a schema bump) at the
  same time; the analyses read only IMU, RC, outputs, parameters and the
  header, and count frames of an unknown kind without stopping (tested).
- **What it does:** `--steps` rebuilds the setpoint from the sticks, the
  mode and the parameters (Stabilize/AltHold: roll and pitch angle, yaw
  rate; Manual: rates with expo), finds stick steps and reports per step
  the time to 63 %, the 10..90 % rise, the overshoot, the settling time
  (5 % band) and the steady error, and a median per axis. `--vibration`:
  Welch gyro and accel spectra, RMS in 1..30 / 30..80 / 80..125 Hz (and
  125..250 / 250..500 at 1 kHz), three lines per axis, and the
  `GYRO_LPF_HZ` rule (an octave below the strongest line from 30 Hz and
  0.5 deg/s; never raised with a line; a line that is a flagged
  oscillation keeps the filter, it is the loop). `--oscillation`: 1 s
  windows a quarter apart, a local peak from 5 Hz of at least 2 deg/s
  holding half the power from 1 Hz, for at least 1.5 s. `--motors`: mean,
  spread, time at idle (0.08) and full (or the bench cap 0.3), the
  roll/pitch/yaw share of the motor differences from the frame geometry,
  the steady split, the allocator's saturation flags.
- **What the normal mode (`LOG_MODE` 1) cannot give, found while doing
  it:** (1) the time of a stick step: RC is logged at most every 100
  steps, so the times from the command (63 %, settling) are 100 ms wide
  ranges; rise, overshoot and steady error are exact. (2) The rate
  setpoint in angle mode is not in the log in either mode, so the rate
  loop cannot be judged alone on roll and pitch in Stabilize (fly Manual
  for that). (3) Above 125 Hz nothing is seen, and it folds. **Proposals
  (not made, the log format belongs to its own package):** log an RC
  frame as soon as one of the four mapped stick channels moved by more
  than 10 us from the last logged frame, at most every 20 steps, keeping
  the 100-step floor, and mark it in the header so `logdec` takes the
  frame as the command time; and add the rate setpoint to `OUTPUTS`.
  Measured on the host with `thin::thin_to_normal_with` (the firmware's
  rules plus the proposed one): on the SITL steps flight every step's
  frame lands on the command (today's rule logged all 12 late, by 40 ms)
  at no extra size (466.2 KB either way over 26.9 s armed); a stick that
  never stops (a 0.5 Hz sweep, 50 Hz receiver) goes from 200 to 600 RC
  frames in 20 s, +1.23 KB/s.
- **Results on simulated flights** (the plants of `tests_airframe`;
  `sitl_flight` example): the 5-inch with `VEH_PROP_IN` 5 in AltHold,
  0.4 stick steps: yaw 82 ms to 63 %, 159 ms 10..90 %, 0.7 % overshoot;
  roll and pitch 141 ms, 218..221 ms, 0.3..0.4 % (replay log); the
  normal-mode copy gives 66..142 ms and 101..201 ms with the same rise
  and overshoot. The props-off bench with the firmware of 2026-11-17:
  yaw cycle at 55.7 Hz, 11 deg/s peak, 5.6 s (true frequency within
  0.5 Hz, amplitude within 15 % in the test), motor differences 100 %
  yaw, yaw saturation flag 87 % of the samples; the filter advice keeps
  30 Hz and names the loop. The matched bench and a calm hover: nothing
  flagged, `GYRO_LPF_HZ` kept at 60 Hz, 0.15..0.16 deg/s rms above
  30 Hz.
- **Tests:** `tools/logdec/src/tests/analyses.rs` (20: spectrum math,
  filter rule, oscillation on synthetic and simulated signals, step
  metrics on first-order steps and on 12 simulated stick steps against
  the true motion, motors, the normal-mode copy's rates, an unknown
  record kind, windows); flights in `tools/logdec/src/tests/flights.rs`.
- **Not done / not verified:** no real flight log exists; nothing here
  has seen real vibration (the simulated gyro has white noise only), a
  hand-made stick step (a ramp, not a jump) or a real limit cycle. The
  thresholds (2 deg/s, 0.5 deg/s, 1.5 s, half the power) are first
  choices to be revisited on the first logs. The idle command 0.08 is
  mirrored from the core (`IDLE_CMD`, private there). The normal-mode
  copy mirrors the firmware's rules; if they change it must follow.
## D5-D7 notes — position flight in SITL (2026-11-21)

**What existed.** PositionHold (F5: position P, speed PI, tilt; GNSS loss
falls back to AltHold), Return (F10, PX4's climb / return / loiter /
descend / disarm), Land (land in place), the geofence (F13: buffer
limits, forced Return or landing, operator modes refused outside), the
GNSS and compass sensor models and their fusion; Rust SITL tests for each
(`tests_flight.rs`, `tests_compliance.rs`). They had never been flown
together, and nothing in `scenarios/` flew a position mode.

**What was missing.** (1) The scenario format could not hold a
transmitter, a mode change, a Return, gusts, a fence, a draggy frame, or
any check against home or the estimate. (2) The GNSS model had white
noise only, so a position hold looked better than a real receiver
allows. (3) A Return asked for during a forced fence landing (action
Land, or a Return impossible at the breach) was accepted and replaced
the landing: a mode change overriding the fence action, against D7 and
the rule written in the code's own comment. Fixed in the core
(ADR-0035). (4) The estimator has no magnetic declination
(`mag_declination_rad` 0, never set): the heading is magnetic. Not fixed
(open below).

**The plant of every position scenario.** 2 kg quad, mean wind
[3.0, 1.5, 0] m/s (3.4 m/s) with 1 m/s gusts (τ 3 s), drag 0.5 N/(m/s),
GNSS 0.5 m white noise plus a 1 m (1σ per axis, τ 60 s) wander. The
transmitter is on throughout; the take-off is the pilot's (AltHold, full
throttle for 4 s). Every criterion is against the true state.

| Scenario | Criterion | Measured (committed seed) | Worst over 8 other seeds |
|---|---|---|---|
| `poshold_light_wind` (D5) | true position within 3 m of its point, 20..100 s | 1.34 m | 2.06 m |
| | estimate vs truth, horizontal | 1.78 m (≤ 4) | |
| | heading estimate vs truth | 4.57° (≤ 6; 4.4° is declination) | |
| | tilt after 15 s / saturation after 15 s | 10.3° / 0 | |
| `return_home_and_land` (D6) | went away / return height / touchdown from home / touchdown speed | 36.2 m / 10.04 m / 0.23 m (≤ 3) / 0.72 m/s (≤ 1) | touchdown 2.34 m from home |
| `land_where_it_is` (D6) | drift from the Land command / touchdown from home / speed | 0.55 m (≤ 1.5) / 32.5 m / 0.69 m/s | drift 0.75 m |
| `geofence_breach_return` (D7) | breaches / refused mode changes outside / mode Return to touchdown / overshoot / touchdown from home / speed | 1 / 4 of 4 / held / 36.7 m / 1.30 m / 0.70 m/s | touchdown 2.17 m |
| `geofence_breach_land` (D7) | breaches / refused (Return included) / SafetyOverride to touchdown / restored before touchdown / drift after braking (from 17.5 s) / touchdown from home / speed | 1 / 5 of 5 / held / 0 / 0.67 m (≤ 1.5) / 36.7 m (32..42; was 26.9 m before the change below) / 0.72 m/s | touchdown 37.5..40.1 m, drift 0.56 m |
| `geofence_poshold_stops_inside` (D7) | breaches / farthest with full stick at a 30 m fence | 0 / 28.3 m | all passed |

All 6 pass, and all 48 seed variants (seeds 11..88) pass. The breach
comes between 13 and 16 s over the seeds; the refused commands are sent
from 16.1 s, while the vehicle is still outside (with the action Return
it is back inside 4 to 5 s after the breach).

**Behaviour seen.** The switch from AltHold to PositionHold brakes the
drift the wind gave AltHold (about 4 m in 1.5 s) at up to
`POS_TILT_MAX`, with a few saturated steps. The forced landing of the
action Land first held the position estimated at the breach, and the
fence limiter drove it back to half a margin inside: it overshot to
37 m, came back to 26.9 m and was counted back inside before the
touchdown. Changed on the owner's decision (ADR-0035 decision 2) to
PX4's behaviour: the target follows the vehicle until it is under
0.5 m/s, the limiter does not act in that landing, and it lands outside
where it stopped (36.7 m), never restored before the touchdown. The
Return path gives the same numbers as before the change. After a
touchdown in wind the motors saturate at idle for the 2 s until the
disarm (none in calm air).

**Not proven here.** Anything on a vehicle (D5..D7 stay "flight");
GNSS latency, multipath jumps, a fix lost and regained in the air (only
`gnss_blackout` on the ground and the Rust tests); a compass with hard
iron or a disturbed field; wind above 5 m/s in a scenario (the Rust
tests use 8 m/s with strong gusts); the RC mode switch path into a
refused mode (the core test covers it, the scenario transmitter has four
channels); the firmware size and the step's machine code.

**Decided (owner, 2026-11-21).** ADR-0035 accepted (renumbered from
0034, which the parameter-store ADR takes); the forced fence landing
lands where it stops (above). Declination and the fence as parameters
are later steps: roadmap D11 and D12.


## D7b notes — fence gaps F1, F3, F4, F5 (2026-11-21)

Measured in SITL (`cargo run --release -p sim-runner -- --scenario
scenarios/position`), before = the same scenario with the change turned
off in the source for the run:

| Scenario | Item | Measured after | Before |
|---|---|---|---|
| `ceiling_without_position` | F1 | no GNSS, full-throttle AltHold climb stops at 17.59 m under a 20 m ceiling; one `ArmedWithoutPosition` | no ceiling without home (review) |
| `home_set_in_air` | F1 | home set 16.0..16.5 s, 8.6 m from the take-off point; breach 40.2 m from it (30 m from the in-air home); Return lands 7.7 m from the take-off point | home never set in the air, no fence |
| `strict_arm_needs_position` | F1 | `ARM_POS_REQ` 1: the arm without a fix refused, the arm with one accepted | (new parameter) |
| `gnss_jump_land` | F3 | 15 m GNSS jump in Land: true excursion 1.8 m | 10.5 m |
| `heading_reset_poshold` | F3 | compass turned 60 degrees in PositionHold, two resets: airframe turned 1.1 degrees, drift 0.73 m | 62.7 degrees, 0.96 m |
| `gnss_jump_poshold` | F3 | PositionHold falls back to AltHold 0.9 s after the jump; the reset at 25 s finds no point: drift 0.39 / 1.10 / 3.82 m | 0.39 / 1.04 / 3.54 m (the same) |
| `geofence_dropout_outside` | F4 | GNSS off 3 s outside: one breach, action kept, an inward nudge restores, PositionHold accepted in the air | two breaches, the action restarted at the fix's return |
| `geofence_land_nudge` | F5 | 6 s stick forward and right in the forced landing: 8.9 m across, 0.46 m further out, lands 37.6 m from home (outside) | the sticks did nothing |
| `geofence_breach_land` | ADR-0035 dec. 2 | touchdown 36.68 m, drift after braking 0.67 m (unchanged) | 36.7 m |

Findings worth keeping:

- With this estimator a GNSS position reset always comes after the
  position has been invalid for 4 s (1 s timeout, 5 s of refusals), so in
  PositionHold the fallback to AltHold happens first and the reset finds
  nothing to shift; with nobody on the sticks AltHold then drifts with
  the wind (83 m in 30 s at 3.4 m/s, a probe run). PX4 keeps dead
  reckoning on GNSS velocity valid in that time; ours fuses the velocity
  but drops the position flag. Not changed here.
- A heading reset to a disturbed compass leaves a wrong heading: held for
  9 s PositionHold circled away and the GNSS gate dropped the position.
  The heading check against GNSS velocity is review item F2's.
- F2 is not nearly free after F4: the held verdict gives the "still
  outside" signal an escalation needs, but a backup fence, a progress
  check in Return and the heading check are each new logic and new
  scenarios.
- Most warning events in the aggressive AltHold flights are
  `ActuatorSaturated` (380 of 384 in `geofence_breach_return`), as before
  D7b.

Hotpath expectation (not measured): `Compliance::evaluate` grows by the
zone memory (an array of two remainders and one branch),
`position_attitude_setpoint` by the stick split (`cruise`, the
`sideways_only_ne` call, the `limit_outward_ne` call), `step` by the
`follow_estimator_reset` call (a few branches, no loop), `supervise` by the
in-air home event, the landing branch by `forced_landing_nudge`, Return by
`return_nudge`; new small functions in the compliance crate. Roughly
+100..200 instructions on the step path; the baseline must be rewritten
with a reason when the gate runs outside a nested worktree.
## D7c notes — position validity on dead reckoning and fence escalation (2026-11-21)

- **Plan check:** review items F13, F2 and F6, recorded as the next work
  after the day's fixes (DL34). The owner's rule: do as the other flight
  controllers do, PX4 where they differ; nothing that grounds or surprises
  a pilot with no computer (DL22). No deviation from the plan; one
  deviation from the review's direction for F2: the heading check against
  the GNSS velocity is left open (a second estimator, ADR-0037 "Open").
- **What the references do (sources in the reading log):** PX4 keeps the
  local position valid while a GNSS position or horizontal velocity fused
  within 1 s and for `EKF2_NOAID_TOUT` (5 s) after; resets to GNSS 7 s
  after the last fusion; checks `eph` against `COM_POS_FS_EPH` (5 m, 2.5
  times once valid) for Return and missions; falls back PositionHold to
  Altitude, RTL to Land to Descend; never escalates a geofence action;
  recovers a bad heading with its EKF-GSF yaw reset after 1 s of failing
  GNSS innovations. ArduPilot keeps the absolute position until 10 s (7 s
  without velocity) without a GNSS position, then resets; lands without
  GNSS after 1 s of failing innovations (EKF failsafe); sets a backup
  fence 20 m beyond the breach, again at each crossing, and lands beyond
  100 m. INAV keeps its position while `eph` (growing 1 m/s) is under
  10 m; ends RTH in an emergency landing when the distance grows 500 m.
  Betaflight's GPS Rescue: 10 s of a stalled climb, 20 s without progress
  home, counted up and down once a second.
- **Before and after**, measured in SITL (`cargo run --release -p
  sim-runner -- --scenario <file>`); before = main at 94cb832 with only the simulator's `rate_mps` added, the same scenario
  files:

| Case (3.4 m/s wind, gusts) | Scenario | Before | After |
|---|---|---|---|
| 15 m jump 2 s, PositionHold: true drift to the end | `gnss_glitch_2s_poshold` | 131.4 m (AltHold 0.9 s after) | 0.60 m, PositionHold |
| 15 m jump 6 s, PositionHold | `gnss_glitch_6s_poshold` | 132.3 m | 0.60 m |
| 15 m jump 20 s, PositionHold | `gnss_glitch_20s_poshold` | 129.7 m | 1.88 m (two resets) |
| GNSS lost for good, PositionHold: drift by 40 s on | `gnss_loss_poshold` | 116.1 m (AltHold at 20.9 s) | 124.9 m (held 5 s: 2.7 m; AltHold at 24.9 s) |
| 15 m jump 2 s, Return: touchdown from home | `gnss_glitch_2s_return` | 27.4 m (level descent) | 0.75 m |
| 15 m jump 6 s, Return | `gnss_glitch_6s_return` | 27.7 m | 0.74 m |
| 15 m jump 20 s, Return | `gnss_glitch_20s_return` | 27.3 m | 1.41 m (reset back before the touchdown) |
| GNSS lost for good, Return | `gnss_loss_return` | 50.2 m | 31.1 m |
| mission holding a waypoint, jump 2 / 6 / 20 s: worst from the waypoint | `tests_dead_reckoning.rs` | 1.1 / 10.9 / 9.8 m, mission abandoned each time | 1.2 / 1.2 / 14.8 m, the mission goes on |
| mission, GNSS lost for good | `tests_dead_reckoning.rs` | 53.8 m | 53.9 m |
| GNSS walking 0.3 m/s for 40 s, then back: drift | `gnss_walk_poshold` | 32.7 m (AltHold after the snap back) | 10.2 m: 8.7 m followed during the walk, 1.65 m at the snap back and reset |
| compass turned 180 degrees in a forced Return (seed 504): farthest from home | `fence_compass_return` | 207.1 m | 119.0 m (one escalation) |
| the same, six seeds (504, 511 to 515) | - | 164 to 207 m | 92 to 119 m |
| compass turned 90 degrees, six seeds | - | 81 to 264 m | 62 to 244 m (seed 504: 83 before, 134 after) |
| wind 5.5 m/s beyond the vehicle, forced Return | `fence_strong_wind_return` | still in Return, 217 m out at 150 s | two escalations, lands 84.1 m out |
| the same wind, Return without a fence | `return_strong_wind_stalls` | still in Return, 94.3 m out at 120 s | stalls, lands 55.9 m out (a level descent there: 104.9 m) |
| motors down to 0.415 of their thrust, Return from 3.7 m | `return_climb_stalled` | sinks to the ground, armed in Return to the end | gives up 10 s on, Land, disarmed |
| normal breach cases | `geofence_breach_return`, `geofence_breach_land`, `geofence_land_nudge`, `geofence_poshold_stops_inside`, `return_home_and_land` | - | identical numbers; `home_set_in_air` touchdown 7.70 -> 7.68 m |

Findings worth keeping:

- The first version counted a GNSS velocity as fused when any one
  component passed the gate (the vertical one always does): with a wrong
  heading the position stayed "aided" for 7 s while the estimate flew home
  and the vehicle flew away. Now north and east must both pass, and a
  receiver refused in both position and velocity ends the dead reckoning
  after 1 s (decision 3 of ADR-0037).
- A wrong heading corrupts the tilt estimate too (GNSS velocity fused
  against the wrong frame): the failsafe's "level" descent was not level
  and reached 12 m/s in one run. Only a heading check against the GNSS
  velocity cures it; the escalation only bounds it.
- The fence's forced landing with a wrong heading flew 577 m in the first
  try (its position loop at a 175 degree error); hence the second
  escalation to a level descent and PX4's rule that a landing is not
  replaced by Return on a new breach.
- After an outage longer than the reset time the receiver came back
  refused and the position stayed invalid 7 more seconds; PX4 counts its
  reset time from the last fusion, so it takes the receiver at once. Done
  so.
- The progress check first sent a stalled cruise to the level descent
  (INAV's and Betaflight's emergency landing); in a wind beyond the
  vehicle that drifted twice as far as Land, so both stalls land in Land
  (or the forced landing).

Hotpath expectation (not measured): `Estimator::update` grows by the
hysteresis (two covariance quadratic forms and a compare each step) and
`flags` by two timestamp comparisons; `fuse_gnss_vel` by the per-axis
result; `Compliance::evaluate` by the backup (a lookup, a compare, a
store); `supervise` by `supervise_return` (a compare each step, the
check's body once a second with one `sqrtf`); `supervise_fence` by the
escalation branch; the failsafe branch of `control` by one flag. Roughly
+80..150 instructions on the step path (the quadratic forms are 15x15
each, about 450 multiply-adds: possibly more); the baseline must be
rewritten with a reason when the gate runs outside a nested worktree.

Log schema 27: events `GeofenceEscalated { zone: u8, level: bool }` (tag
36) and `ReturnStalled { climbing: bool }` (tag 37); nothing else.
OxiDeck reads 24 to 26: it needs 27 and the two tags (texts in
`oxi_report`: `fence: still going out, landing`, `fence: still going out,
landing level`, `Return: no way home, landing`, `Return: cannot climb,
landing`).

Not done / not verified: nothing flown, firmware not built for size or
measured on the board; the dead reckoning time and the reset time are
PX4's numbers, not tuned on our IMUs (5 s on a real MEMS IMU may drift
more than in SITL); no event says "dead reckoning"; the heading check
against the GNSS velocity is open.
## D3 notes — compass calibration

- **Plan check:** roadmap D3 ("a rotate-the-vehicle calibration in
  OxiDeck, stored as parameters"). The pattern of the six-side
  accelerometer calibration: a core command that runs over many steps,
  progress and end as events and STATUSTEXT, the result in parameters
  in effect at once and kept by Save. No deviation. Log: one command tag
  and two event tags added without a schema version change, as the
  accelerometer calibration did (old logs decode unchanged).
- **Method:** least-squares axis-aligned ellipsoid (hard iron + diagonal
  scale), from up to 64 readings spread over the eight octants. The
  diagonal is kept because full coverage determines it as well as the
  centre, and chips' axes differ by a few percent; off-diagonal soft iron
  is not fitted (smallest on a small quad, least well determined by hand).
  Refusals: not an ellipsoid or rms off it over 6 % of the field (a
  moved magnet), field outside 0.15..0.85 G, offset over 1.5 G, scale
  outside 0.8..1.25, 120 s without all octants. No source code of other
  autopilots was read; the limits are our own judgement (ArduPilot's
  `COMPASS_CAL_FIT` and offset limit are known as numbers only).
- **MAVLink contract:** `PREFLIGHT_CALIBRATION` param2 1; progress
  `mag cal N/8: keep turning [flags]`, end `mag calibration done: <mG>
  mG, Save to keep it` or `failed: not turned enough / readings
  inconsistent / out of range`, `cancelled: armed` (book: MAVLink
  reference, "Compass calibration"). OxiDeck's UI is not part of this.
- **Tests:** `mag_cal.rs` (tumbled vehicle: offset within 0.01 G, the
  gains undone to one factor; yaw only on the desk: times out at 120 s;
  a drifting magnet: `BadFit`; three times the field: `OutOfRange`;
  non-finite and absurd readings ignored; singular system);
  `tests.rs` (the command through `step()`: parameters written, a bad run
  changes nothing, desk run times out, refused while armed and twice,
  arming cancels, `MAG_OFF_Y` 0.3 G turns a 55 degree heading error back
  to north in the estimator).
- **Not done / not verified:** no run on the board or with a real
  compass (bench step 13); the octant scheme's comfort for a person
  turning a quad by hand (how long a real run takes) is unknown; OxiDeck
  has no page for it yet; the SITL compass has no hard iron to
  calibrate.

## D2 notes — compass

- **Plan check:** roadmap D2, ADR-0007 (a new manifest family: one
  `Kind` in `build/gen.rs`, trait module, manifest table), ADR-0008 (the
  bus and the expected chip in the board file), ADR-0010 (the HAL `I2c`
  trait only), ADR-0002 (I/O task, `Topic` to the loop). No deviation.
  The log schema is unchanged: `Inputs::mag` was already logged.
- **Which chips:** QMC5883L first (most small-quad GNSS modules), IST8310
  second (Pixhawk-class modules; the owner's Cube Orange+ ecosystem).
  Not written: HMC5883L (older BN-880s), QMC5883P (newer modules at 0x2C),
  compasses inside an IMU. Written from the datasheets only; no other
  autopilot's compass driver was read.
- **Board file:** the GEPRC's I2C1 pads (PB8/PB9, the INAV target's
  compass bus, reading log 2026-11-11) are now `[bus.i2c1]`, and
  `[sensor.mag0]` names a QMC5883L there. A board file cannot know which
  module a user plugs in, so the firmware probes the named chip first and
  every other compass driver after it (`mag::probe`), and `MAG_ROT`
  overrides the mounting (as Betaflight's `align_mag`, ArduPilot's
  `COMPASS_ORIENT`). **The board image changes: it must be flashed again
  with the firmware.**
- **Absent is harmless:** no boot fault, no arm refusal; the task probes
  once a second (a module on battery power comes later) and goes back to
  probing after half a second of bus errors.
- **Rejection in the core:** the estimator already gated the heading and
  reset it after 5 s of refusals (F9); new tests: a field turned by 60
  degrees for 2 s does not move the heading and causes no reset;
  non-finite and zero readings are ignored.
- **Tests:** register traces for both chips (boot, scaling, saturation,
  wrong id, lost measurement start), the probe on a fake I2C bus (board
  chip first, another chip found, empty bus gives the bus back after
  every address, wrong identity refused).
- **Not done / not verified:** nothing on the board (bench step 12 in
  the book's testing page); the chips' axes against the z-up frame the
  rotation expects; which `MAG_ROT` a real module needs; the IST8310's
  measurement time at 16x averaging (the driver reads at 50 Hz and starts
  a new measurement after each read); I2C1's pull-ups on the GEPRC (the
  module usually brings its own). Hard and soft iron: D3.

## D1 notes — GNSS (u-blox UBX)

- **Plan check:** roadmap D1, ADR-0014 (the GPS role was defined, the
  task was missing: a `ubx` port was reported as `6:ubx-`), ADR-0010 (no
  new HAL trait: the platform UART gained `set_baud`, `tx_idle` and a
  non-blocking `try_write`), ADR-0002 (the task is I/O on the I/O
  executor; the control loop only takes the latest fix from a `Topic`),
  ADR-0007 (the GNSS family was already in the manifest; the firmware
  uses `ubx::Driver` directly, as `rc.rs` uses `crsf::Driver`, because the
  setup needs more than the `Gnss` trait carries). No deviation. The log
  schema is unchanged: `Inputs::gnss` was already logged.
- **Baud rate:** read how ArduPilot and INAV do it (reading log). Ours:
  listen 1.2 s at each of 115200, 38400, 9600, 57600, 230400, 19200,
  460800 with two `MON-VER` polls per dwell (a receiver with its output
  off answers those); two valid frames, UBX or NMEA, prove a rate; the
  change to 115200 goes out as `PUBX,41`, `CFG-PRT` and `CFG-VALSET` and
  is checked by a `MON-VER` answer at the new rate, else the receiver is
  used where it was found. 115200 because 10 Hz `NAV-PVT` is 1 kB/s and
  INAV reports trouble above it on some M8. Nothing is saved in the
  receiver (RAM layer only); every boot repeats the setup.
- **M8 against M10:** M8 knows only `CFG-PRT`/`CFG-MSG`/`CFG-RATE`, M10
  only `CFG-VALSET`, M9/F9 both; factory rates 9600 (M8) and 38400
  (M9/M10). The generation comes from `MON-VER`; without an answer the
  setup tries `CFG-VALSET` and falls back to the legacy messages. A
  refused 10 Hz falls back to 5 then 1 Hz; a link slower than 38400 baud
  starts at the rate it can carry.
- **Tests:** `crates/drivers/src/gnss/ubx_tests.rs`: every fix type,
  frames split at every position, bad checksum, interleaved and broken
  NMEA, a 65535-byte length followed by a good frame, `ACK`/`NAK`/`MON-VER`
  decoding, 2.4 M random and biased bytes over 8 seeds without a panic,
  the `PUBX,41` checksum; and the setup against a simulated receiver: M8
  and M10 from factory settings to 115200 and 10 Hz, already at 115200,
  output off, a receiver that keeps its baud (38400, still 10 Hz), 9600
  only (1 Hz), 10 Hz refused (5 Hz on M8 and M10), absent for a minute
  (about 4 kB sent, found when plugged in), power-cycled while running,
  wrapping time, nothing timed while the UART still sends.
  `crates/mavlink/src/tests.rs`: `GPS_RAW_INT` CRC extra from the
  definition (24), round trip with the extensions, field offsets.
- **Not done / not verified:** nothing of it ran on the board yet (bench
  step 11 in the book's testing page); no receiver was connected;
  `GPS_RAW_INT` not seen in a ground station; the module's power on the
  GEPRC (5 V pad, battery only?) not checked; the `ACK` timing and the
  generation strings of real modules not observed. The estimator already
  fuses GNSS (A11); with a real receiver that is D4.
## CF0 notes — Crazyflie first flights (ADR-0024)

- **Why:** the owner can borrow a Crazyflie (about 30 g) for the first
  flights; probably the brushed 2.1+, not confirmed. Goal changed during
  the study: a ground-station take-off, short hover and landing, no pilot
  on the sticks. Constraints: stock firmware must stay restorable, no
  large rework, core changes only as owner decisions.
- **Confirmed from Bitcraze schematics and datasheets:** the 2.1+ uses
  the 2.1 control board (schematic Rev.B); 8 MHz HSE; motors PA1, PB11,
  PA15, PB9 through N-MOSFETs with 10 kΩ gate pull-downs; BMI088
  (accel 0x18, gyro 0x69) and BMP388 (0x77) on I2C3 PA8/PC9; syslink on
  USART6 PC6/PC7 at 1 Mbaud with flow control on PA4; application at
  0x08004000 after Bitcraze's 16 KB bootloader; ROM DFU forced by the
  nRF's write-protected button logic. Brushless: M4 on PB10 (all TIM2),
  BMP390 on the schematic.
- **Unconfirmed:** the brushless model's clock source (crystal or the
  nRF's 8 MHz output), DShot push-pull against the ESC's pull-up to the
  battery, link rates over BLE, the VL53L1x licence path.
- **Measured on the host:** `for_prop(1.85..2.17)` gives 5420..4519
  rad/s² of thrust·arm/Ixx, about 13 times what the sources give for the
  brushed Crazyflie: `VEH_PROP_IN` cannot describe it (D3).
- **Computed, not measured:** the IMU read on I2C at 400 kHz takes about
  0.42 ms per sample (D8).
- **Not done here by brief:** firmware task structure, PWM output,
  syslink wiring in `main.rs`, board files (the schema cannot express the
  motors, the syslink port or the offset yet; draft in ADR-0024
  appendix A).

## CF2/CF3/CF5 notes — Crazyflie as data (ADR-0024)

- **Owner's rule:** nothing board-specific in code. No board name,
  feature or `cfg`, no Crazyflie pin, timer, address, frequency or rate in
  Rust; the code interprets the schema (a `brushed` output on any timer
  pin of any board). Checked by reading the diff: the Crazyflie numbers
  are in `boards/crazyflie-2-1.toml` (and as MCU facts in
  `mcu/stm32f405.toml`) only.
- **Decisions (ADR-0024):** accepted with the recommendations,
  2026-11-18 (D1..D8).
- **CF2, schema (additive):** `brushed` protocol with `pwm_hz` (required
  there, allowed for `pwm`, an error for DShot; outputs share a timer only
  with the same protocol and frequency); UART `syslink` with `flow` (a
  CTS-style GPIO input; syslink needs it), `flow_pull_up`, `baud`;
  `[board] app_offset` (multiple of 0x200) and `loop_hz` (50..8000);
  `[led.<name>]`. Log flash absent = no `flash0` (as before); I2C IMU and
  barometer were already expressible. Image: optional records after the
  ADC block, written only when used, so the version stays 4 and the GEPRC
  and `ornek-f405` images are **byte-identical** to the ones built before
  (compared with `cmp`). `SERn_ALLOW` of ports without a flow pin is
  unchanged (syslink needs one; test).
- **CF3, link offset:** the linker looks in its working directory first,
  so `memory.x` moved to `crates/firmware/link/` (content unchanged);
  `build.rs` reads `OXI_BOARD`, lints the board and, for an offset, links
  a moved copy (`ORIGIN = 0x08004000, LENGTH = 0xbc000` for the
  Crazyflie); `layout.rs` feeds `FLASH_BASE`/`FIRMWARE_MAX` (boot CRC) and
  the VTOR write. Checked on the build: vector table at 0x08004000, reset
  vector 0x08004189, `fwstamp` finds the stamp at bin offset 0x33ef0 =
  its link address minus 0x08004000. Boot faults `firmware linked for
  another app_offset` and `board loop_hz not supported by firmware`.
- **CF5, brushed output:** `oxi_drivers::esc::brushed` (duty per output:
  0 disarmed except the motor test, armed command clamped, NaN/negative/no
  motor 0; compare value; prescaler and period, refused below 100 ticks;
  8 tests); `platform_embassy::pwm` (compares 0 before the pins become
  timer outputs, TIM5/6/7 refused, `stop_all` in the panic handler);
  `motors.rs` picks DShot or brushed by the image's protocol; ESC
  identification refused on brushed outputs. Battery compensation not
  done (the voltage comes over syslink, CF4).
- **Unverified (from ADR-0024, marked in the board file):** whether PA4
  has an external pull-up (internal one set); USART3 or UART4 on
  PC10/PC11; the IMU `rotation` (`cw0`); every MCU table entry used
  (TIM2_CH1/2/4 AF1, TIM4_CH4 AF2, I2C3 AF4, I2C1 on PB6/PB7 AF4), as for
  all of the table.
- **Not done here:** syslink task, IMU on I2C in `setup_imu`, MAVLink
  over CRTP, running the loop at `loop_hz` (CF4); the brushless board
  file; nothing flashed.

## CF4 notes — syslink, MAVLink over CRTP, I2C IMU (ADR-0024)

- **Owner's rule kept:** no board name, feature, `cfg`, pin, peripheral,
  address, baud or rate of the Crazyflie in Rust. The syslink task runs on
  whatever UART has the `syslink` function, at the board file's `baud`
  (else `oxi_crtp::syslink::BAUD`, a protocol fact), the flow pin and its
  pull-up from the image; the IMU is created on SPI or I2C by the image's
  bus kind; the shared-bus hold applies to any board whose IMU is on I2C.
  The GEPRC (CRSF receiver, SPI IMU, no syslink port) takes none of the new
  paths, and its board image is byte-identical (`cmp` against the image
  built from 782ec68; `ornek-f405` and `crazyflie-2-1` too: no schema
  change).
- **Pure, host-tested:** `oxi_crtp::link::Session` decides everything the
  STM32 says on syslink: nothing while the flow line is high; autoupdate
  at start and every 1 s until a battery report arrives; `RADIO_READY`
  once; one `RADIO_RAW` per received unicast `RADIO_RAW` (piece, else the
  null packet; credits capped at 4; broadcasts open no slot); shutdown
  ack first; link alive while radio packets come at most 1 s apart;
  battery passed on at most every 100 ms; RSSI fresh for 0.5 s.
  `oxi_crtp::tunnel`: port 10 channel 0, pieces of at most 18 bytes, a
  plain byte stream with no header (OxiDeck's `plan-ble-crazyflie.md`, A1
  and §2(b): same port, same piece size, same framing; ADR-0024 had
  proposed port 11, updated). `TxQueue` refuses a frame that does not fit
  as a whole. Tests run the stream through `oxi_mavlink::Parser`: a lost
  piece costs only the frames it touched, a receiver starting mid-frame
  finds the next one, oversize frames are refused whole, the ring wraps.
- **Firmware (build only):** `syslink.rs` (1 ms loop: DMA bytes into the
  parser, `Session::receive`, route; `Session::poll` until dry, blocking
  UART write), battery to `battery::SAMPLE` (the B1 path, so
  `Inputs::battery`, cell count and `SYS_STATUS` unchanged), RSSI to the
  virtual sticks' `LinkQuality` and status slot 20. MAVLink: `mavlink_link`
  runs on a `Transport` enum (`Usb`, `Radio`), one code path for both
  (D4: the handlers changed only their parameter type; `write` dispatches);
  the radio task `radio_link` sends attitude at ~8 Hz, no RC/servo/GPS
  streams, no log download, and ends a session (motor test stopped) when
  radio packets stop for 1 s. `MANUAL_CONTROL` on either transport is
  published on `rc::FRAME` by `rc::virtual_sticks` only when no receiver
  task runs; the core's `RC_TIMEOUT_T` then runs the RC-loss chain when
  the sticks stop (no core change). The AETR mapping moved to
  `oxi_mavlink::ManualControl::sticks`, and `sim-runner`'s `manual_to_rc`
  calls it (same numbers).
- **I2C IMU (D8):** `setup_imu` matches the bus kind; an I2C IMU is read
  in the control interrupt (500 Hz is the board's plan) and its bus is
  marked with `share_with_interrupt`: barometer and compass transactions
  on it disable TIM6 in the NVIC while they run (restored after), so the
  loop starts late by at most one transaction (~0.25 ms for a BMP388
  read, computed) instead of cutting into it.
- **Seen, left for the next step:** the Crazyflie image still boots with
  `board loop_hz not supported by firmware` (the check runs before
  `setup_imu`), so the IMU arm is not reached on that board yet; the I/O
  side (USB, syslink, radio MAVLink, barometer) runs. Running the loop at
  `loop_hz`, the nano vehicle model and SITL take-off/land are next.
  (Done in CF6, see its notes.)
- **Not done:** commander setpoints (CRTP port 3) are not mapped to RC
  (MAVLink sticks are the input; a mapping needs the core's angle and
  rate scales); the charging and USB-power flags do not refuse arming (a
  `BatterySample` field would be needed; done differently in CF6, through
  `motor_outputs_held`); brushed battery compensation
  (needs a reference-voltage parameter and a rule against the learned
  thrust gain; decided on the desk).
- **Assumptions only the vehicle confirms:** the one-answer-per-packet
  rule also over BLE (if not, the downlink runs at the uplink's rate);
  `RADIO_READY` and the autoupdate retry accepted by the nRF firmware
  version on the vehicle; PA4 high = stop and its pull-up; that 1 ms
  polling with a 1 KB DMA buffer keeps up at 1 Mbaud; the radio's real
  throughput against the telemetry pace; BLE piece framing (OxiDeck's
  open question on the control byte); the I2C hold's effect on loop
  timing.

## CF6 notes — loop rate from the board, nano vehicle class (ADR-0024)

- **Plan check:** ADR-0024 D8 (500 Hz on the Crazyflie, `loop_hz` in the
  board file) and D3 (a nano class in `core-vehicle`) as accepted; D2
  (virtual sticks, no on-board take-off) and D5 (barometer only) kept, so
  no core take-off command. One detail differs from ADR-0024 section 9's
  proposal: the nano class is used **below 2 inches**, not below 3, so
  every model from 2 inches up keeps its numbers (the 3-inch SITL tests
  are unchanged); the class boundary is therefore a step at 2 inches.
  Written into the ADR.
- **Loop rate:** `fits_this_firmware` returns the rate
  (`oxi_board::load::loop_rate`: 0 -> 1000, 500 and 1000 run, anything
  else the existing boot fault). The rate goes to the TIM6 reload,
  `Config::loop_rate_hz` (step `dt`, gyro/torque filters, motor model),
  the log header (the field existed), the 1 s load window, the yaw
  oscillation second, the 250 ms parameter-table publication, the log's
  step divisors (IMU 250 Hz, RC 10 Hz, thin 10/1 Hz; the replay outputs
  stay on a block's last step: 20 Hz at 1 kHz, 25 Hz at 500 Hz), the DShot
  beep (50 ms) and the direction-command period (2 s). All computed once
  at boot; no step does more work than before (a field instead of a
  constant divisor).
- **1 kHz assumptions checked and left as they are (time-based or a
  count by design):** core timeouts, failsafe hold, landing and idle
  disarm, calibration windows (Timestamps; the gyro/accel calibrations'
  minimum sample counts, 50, are far below what 2 s gives at 500 Hz);
  estimator (IMU time stamps; covariance every 4th sample with a summed
  `dt`; one fusion source a step, 250 slots/s at 500 Hz); battery filter
  (sample spacing); log block size (10 steps, a size); DShot direction
  burst (10 frames, a repeat count); I/O tasks, telemetry pace and the
  STATUSTEXT rotation (Embassy timers); escid hold and motor test
  timeouts (ms); the boot estimator benchmark (synthetic 1 ms samples, a
  cost per sample); `GYRO_LPF_HZ` max 200 Hz stays below the 250 Hz
  Nyquist limit at 500 Hz. The BMI088's own output rate (gyro 2 kHz,
  230 Hz filter) is read at 500 Hz: the loop sees the newest sample;
  aliasing above 250 Hz is for the desk to look at (CF7).
- **Nano class:** `MultirotorParams::quad_x_nano` (30 g, arm 46 mm,
  inertia 1.66e-5 / 1.66e-5 / 2.93e-5 kg·m², 0.15 N per motor, 0.006 m,
  30 ms, drag 0.007; published numbers, not measured) at `NANO_PROP_IN`
  1.77; `for_prop` below 2 inches runs the power law between it and the
  5-inch anchor; roll effectiveness about 400 rad/s² against 5420 for the
  brushless law at 2 inches. `rotor_momentum_nms` reads a model under
  0.1 kg as nano (6e-8 kg·m² at 2600 rad/s, assumed) because the nano arm
  overlaps the brushless law's extrapolated arms. Selected by
  `VEH_PROP_IN` alone (lower bound now 1); defaults unchanged (5).
- **SITL (simulation only, seeds 41..44, 500 Hz, no GNSS, no compass,
  barometer at 1.3 Pa, 0.2 m/s gusts), measured:** hop to 0.3 m on the
  telemetry height and a 5 s hover: height error at most 0.064 m (mean
  0.256 m), tilt at most 1.23 deg; `NAV_LAND`: 0.73 deg, touchdown
  0.61 m/s, disarmed. Link loss (sticks stop, `FS_HOLD_T` 0): RC loss
  1.0 s after the last stick (0.5 s bridge cut + 0.5 s `RC_TIMEOUT_T`),
  tilt 2.58 deg, touchdown 0.69 m/s, disarmed. Model error (+20 % mass,
  -15 % thrust, +30 % inertia, +50 % motor lag): 0.159 m, 1.12 deg,
  0.51 m/s. Half roll stick: 13.8 deg of 15 (the tilt estimate without
  GNSS under sideways acceleration), 0.05 deg overshoot. The same plant
  on the 2-inch brushless model does not leave the ground (motor command
  at most 0.40 at 70 % stick).
- **Charging / USB power:** the syslink battery report's flags (bit 0
  charging, bit 1 USB) set `motor_outputs_held` (`syslink::power_hold`,
  kept until a report clears it): arming is refused with "charging or on
  USB power: unplug". No core change (the existing input and reason; its
  documentation names the new cause). A board without syslink: never set.
- **Not data-driven, reported:** the nano anchor's numbers are a class
  anchor in `core-vehicle` (like the 5-inch one), not a board constant;
  the 2-inch class boundary and the 0.1 kg momentum threshold are
  constants of the model. The TOML scenario format has no stick or
  command events, so the nano runs are Rust tests, not scenario files.
- **Before a first hop (measure, do not assume):** the loop really at
  500 Hz (TIM6, log header, load window at about the computed share),
  the worst step with the I2C IMU read and the barometer hold; the
  vehicle's mass, hover duty (thrust gain), motor time constant and
  inertia against the anchor; BMI088 rotation and noise at 500 Hz; the
  barometer offset in prop wash and ground effect (CF9; the simulation
  has neither); 1S voltage under hover load against the battery
  thresholds; that the charging/USB hold clears on battery power.

## B3 notes — log download and decoding

- **Why now:** a control-loop oscillation on the bench (2026-11-17) could
  not be confirmed, because the board's flash log could not be read back.
- **Plan check:** ADR-0013 left download over MAVLink and `logdec` open.
  One deviation: `logdec` is now GPL (the A6 note left "GPL or split the
  schema" to the owner; the task chose GPL, where `replay` sits): it
  decodes with `oxi-log` (GPL), the only implementation of the schema.
  `logget` needs only `oxi-mavlink` and is Apache-2.0. **Open:** the
  licence tables (`docs/lisanslama.md`, book `architecture/licensing.md`,
  `reference/crates.md`) and the book's introduction and overview still
  list `logdec` as an Apache placeholder; they were left to the branch
  that edits those pages.
- **Decisions:** standard `LOG_*` messages so stock ground stations work;
  ids `0..num_logs` oldest flight first (QGroundControl indexes a
  non-ArduPilot autopilot's logs from 0). Disarmed only: a list request
  while armed gets a WARNING STATUSTEXT, data requests are ignored,
  arming ends a session (a download never refuses an arm). The current
  flight is included and frozen: the writer appends nothing during a
  session, the frames meanwhile are dropped and noted. The session also
  ends on `LOG_REQUEST_END`, a broken USB link (the 100 ms write timeout)
  and 60 s without a request or a reply. `LOG_ERASE` left out: erasing
  under the running flight's writer is not simple, and the ring erases
  the oldest flights first anyway.
- **Bus and loop:** the flash reads for the replies run in the writer
  task (thread mode, lowest priority), the only user of the flash device,
  between its appends; the link task sends replies for up to 35 ms per
  40 ms tick and polls for input 5 ms instead of 40 while a session runs.
- **Tests:** `crates/log/src/tests.rs` (catalog order, exact read-back,
  inputs-off tail, damaged last frame kept, stable ids per session, the
  server's replies), `crates/mavlink/src/tests.rs` (CRC extras from the
  definitions, round trips), `tools/logget/src/tests.rs` (retries against
  a vehicle losing messages, time-outs), `tools/logdec/src/tests.rs`
  (SITL log, synthetic normal-mode log, raw dump, spectrum, aliasing),
  `tools/logdec/src/tests/download.rs` (two flights on a simulated flash,
  the server behind a link losing every 13th message, `logget`, `logdec`).
- **Board check (2026-11-17, USB, no battery):** `logget --list` showed
  two logs; the current boot's log (514566 B) came down in 2.9 s, the
  previous one (15483294 B) in 97.3 s (about 155 KB/s), no repeated
  requests; `logdec --summary` decoded both (schema 14, `LOG_MODE` 1, IMU
  250 Hz, no gaps).
- **Found on the board:** the log is written while disarmed too (about
  13 KB/s in the normal mode), so the 16 MB ring wraps in about 20 minutes
  and an idle board overwrites its earlier armed flights. The bench yaw
  test of the same day was lost this way. Fixed the same day: the normal mode
  now follows the arm state (`oxi_log::pace`, ADR-0013 amendment): full
  rate armed and 5 s after, thin for 5 minutes disarmed, then no periodic
  records. Board check (USB, no battery): the
  disarmed log grew at about 0.65 KB/s (41862 B in 63 s) instead of
  13 KB/s. Not measured on the board that day: that it stops after 5 minutes (the
  board was unplugged first; host-tested in `crates/log/src/pace.rs`), and
  the full rate while armed. Seen later, 2026-11-18 (bench notes): the
  disarmed log stopped after 299.8 s and the full rate while armed (3.0 MB
  in the second run).
- **Not done / not verified:** QGroundControl's log page; `replay` of a
  downloaded `LOG_MODE` 2 log (B4).

## B5 notes — learned thrust gain kept across a restart (ADR-0022)

- **Plan check:** roadmap B5 says "parameter written at disarm"; done that
  way. The persistence path follows the accelerometer calibration's: the
  core writes its own table and raises an event, the platform saves; no
  new `Outputs` field, the core never sees storage (ADR-0003). Recorded as
  ADR-0022. **Deviation from the accelerometer path:** the board saves the
  gain by itself (no operator Save), because the gain is learned on every
  flight; that save restarts the board (F15g: a save is done across a
  reset).
- **Core:** `THR_GAIN` (0.3..5, default 1, disarmed only) is what every
  arm starts from (`Autopilot::new` and the arm path; not finite or out
  of bounds is 1). At disarm (`set_mode` to `Disarmed`, the one disarm
  path) a flight that learned for at least 3 s (three time constants)
  writes the gain and raises `ThrustGainLearned { gain }`. The bench
  profile and an arm that never left the ground never learn, so they
  never write. **Defect found and fixed:** the gain kept learning after a
  disarm while the landed flag was still false (the motor model spinning
  down); found because the stored value differed from the in-memory one
  in the last digits. Learning now needs an armed mode.
- **Changed at the merge (2026-11-18):** the automatic save is opt-in,
  `THR_GAIN_SAVE` (default 0: the notice ends `: Save to keep it` and the
  operator's Save keeps the gain; 1: the behaviour below). Reason: a
  board that erases its parameter sector and restarts by itself after a
  flight should be something the operator turned on.
- **Board (with `THR_GAIN_SAVE` 1):** `params::gain_save_task` (I/O executor, 4 Hz check) saves 8 s
  after the disarm when still disarmed, no ESC link session, no log
  download, and the gain differs by 2 % or more from the value loaded at
  boot. STATUSTEXT `thrust gain 1.123 learned: saving, reboot in 8 s`
  (48 characters). The save stores the whole table in effect (unsaved
  `PARAM_SET` changes too); power pulled during the 1-2 s erase loses the
  table, as with a manual Save. An append-only record without erase or
  reset is the better design and stays open (ADR-0022 alternatives).
- **Tests:** core (`crates/core-autopilot/src/tests.rs`):
  `a_flight_that_learned_the_thrust_gain_writes_it_at_disarm`,
  `a_short_hop_does_not_write_a_half_learned_gain`,
  `an_arm_that_never_left_the_ground_does_not_write_the_gain`,
  `the_bench_profile_never_writes_the_gain`,
  `a_new_autopilot_starts_from_the_stored_gain`,
  `every_arm_starts_from_thr_gain_so_a_reset_to_one_learns_again`,
  `a_nonsense_stored_gain_falls_back_to_one` (NaN, 9, -1, infinity in a
  stored image with a valid CRC). SITL: `the_learned_thrust_gain_survives_a_restart`
  (thrust-to-weight 4.9 vehicle, learns 2 within 10 %, a new `Sim` from
  the saved table starts from it). Log: `events_with_a_payload_added_late_round_trip`.
- **Measured (SITL):** climb-and-hold top 3.068 m on the first boot,
  3.138 m after the restart: starting from the learned gain does not
  shrink the take-off overshoot of this test; no claim is made that it
  does.
- **Not verified:** nothing on the board: the automatic save, its
  conditions and the restart are build-checked only.

## Battery notes — roadmap B1 (code) and B2 (ADR-0023)

- **Plan check:** roadmap B1 asks for the voltage (and current if the
  board has a sensor) in `SYS_STATUS`, shown in OxiDeck and checked
  against a multimeter; B2 for warning and critical levels as parameters,
  a forced landing on critical, an arming refusal under the warning level
  and a SITL test. There was no ADR on the failsafe chain; ADR-0023 records
  where the battery fits (PX4's "most severe wins"). **Deviations:** the
  current input is in the board image but not read (no `current_a` on the
  board); `SYS_STATUS.battery_remaining` is -1 (no remaining estimate:
  with no current or capacity a voltage under load is not one); the
  critical action defaults to Land (PX4's default is warn only). OxiDeck
  showing the voltage is not checked (separate repository).
- **Reading log:** INAV, PX4, ArduPilot and Betaflight read for behaviour
  (2026-11-18 row): cells counted as INAV does, per-cell levels 3.5 / 3.3 V
  as INAV's defaults, a confirmation timer as ArduPilot's (2 s, not 10),
  `BAT_CRIT_ACT` after PX4's `COM_LOW_BAT_ACT`, 11:1 as Betaflight's
  default divider.
- **Decisions:** no sample is no battery (no sensor, under 2.5 V = USB
  power, silent for 1 s); 1 s low-pass plus 2 s confirmation against
  sag; arming on the filtered voltage without the confirmation; each level
  once per pack; the action once a flight, in the air only; a landing
  under way is kept, Hold and Return are replaced, RC loss and a fence
  breach do not replace it afterwards, the pilot can take over with a mode
  change.
- **Measured (SITL, simulated 4S 5 Ah pack, 0.03 ohm, assumed):** a
  full-throttle half second sagged the pack to 11.95 V (2.99 V a cell)
  and raised nothing; with the charge dropped to 5 % in an AltHold hover,
  Land started 3397 ms later and the vehicle touched down 0.11 m from where
  Land started, then disarmed.
- **Known limit:** a 4S plugged in under about 3.19 V a cell is counted as
  a full 3S (the scenario comment and the book say so; `BAT_CELLS` fixes
  it).
- **Tests:** monitor (`crates/core-autopilot/src/battery.rs`):
  `cells_are_counted_as_inav_counts_them`, `no_sample_is_no_battery_and_never_low`,
  `usb_power_reads_no_pack_and_never_low`, `a_pack_is_counted_after_it_settles_and_announced_once`,
  `bat_cells_overrides_the_count`, `a_throttle_punch_does_not_trigger_critical`,
  `a_held_low_voltage_warns_then_goes_critical_once_each`,
  `a_pack_plugged_in_empty_raises_both_levels_together`,
  `a_sensor_that_goes_quiet_is_unknown_not_low`, `nan_and_negative_readings_are_ignored`,
  `a_new_pack_starts_again`; core (`tests.rs`):
  `arming_is_refused_under_the_battery_warning_level`, `a_charged_pack_arms`,
  `no_battery_sample_or_usb_power_never_blocks_arming`,
  `a_critical_battery_on_the_ground_raises_the_event_but_does_not_land`,
  `the_critical_battery_in_the_air_lands_by_default`; SITL
  (`sim/runner/src/tests_battery.rs`):
  `without_a_battery_sample_the_vehicle_arms_and_nothing_about_the_battery_happens`,
  `arming_is_refused_under_the_warning_level_and_allowed_on_a_charged_pack`,
  `a_low_battery_in_flight_warns_once_and_the_flight_goes_on`,
  `a_critical_battery_in_flight_lands_where_it_is_and_disarms`,
  `a_throttle_punch_does_not_trigger_a_battery_level`, `bat_crit_act_zero_only_warns`,
  `bat_crit_act_two_returns_home_when_it_can`, `a_battery_landing_goes_on_when_rc_is_lost`,
  `a_critical_battery_during_an_rc_loss_return_lands_instead`; scenarios
  `scenarios/battery/empty_pack_on_the_ground.toml`, `charged_pack.toml`,
  `no_battery_sensor.toml`; sim pack (`sim/vehicles/src/battery.rs`, 4
  tests); `SYS_STATUS` CRC and fields (`oxi-mavlink`); lint `adc` pins
  (`oxi-board`, 3); log round trip of the battery list and events.
- **Board (B1):** `[adc] battery = "PC1"`, `current = "PC0"` (pins from
  the board file's INAV hint, not probed), ADC channels 11 and 10 in the
  MCU table (`verified = false`, from the author's knowledge of DS8626),
  board image version 4 (**a v3 image does not boot this firmware: flash
  the new image with it**), ADC1 at PCLK2/4, 480-cycle sample, 3.3 V
  reference assumed, eight conversions every 100 ms in an I/O task.
- **Not done / not verified:** the battery test of this package was not
  done when it was written. Seen later on the GEPRC (2026-11-18, bench
  notes): the USB-power case (no battery) and a 6S read against the meter
  (22.26 V against 22.65 V); the cell count was wrong and is fixed, not yet
  seen with a battery. Still open: warning and critical levels on a real
  discharge; the multimeter check is step 11 of the book's testing page; the
  current sensor; OxiDeck's display; a voltage-based remaining estimate;
  re-detection of cells under load if the sensor drops out in flight
  (counted again from the loaded voltage when it comes back).

## B8 notes — arming checks review

- **Plan check:** roadmap B8 says "a test, a STATUSTEXT and a line on the
  checklist"; the checklist is OxiDeck's (B7, not done, separate
  repository), so the line is a row in the book's arming table instead
  (the task's wording). No ADR covers arming as a whole; the order is
  `arm_reject_reason`'s and did not change.
- **The list (core, `arm_reject_reason`, in order):** already armed, kill
  switch, unexpected reset, platform fault (four texts: firmware CRC,
  board setup, parameter store corrupt, save failed), outputs held (ESC
  link), system overloaded, motor outputs (output map or no mixer),
  estimator not ready, not level, compliance (fence, Remote ID), battery
  low, no RC, RC channels shared, throttle not low. **Outside it:** the
  arm switch high at the first frame, a refused arm's switch not cycled,
  a clock fault step, more commands than a step takes, and on the board
  a malformed `COMPONENT_ARM_DISARM` (param1 not exactly 1 or 0) and the
  20 ms verdict wait.
- **What was missing and was added:** (1) the arm switch already high at
  the first RC frame was a **silent** refusal: the vehicle simply did not
  arm. It now raises `ArmRejected { ArmSwitchHigh }` once at that frame
  (`arm refused: arm switch was on: off, then on`); arming behaviour is
  unchanged. (2) Arming an armed vehicle read `arm refused: already so`;
  now `arm refused: already armed`. (3) A malformed arm command on the
  board answered DENIED with no text; it now also sends `arm refused:
  param1 must be 1 (0 disarms)`. (4) Tests that were missing:
  `arming_an_armed_vehicle_is_refused_as_already_armed`,
  `a_watchdog_or_brown_out_reset_refuses_arming_and_a_deliberate_one_does_not`
  (the core had only the SITL watchdog test),
  `two_rc_functions_on_one_channel_refuse_arming` (only the parameter
  check was tested, not the arm refusal). (5) The book listed the order
  without the load rule and the battery, and `NotLevel` in the wrong
  place; replaced by the table.
- **Defects found:** none in the arming decisions themselves. Found in
  this branch's earlier packages: the thrust gain kept learning after a
  disarm (B5 notes, fixed). The silent arm-switch refusal (above) is a
  pilot-information defect, fixed by the new reason.
- **Not verified:** the board texts (`notices.rs`, the malformed-command
  STATUSTEXT) are build-checked only; the firmware binary has no host
  tests, so the malformed-command path has none.

## Integration notes (2026-11-18)

- **What:** `feat/first-flight-code`, `docs/plan-english`,
  `feat/log-analysis`, `feat/gnss-compass` and `feat/crazyflie` were
  written side by side and merged in that order on `feat/integration`.
- **Renumbered at the merge:** compass calibration events to log tags 27
  and 28 (the battery work took 23..26), log schema 18; notice codes 11
  and 12; the compass parameters after the battery ones; the Crazyflie
  study from ADR-0022 to ADR-0024.
- **Changed at the merge:** `THR_GAIN_SAVE` (default 0) makes the
  automatic save of the learned thrust gain opt-in (see the B5 notes).
- **Plan translated:** `docs/plan/project-plan.md` is English now (892
  lines, structure unchanged).
- **OxiDeck side (repository `abcmakine/oxideck`, branch
  `feat/preflight-and-logs`, not merged):** the pre-flight checklist card
  (B7), the vehicle log page and a plan for Bluetooth LE to a Crazyflie.
  The card can show at best "not confirmed" with today's firmware: it
  needs the pre-arm check bit and the AHRS bit in `SYS_STATUS`, a rotating
  `prearm: <reason>` line and the reset cause in every boot line (proposed
  as B7a; not done). The log page is tested against a fake vehicle only.
- **Found at the merge:** the log header carries the whole parameter
  table and must fit the firmware's 2048-byte frame; a test guards it. At
  83 parameters it still fits, but the room is finite: the frame has to
  grow, or the header has to be split, before many more parameters come.
- **Gates:** all 12 pass on the merged tree, JSBSim included. Nothing of
  this ran on a board.

## B7a notes (2026-11-18): the vehicle side of the pre-flight card

- **What:** the board firmware reports what OxiDeck's pre-flight card
  (`feat/preflight-and-logs`, `docs/contract.md`) asked for: the
  `SYS_STATUS` pre-arm, `AHRS` and sensor bits, the load, a rotating
  `prearm: <reason>` and the reset cause in every boot line.
- **One check:** `Autopilot::arm_refusal(t)` (core, additive, read-only,
  time as an argument) is `arm_reject_reason`, the function the arm
  command and the arm switch run; the test
  `the_pre_arm_query_says_what_an_arm_request_would_get` steps a vehicle
  through no RC, throttle up and ready and checks that the query and the
  next arm request agree.
- **Spread, not added to a step:** the control interrupt asks at most
  every 100 ms of steps, and only on a step that so far took less than
  half the worst step seen, so the question never makes a worst step;
  the answer and its time go to atomics (`PREARM`, `PREARM_MS`), and the
  battery monitor's warning flag with it. Everything else (`SYS_STATUS`,
  the line) is built in the telemetry task from published state.
- **Bits (present / healthy), all from the board image or a task's own
  state, no board names:** gyro and accel 0x1/0x2 (an IMU in the image /
  set up and no new read error), mag 0x4 (compass in the image / running),
  baro 0x8 (in the image / running), GPS 0x20 (a GPS port / 3D fix within
  2 s), RC 0x10000 (a receiver port or ground sticks seen / frames within
  500 ms), AHRS 0x200000 (always / `supports_attitude_control`), logging
  0x1000000 (`LOG_MODE` not 0 and a log flash in the image / writer
  running), battery 0x2000000 (a voltage / not under `BAT_WARN_V` per
  cell), pre-arm 0x10000000 (always / armed, or the latest answer within
  1 s says an arm would be accepted). `load`: 1 s average, per mille.
- **Texts:** `prearm: <reason>` (NOTICE), every 2 s on its own telemetry
  tick (the 20-slot rotation keeps its period), only disarmed and refused;
  `<reason>` is the `arm refused:` table's text. Boot lines: `Oxipilot
  ready, reset: <cause>` unchanged; a boot problem now reads `<problem>;
  reset: <cause>`. To fit 50 characters three problem texts were
  shortened and two renamed so every boot line starts with a prefix the
  card reads as the boot line: `no board image in flash sector 11`,
  `board image has no crystal`, `board image app_offset mismatch` (was
  `firmware linked for another app_offset`, which the card took for a
  firmware line), `board image loop_hz unsupported` (was `board loop_hz
  not supported by firmware`). The reset cause was already read
  generically from the MCU's reset flags (`take_reset_cause`, F15d).
- **Against OxiDeck's card (read, not changed):** it reads `0x10000000`
  and `0x200000` exactly as sent, and `Oxipilot ready, reset: <cause>`.
  Not matched yet on its side: it does not parse `prearm:` lines (its
  proposal says to map them with the refusal table, which the texts
  follow), and its boot parser takes a reason only after `Oxipilot
  ready, reset: `, so `board image has no crystal; reset: pin` still
  reads as "no reset cause" there. Its contract also asked for SYS_STATUS
  and the rotation in the SITL: not done (the SITL sends the battery bit
  only, no STATUSTEXT).
- **Found:** `SYS_STATUS` and `GPS_RAW_INT` both use frame slot 5 at
  telemetry tick 12 of each second, so that second's `GPS_RAW_INT` is
  overwritten (4 of 5 a second go out); left as it was.
- **Not verified:** firmware build only, both boards; nothing ran on a
  board when this was written (the GEPRC part was seen in the 2026-11-18
  bench runs: boot line, `prearm:` line, `SYS_STATUS` bits). Board images byte-identical to 07e2bf8 (`cmp`, all three).

## Log additions notes (2026-11-18): RC on a change, rate setpoint (schema 19)

- **Checked first:** replay logs (`LOG_MODE` 2, SITL) already hold every
  RC frame the core saw, so the change rule is for `LOG_MODE` 1 only.
- **RC on a change:** `oxi_log::pace::rc_moved` (any channel by more
  than 10 us from the last logged frame), at most every 20 ms of steps,
  at the full pace only; the 10 Hz frame stays; thin and stopped
  unchanged (ADR-0013 amendment of 2026-11-18). The firmware's
  `step_normal` and the mirror `logdec::thin` use the same function;
  `thin_to_normal_with(.., None)` keeps the rule before it for
  comparison. `logdec --steps` takes a step's frame as exact when the
  logged frame before it is 40 ms or more older (`EXACT_AFTER_S`), else a
  range under 40 ms (was up to 100 ms). No header flag: schema 19 says it.
- **Rate setpoint:** `Outputs::rate_sp_rps` (core-types, additive),
  recorded by `AttitudeController::update_rate` and cleared by `reset`
  (`rate_setpoint_rps`), set by the core where it sets the demanded
  wrench; at the end of the `OUTPUTS` record. `logdec`: three columns at
  the end of `outputs.csv`; `--oscillation` gives each finding and each
  axis the target's, the measured rate's and the error's RMS and says
  whether the target is calm (the rate loop's cycle) or swings with it.
- **Found:** the firmware encoded `OUTPUTS` through a 300-byte buffer;
  the largest record (a full queue of `ParamRejected`) is 486 bytes (474
  before this field), so such a step's outputs were lost. The buffer is
  now `oxi_log::MAX_OUTPUTS_FRAME` (512) and a test keeps the largest
  record within it. Without events the record is 286 bytes.
- **Measured (not estimated):** `sim-runner --duration 20 --log`
  6235021 -> 6475021 bytes (+12 B x 20000 outputs, +12.0 KB/s at the
  SITL's every-step outputs); on the board that is +0.30 KB/s armed in
  `LOG_MODE` 1 (25 Hz), +0.24 KB/s in `LOG_MODE` 2 (20 Hz). The
  normal-mode copy of the SITL steps flight: 477684 -> 485808 bytes, the
  RC frames 274 either way, all twelve step frames on the command
  (before: 40 ms late). A stick that never stops (0.5 Hz sweep, 50 Hz
  receiver, on the mirror): 200 -> 600 RC frames in 20 s, +1.23 KB/s.
  `replay` of the new SITL log: 20000 compared, identical.
- **Tests:** `oxi_log` pace (change rule), outputs round trip and the
  largest-record fit; `core-control` rate setpoint kept and cleared;
  `logdec` normal-mode step exact and range cases, RC on change against
  the old rule, no change frames at the thin pace, the bench cycle's
  target calm, the `outputs.csv` columns.
- **Not verified:** nothing on a board when this was written (RC frames in
  the log at 47.6 Hz were seen in the second bench run); the firmware's
  `step_normal` rule is build-checked only (the mirror is what the tests run). Board
  images byte-identical to 07e2bf8.

## CF fixes notes (2026-11-18): seven open issues of B7a, CF4, CF6

- **Plan check:** ADR-0024 §4 (radio budget), §7 (brushed compensation),
  D4 (MAVLink over CRTP), ADR-0003/0004 (the shared code is GPL, so no
  Apache crate sees it) and the B7a contract with OxiDeck
  (`feat/preflight-and-logs`, read only). One decision changed, see the
  height message.
- **1. `SYS_STATUS` and `GPS_RAW_INT`:** each stream has its own frame
  slot now (8 slots: SYS_STATUS 6, height 7), so tick 12 sends both and
  `GPS_RAW_INT` goes out five times a second. The schedule is inline in
  the firmware's telemetry task (not host-testable); with one slot per
  stream there is nothing left that two streams share, except the text
  slot, which is a single if/else chain by design. RAM +1104 B (the two
  MAVLink tasks hold their frames across the writes).
- **2. Height:** `LOCAL_POSITION_NED` (#32), not `GLOBAL_POSITION_INT`
  as sim-runner sends: OxiDeck reads both, but takes `GLOBAL_POSITION_INT`
  only with a fix (`fix_deg` refuses 0/0), which a board without GNSS
  never has; `LOCAL_POSITION_NED` it takes as it is, and it wins over
  the global one for 1 s. `oxi_report::local_position`: sent only while
  the estimate is `initialized` and `vertical_valid` (nothing otherwise);
  `z` height (down, from the NED origin), `vz`; `x`/`y` and `vx`/`vy`
  only when their flags say so, NaN otherwise. 5 Hz on USB and the radio
  (tick % 5 == 4), 40 B a frame: the radio telemetry goes from about
  455 to about 655 B/s (about 37 of the 52 pieces a second that the
  ground side's 25 Hz sticks open; about 280 B/s left for parameters and
  replies). The SITL sends it too (5 Hz); the nano hop checks that it
  reads the hover height and carries no north/east without GNSS.
- **3. `SET_MODE`:** `CommandLong::from_set_mode` (param1 `base_mode`,
  param2 `custom_mode`, `DO_SET_MODE`); the board passes the result to
  `handle_command`, so the rules (an exact 1..7) and the verdict are the
  `DO_SET_MODE` ones and the reply is a `COMMAND_ACK` for 176 (as PX4).
  sim-runner already took `SET_MODE` (without an ACK); it now converts
  the same way and goes through its `DO_SET_MODE` branch, with the ACK.
- **4. Brushed compensation:** `brushed::battery_factor(cells, filtered
  V)` = cells x 4.2 / V clamped to 1..1.3; 1 without a voltage (the core
  monitor drops one that stopped for 1 s), without a cell count, or
  outside 2.5..4.5 V a cell. `compensate` scales and clamps to 100 %.
  Firmware: brushed outputs only, armed only (not the motor test), from
  `Autopilot::battery()` in the control interrupt: a multiply and a
  divide per step, no new parameter. `THR_GAIN`: the learner compares the
  accelerometer with the command-based model; compensated, the command
  gives full-pack thrust at any charge, so the learner sees one relation
  and holds the full-pack gain; below 1/1.3 of full or at a saturated
  duty the shortfall shows in the gain as before. Written in
  `subsystems/drivers.md`.
- **5. RC rule:** `oxi_log::pace::log_rc` (the paced frame or a moved
  one, with `RcChange`) is the whole decision; the firmware's
  `step_normal` and `logdec::thin` call it (the logdec copy is gone). The
  firmware passes its wrapping step count, logdec `None` before the first
  frame; both as before.
- **6. SITL parity:** `oxi_report` (new crate, GPL, no_std: core-types and
  oxi-mavlink) holds the `SYS_STATUS` bit building, the refusal word
  table (moved out of `notices.rs`; the board passes its platform-fault
  text and power hold as `PlatformContext`), the `prearm:` and boot lines
  and the reset names; the firmware and sim-runner both use it, so no
  table exists twice. sim-runner: present once a sensor sampled, healthy
  while it samples; RC once sticks came; logging with a log file;
  `AHRS`, `PREARM_CHECK` from the core as on the board; boot line at the
  first heartbeat and every 20 s, `prearm:` on odd seconds while refused.
- **7. Docs:** `drivers.md` and `battery.md` said the charging/USB flags
  were unused; they hold the outputs and refuse arming since CF6. Fixed.
- **Not changed:** no log or parameter format (no schema bump, paramgen
  unchanged); board files untouched, board images byte-identical to
  ad64708 (`cmp`, all three).
- **For OxiDeck (not changed, read only):** read `LOCAL_POSITION_NED`
  `z` as the height and treat NaN `x`/`y` as "no horizontal position"
  (today it copies them into the position as they are); it can close the
  take-off climb on `-z` on the radio; a `SET_MODE` gets a `COMMAND_ACK`
  for 176; the SITL's `prearm:` and boot lines are the board's.
- **Before trusting it (a board or a vehicle only):** that the radio
  carries the about 655 B/s (CF7) and the 5 Hz height arrives over BLE;
  the barometer height near the floor (CF9) that the height message
  shows; the compensation against a real 1S pack: hover duty over a
  discharge, and `THR_GAIN` steady across it; that `SET_MODE` from a real
  ground station is answered.
- **Gates:** all 12 pass (`kapilar.sh`, JSBSim included); firmware builds for both boards (sizes in the size history). Nothing ran on a board.


## Commanded take-off notes (2026-11-19): ADR-0024 D2 option B

- **Plan check.** ADR-0024 D2 was "virtual sticks first"; the owner
  changed it to B (commands from the computer; the Bluetooth tunnel's
  470 B/s makes the on-board height loop the robust choice as well), with
  arming without RC. Deviations from ADR-0024 6.2 B's sketch: no
  take-off time limit parameter (the ground station sends Land; the two
  new parameters are `RC_NEED` and `TKO_ALT_MAX`); arming without RC
  added; the ground-station loss takes the RC loss's path whole, so on a
  vehicle with a position it returns first (the Crazyflie has none: it
  lands). Compliance: the bench profile (30 %, 60 s) applies unchanged to
  a commanded take-off; the geofence ceiling clamps its height and its
  climb limit acts in AltHold.
- **Inputs.** `Inputs::gcs_heartbeat` is new: nothing about the ground
  station reached the core before (commands come through
  `Inputs::commands`, `MANUAL_CONTROL` as `Inputs::rc`). The board counts
  HEARTBEATs with `MAV_TYPE` 6 on USB and the radio; the control
  interrupt gives one flag per change.
- **Timeout.** A constant 3 s (`GCS_TIMEOUT`), not a parameter, and not
  `RC_TIMEOUT_T`: ground stations beat at 1 Hz, `RC_TIMEOUT_T` (0.5 s,
  at most 5 s) is the RC frame rate's. So a silent ground station lands
  the vehicle within 3 s + `FS_HOLD_T` (ADR-0024 6.5).
- **No sticks.** A stale RC frame's sticks were read until now (harmless
  with `RC_NEED` 1, where the RC loss has acted by then); the sticks now
  come only from a fresh frame (`rc_fresh`, once a step), so a frame seen
  once before arming cannot tilt a commanded hover. Stick modes stay
  refused without fresh frames; a lost height in AltHold goes to the
  failsafe instead of Stabilize when there are no sticks (Stabilize would
  idle the motors in the air).
- **Take-off.** `takeoff_pending` holds AltHold's take-off request until
  the vehicle leaves the ground: AltHold asks for a take-off only above a
  0.3 m/s climb set point, which a target under 0.2 m (`ALT_P` 1.5) would
  never give.
- **Measured (simulation only, nano plant at 500 Hz, barometer only, 0.2
  m/s gusts):** 90 % of 0.3 m in 1.30 s, highest 0.337 m, hover error
  0.046 m, tilt 2.72 deg, touchdown 0.65 m/s; ground station closed in
  the hover: loss seen after 2.9 s, landed 0.65 m/s; silent in the climb:
  loss at 0.15 m, landed 0.69 m/s. **Drift 4.7 m in the 5 s hover**: no
  position, the vehicle goes with its tilt error and the air; the tether
  or net of ADR-0024 6.4 is required.
- **Hot path:** 35623 -> 36280 instructions (+1.8 %): `handle_command`
  +238 (the take-off), `step` +361 (the link supervision, the
  height-loss choice, the take-off request, the freshness of RC taken
  once a step), `arm_reject_reason` +26; baseline rewritten.
- **Findings, not done here:** there is no tilt or crash cut-off for
  multirotors (only the arm check looks at the tilt); a vehicle that
  tips over in a commanded flight keeps its motors running until the
  landing detection or a forced disarm. The landing's touchdown raises
  `ActuatorSaturated` warnings on the nano plant (about 250 in the last
  seconds of `commanded_hop_and_land`), as the virtual-stick landing
  does.
- **For OxiDeck** (not changed here): HEARTBEAT `type` 6 at 1 Hz while
  connected; arm (400, param1 1); take off (22, param7 height); land
  (21); stop (400, param1 0; param2 21196 in the air); repeat until the
  COMMAND_ACK. Book: MAVLink contract, "Commanded flight without RC".

## Thrust hop notes (2026-11-19): ADR-0024 6.7, the first flight without a height

Why: on the Crazyflie the barometer read 0.8..1.2 m low with the motors at
25..29 % (bench notes of the same day), so no height loop near the
ground; the owner's first flight is a hop of a few centimetres, level,
from the computer, tethered by the USB cable.

- **Plan check.** ADR-0024 6.6 flew the first hop in AltHold on the
  barometer; 6.7 (new) replaces it for the first flight by an open-loop
  thrust hop. Deviations: (1) the hop's rate loop runs without INDI's
  increment (below), the only place in the core where INDI is not the rate
  law; (2) the owner raised the bench profile's cap from 30 % to 50 %
  (30 % does not lift the vehicle; without the profile the board does not
  arm on the cable nor without Remote ID); (3) under the bench profile a
  hop is allocated within the cap and passed through the exact inverse of
  the squeeze, so the cap still bounds the outputs through the same
  `bench_scale` but the hop's roll and pitch authority is not squeezed. No
  new parameter; no new flight mode.
- **Where it lives.** An internal state of Stabilize (`Autopilot::hop`):
  no flight-mode wire tag, no `custom_mode`, nothing in OxiDeck's mode
  mapping; the mode stays Stabilize. Visible through the events
  `ThrustHopStarted` / `ThrustHopEnded { reason }` and their lines.
- **Command.** `Command::ThrustHop { ceiling, ramp_s, hold_s }` (log tag
  12); MAVLink 31012 (`MAV_CMD_USER_3`, next to 31010 beep and 31011 ESC
  identify; `NAV_TAKEOFF` has no thrust form): param1 ceiling (level motor
  command, the fraction of the motor range the ESCs receive), param2 ramp
  s, param3 hold s. Clamped: ceiling `MOT_IDLE`..1 (the cap under the
  bench profile), ramp 0.2..5 s, hold 0..10 s; not finite or a ceiling not
  above zero refused.
- **Integrators and airmode on the ground.** Stabilize today resets the
  INDI filters every step while `landed` (`hold_idle`) and gives no
  moment, except under the bench profile. A hop cannot use `landed` for
  that: without a height the core cannot tell when it left the ground.
  INDI on the ground builds up moment (host test: 59 times the
  proportional moment after 0.5 s for a 2 degree error held by the
  ground), so the hop uses the proportional rate law throughout
  (`update_yaw_rate_direct`: moment = I K_rate (rate target - filtered
  gyro)), which cannot wind up; it loses INDI's rejection of a steady
  disturbance (a small steady tilt). No thrust-gain learning during a
  hop. `landed` turns false at 90 % of the model's hover thrust (estimator
  hint, the disarm rule). Airmode is unchanged; the proportional moments
  on the ground are tiny, so it raises nothing there.
- **Ends.** Ramps down from where it is at the same rate on Land, link
  loss (no failsafe mode), critical battery (whatever `BAT_CRIT_ACT`),
  attitude loss; stops at once on any disarm (the 60 s bench limit and
  the tilt cut-off included); another mode drops it.
- **Tilt cut-off** (finding of the commanded take-off notes): 60 degrees
  (or `STAB_TILT_MAX` + 20) for 0.3 s, armed, self-levelling modes (not
  Manual), attitude valid: disarm and `TiltCutoff` (tag 33, critical).
- **SITL** (nano plant, 500 Hz, barometer only, no RC, `RC_NEED` 0): the
  plant hovers at a level command of **0.70** (sqrt(0.294 N / 0.6 N), no
  ground effect modelled). `thrust_hop`: 0.72, ramp 1.5 s, hold 0.3 s:
  up 0.055 m, tilt 0.06 deg, touchdown 0.60 m/s, disarmed by itself at
  about 8.8 s. Sensitivity: 0.74 / 0.6 s hold: 0.45 m, touchdown 2.3 m/s;
  0.73 / no hold: stayed down (0.006 m); 0.71 / 0.5 s: 0.047 m.
  `thrust_hop_link_loss`: 0.71, the heartbeat stopped at 5 s, lost at 8.0
  s in the hold, ramped down and disarmed in Stabilize, up 0.087 m,
  touchdown 0.78 m/s. `thrust_hop_tip_over`: a motor dies at 7.2 s, the
  vehicle rolls to 65 deg, the cut-off stops the motors within a second.
- **Hot path:** 36280 -> 38007 instructions (+4.7 %), 1121 -> 1227 call
  sites: the hop branch and the direct rate law, the tilt check every
  armed step (`acosf`), `allocate_multirotor_within` out of line,
  `handle_command` +231 (the hop command), `set_mode` +22 (the hop's end);
  baseline rewritten.
- **Bench procedure** (nothing run yet): ADR-0024 6.7 and the book's
  [thrust hop](book/src/subsystems/modes-and-failsafe.md#thrust-hop); in
  short: weighted down first at 0.20, then free from below the expected
  hover, raised in steps of 0.02..0.03.
- **Open:** everything on a vehicle; the real hover command of the
  Crazyflie (the model's 0.70 is a guess: the owner's 30 % did not lift
  it); the ground effect, which the plant does not model, lowers the
  thrust needed for the first centimetres.

## Log destinations notes (2026-11-19): ADR-0028, the USB stream first

Owner's decision: how a board can log is a property of the board file;
the first new destination is a live stream over USB, so a tethered
flight of the Crazyflie (no log flash) is recorded on the PC.

- **Plan check.** ADR-0013 decision 3 foresaw a MAVLink stream backend
  and named the parameter `LOG_BACKEND`; it is `LOG_DEST` here (amendment
  in ADR-0013), and the stream is USB only. ADR-0024 D6 ("no on-board log
  for the first hops") is superseded for a tethered flight (note in
  ADR-0024). Roadmap: new step CF7a; CF10 keeps the log too.
- **Schema.** `[log]` with `default` and `[log.dest.flash|usb|internal]`
  (`max_mode`, `address`, `size`); image record 7, 11 bytes, one per
  destination; a board without `[log]` keeps its image and its flash as
  the only destination (`BoardImage::log_destinations`). Numbering 0
  default, 1 flash, 2 usb, 3 internal (reserved: boardlint refuses it,
  the record already has address and size). The GEPRC, Crazyflie and
  `ornek-f405` images grew by their records.
- **Choice.** `oxi_board::logdest::choose` (host-tested): a refused
  `LOG_DEST` falls back to the default, a `LOG_MODE` above `max_mode` is
  lowered; both a WARNING at every connection and every other log line;
  the header carries the mode in effect.
- **Stream.** Writer (thread mode) to an 8 KB ring of whole frames, header
  first at every start (a generation counter: the link raises it at every
  start, the writer queues the header for it); the USB link task packs
  LOGGING_DATA (`oxi_mavlink::logging::Packer`) for at most 15 ms a turn,
  turns every 5 ms while the stream is the destination and keeps the
  telemetry on a 40 ms clock. Starts with every new link session and on
  `MAV_CMD_LOGGING_START`; `LOGGING_STOP` holds it. A full ring drops
  whole frames, counted (`drop C+S`) and noted in the stream.
- **hotpath.** The first build failed the gate: the stream ring's push
  used the same iterator chain as `FrameRing::push`, and the shared
  generic instance went out of line in the control interrupt too
  (`Enumerate::next` called from `FrameRing::push`). Plain index loops in
  the stream ring fixed it; the gate passes on the old baseline (36301
  -> 36300 instructions, 1121 -> 1118 call sites, against the tree before
  this package built the same way).
- **Bench timing test** (not run): the book's log page, "Bench timing
  test": `BENCH_PROFILE` 1 with the USB stream gives the armed pace while
  disarmed; `logget --watch` is the baseline (stream stopped, the feed
  runs), `logget --stream --status` the measurement, `LOG_MODE` 2 the
  worst case; pass numbers in the table there.
- **OxiDeck's `.tlog`** (read only, not changed): the recorder writes
  every message its `mavlink` 0.19 common dialect decodes, re-encoded
  with `write_v2_msg`, after an 8-byte big-endian time stamp. LOGGING_DATA
  is in the common dialect, so the stream is kept; a message id outside
  the dialect would be dropped (the reader skips it whole). OxiDeck
  ignores LOGGING_DATA otherwise; whether it reads the port fast enough
  for replay mode is not measured.
- **Open:** everything on a board: the stream on the Crazyflie and the
  GEPRC, the timing test, whether a host that closes the port makes the
  writes time out on Windows (the restart rule relies on it; a
  `LOGGING_START` covers it either way), OxiDeck holding the port while
  the stream runs. The SITL does not stream (it logs to a file).

## Level take-off and PX4's rate loop notes (2026-11-19): ADR-0029, ADR-0030

- **Plan check.** ADR-0024 6.7 (the hop's proportional-only law) and
  ADR-0020 (INDI with a vehicle model from `VEH_PROP_IN`) are superseded;
  ADR-0019, 0021, 0022, 0025 amended (status lines). The owner changed the
  direction twice during the package: first from a bounded INDI share
  (ADR-0029's withdrawn design) to a PX4-style law, then to PX4's own
  logic and base values with no inventions of ours ("stay on PX4's road";
  our part is the hobby side). Deviations kept and stated in ADR-0030:
  `ALLOC_AIRMODE` default 1, `GYRO_LPF_HZ` 60, no yaw weight in the
  attitude loop, the climb integrator held through the take-off ramp, the
  learned hover thrust stored at disarm.
- **Study (ADR-0029).** PX4, ArduPilot, Betaflight and INAV all hold their
  rate integrators while the vehicle is known to stand, release them on
  thrust or throttle evidence and bound them (0.3..0.8). The bench's
  slide and lean came, in simulation, from the steady moment (centre of
  gravity, motor mismatch) against a law without integral action; the
  30-degree yaw from a steady yaw moment.
- **SITL error plant** (new hooks): `QuadParams::cg_offset_m`,
  `yaw_torque_per_thrust_m`, `spin_reversed`; `SimConfig::floor_tilt_rad`;
  `ImuConfig::accel_offset_mps2`; `[scenario.plant]` in scenarios with the
  checks `max_drift_m` and `max_yaw_change_deg`. The plant's ground is
  rigid (no pivot, no slide, no roll on the feet), noise is white, the
  motors quadratic first-order: the light phase before lift-off, vibration
  rectification and brushed motor curves are not simulated.
- **Numbers** (nano with the bench's errors, defaults only): the table in
  ADR-0030. Hop: 18 deg / 0.75 m / 28 deg yaw (INDI's proportional hop) ->
  3..5 deg / 0.2..0.3 m / 10 deg (PX4). Pilot: 6..11 deg -> 1..2.4 deg.
  Held at 90 % of hover: the integrator winds to its limit (PX4's rule),
  motor spread 0.44 -> 0.92, tips in one seed of two.
- **Parameters**: 90 -> 95 (`VEH_PROP_IN`, `INDI_YAW_G2` out; `RATE_RP_P`,
  `RATE_RP_I`, `RATE_RP_D`, `RATE_Y_P`, `RATE_Y_I`, `GYRO_DLPF_HZ`,
  `EKF_DRAG` in; `THR_GAIN`/`THR_GAIN_SAVE` renamed `THR_HOVER`/
  `THR_HOVER_SAVE`). Log header 2052 B: `MAX_FIRMWARE_FRAME` 2048 ->
  3072; schema 23 -> 24 (also `board_positions` in the header); old logs
  do not replay.
- **Part 4, motor layout.** `MOT_REV` does nothing on brushed outputs
  (DShot direction commands only), so the bench's "MOT_REV 1 fixed the
  yaw" cannot be its doing. PX4's Crazyflie 2.1 airframe gives the rotor
  directions of the core's quad X table. The board file now states
  `positions = [1, 4, 2, 3]` and `spin = "frame"` (image record 8);
  `OUTn_FUNC` -1 means the board's position, a set value overrides; a
  `spin = "reversed"` board flips the mixer's yaw sign.
- **Hot path:** 37538 -> 37085 instructions, 1186 -> 1165 call sites;
  baseline rewritten.
- **Open:** everything on a vehicle; the yaw sign of the Crazyflie from a
  logged hop; the gains identified in flight (roadmap C4b); a ground
  model that pivots; the nano's drag for `EKF_DRAG` (0.23 in the model,
  not measured).

## Room left in the parameter stores (measured 2026-11-19, after ADR-0030)

- **Log header:** 2052 B with 95 parameters; the frame is 3072 B since
  ADR-0030 (`oxi_log::MAX_FIRMWARE_FRAME`), about 48 more parameters.
- **Parameter store:** 95 x 21 + 10 = 2005 of 2048 B: two more.

## Room left in the parameter stores (measured 2026-11-19, after `LOG_DEST`)

- **Log header:** 1968 B of the 2048 B frame (`oxi_log::MAX_FIRMWARE_FRAME`)
  with the core's 90 parameters (SITL header, measured from a
  `sim-runner --log` file; 1947 B with 89 before `LOG_DEST`, 1905 B with
  87 on 2026-11-18): 80 B left, about three more parameters. The test
  `header_round_trips` (`crates/log/src/tests.rs`) keeps it.
- **Parameter store:** 2048 B, 21 B a parameter after 10 B of framing:
  the core's 90 take 1900 B (the build-time assertion in
  `crates/firmware/src/params.rs` counts these), 148 B left, seven more;
  counted as on 2026-11-18 with the six `SERn_ALLOW` (96), 2026 B, room
  for one.
- Anything that needs many settings (an OSD layout) must not go into the
  core's table as it is: grow or split these first, or keep such settings
  outside the core's table. The OSD layout took the second way (ADR-0027):
  its own table and record, nothing added to these two.

## Bench notes (2026-11-21): HL2 on the Crazyflie 2.1+, Land on the floor

Main 94cb832 flashed, driven over Bluetooth from OxiDeck. No GNSS, no
compass, no range sensor.

- **Parameter store migration** seen on the board: "loaded (old format)",
  Save accepted, "saved and loaded", 102 of 102 parameters identical
  before and after; cold boot "loaded from flash".
- **Control step**: worst 1041 to 1135 us of the 2000 us step at 500 Hz,
  no overruns.
- **Status lines**: "Accelerometer calibration: not calibrated (offsets 0,
  scales 1)" (OxiDeck's check), "yaw osc 141 Hz 35 dps", loop max 1135 us,
  barometer 99899 Pa.
- **Hops of 25 % and 50 %** (1.5 s ramp, 1 s hold): stayed on the floor,
  ramped down and disarmed by themselves, clean.
- **65 %** (ramp 2.5 s, hold 0.5 s): the owner saw it lift very slightly
  and come straight back down; then the motors ran on the floor for a long
  time; it did not tip over (roll -0.5, pitch -0.9 degrees afterwards) and
  disarmed by itself. Telemetry (LOCAL_POSITION_NED at about 1.5 Hz; z
  down, positive z is under the arming point):
  - ramp up: z 0.00, 0.03, 0.16, 0.26, 0.29, 0.39, 0.43 (the estimate sinks
    0.4 m into the floor while the vehicle sits on it), vz about 0;
  - hold done at t0, `Stabilize -> Land` 0.13 s later: z 0.75 (t0 - 0.3),
    0.80 (+0.6), 1.04 (+1.5), 1.28 (+2.1), 1.32 (+3.1), 1.20, 1.14, 1.15
    (+5.3), 1.30, 1.38, 1.43, 1.54, 1.60 (+9.1), 1.52, 1.29, 1.01 (+11.3);
    vz +0.07 .. +0.57 m/s (down) throughout;
  - `Land -> Disarmed` at t0 + 11.8 s; disarmed on the floor afterwards,
    z 0.00 (the reference follows the estimate while disarmed) and vz
    -0.21, -0.32, -0.36, -0.37, -0.36, -0.34, -0.32, decaying slowly.
- **Reading** (HL3, ADR-0036 amendment): the estimate's vertical speed was
  biased the whole Land, so the touchdown suspicion (|vz| under 0.15 m/s
  for 0.3 s) did not come; in SITL with the HL1 wash model it took under
  3 s. SITL reproduces the trace with an accelerometer shift that exists
  only with the motors on (+0.3 to +0.35 m/s^2 per unit command, fitted,
  not measured); the wash alone does not. HL3 adds the IMU's ground cue
  and thrust probe to every landing.
- **Next on the bench**: the same 65 % hop; Land should disarm within about
  2 s on the floor. A Land from a hover: no thrust dips in the air.
  Calibrate the accelerometer and repeat; a `LOG_MODE` 2 log of a few
  seconds on the floor at 65 % (motors on, then off) measures the shift.

## Bench notes (2026-11-18): first run of the merged main on the GEPRC F405

USB power only, no battery, no RC, no propellers; firmware built from main
(6ab254b) plus the battery-bit fix below, flashed together with board
image version 4.

- **Seen on the board:**
  - Boot line `Oxipilot ready, reset: software`; `firmware crc ok`;
    `params: loaded from flash`.
  - `prearm: no RC` every 2 s; an arm request is answered
    `arm refused: no RC` (the same reason).
  - Loop: last 217 us, max 489 us, 0 overruns, load 25 % (1 s average).
  - Stream rates over 50 s: HEARTBEAT 1.0 Hz, SYS_STATUS 1.0 Hz,
    GPS_RAW_INT 5.0 Hz (no longer overwritten), LOCAL_POSITION_NED 4.9 Hz
    with NaN x/y, ATTITUDE 24.8 Hz.
  - SYS_STATUS bits: gyro, accel, baro, AHRS, logging present and healthy;
    mag, GPS and RC present and not healthy (nothing wired);
    PREARM_CHECK not healthy.
  - GNSS task searching (38400 and 9600 baud), compass probe without an
    answer: both as expected with nothing connected.
  - 89 parameters listed (83 + 6 `SERn_ALLOW`); a `PARAM_SET` followed
    by Save came back after the reset (`params: saved and loaded`).
  - Log pacing: the disarmed log held 3000 IMU rows over 299.8 s (10 Hz)
    and 298 barometer rows (1 Hz), then stopped: 208884 B, unchanged on a
    second listing. `logget` downloaded it in 1.2 s (171.9 KB/s);
    `logdec` shows the three rate-setpoint columns.
  - OxiDeck (main plus its fix branch) on the same board: the pre-flight
    card reads the boot line, reset cause, CRC, parameter store, load and
    the pre-arm reason; forced disarm is accepted.
- **Found and fixed:** on USB power the battery sense pin reads 0.75 V and
  SYS_STATUS reported a present, healthy battery. `battery::voltage_v`
  now reports no battery under the core's `PRESENT_V` (2.5 V); seen on
  the board (voltage 65535, battery bit not present).
- **Seen, by design:** a mode change while disarmed is refused
  (`refused: not armed`).
- **Not verified (needs a battery, RC, GNSS or a compass):** battery
  voltage scale and failsafe, RC and switches, the motor path with
  `GYRO_LPF_HZ` and the INDI change, the thrust-gain save, GNSS fix,
  compass and its calibration, RC-on-a-change logging.
  (The RC, switches and RC-on-a-change logging were seen in the second
  run below.)

## Bench notes (2026-11-19): commanded flight, first steps on the Crazyflie

- **Set and saved:** `VEH_PROP_IN` 1.77 (the board still had 5.0),
  `RC_NEED` 0, `BENCH_PROFILE` 1, `FS_HOLD_T` 0.
- **Found: the vehicle never reported its arm check.** The pre-arm answer
  was taken only on a step shorter than half the worst step seen. Here
  every step takes about 700 us (the IMU read over I2C) and the worst is
  about 950, so that never held: `SYS_STATUS` showed the check as failing
  and no `prearm:` line was sent. The answer is now also taken on a step
  shorter than half the loop period.
- **Arm on USB under the bench profile:** accepted (the USB power hold is
  waived there), mode Stabilize, outputs 1080..1093 us (idle 8 %), and
  the vehicle disarmed itself after the idle time. Propellers on, the
  vehicle weighted down by the owner.
- OxiDeck's own gate still stops its Take off sequence: the accelerometer
  is not calibrated (six-side calibration not done).
- **Commanded sequence, propellers on, vehicle weighted down, on USB,
  log streamed (`LOG_MODE` 2):** arm, `NAV_TAKEOFF` 0.1 m, hold, `NAV_LAND`
  all accepted; Stabilize at idle 8 %, AltHold stepping to 24 % and
  climbing to the bench cap (29 %), the four outputs within 2 % of each
  other.
- **Barometer under the propellers:** the pressure rises with thrust:
  +2.5 Pa at idle (0.2 m low), +10..14 Pa at 25..29 % (0.8..1.2 m low).
  The height estimate followed it to -1.4 m while the vehicle stood
  still. Barometer height is not usable near the ground on this vehicle
  (the weight on top may have made it worse; not separated).
- **Land on the desk** did not end by itself in 5 s: it ramps down while
  the estimated height still falls (24 % to 21 % in 3.5 s).
- **Vibration, motors at 25..29 %:** accelerometer standard deviation
  3.5 / 5.1 / 9.4 m/s2 (x/y/z; 0.04 with motors off), gyroscope 0.36 /
  0.45 / 0.20 rad/s (0.01 off), sampled at 500 Hz. Roll moved 1.5 degrees
  and yaw 25 degrees in 8 s. Mean accelerometer offsets with motors off:
  0.05, -0.04 m/s2 (0.3 degrees of level error, uncalibrated).
- **Ground-station link cut in AltHold** (OxiDeck killed): SafetyOverride
  about 3.4 s after the cut, motors to 20 %, disarmed about 6.7 s after
  the cut, no command sent.
- **Stop motors** (forced disarm): disarmed 4 ms after the command
  reached the core.
- Conclusion for the first flight: no barometer in the loop near the
  ground; an open-loop thrust hop with level attitude instead.

## Bench notes (2026-11-19): commands over Bluetooth did not arrive

- **Seen:** OxiDeck over Bluetooth showed telemetry and listed the
  parameters, but the vehicle kept saying `prearm: no ground station
  heartbeat` and an arm command got no answer. Nothing had been commanded
  over Bluetooth before (the earlier run was read-only).
- **Measured** with counters added to the syslink status line (`sysl rx R
  dr D/U up NB Mf hb H`: uplink MAVLink bytes, whole frames, heartbeats),
  read over USB while OxiDeck talked over Bluetooth: 4820 bytes up, 40
  frames, 2 heartbeats in 75 s. The bytes arrive, frames of two pieces or
  more arrive cut; frames of one piece (parameter requests) pass.
- **Cause:** the ground side wrote values without a response 10 ms apart
  in bursts of 4; about 26 a second reached the vehicle, the rest were
  dropped on the way. (The earlier "the link carries 26 packets a
  second" was this loss, not a pace.)
- **Tried in OxiDeck's device profile** (data, not code): the other
  length rule: no link at all, so the rule in use is right. Writes with a
  response: under one value a second, no link. Writes without a response
  one at a time: 45 ms apart, 15 packets a second arrive, heartbeats
  1.8 of the 2 a second, never 3 s without one, the vehicle ready to arm;
  30 ms apart, 26 packets a second but heartbeats 1.4 a second and three
  `no ground station heartbeat` lines in 95 s.
- **State:** the profile with 45 ms is in OxiDeck's working tree, not
  committed: fourteen of its end-to-end tests assume the old pace. No arm
  or hop was sent over Bluetooth (owner away, propellers on). With 15
  packets a second the downlink carries about 270 B/s, less than the
  radio streams ask for.

## Bench notes (2026-11-19): thrust hops, weighted down

Crazyflie 2.1+, propellers on, a weight on top (owner), USB cable, bench
profile (cap 50 %), `LOG_MODE` 2 streamed. Sent with `logget --stream
--gcs --do 4:400:1 --do 5.5:31012:<ceiling>,1.0,2.0` (the tool sends a
ground station's heartbeat and the timed commands; a forced disarm at
13 s as a net).

| Ceiling | Outputs in the hold | Roll / pitch, largest | Gyro sd (rad/s) | Accel sd x/y/z (m/s2) | End |
|---|---|---|---|---|---|
| 20 % | 0.19..0.21 | 0.6 / 0.7 deg | 0.19 0.25 0.22 | 4.7 7.1 3.2 | hold done, ramp down, disarmed by itself |
| 35 % | 0.34..0.36 | 0.7 / 0.8 deg | 0.20 0.10 0.11 | 3.8 9.2 6.1 | the same |
| 50 % | 0.49..0.50 | 0.8 / 0.9 deg | 0.21 0.11 0.10 | 8.4 16.3 9.7 | the same |

- Ramp 1 s, hold 2 s, ramp down as commanded each time; ACKs and the
  `thrust hop:` lines arrived; no stream gaps; the four outputs within
  0.02 of each other in the hold (0.06 during the ramps).
- The attitude estimate did not move (under 0.3 degrees of change over a
  hop) although the accelerometer noise reaches 16 m/s2 (sd) at 50 %.
- Battery 4.21 V at rest, 3.99 V lowest at 50 %; barometer +22 Pa at 50 %
  (1.9 m low).
- Not learned here: whether 50 % lifts the vehicle (the weight held it;
  the nano model says hover needs about 70 %), and how much of the
  vibration is the weight on the frame.

**Owner's decision after these (2026-11-19):** the bench profile is what
lets a vehicle be commanded while it hangs on the computer's cable, not a
thrust limit; a better name for it is to follow. First step, done here:
a thrust hop is no longer under the profile's motor cap (its ceiling is
the limit; clamp `MOT_IDLE`..1). Every other mode keeps the 50 % squeeze
for now: removing it altogether changes three desk yaw tests whose cause
is not understood yet. `hotpath` baseline rewritten: 38007 -> 37538
instructions (the within-cap allocation left the step).

**Free, limited from above by the owner, ramp 1.5 s, hold 0.5 s:**

| Ceiling | Largest roll / pitch | Yaw change | Gyro sd x/y (rad/s) | Battery, lowest | Owner saw |
|---|---|---|---|---|---|
| 40 % | 1.3 / 1.1 deg | none | 0.84 / 0.88 | - | did not lift |
| 45 % | 2.4 / 0.4 deg | 1 deg | 0.90 / 0.89 | 4.03 V | did not lift |
| 50 % | 3.1 / 0.8 deg | 5 deg | 0.78 / 0.86 | 4.00 V | (asked) |

Each ran as commanded and disarmed by itself. The mean specific force
stayed within 9.0..10.8 m/s2: no sign of leaving the ground in the log.
The roll grows with the ceiling and at 50 % the vehicle turned 5 degrees
on its feet: it is getting light. The vibration free (accelerometer sd
up to 18 m/s2 at 50 %) is as high as under the weight, so it is not the
weight's doing.

**After the cap was lifted for hops (hold 0.3 s):**

| Ceiling | Largest roll / pitch | Yaw change | Specific force (0.25 s means) | Owner saw |
|---|---|---|---|---|
| 55 % | 3.0 / 1.1 deg | 5 deg | 9.0..11.2 | - |
| 60 % | 4.3 / 2.1 deg | 28 deg | 8.8..10.6 | not quite off the ground, slid one way |
| 65 % | 9.1 / 9.0 deg | 29 deg | 12.7 then 6.7 | (asked) |

- At 65 % the vehicle left the ground for about 0.3 s: the specific
  force jumps to 12.7 and falls to 6.7 m/s2, the rates reach 4.8 rad/s
  and the outputs spread from 0.08 to 0.76. Lift-off is between 60 and
  65 % of the motor range (battery 3.85 V under that load).
- Output assignment and spin directions were checked against the core's
  frame table (`OUT1..4_FUNC` = 1, 4, 2, 3 set by the owner): they match.
  The lean (always to the left, growing with thrust) and the yaw are a
  steady disturbance (the USB cable, the owner thinks) that the hop's
  proportional rate law does not cancel.
- Open: disturbance rejection once the vehicle is light; the vibration
  (gyroscope sd up to 2.9 rad/s in the 65 % hop).

**70 %, hold 0.2 s:** in the air for about 0.6 s; roll to 26.6 degrees,
pitch to 14.8, yaw 120 degrees at up to 5.4 rad/s, outputs from 0.08 to
0.93; disarmed by itself (the tilt cut-off's 60 degrees not reached). In
the log the yaw rate grew against the yaw command twice.

**The yaw sign was wrong: `MOT_REV` 1.** Single-motor pulses (45 % and
60 %, disarmed) did not move the vehicle on its feet, so they showed
nothing. The comparison that did: the 60 % hop, where the vehicle is
light but stays down.

| `MOT_REV` | Yaw change in the 60 % hop | Largest roll |
|---|---|---|
| 0 | 28 deg | 4.3 deg |
| 1 | 6 deg, repeated: 3 deg | 3.3 deg, repeated: 2.0 deg |

The propellers of this vehicle turn the other way round from the core's
default for a quad X (front right and rear left clockwise seen from
above, it follows). With 0 the yaw loop fed the turn. Saved on the board
as 1. Open: this is a fact of the vehicle and belongs in its board file
as the default, not in a parameter someone has to know to set; ADR-0024
and OxiDeck's diagram both assumed the other direction.

**70 % again with `MOT_REV` 1 (hold 0.2 s):** in the air for about half a
second; yaw 14 degrees (120 before), roll to 20.9 degrees, pitch to 13.9,
rates to 6 rad/s, outputs 0.25..0.79; disarmed by itself. The yaw holds
now; roll and pitch still swing widely in the half second (the owner
limits the vehicle from above: contact with that limit is not separated
from the control's own behaviour).

## Bench notes (2026-11-19): log stream over USB, timing without motors

Crazyflie 2.1+, disarmed, bench profile (armed log pace), 500 Hz loop,
`logget --stream`; baseline taken with the stream held (`--watch`).

| | Baseline | `LOG_MODE` 1 | `LOG_MODE` 2 |
|---|---|---|---|
| Stream | - | 16.8 kB/s | 25.9 kB/s |
| Dropped (ring + stream), sequence gaps | - | 0+0, 0 | 0+0, 0 |
| Load, 1 s average | 31 % | 31 % | 31 % |
| Worst step | 957 us | 957 us | 1041 us (log segment 95 us) |
| Feed in the step, longest | - | 21 us | 121 us |
| Longest USB write (lowest priority) | - | 5.7 ms once, then 1.3 ms | 1.6 ms |
| Overruns | 0 | 0 | 0 |
| Telemetry beside the stream | - | attitude 25 Hz, heartbeat 1 Hz | the same |
| `logdec` on the capture | - | IMU 250 Hz, outputs 25 Hz, no gaps | every step (IMU 500 Hz), no gaps |

Normal mode streams more than the 6.5 kB/s the note above predicted for
500 Hz (the armed pace under the bench profile logs more steps); it fits
with room. Not measured: armed with the motors running, and with OxiDeck
as the reader instead of `logget`.

## Bench notes (2026-11-19): first boot on a Crazyflie 2.1+

- **Flashing:** the stock flash was read out first (1 MB over the ROM
  DFU, kept outside the repository; bootloader at 0x08000000, stock
  application to 0x0803FBFF, sectors 10 and 11 empty). Oxipilot written
  at 0x08004000 and the board image at 0x080E0000 with `dfu-util`;
  Bitcraze's bootloader untouched. Entry: battery out, button held while
  USB goes in until the blue LED blinks fast.
- **Seen:** USB serial port, `firmware crc ok`, barometer 99.67 kPa,
  500 Hz loop. No IMU data: attitude and rates exactly zero.
- **Cause (measured by reading the registers back):** on I2C the driver
  made its pauses with chip-id reads addressed to the accelerometer.
  A transfer to the accelerometer while it leaves suspend keeps it
  suspended: `ACC_PWR_CONF` read 0x03 after every write, and `ACC_CONF`
  kept its reset value because a suspended accelerometer ignores it.
- **Fix (`oxi_drivers::imu::bmi088`):** pauses address the gyroscope;
  out of suspend first, then on, then rate and range; each register is
  read, written only when it differs, and the pass repeated until all
  hold, else `DriverError::ConfigNotKept`. The status line shows why an
  IMU did not start (`imu reg 0x7c reads 0x03`) and `imu: no sample yet`
  in place of a meaningless temperature.
- **After the fix, on USB power, no battery:** gyroscope, accelerometer
  and attitude healthy, roll -0.6, pitch -0.6 degrees on the desk, height
  0.00 m, IMU 39.5 C. Load 30 % at 500 Hz, worst step 948 us of 2000
  (`i554 a361 l2 m14`: the IMU read on I2C takes 0.55 ms).
- **Cold boot (USB pulled and put back):** Bitcraze's bootloader starts
  Oxipilot (`reset: power-on`), the IMU starts from power-on, and the
  battery state arrives over syslink (`battery 1S, 3.83 V`). `rx 0` on
  the syslink line counts radio packets, none without a radio client.
- **`hotpath` gate:** it failed on the first version of the fix (the
  gyroscope read, now used at start-up too, went out of line: one more
  call in the step); the read is inlined and the gate passes on the
  unchanged baseline.
- **MAVLink over Bluetooth LE (OxiDeck's `ble` source, first try):**
  the scan finds the vehicle (-53 dBm on the desk), the connection opens,
  heartbeat, status texts and telemetry arrive, the 93 parameters list
  completely (about 135 s), the link stayed up for the 140 s watched.
  The tunnel is saturated: about 1.4 kB/s reach the ground, `ATTITUDE`
  6.4 Hz of the 25 sent, `LOCAL_POSITION_NED` 3.0 of 5, `HEARTBEAT` 0.8
  of 1, and 576 sequence gaps in 1623 frames. Open: stream rates that
  fit this link.
- **The tunnel's pace, measured and fixed:** the syslink status line was
  cut at 50 characters and lost its drop counts; shortened (`syslink rx
  R tx T bad B fl F rssi S dr D/U`). The ground side reaches the vehicle
  with about 26 packets a second, so 26 pieces go down (470 B/s); the
  vehicle dropped about 4 frames a second. A second downlink slot per
  uplink packet was tried and dropped again: the vehicle sent 53 pieces
  a second and lost none, but 18 % of the frames went missing on the way
  to the PC. Attitude now fills spare capacity only: heartbeat,
  `SYS_STATUS`, height (5.1 Hz) and the status rotation arrive at their
  full rates, the parameters in about 110 s, attitude at about 2 Hz.
  Open: a shorter Bluetooth connection interval on the ground side.
- **Found, open:** after `dfu-util ... :leave` the board comes back in
  DFU once when Oxipilot itself asked for the bootloader (a second write
  with `:leave` starts it). Not tried yet: sticks and commands over the
  link, the radio dongle, motors, anything in the air.

## Bench notes (2026-11-19): a vehicle on the desk shown in the air

- **Seen:** OxiDeck showed the board about 3 m up after it had been
  powered for a while. Measured by listening only (battery in, RC up,
  disarmed, on the desk): `LOCAL_POSITION_NED` height within 0.3 m of
  zero 5 minutes after power-up, between +0.4 and +1.5 m after 7.
- **Cause:** the height zero was the estimator's start point, taken once
  at power-up; the barometer drifts as the board warms (the VTX heats it
  with a battery in) and nothing held the ground at zero. Flight logic
  was not affected (home height is taken at arming); the number shown to
  the operator, to OxiDeck's hop and on the OSD was.
- **Fix:** `Outputs::height_m`, the height above the ground reference.
  Disarmed, the reference follows the estimate (the ground reads zero);
  arming freezes it. `LOCAL_POSITION_NED.z` and the OSD altitude use it.
  The estimator is untouched. Log schema 21 (`height_m` at the end of
  `OUTPUTS`, column `height_m` in `outputs.csv`), replay compares it.
  Tests: a 30 Pa drift over 15 s leaves a disarmed vehicle at zero, a
  further drift after arming shows as height.
- **Also seen (2026-11-19):** after the battery was pulled the status
  lines kept the receiver's and the video transmitter's last answer
  (`rc dev BFPV Nano ...`, `vtx sa2.1 ... 25mW`), which read as if both
  were still powered. They now say `rc dev silent, was <name>` and `vtx
  silent, was ...` when nothing arrived since the line before. Not
  verified on the board (needs a battery put in and pulled); OxiDeck's
  VTX card does not read the silent line yet and keeps its last values.
- **On the board (no battery, disarmed):** the build before read +2.59 m
  at 1121 s of uptime; this build reads 0.00 m through its first minute,
  load 25 %, worst step 484 us. `hotpath`: 35653 instructions against
  the baseline's 35623 (within tolerance, baseline not rewritten).
  Not verified: the height after arming, on a battery.

## Bench notes (2026-11-19): PX4 rate loop on the Crazyflie: first hops

Crazyflie 2.1+, firmware from `feat/level-takeoff` (4a787a4) flashed over
USB. Everything below is what was seen; what was not measured is said so.

- **Boot and cost:** boot clean, stored parameters carried over. Step last
  569 us, max 868 us of 2000 at rest; worst step 1049 us during the hops.
- **Parameters set** from PX4's Crazyflie 2.1 airframe: `RATE_RP_P` 0.07,
  `RATE_RP_D` 0.002, `GYRO_LPF_HZ` 100, `GYRO_DLPF_HZ` 70, `THR_HOVER` 0.7,
  `MOT_REV` 0 (no effect on brushed outputs). `OUT1..4_FUNC` left at
  1, 4, 2, 3 (the same as the board file's positions).
- **A hop's ceiling is now the motor command** (it was a thrust fraction):
  0.40 now is about 16 % thrust; the old lift-off at 60..65 % thrust
  corresponds to about 0.78..0.81 command.

**Weighted down, USB, logged:** hop to 0.40, ramp 1.5 s, hold 2 s. Roll
under 0.7 deg, pitch under 1.0 deg, heading steady. The motor commands
spread from 0.37..0.43 to 0.33..0.46 over the hold: the rate integrator
working against the ground, PX4's known behaviour (ADR-0030). Stream 340 kB
with no gaps; battery minimum 3.98 V.

**Free, over Bluetooth** (no full log; attitude at 2.5 Hz from the ground
station), ramp 1.5 s unless said:

| Ceiling | Hold | Result |
|---|---|---|
| 0.60 | 0.5 s | Completed; did not lift (owner: "not bad") |
| 0.70 | 0.5 s | Lifted and came straight down (owner: "it took off and landed dead straight"); roll 0.0, pitch -0.3 deg after; heading changed about 24 deg between before and after |
| 0.70 | 0.5 s, again | Completed; heading changed 41 deg (owner did not report anything wrong) |
| 0.70 | 1.5 s | The ground station's 20 deg tilt rule disarmed it in the air (21 deg); it dropped, bounced and turned over. Afterwards the attitude estimate was 24 deg off while lying still and came back at about 0.2 deg/s |
| 0.70 | 1.5 s, again | Completed normally; heading +62 deg (the other direction); the estimate read 13 deg roll / 12 deg pitch right after landing |
| 0.70, ramp 3 s | 1.5 s | Tilt 22 deg, the ground station sent Land, the vehicle turned over |

- **Likely cause of the last one, not measured:** the slow ramp keeps the
  vehicle light on the ground for twice as long while the rate integrator
  runs (PX4 integrates above idle + 0.01). ADR-0030 lists this wind-up as
  known behaviour and the simulation tipped in 1 of 2 seeds.
- **Void:** one logged USB hop to 0.70. The owner was holding the vehicle (a
  misunderstanding about what "cable in" meant). **Rule from it:** no motor
  action with the USB cable in; every motor action needs its own explicit go.

**Not yet shown on the vehicle:** the yaw loop's sign (heading changes of
24, 41 and 62 deg in both directions, no rate data); the cause of the tilt
in the long holds; hover thrust learning (needs a Stabilize flight above
1 m); the commanded take-off with the new loop.

**Open follow-ups:**

- The ramp down should be separate from, and slower than, the ramp up.
- The ground station's tilt rule should ramp down (Land) rather than
  disarm in the air.
- The attitude estimate after a hard landing recovers slowly.
- A logged free hop needs a log path that is not the USB cable (the vehicle
  has no flash for logs; the radio link carries 15 packets/s).

## Bench notes (2026-11-21): long USB writes leave the vehicle deaf

**Finding** (Crazyflie 2.1+, USB full speed CDC, Windows 11 `usbser`, main
94cb832): a single host write of 35, 44 or 63 bytes is received and
handled. A single write of 65, 84 or 105 bytes (one full 64-byte packet and
a short one) fails on the host with `ERROR_SEM_TIMEOUT` after its 1.5 s
write timeout, and from then on the vehicle receives nothing (a later
35-byte parameter list request is not answered) until a reset, while its
telemetry goes on.

**What the sources rule out** (embassy-usb 0.6.0, embassy-usb-synopsys-otg
0.3.3, the versions in `crates/firmware/Cargo.lock`):

- *Cancelling the read.* `CdcAcmClass::read_packet` is the endpoint's
  `read` (`embassy-usb-0.6.0/src/class/cdc_acm.rs:337`). The driver's
  `read` (`embassy-usb-synopsys-otg-0.3.3/src/lib.rs:1243-1304`) is one
  `poll_fn` with no await inside: a pending poll changes nothing but the
  waker, and the copy, the buffer release and the re-arm happen in one
  poll. The interrupt copies a packet into the endpoint's own buffer
  (`lib.rs:74-96`) whether a read is waiting or not, so a packet that
  arrives while no read exists is returned by the next one. Dropping the
  read at the 40 ms or 5 ms timeout loses nothing. The crate does not
  document cancel safety, but the code has no state to lose.
- *A 64-byte buffer.* `BufferOverflow` is returned only for a packet
  longer than the buffer (`lib.rs:1261`); 64 into 64 fits.

**What is left, ranked** (not proven without the board):

1. *The re-arm after a full-size packet does not take.* The driver arms
   an OUT endpoint with `EPENA` once, when it is enabled (`lib.rs:1079-1089`);
   after delivering a packet it writes the size, one packet, and clears NAK
   only (`lib.rs:1272-1298`). The reference manual says the core clears
   `EPENA` when a transfer completes; the reference stacks (ST's HAL,
   Linux dwc2) set it again every time. That short packets keep working
   says that a NAK clear alone is enough after a short packet on this
   core; a transfer ended by the packet count (full-size packet) is the
   case left. Predicts: a single 64-byte write already leaves the vehicle
   deaf, although that write itself succeeds on the host; the first
   packet's frames are handled.
2. *The core's NAK lands after the driver's NAK clear.* The OUT
   transfer-complete entry, when popped, makes the core set NAK; the
   driver only clears NAK when it delivers a packet (`lib.rs:1294-1297`).
   If the endpoint ends up NAKing while the driver holds no packet, it
   stays so; two packets back to back are where such an ordering differs
   from one. Predicts: a 64-byte write and everything after it work; only
   writes of two or more packets break.
3. *A packet discarded as overflow* (`lib.rs:97-105`: a packet that comes
   in while the driver still holds one is dropped). Loses data but does
   not stall; it does not explain the host's timeout and is listed only
   as what the fix must not make more likely.

**Fix** (`fix/usb-rx-stall`): the USB read (`usb_read_packet` in
`crates/firmware/src/main.rs`) polls the driver's read inside a critical
section. When that poll is pending, the driver holds no packet and the USB
interrupt cannot hand it one before the check, so the CDC OUT endpoint's
state is read without a race: if it NAKs, or is disabled right after a
full-size packet, or has been disabled for 200 ms, it is armed the way the
reference stacks do (NAK, size of one packet, NAK clear, enable). Nothing
is done while the receive FIFO holds an entry (that packet reaches the
driver, which then arms the endpoint itself), so no packet can be let in
on top of one the driver holds (candidate 3). The decision is
`oxi_drivers::usb::OutWatch` with host tests; the timeout around the read
stays, as cancelling it is safe (above), so the 25 Hz pace and the 5 ms
turn while streaming are unchanged and no task or ring is added. Status
slot 7 counts the re-arms (`ur N`; the line is now `motors .. dshot ..
spread .. ua .. ur ..`).

**Not yet tried on the board.** The bench check, with the ground station's
link closed and a script writing raw bytes to the CDC port, GCS heartbeats
(21 bytes each, 64 and 65 bytes made of whole heartbeats plus the start of
one more): single writes of 64, 65, 84, 105, 200 and 300 bytes, each must
complete on the host and be counted (the syslink status line's `hb` grows
by the whole heartbeats in it), then a parameter list request must be
answered. Read slot 7's `ur` before and after: still 0 means neither
candidate happened (the fix is then not shown); growing by one per full
packet points at candidate 1, growing only on multi-packet writes at
candidate 2; growing by about five a second with no writes at all means
the endpoint reads disabled while it still receives after short packets
(the 200 ms rule then arms it, which does no harm but should be known).
To tell the candidates apart on main 94cb832 (no fix): a
single 64-byte write followed by a 35-byte parameter list request; no
answer is candidate 1, an answer and a stall only after the 65-byte write
is candidate 2.

### Second round (2026-11-21): the first fix on the board, and what it showed

**Seen** (0183e80 on the Crazyflie): on main, a 64-byte write followed by
a list request was answered in full (102 of 102): candidate 1 is out. On
0183e80, 64 bytes ok, then 65, 84, 105, 200 and 300 bytes each failed on
the host (`ERROR_SEM_TIMEOUT`), the re-arm ran (`ur 7`, later 9), and
three 35-byte list requests afterwards completed on the host but were not
answered. Telemetry, loop and resets normal.

**Two separate faults.** (b), short writes accepted but not acted on, is
proven on the host and is in the firmware, not in USB: what reached the
vehicle was the first 64-byte packet of each failed write. The 84-byte
write's first packet ends with the fourth heartbeat's STX (`0xFD`); the
next packet's STX then reads as that frame's length (253) and its
heartbeat length byte as the incompat flags (9: signed), so the parser
waits for a 278-byte frame and every later byte, the requests included,
sits inside it. On a CRC failure it rescans, but the link loop took only
the frame `push` returned and never drained `poll`, so frames found by
the rescan came out one per later byte at best. Host tests in
`crates/mavlink/src/tests.rs`:
`only_first_packets_of_the_bench_writes_hold_the_next_requests_back`
(the bench's exact first packets, then three requests: none comes out;
after a cut at a pause they do) and
`whole_writes_of_padded_heartbeats_leave_the_parser_clean` (all six
lengths received whole: every heartbeat and the request come out).

(a), a two-packet write timing out on the host, is still not explained.
The receive FIFO is 62 words (30 extra + 16 + 16, `embassy-stm32
usb/otg.rs:47`, `synopsys-otg lib.rs:787`), enough for a packet and its
status words whatever the IN traffic; `BufferOverflow` cannot happen
with a 64-byte buffer; a cancelled read loses nothing. What the code
does show: the link loop read one packet per turn, after its writes,
and a write could wait 100 ms a packet and kept writing the rest of a
turn's frames after a failure; `ua 521` says the host often did not take
IN packets for 100 ms. So the first fix's look at the endpoint ran only
once a turn, possibly long after the host started retrying the second
packet. What clears the endpoint's NAK after the first packet is the
driver's read that takes that packet; whether `EPENA` must be set again
(the reference manual) or not (main keeps receiving short writes after a
full one) is exactly what the registers below answer.

**Fix, second round** (the first one is kept, it is part of this):

- `usb_rx`, a new task (tasks.toml, started by `mavlink_usb`), owns the
  receive half of the CDC class and keeps reading it, looking at the OUT
  endpoint at least every 2 ms and right after each packet the driver
  delivers (in the same critical section as that delivery: the driver
  holds no packet then, so arming cannot let a packet in on top of one).
  Bytes go to the link loop through a 512-byte pipe (`USB_RX_BYTES`).
  The link loop never touches the USB OUT endpoint any more.
- The link loop drains the parser after every byte and, when a frame
  started and nothing came for 500 ms (`STALE_FRAME_MS`), drops it and
  takes the frames it hid (`Parser::end_of_datagram`): fault (b) is gone
  whatever happens to (a).
- After a failed write the loop does not write the rest of that turn's
  frames.
- Instrumentation (MAVLink contract page): `usbrx p b z d o w`,
  `usbrx r<nak>/<full>/<idle> g f x n c`, `usbR` (registers at the last
  re-arm, before it) and `usbL` (registers now), every 15 s and right
  after any receive event.

**The bench check** (run on the board, result in the next section), raw single writes as
before (whole heartbeats, zero padded), each followed by reading the four
lines (they come one a second right after a receive event; otherwise
every 15 s):

1. After boot, note the four lines.
2. 64 bytes: host ok; `p` +1, `b` +64, `hb` +3.
3. 65 bytes, then a 35-byte list request 2 s later. The request must be
   answered in every case (fault b). For the write:
   - host ok, `p` +2, `b` +65: (a) is fixed by reading at once.
   - host timeout, `p` +1, `b` +64: the second packet never arrived.
     Then `usbR`/`usbL` say why. DOEPCTL bit 31 EPENA, bit 17 NAKSTS,
     bit 15 USBAEP, bit 21 STALL; DOEPTSIZ bits 19..28 PKTCNT, 0..18
     XFRSIZ; GINTSTS bit 4 RXFLVL, bit 7 GONAKEFF; DOEPINT bit 0 XFRC,
     bit 4 OTEPDIS, bit 13 NAK. EPENA 1, NAKSTS 0, PKTCNT 1 in `usbL`
     while the host retries means the core is armed and still refuses:
     not a software state (look at GONAKEFF and DOEPINT). NAKSTS 1 that
     comes back after every re-arm (`r` first number climbing) means
     something sets NAK again. `g` above about 10 ms means `usb_rx` was
     starved.
   - `o` or `z` above 0, or `d` climbing: the driver itself returned
     something unexpected; the line says which.
   - `c` +1 about 0.5 s after a failed write: the cut half frame
     (expected after a failure).
4. 84, 105, 200 and 300 bytes, each followed by a list request: the same
   reading.

### Second round on the board (2026-11-21): both faults gone

Crazyflie 2.1 on USB, battery out, no motor command; image of commit
df32045 (323720 B, `firmware crc ok`, loop max 860 us of 2000). Single raw
writes of whole heartbeats, zero padded, each followed by a 35-byte
parameter list request.

| Write | Host | After it: `p` / `b` | List request |
|---|---|---|---|
| 64 B | ok | 1 / 64 | 102 of 102 parameters |
| 65 B | ok | 4 / 164 | 102 of 102 |
| 84 B | ok | 7 / 283 | 102 of 102 |
| 105 B | ok | 10 / 423 | 102 of 102 |
| 200 B | ok | 15 / 658 | 102 of 102 |
| 300 B | ok | 21 / 993 | 102 of 102 |

- **Seen:** no write timed out; every byte sent was counted (`b` 1028 at
  the end, the six writes plus six requests); `d`, `o`, `z` stayed 0; no
  half frame was cut (`c` 0); the longest gap between endpoint checks was
  3 ms; the pipe was waited on twice (the 200 and 300 byte writes).
- **What it says about fault (a):** the endpoint was re-armed 11 times
  "after a full packet" and 11 times "idle", never for NAK (`r0/11/11`).
  A full 64-byte packet does leave the OUT endpoint disabled, and
  re-arming it within 2 ms is what lets the host's next packet in. With
  the first round's re-arm once per link turn the host had already given
  up. The slow re-arm was the cause; the registers were not needed.
- **Not checked:** a ground station's own traffic (OxiDeck over USB, a
  parameter write, a log download); the radio link is not affected by any
  of this. The four diagnostic lines stay for now (one group every 15 s)
  and can go once a ground station session has run clean.

### Main 39da08d on the board, and an OxiDeck session over USB (2026-11-21)

Crazyflie 2.1 on USB, battery out, no motor command. Main with the USB
fix, HL3 and D7c flashed (326888 B): `firmware crc ok`, `params: loaded
from flash`, loop max 956 us at boot and 1000 us over the session, no
overrun.

- **Write lengths again:** 64 to 300 bytes, the same counts as on the
  fix's own image; 102 of 102 parameters after each.
- **OxiDeck over USB, about 80 s:** connected, 102 of 102 parameters;
  `ARM_POS_REQ` written to 1 (the vehicle's `prearm: no position
  (ARM_POS_REQ 1)` line followed), written back to 0, both read back; the
  list requested again and complete. Over the session the board counted
  178 packets, 3752 bytes and 178 frames, no byte skipped, no read error,
  no half frame cut (`d0 o0 z0 c0`); the USB log stream ran at about
  26 KB/s with no drop.
- **Not checked:** a parameter Save from OxiDeck, a log download (this
  board has no log flash), HL3 on the vehicle (the 65 % hop, over
  Bluetooth with the cable out), the accelerometer calibration. The
  battery voltage read 4.21 V with no battery in (the charger's output on
  USB power, as it seems; not looked into).

### HL3 on the vehicle: hops at 25, 50 and 65 % (2026-11-21)

Crazyflie 2.1, main 39da08d, over Bluetooth with the cable out, held from
above by the owner, battery 4.01 V at the start; each hop sent after the
owner's yes. Times and angles are from OxiDeck's link log (ATTITUDE,
LOCAL_POSITION_NED, status texts); motor outputs and the raw IMU do not
come over this link, so what the motors did is the owner's word.

| Hop | Tilt, max | Yaw turned | Height estimate | Hop's end to disarm | Owner saw |
|---|---|---|---|---|---|
| 25 %, ramp 2.5 s, hold 0.5 s | 0.5 deg | about 4 deg | 0.69 m under the floor, vz +0.26 m/s | about 3 s | turned a little, stopped |
| 50 %, 2.5 s, 0.5 s | 1.7 deg | 33 deg | 0.51 m under | 2.4 s | turned, did not lift |
| 65 %, 2.5 s, 0.5 s | 3 deg | 31 deg | **5.0 m above** the floor, vz -1.05 m/s for about 4 s | **10.1 s** in Land | lifted very little, came down, spun on the floor "a little long" |
| 65 %, 2.5 s, 1.0 s | 2.3 deg | 27 deg | **5.5 m under**, vz +2.28 m/s | 2.4 s: Land, 1.3 s later Failsafe, 1.1 s later disarmed | "this was better" |

- **HL3 is not confirmed on the vehicle.** At 65 % with the 0.5 s hold the
  Land lasted 10.1 s, about what it was before HL3 (11.7 s); the motors
  stopped only once the estimate's vertical speed had come back to zero,
  so the IMU ground cue did not act. Why is not known: the cue's inputs
  are not in this log.
- **The height estimate is wrong by metres in a hop, in either
  direction** (1.6 m under on the earlier bench, 5.0 m above and 5.5 m
  under here), with a vertical speed of 1 to 2 m/s on a vehicle that left
  the floor by centimetres. The simulated plant of HL3 (a shift of
  0.3 m/s² per unit command) does not reach these numbers. The
  accelerometer is not calibrated on this board.
- **The second 65 % hop ended quickly through another path**: Land turned
  into Failsafe 1.3 s later and that disarmed. Which condition raised the
  failsafe is not in the link log.
- **Yaw:** about 30 degrees on the floor at 50 and 65 %, mostly in the
  hold and the ramp down; on the bench before HL2 the owner saw almost
  none at 50 %. Not explained.
- Battery sagged to 3.78 V in the first 65 % hop; 3.96 V at rest after.
- **Next on the bench, nothing new in code first:** the six-side
  accelerometer calibration, then a 65 % hop with the full log (`LOG_MODE`
  2) so the cue's inputs and the accelerometer during the hop are seen.
  Over Bluetooth the full log does not come; the owner decides how.

## Bench notes (2026-11-18, second run): battery, RC, armed without propellers

GEPRC F405, 6S pack, RC on, propellers off; the owner armed and moved the
sticks while the link was only listened to. Multimeter: 22.65 V.

- **Seen on the board:**
  - RC: receiver identified, 0 bad frames; the RC bit healthy, the
    `prearm:` line gone and PREARM_CHECK healthy once frames arrived.
  - Armed: mode changes Stabilize and Manual; a position mode refused
    (`no position for this mode`); load 39 %, worst step 602 us, 0
    overruns.
  - Log: 3.0 MB, 0 dropped, downloaded in 17.7 s. RC frames in the log at
    47.6 Hz (logging on a change works). No gyro line at or above 30 Hz
    over 0.5 deg/s, no sustained oscillation.
  - Without propellers the rate tracking error and the yaw saturation
    (53 %) say nothing.
- **Found and fixed:**
  - **Cells counted wrong:** `battery 2S, 7.86 V` for a 22 V pack: the
    count was taken 0.5 s after the pack appeared, while the reading still
    climbed. The warning and critical levels would have sat at a third of
    their place. The count now waits for the voltage to stand still and is
    raised if the voltage exceeds what the counted cells can hold.
  - `BAT_DET_V` (default 4.25, INAV `vbat_cell_detect_voltage`): the
    cell voltage of the automatic count is a parameter.
  - `MOT_IDLE` (default 0.08, unchanged): the lowest armed motor command
    was a constant; the owner asked whether it is high.
  - **Events missing from the log:** in normal mode the log wrote the
    outputs 25 times a second and with them only that step's events; an
    arm, a mode change or `BatteryDetected` on any other step was not in
    the log (the armed log held 372 saturation events and nothing else).
    The outputs of every step that raises an event other than a
    saturation are now written at once, at any pace; `logdec` counts a
    step's events once. Not yet seen with a battery.
- **Measured:** the board read 22.26 V against 22.65 V on the meter:
  `BAT_V_SCALE` 11.19 instead of 11 on this board (1.7 %).
- **Parameter set:** `MOT_IDLE` 0.055 on this board (default 0.08). Its
  effect on the motors with propellers was not tried.
- **Bidirectional DShot build flashed, `MOT_BIDIR` 0** (B11 notes): the
  plain path runs as before. Load 25 % (1 s average), worst step 489 us,
  motor segment 58 us. The first build of it measured load 28 % and a
  motor segment of 75..79 us: the per-bit iterator calls had been moved
  out of line at `opt-level = "z"`; fixed (see B11 notes), and the
  numbers above are after the fix. Nothing bidirectional was tried (no
  `MOT_BIDIR` 1, no ESC reply seen).
- **Not verified:** warning and critical levels on a real discharge, the
  corrected cell count and the events in the log with a battery, the
  thrust-gain save, `MOT_IDLE` 0.055 on the motors with propellers,
  bidirectional DShot, GNSS and compass.

## B11 notes (2026-11-18): bidirectional DShot, driver part (ADR-0025)

Roadmap B11, the driver only: the measured speed reaches the core and the
log; INDI and an RPM filter use it later. **Nothing bidirectional has run
on a board** (a build with the driver was flashed with `MOT_BIDIR` 0; see
the regression note below).

- **Design:** timer-paced DMA copies each motor port's input register
  after the frame (ADR-0025 option b), decoded in an I/O task. CPU sampling
  in the interrupt (a) would add ~60 us to every step; per-pin input
  capture (c) needs a stream per motor. Computed, not measured: under
  1.5 us more with interrupts masked, 2 to 4 us more per step, ~40 us of
  decoding per step in the I/O executor for a quad.
- **Selected by data:** `MOT_BIDIR` (0 default: output path, table and
  duty as before; the existing DShot tests pass unchanged), `MOT_POLES`
  (14, display only). The capture's timer request and DMA stream per GPIO
  port come from boardlint (MCU table `gpio_dma`, `tim1_up`, `tim8_up`)
  into the image record `TAG_BDSHOT_CAPTURE`; GEPRC: TIM1 CH1/CH2
  requests on DMA2 streams 1 and 2. GEPRC and example images grew by the
  record (268 -> 282 B, 159 -> 167 B); the Crazyflie image is
  byte-identical.
- **ESC without support:** inverted frames do not spin it; with
  `MOT_BIDIR` 1 arming is refused (`no ESC rpm reply (MOT_BIDIR 1)`)
  until every output answered within 500 ms. A board without the capture
  boots with plain DShot, says so in the status line, and refuses arming
  the same way. Nothing writes ESC settings or the bootloader.
- **Seen:** `logdec` writes `esc_rpm.csv`; `replay` re-runs it (schema
  20). `ESC_STATUS` (#291) 5 Hz on USB.
- **Bench procedure (props off, battery):** set `MOT_BIDIR` 1, Save,
  reboot, plug the battery; the status line must read `rpm 0 0 0 0 err
  0% ...` and no `prearm: no ESC rpm reply`; a motor test at 10 % must
  raise only that output's rpm and bring it back to 0; `bdshot: no ESC
  replies` means set `MOT_BIDIR` 0 and report.
- **Bench regression found and fixed (2026-11-18):** flashed with
  `MOT_BIDIR` 0 the motor segment of the step was ~25 us slower (m75..79
  against m46..54). Cause, from the disassembly against 2ba381a: at
  `opt-level = "z"` the second user of `send`'s iterator adapters made
  LLVM outline `Enumerate<ChunksExactMut>::next` (a call per bit and
  motor, 64 a step) and `black_box`; `send_bidirectional` now uses index
  loops and a volatile read, and the plain path's loops compile to the
  base's instructions again (only register allocation differs, plus one
  slice-index call a step). Re-measured on the board (flashed with
  `MOT_BIDIR` 0): load 25 %, worst step 489 us, motor segment 58 us,
  against load 28 % and 75..79 us before the fix.
- **Open (battery test only):** the ESCs answering inverted frames at the
  measured duty, the ~30 us reply delay inside the 85 us window, the
  pull-up idle level, an ESC powered after the board leaving its
  bootloader with the line idling high, DMA2 reading the port at the
  timer's compare requests, the error rate, the rpm against a known
  speed, the pole count, the decoder's I/O-executor load.

## Road to first flight (agreed 2026-11-12)

Boot sequence compared with Betaflight/INAV, ArduPilot and PX4: the plan's
binding decisions hold (runtime board image, async-free 1 kHz loop, core
without HAL, boot check with readable errors, full-core replay - stronger
than the others' estimator-only replay). Order before the first flight:

1. **Watchdog - done (F15d, 2026-11-13).** Hardware: IWDG, 50 ms nominal
   (LSI, 34-94 ms), fed after every completed control step, so a stalled
   loop resets the board and a stalled USB task does not. The reset cause
   (RCC_CSR) goes to the core as `Config::reset_cause` and into the log
   header (schema 8); after a watchdog or brown-out reset arming is refused
   (`UnexpectedReset`) until a deliberate restart; STATUSTEXT reports it.
   Bench test: `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` param1 = 99 spins the
   loop; verified on the GEPRC F405 (`reset: WATCHDOG` after the hang).
   Virtual: `sim-runner` models the same watchdog on simulated time;
   `Sim::hang_core` injects a stall, the autopilot restarts disarmed with
   motors stopped and refuses to arm. Open: in-air restart policy (ArduPilot
   resumes armed after an in-flight watchdog reset) is a later decision.
2. **Estimator rate split - done (F15e, ADR-0012 accepted).** State and
   control at 1 kHz, covariance every 4th sample. F405: typical step
   405 -> 181 us. Worst case (F15i, measured on the board with the boot
   bench): a fusion no longer forces a prediction and never shares a step
   with one; worst step 837 -> 697 us with baro, 800 -> 584 us without.
3. **Bench profile - done (F15j, 2026-11-13, owner's choices).** Parameter
   `BENCH_PROFILE` (disarmed only, takes effect at the next boot, stored in
   flash). `ComplianceConfig::bench()`: regulated geofence, Remote ID not
   required, `bench_profile` recorded in the log header (schema 9). The
   core caps motors at 30 % (`BENCH_MOTOR_MAX`) and disarms after 60 s
   armed (`BENCH_ARM_LIMIT`); the firmware sends a WARNING STATUSTEXT every
   other second while it is on. SITL: arms without Remote ID, full throttle
   stays at 30 % and does not lift off, disarms at 60 s; the regulated
   profile still refuses. Board (2026-11-13): BENCH_PROFILE set and saved,
   after the reset the WARNING STATUSTEXT comes; off again, it stops.
4. **RC input - link proven (2026-11-14).** CRSF on USART2 from the board
   image, 420 kbaud, circular DMA (an interrupt receiver lost bytes: one-byte
   USART buffer vs ~750 us control steps and the ~27 us DShot mask). The FC
   pings the receiver; it answers "BFPV Nano 2G4RX", ExpressLRS 4.0.0,
   every ping, 0 bad frames, without a bound transmitter. Next: channels
   into the core, arm switch, motor order/direction with props off.

VTX over SmartAudio - done (F15l, 2026-11-14): the GEPRC F405's analog
VTX is on USART1 (Betaflight `serial UART1 2048`; the board file said
mavlink2, corrected). One wire, 4800 baud, 2 stop bits, pull-down, DMA
receive. At boot the firmware lowers the power to the lowest listed level:
29 dBm (800 mW) -> 14 dBm (25 mW) on the bench, confirmed by the VTX's own
power LEDs. Betaflight's and INAV's SmartAudio line settings were read
(reading log). F15m: the power follows `VTX_POWER` (mW, default 25, rounded
down to a VTX level, as ArduPilot) and `VTX_LOW_DISARM` (lowest while
disarmed, as Betaflight); live change 14 -> 23 -> 14 dBm verified.
5. **DShot (F15c) - done on the bench (2026-11-13).** DShot600 on the four
   motor pins of the board image, CPU-timed GPIO in the control interrupt
   (~27 us per frame; the encoder's timer + DMA design can replace it).
   One host-tested decision (`esc_frames`): throttle only while armed,
   otherwise stop; only beeps on the disarmed command path. With a battery
   and props off the ESCs recognise the signal and beep on
   `COMMAND_LONG` 31010 (one command, one beep). Worst step ~750 us, 0
   overruns. Open before the first arm: motor order and spin direction.

Baro over I2C - done (F15f, 2026-11-13): register-level F4 I2C master
(400 kHz, bounded waits, reference-manual read endings so the control
interrupt cannot cause an extra ACK) from the board image; the DPS310 is
read at 32 Hz in an async I/O task and handed to the 1 kHz loop through a
`Topic` (ADR-0002). GEPRC F405: 99.4 kPa, 0 errors. The worst step rose to
~930 us with baro fusion (still 0 overruns); fixed in F15i (697 us).
**DPS310 temperature on this chip (2026-11-13):** reads ~7 C with the
IMU at ~29 C. `COEF_SRCE` reads 0x2E (bit 7 = 0: coefficients for the
internal sensor); with the external sensor (one-off experiment) it reads
30 C and pressure is 337 Pa higher. Infineon's fuse-bit workaround (as in
INAV and ArduPilot, now in our driver) and an extra flushed temperature
measurement do not change it. Betaflight, INAV, PX4 and ArduPilot all
follow `COEF_SRCE`, so they would show the same. Flight is not affected:
altitude is relative to the boot reference. Absolute pressure is off by
~340 Pa; an override (e.g. pick the sensor whose temperature agrees with
the IMU) is an open, owner-level choice.

Parameters on the board - done (F15g, 2026-11-13): MAVLink parameter
protocol (list, read, set; same mapping as the SITL link) and storage in
flash sector 10. The F405 has one flash bank, so erasing stalls code fetch
for 1-2 s and the watchdog would fire: `MAV_CMD_PREFLIGHT_STORAGE`
(param1 = 1, refused while armed) puts the encoded table in reset-surviving
RAM and resets; the next boot writes it before the watchdog and the loop
start, then loads it. Verified on the GEPRC F405: a changed value survives
the reset ("params: saved and loaded").

Firmware CRC - done (F15h, 2026-11-13): the firmware carries a stamp
(`oxi_board::fwstamp`); `fwstamp <bin>` writes the image length and CRC-32
after the build, and the board checks its own flash at boot (~20 ms).
A mismatch is a CRITICAL STATUSTEXT and a critical heartbeat; an unstamped
development flash is reported as such. Verified on the GEPRC F405 with a
good and a deliberately corrupted image. Flash flow: build -> objcopy ->
`cargo run -p fwstamp -- <bin>` -> dfu-util.

On-board log, step 1 (ADR-0013 accepted, 2026-11-14): lossless `BLOCK`
frames in `oxi-log` (schema 10) - one framing per block, delta times, a
presence mask. SITL 10 s: inputs 76.5 -> 39 B/step; with outputs at
20 Hz 44.2 KB/s, ~6.3 min on 16 MB; replay identical. `sim-runner
--log-out-every N`. Step 2: writer policy `oxi_log::store` over the HAL
`Storage` (flights, oldest erased first, inputs-off tail ring, `NOTE`
frames), host-tested on the in-memory NOR model. Step 3: W25Q driver
(flash family), `FlashStorage`, SPI2 + `flash0` on the GEPRC board; the
firmware logs from boot (writer in thread mode, I/O tasks on an interrupt
executor). Measured: ~40 KB/s, 0 drops; a bitwise CRC first cost 1.08 ms
per step (overruns), table CRC + opt-level 3 -> feed 311 us, step 823 us
worst, 0 overruns. Next: download over MAVLink, logdec, LOG_MODE.

Serial ports, ADR-0014 (2026-11-14): the board file states what each UART
physically is (pins, `rx_inverted`, `label`), the MCU table whether it can
invert; `oxi_board::ports::check` is the one rule (boardlint, firmware,
ground station). User choice `SER1_FUNC`..`SER6_FUNC` (next boot), board
capability `SERn_ALLOW` (read-only). Board image v2. GEPRC F405: ports 1,
2, 6 allow none/MAVLink/CRSF/UBX/SmartAudio (no SBUS: no inverter, F4
cannot invert); SBUS chosen on port 6 is refused at boot with the reason.
Amended the same day: `SERn_FUNC` is a role (0 none, 1 telemetry, 2 RC,
3 GPS, 4 VTX) and the receiver protocol moved to `RC_PROTO` (0 board
default, 1 CRSF, 2 SBUS), as in Betaflight/INAV; `SERn_ALLOW` stays a
protocol mask, board files and the rule are unchanged. 26 core parameters.
Board: 32 parameters, `RC_PROTO = 2` gives `port 2: sbus needs an inverted
RX`. F405: text 127 164 B, rodata 7 844 B; loop max 786 us, 0 overruns.

Pre-flight review (2026-11-14), a read of firmware, platform layer, core,
estimator, controllers and the main drivers before the first arm. Fixed:
vehicle model from `VEH_MASS`/`VEH_ARM`/`VEH_THRUST_MAX` instead of the
fixed 2 kg reference; DFU reboot and the watchdog test refused while
armed; heartbeat carries the armed flag and flight mode; position modes
need a valid heading; failsafe with attitude but no height levels the
vehicle and does not mistake a meaningless climb rate for a landing; a
panic stops the control loop (watchdog reset blocks arming) instead of
leaving it flying without I/O; status rotation picked the RC lines with
the wrong modulus. F405 after this: text 126 988 B, rodata 7 688 B.
Still open from the review: motor order and direction against the
core's order (props-off test), a mission waypoint is skipped after an RC
hold, home stays in the old local frame after an estimator reset, IMU and
control loop run on unsynchronised 1 kHz clocks, telemetry rates follow
the loop count not time, `Uart::write` timeout is marginal at 4800 baud,
two devices on one SPI bus are not guarded (boardlint should refuse).

Vehicle model without asking the user (owner's decision, 2026-11-14).
Principle: Oxipilot sits between hobby and industry, and setup must not
ask for what the vehicle can find out itself; PX4 and ArduPilot do not
ask for mass, arm or motor thrust (they learn the hover throttle), so
neither do we. `VEH_MASS`, `VEH_ARM` and `VEH_THRUST_MAX` were removed the
same day (23 core parameters); the firmware runs on the reference model
and the learned thrust gain. Board: 29 parameters served, saved
choices kept (stored by name); text 127 492 B, rodata 7 384 B.
Measured in the simulator (core keeps the 2 kg reference model, the
simulated vehicle differs, AltHold climb to 3 m, hold, 15 degree roll step):

| Simulated vehicle | Result |
|---|---|
| 0.6 kg / 0.11 m and 0.25 kg / 0.065 m, same thrust-to-weight (2.4) | as the reference: height within 0.07 m, roll step 11.6 degrees |
| 4 kg / 0.35 m, thrust-to-weight 2.0 | flies; height within 0.03 m |
| reference size, thrust-to-weight 1.6 | flies; slow climb, 8 degrees of tilt on the way up |
| reference size, thrust-to-weight 3.6 and 4.9 | AltHold fails: ends on the ground |
| 0.25 kg, thrust-to-weight 6.5 | runs away to 90 m |

So size does not matter (for geometrically similar frames) and one number
does: thrust-to-weight, that is the hover thrust fraction. Not covered:
frames that are not geometrically similar, other motor time constants.
Done (same day), after reading how PX4 and ArduPilot do it (read log in
`docs/temiz-oda-politikasi.md`):
1. Cause of "ends on the ground": landing detection, not the height loop.
   "Descent wanted and vertical speed about zero for 300 ms" is also true
   at the top of an overshoot, and AltHold then cut the motors in the air.
   Now a suspected touchdown ramps the thrust to zero over 0.7 s first: in
   the air the vehicle sinks, is no longer still and gets its thrust back;
   on the ground it stays still and is landed (`update_landed`).
2. Thrust gain learned in flight (`learn_thrust_gain`): specific force on
   the body z axis over the thrust the model expected, first-order filter
   of 1 s, bounds 0.3 .. 5, not on the ground and not during a suspected
   touchdown. It scales the model's motor thrust, so height loop, INDI
   and allocation all use real newtons.
3. On the ground with an automatic throttle the idle-disarm timer runs
   whatever the climb controller asks (AltHold with the stick at 1100 us
   used to sit armed for ever).
Simulator, AltHold take-off from the ground with nothing learned, hold,
roll step, land (`vehicles_the_model_does_not_describe_fly_and_land_in_althold`):
thrust-to-weight 1.6 to 6.5, 0.25 kg to 4 kg: all hold height within
0.1 m, overshoot under 0.25 m, gain within 5 % of the truth, land and
disarm. F405: text 127 908 B (+744), rodata 7 844 B. Still open here: the gain is not stored across boots (every
flight starts from the model and learns within about a second); frames
that are not geometrically similar and other motor time constants are
not covered by the simulator runs.

Motor outputs, motor test, RC arm and modes (ADR-0015, 2026-11-14):
`OUT1_FUNC`..`OUT8_FUNC` (motor position per output, default Betaflight
numbering; arming refused unless each position has one output),
`MOT_REV` (DShot direction commands every 2 s while disarmed),
`MAV_CMD_DO_MOTOR_TEST` with the owner's limits (no throttle cap; one
output, disarmed, 3 s, stops on link loss, arming, throttle up; OxiDeck
asks for a "propellers removed" switch). RC frames now reach the core:
`RC_MAP_*`, arm switch `RC_ARM_CH`, mode switch `RC_MODE_CH` +
`RC_MODE1..6`. Arm refusals and mode changes are STATUSTEXT. 44 core
parameters. Not yet tested with a battery on the board. Next for other
frames: one firmware, the vehicle type chosen by a parameter (as INAV,
not ArduPilot's separate binaries; ADR-0007/0008 already plan for it):
frame tables (quad +, hexa, octo) for `OUTn_FUNC`, then plane and rover
output roles.

Loop overruns while armed (2026-11-15): with RC arming on the board,
the armed loop reached 1087 us, 88 overruns, log feed ~460 us; the
earlier "board silent, OxiDeck cannot connect" is most likely a loop
that kept overrunning and starved USB. `LOG_MODE` added (ADR-0013
amendment): normal (default, PX4-like rates, outputs encoded by the
writer) and replay (every input). Normal mode then copies the step's
inputs into a queue and an encoder task builds the blocks: feed 331 ->
20 us, log ~13 KB/s, disarmed loop max ~790 us (baro steps), 0 overruns.
Armed with RC (bench profile, no battery): loop max 845 us, 0 overruns over
3 minutes of arm/disarm and mode changes; mode switch gives Stabilize and
AltHold, PositionHold refused without a position ("no position for this
mode"), heartbeat carries armed + mode.

Frame types (ADR-0016, 2026-11-15): one firmware, `FRAME_TYPE` 0 quad X,
1 quad +, 2 hexa X, 3 hexa +, 4 octo X, 5 octo +; geometry tables in core
and sim (Betaflight motor order), least-squares allocation for any
balanced frame, `OUTn_FUNC` defaults per frame, arming refused when a
motor has no output or one beyond the board's outputs. SITL: every frame
takes off in AltHold, holds height within 0.15 m, follows a roll step and
lands. Log schema 11. Not done: tricopter, Y6/X8 coaxial, vehicle
classes (plane, VTOL, rover).

Audit of the code against plan and book (2026-11-15), fixed: the board
took no arm, disarm or mode command from the ground station (now through
`COMMANDS` into the core; disarm no longer depends on RC); parameter
saving would have silently stopped at the 49th parameter (store 1024 ->
2048 B, build-time check, FAILED instead of a false ACCEPTED); in a
height mode a bumped arm switch with the stick at the bottom disarmed in
the air (now only on the ground); a notice could displace a heartbeat;
arming refused when two RC functions share a channel (`RcChannels`).
OxiDeck: frame table self-check, channel clash warning. VTX band and
channel (`VTX_BAND`, `VTX_CHANNEL`, SmartAudio set channel) and the
OxiDeck VTX section. 48 core parameters. Never verified on hardware and
still open: `MOT_REV`, RC-loss failsafe while armed, frames other than
quad X, VTX channel change.
Board: disarm and DO_SET_MODE from the ground get the core's answer
(`refused: already so`, `refused: not armed`), save works with the
larger store, 54 parameters, loop max 773 us, 0 overruns; text 137 092 B,
rodata 12 556 B.

ADR-0017 (2026-11-16): PX4-style switches (`RC_RTL_CH`, `RC_KILL_CH`
added; OxiDeck finds channels by "Detect") and VTX control for any
transmitter: SmartAudio 1/2/2.1 and IRC Tramp (`VTX_PROTO`), power by
level (`VTX_LEVEL`) from the levels the transmitter reports, frequency
(`VTX_FREQ`) besides the standard table, pit mode (`VTX_PIT`); the VTX
table (bands, labels) lives in OxiDeck and imports Betaflight VTX table
files. Board file: every UART of the GEPRC F405 listed (USART3, UART4,
UART5 were missing; platform drives UART4/5 now), status LED (`[board]
led`, image v3, `led.rs` patterns). 54 core parameters. Host-tested only:
Tramp, SmartAudio 1/2, frequency and pit commands, Return and Kill
switches.
Board: image v3 and firmware flashed, 60 parameters, `ports 1:sa 2:crsf
3:off 4:off 5:off 6:ubx-`, all six `SERn_ALLOW` 119, saved settings kept;
text 141 444 B, rodata 13 656 B, bss 28 824 B.

IMU axes, motor response and Manual mode (2026-11-16): the motor response
test on the bench showed roll/pitch answered backwards and the outputs
swinging with the sticks centred; the board's estimate read roll 179 deg
level on the desk. Cause: the IMU chip's z-up frame was never turned into
the core's FRD frame (`platform_embassy::board::rotate`; SITL sensors are
FRD already, so tests could not see it). Fixed and checked by hand: tilt
right roll +94, left -85, nose down pitch -88, up +77. Arming is refused
when not level (`NotLevel`). The bench limit now scales motor commands
into idle..30 % instead of cutting at 30 % (cutting hid every difference
at mid throttle). Motor outputs go out as `SERVO_OUTPUT_RAW`. New mode
Manual (rate, `ACRO_RATE`, mode code 1). Board, after the fix: every stick
in Stabilize and Manual moves the right motors (roll right: left up, right
down; pitch forward: rear up, front down; yaw right: front right and rear
left up). Every earlier board test ran on an upside-down estimate.
Rates and expo for Manual (`ACRO_RATE`, `ACRO_YAW_RATE`, `ACRO_EXPO`,
`ACRO_EXPO_Y`, PX4's curve). 58 core parameters. F405: text 144 700 B,
rodata 14 360 B, bss 29 144 B.

Audit 2 (2026-11-16): a cross-cutting audit of core, firmware and docs,
fixed in one working tree. **None of it has been flashed or verified on
the board yet.**
Core: with a manual throttle (Stabilize, Manual) landing needs the stick
at the bottom and a vertical estimate, and take-off needs the stick above
the bottom plus near-hover thrust, a climb or a 0.5 m rise over the
last idle height (a strong quad at a low hover stick latched "landed" in
the air); Manual is refused while a fence action is forced, as the other
operator modes; the kill switch blocks every arm (ground station too); the
Return switch acts on an edge and its first reading is not one; Manual has
no tilt compensation (the stick is the thrust); Manual flies on the gyro
alone and the failsafe takes over when the gyro is lost (100 ms without a
plausible sample); the arming tilt limit is a fixed 30 degrees, not
`STAB_TILT_MAX`. New: **platform faults block arming** (`PlatformFault`:
firmware CRC mismatch, board setup not `BOOT_OK`, parameter store corrupt
or save failed; `Config::platform_fault`, in the log header, schema 11 ->
12; the parameter case recovers by checking and saving, which restarts
into a valid store) and **a ground-station or onboard disarm in the air is
refused** (`NotLanded`, COMMAND_ACK DENIED) unless forced with param2
21196 (taken as a confirmed emergency stop); the RC arm and kill switches
work in the air as before. Wire codes 19 and 20.
Embedded: rotation codes renamed to Betaflight's `cw0` .. `cw270_flip`
with exactly Betaflight's meanings (board files `cw180`, `cw90`); MAVLink
commands need exact values (param1 1.0/0.0, exact mode integers) and a
matching target system; Land accepted on the board (`DO_SET_MODE` LAND);
save failures reported precisely (erase vs program, which table is in
effect); the log stays off when the log flash shares the IMU's SPI bus
(boardlint rejects it too); the UART TX wait is bounded by the baud rate
(byte time from `BRR`), not a fixed count; SmartAudio 2.1 power list read
with its leading 0 dBm (pit) entry; armed re-checked right before a
parameter save or DFU reboot; a motor test is published in a safe order
(invalidate first, output last) against the control interrupt; the motor
list is not compacted (an output that cannot be driven ends the list, so
output k stays motor k + 1); `UartError` and DMA docs list UART4/5.
Docs: book pages for boot faults, parameter-store recovery, disarm rules
and MAVLink ARM_DISARM force; Turkish rows of this table touched in the
audit are in English. 58 core parameters (unchanged).
Re-verify on the board: arming refused with `firmware CRC mismatch:
reflash` on a stamped image altered after stamping (and armed again after a
proper flash); a corrupt or failed parameter store refuses arming with
`params reset to defaults: check, Save`, and a Save clears it after the
restart; GCS disarm while hovering refused (DENIED, STATUSTEXT) and with
param2 21196 accepted; arm switch and kill switch still cut in the air;
Manual take-off and landing detection with the real thrust-to-weight;
IMU orientation with the renamed `cw180` code (roll right +, nose down
-); SmartAudio 2.1 power levels and the highest level; motor test
output order with every motor connected; the UART TX bound at 4800 baud
(SmartAudio) and 420 kbaud (CRSF); Land from the ground station. F405:
text 146 476 B, rodata 14 464 B, bss 29 144 B.

Gyro calibration on request (2026-11-16): the owner asked for a gyro
calibration area in the ground station. The estimator already measures
the gyro bias at every start and tracks it, so no parameter was added
(nothing the vehicle can learn is asked or stored). New
`Command::CalibrateGyro` (wire tag 9; the note in `command.rs` that
calibration is not a command no longer holds for this one-shot),
`Event::GyroCalibration { ok }` (wire tag 20), `RejectReason::NotDisarmed`
(21), `Estimator::set_gyro_bias`; MAVLink `PREFLIGHT_CALIBRATION` param1 1
on the board and in SITL. OxiDeck: VEHICLE, Sensors: live body rates and
the button. Flashed: "gyro calibration done" on the GEPRC F405. F405:
text 147 596 B, rodata 14 536 B, bss 29 144 B.

Six-side accelerometer calibration (2026-11-16): what the owner meant by
calibration (hold the vehicle on each side, values stored on the
controller, as PX4/QGC, ArduPilot and INAV). `accel_cal.rs` in
`core-autopilot`, `Command::CalibrateAccel` (wire tag 10),
`Event::AccelCalSide` (21) and `Event::AccelCalibration` (22), six new
parameters `ACC_OFF_*` / `ACC_SCALE_*` (64 in all), applied in the
estimator; MAVLink `PREFLIGHT_CALIBRATION` param5 1. OxiDeck: VEHICLE,
Sensors: six tiles the vehicle ticks off, then Save. Board
(GEPRC F405, 2026-11-16): the owner ran all six sides from OxiDeck and
it works. F405: text
150 644 B, rodata 15 784 B, bss 29 192 B. Still open: level trim (board
not mounted flat), compass calibration when a compass is fitted.

Audit 3 (2026-11-16): operator Land and a set of audit fixes, in one
working tree. Flashed to the GEPRC F405 the same day (USB power, no
battery): clean boot, "firmware crc ok", parameters loaded from flash; a
ground-station Land while disarmed gets COMMAND_ACK DENIED and "refused:
not armed"; a gyro calibration right after it is ACCEPTED and reports
"gyro calibration done" (two notices in a row both arrive); the loop,
parameter and step-time STATUSTEXT lines now appear with the bench
profile on ("notices lost 0"). Not verified yet: Land in the air, the
ACK for a refused arm, `RC_MODEn` = 7.
Core: **Land works** ("land here, now", PX4 Land / ArduPilot LAND).
`Command::Land` and `SetMode(Land)` from any armed mode (a failsafe hold
included) enter `FlightMode::Land` (`enter_land`); it is flown by the
SafetyOverride branch of `control`, not a second landing: position held
when the estimate allows, else level; the sticks nudge it while RC is
there; descent at `FS_DESCENT_VEL`; the touchdown detection with its
thrust ramp; disarm 1 s on the ground. Refused while disarmed
(`NotArmed`, checked first), without attitude or height, and while a
geofence action is in force (`ComplianceDenied`: Land joins the operator
modes the fence refuses). The pilot leaves it with the mode switch (only
a change acts) or a command; RC loss does not interrupt it; loss of
attitude or height hands over to SafetyOverride. `RC_MODEn` accepts 7
(Land); still 64 parameters, no wire or schema change (Land had its
numbers). A test pairs every parameter index constant with its name.
Embedded: notices are a lock-free 8-entry queue (oldest dropped and
counted, `notices lost` in STATUSTEXT slot 6) sent one per telemetry
tick in order, instead of latest-wins; the board's COMMAND_ACK for arm,
disarm and mode commands is the core's answer (20 ms later from the
outputs, DENIED when not done), as SITL's; `NAV_LAND` is handled on the
board; the control step drains `MAX_COMMANDS_PER_STEP` (4) commands, not
2; with the bench profile the STATUSTEXT rotation runs at half speed so
slots 1, 3, 5 are sent again; a board image without a crystal
(`BOOT_NO_HSE`) is a warning for the heartbeat, the boot STATUSTEXT and
the LED too, as for arming. MAVLink tests cover the CRC extras of
RC_CHANNELS and SERVO_OUTPUT_RAW and their round trips. Stale comments
fixed (`rc.rs`, `imu_dropout`, `reject_params`, the GNSS position
Jacobian row).
Verify on the board: OxiDeck Land while hovering (AltHold and
PositionHold, and Stabilize without GNSS): descends in place, touches
down, disarms after about 1 s, the ACK is ACCEPTED and the heartbeat
shows Land; Land while disarmed gives DENIED and `refused: not armed`;
the mode switch moved during Land takes over; an `RC_MODEn` slot at 7;
two notices close together (for example arm refused, then a mode change)
both arrive in order; an arm refused by the core is ACK DENIED; the bench
profile rotation shows loop timing, storage and estimator bench; the
command ACK wait (20 ms) does not disturb the 25 Hz telemetry. F405: text
151 964 B, rodata 15 896 B, bss 29 224 B.

Also open: the worst-case step (roadmap B9). First battery session
(2026-11-16, RC on, VTX on, armed from the switch, bench profile): 7
overruns, worst step 1080 us with a barometer sample and 951 us without;
typical 280-510 us. Measured since, on the desk (USB, disarmed):

- The step is taken apart in STATUSTEXT slot 14. The worst step (804 us)
  spent 47 us reading the IMU, 646 us in `Autopilot::step`, 16 us in the
  log feed and 64 us sending DShot.
- Inside the estimator (throwaway build with the cycle counter, not
  committed): covariance prediction 226 us, barometer fusion (one scalar)
  114 us, pseudo-measurements on the ground (three scalars) 388 us, so
  ~125 us per scalar fusion. A barometer sample and the pseudo-measurements
  share a step several times a second; in the air the pseudo-measurements
  are four scalars.
- Cause 1, fixed: the flash accelerator was off (embassy-stm32 sets only
  the wait states). With prefetch and both caches on: prediction 155 us,
  baro 79 us, pseudo 265 us, worst step 804 -> 553 us, typical ~200 us.
- Cause 2, fixed: fusions of different sources shared a step. Now one
  source a step, round-robin (ADR-0012 point 4; GNSS position and
  velocity, and the in-air pseudo-measurements, are split in two). On the
  board: worst step 553 -> 483 us, the same with and without a barometer
  sample; boot bench baro step max 253 -> 176 us. Three new estimator
  tests; all 12 gates pass.
- With the accelerator on, the ESCs stopped spinning the motors. Root
  cause: the DShot duty ratio. BLHeli_S and Bluejay ESCs decide a bit by a
  fixed threshold on the high time (gated timer, ~40.8 ns a tick), never
  by the bit period: at DShot600 a high under 653 ns is a 0, at DShot300
  1306 ns. Betaflight and INAV send 7/20 and 14/20 of the bit (583 / 1167
  ns at DShot600). Our output used 3/8 and 3/4: a 625 ns zero, one ESC
  tick under the threshold. The old CPU-paced loop (accelerator off)
  worked by accident: it never waited, its high times were code time and
  short enough; with the accelerator on, cold flash-cache misses made its
  first rising edges late. Owner's battery tests (GEPRC F405, props off):

  | Signal | Armed | Disarmed |
  |---|---|---|
  | Old CPU-paced loop, accelerator off, "DShot600" (~335 cycles a bit) | motors spin | quiet |
  | Edge table, 3/8, DShot600 | no spin | - |
  | Edge table, 3/8, DShot300 | motors spin | random twitches (misread zeros passing the 4-bit CRC), also with stop frames only |
  | Edge table, 3/8, DShot150 | no spin (newer Bluejay drops DShot150) | quiet |
  | Edge table, 7/20, DShot600, accelerator on | motors spin | quiet for 30 s |

  Fix (`platform_embassy::dshot`): a 48-edge table (time + one BSRR word
  per port) built at construction, every edge runs the same wait and four
  writes, a warm-up pass fills the flash cache first, the first edge
  starts 64 cycles after the start time is read, and the duty is 7/20 /
  14/20 (`ZERO_HIGH`, `ONE_HIGH`). Measured: every edge of a frame within a
  few cycles of its target, accelerator on or off; slot 7 reports this as
  `edge spread`. `oxi_drivers::esc::dshot::pulse_widths` uses the same
  ratio. Sources: clean-room log, 2026-11-17.
- Still unverified: the ESC firmware is not identified (BLHeli_S /
  Bluejay inferred from behaviour), the waveform was not checked on the
  wire (no scope) (roadmap B10). Disarmed soak on the final build
  (2026-11-17, battery, RC on, about two minutes, then one arm): no motor
  moved, `edge spread 6`, worst step 484 us, 0 overruns. The planned five
  minutes were not completed.
- Step times with both fixes, owner's battery run, armed with motors
  spinning: worst step 603 us (`worst 603 @353s i43 a489 l10 m46`),
  typical ~205 us, 0 overruns, edge spread 6. (Before: 1080 us, 7
  overruns.) The worst step leaves 40 % of the 1 ms period; whether that
  closes B9 is the owner's call.

The F15b guess (numeric Jacobians in the 100 ms pseudo updates) no longer
applies, since `numeric_rows` is test-only and the drag rows are analytic.
(The on-board flight log, F15n / ADR-0013, and the firmware CRC check at
boot, F15h, both listed here before, are done.) Design
watch: Betaflight moved from one binary + runtime config to per-board
builds because of flash size; the plan's custom-build path (Phase 2) is the
answer when the driver set outgrows Tier 0 flash.

## Packages closed to me, owned by the project owner

These are not code work and cannot be completed by software. The places on the
code side are prepared (file and policy skeletons exist).

| Package | Why it is outside | Prepared place |
|---|---|---|
| Having the CLA text written in line with FSEK (Turkish copyright law) | Needs an intellectual property lawyer; a template will not be copied | `CONTRIBUTING.md` (requirements written) |
| Linking exception text | Same | `docs/lisanslama.md` section 5 |
| TÜRKPATENT trademark application (Class 9 + 42) | Official application | `docs/lisanslama.md` section 6 |
| First contact with SHGM (civil aviation authority), query on the certification test scope | Institutional correspondence | `core-compliance` was kept isolated |
| Flight test on the real F405 board | Physical hardware | `crates/firmware` is flashed and bench-tested on the GEPRC F405 (F15b onward) and on the Crazyflie 2.1+ (thrust hops since 2026-11-19; the tip-over in the ramp down of 2026-11-21 is open); the first flight is the owner's |
| Setting up the HIL test bench | Physical hardware | `crates/platform-hil` skeleton |
| Ferrocene commercial licence | Purchase; a Phase 3 item | `rust-toolchain.toml` is pinned, version compatibility can be tracked |

## Open questions carried into Phase 1

These are not decided now; they are closed by measurement:

1. **Is the Embassy WCET enough?** It is measured at the end of Phase 1; if it
   is not enough, we move to RTIC (the fallback plan of ADR-0002).
2. **How many drivers can the Tier 0 driver package carry?** It becomes clear
   as the size gate measures (ADR-0007).
3. **The İHATTYS protocol** has not been published; the adapter boundary was
   drawn, the inside is empty.
4. **`logdec` licence:** will it move to GPL, or will the schema be split (A6
   notes).

## Decided

- **`sim-runner` and `replay` licence (2026-09-25, project owner's approval):**
  GPL. The physics, sensor and vehicle models stay Apache. An update was added
  to ADR-0004.
