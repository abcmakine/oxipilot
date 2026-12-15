<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Roadmap from the bench to the Phase 1 gate and beyond

Written 2026-11-16, rewritten 2026-11-26 (DL296). This file is the
forward plan: what is still to do, in order, split into phases and steps.
Other files hold the rest:

- `docs/plan/project-plan.md` is the full project plan (market,
  regulation, architecture, Phase 0-3). Its phases are the frame; this file
  breaks the road to its gates into steps.
- `docs/hardware-status.md` says what runs on which board and what has
  never been seen on it; `docs/bench/<board>.md` lists each board's open
  checks with ids (`GP*` GEPRC, `CO*` Cube Orange).
- Package notes are in the bench pages (`docs/bench/*.md`) and in the ADRs' status lines and notes sections (DL349);
  `docs/work-packages.md` is the frozen record up to 2026-11-21 (DL293).
- Every decision is in the decision log (`docs/decision-log.md`).

Both repositories are covered: Oxipilot (this one) and OxiDeck
(`abcmakine/oxideck`, the ground station). The project is multirotor only
today; the other vehicle classes (Phase F) are later (ADR-0046).

## First targets (2026-11-26)

1. **The GEPRC F405 bench.** The plan is proven on the board in hand
   first: the open checks of `docs/bench/geprc-f405-hd.md`, starting with
   the first run of `main` after PR 95 (GP3), the board rotation (GP1)
   and OxiBoot's hand-over (GP2, PR 93), then Phase A's switches and
   failsafes and Phase B's battery checks, then the flight configuration
   (A11) and Phase C.
2. **The Cube Orange.** The first run of everything merged since PR 95
   (CO1), the chip rotations (CO2), the barometer out of the step (CO3),
   the on-board compass (CO4) and the heater (CO5), then the other sensors
   for ADR-0044 (CO6). Its board file is derived again from PX4's board
   support and from these measurements (DL290).
3. **The Crazyflie is set aside** (DL296). Its code stays and is kept
   building; track CF below is the record and is not worked on until the
   owner takes it up again.

Before any flight on either board: the anti-windup fix and the `RATE_*_I`
defaults decided from `scenarios` and `jsbsim` (DL291).

## Where we are

State of 2026-11-29. Per board, with sources, in `docs/hardware-status.md`.

- The first real flight: 2026-12-01 on the GEPRC F405, two flights of
  4 to 5 s in Stabilize; not yet C2: a 13.5 Hz roll oscillation and three
  code defects (bench GP24). The control law is PX4's cascade
  (ADR-0030). The gates run locally (`bash tools/ci/gates.sh`); GitHub
  Actions is off.
- **GEPRC F405** (ICM-42688-P, DPS310, CRSF, DShot, on-board log,
  parameters in flash, watchdog, board image): starts through OxiBoot
  (ADR-0042 OB4; installed through the ROM loader, updated over USB DFU,
  106 parameters unchanged; worst step 498 us at rest at 190f492). Seen
  on the bench: A2 (axes), 16 RC channels at 100 %, 6S at 21.92 V, the
  pre-flight card ready except compliance (bench profile). Seen before
  2026-11-21: motor order and response, arming from the RC switch, mode
  switch, accelerometer and gyro calibration, parameter save, ESC
  identification (four Bluejay ESCs), USB recovery, log download, battery
  against a meter. Since 2026-11-27: motor test per output, the kill switch
  on channel 8 (the owner), the crash and runaway guards (DL355, bench GP19
  open) and the switch bands (DL357) booted. Open before a flight: `RC_RTL_CH` is
  0, GP17 (airmode, launch control) and GP19 are not run, `BENCH_PROFILE` is 1, `BAT_V_SCALE` 11.0 (11.19 fits the meter); the
  board restarted once when the battery was plugged in with USB connected.
  Code only on this board: GNSS, compass and its calibration, the
  hover-thrust save, battery levels on a real discharge, bidirectional
  DShot, the OSD.
- **Cube Orange** (STM32H743): first start 2026-11-26 under its shipped
  bootloader (ADR-0033 BC7g, DL229): USB, the 1 kHz loop, heartbeat and
  status texts, reboot through the bootloader. Since the SPI start-up fix
  (BC7h, DL231) the ICM-20602 on SPI4 and the MS5611 on SPI1 answer. The
  other two IMUs and the other barometer were not exercised, the compass
  was not read then, the barometer is read inside the step (about 245 us of
  257 us). Since 2026-11-27 it runs `main` with the FRAM parameter store
  and the on-board compass; on 2026-11-29 `main` at e179301 booted with
  0 overruns and a 244 us step peak.
- **Crazyflie 2.1+**: set aside (track CF). Its last state: thrust hops
  with PX4's rate loop; a hop to 0.70 tipped the vehicle over on the ramp
  down, cause open (2026-11-21).
- On `main`, simulation only: position flight with the fence, dead
  reckoning and escalation (ADR-0035, ADR-0037), touchdown handling
  (ADR-0036), the IMU loss handling (PR 99). The two-slot parameter store
  (ADR-0034) migrated on the Crazyflie; not recorded on the GEPRC.
- The plan's Phase 1 gate is: stabilize and position-hold flight on the
  F405, 20 hours of cumulative flight, flash under budget.

## How to read the steps

Each step has an id, what "done" means, and who can do it:
**code** (can be finished on the host and in SITL), **board** (needs the
board on the desk, the owner's hands, sometimes a battery), **flight**
(needs the vehicle in the air), **owner** (not software at all).

Rules that hold for every step: check the ADRs and the plan before writing
code and state any deviation first; the book page changes in the same PR;
measure on the board, do not estimate; propellers off for anything with a
battery on the bench. A board step done is recorded on the board's bench
page and in `docs/hardware-status.md`, then ticked here. The step rows
below keep the text and dates they were written with.

**Packages that are not in the tables below.** Work started on 2026-11-24
and later keeps its staged plan inside its ADR: the estimator that
follows EKF2 (ADR-0041, packages E1 to E10), the project's own bootloader
(ADR-0042, OB1 to OB10), the parameters beside their modules (ADR-0043,
PM1 to PM6), redundant sensors (ADR-0044), the board mounting
(ADR-0045), multirotor only today (ADR-0046), one driver per chip and
drivers chosen by the board file (ADR-0047, DM1 to DM9) and the actuator
output functions (ADR-0048, AO1 to AO8). The H7 port's packages (BC7a to
BC7i) are in ADR-0033; the row BC7 below points there. Mind the ids: ADR-0041's E1 to E10 are not
the steps E1 to E21 of Phase E in this file; write "roadmap E7" or
"ADR-0041 E7", never a bare "E7" (DL294). Older decision-log rows use
both bare: "E1" in DL8 is this file's step, "E1" in DL92 the estimator's
package.

---

## Phase A - Close the bench

Goal: everything that can be proven without flying is proven, and the board
is in flight configuration.

| Id | Step | Done when | Who |
|---|---|---|---|
| A1 | Merge and flash "Audit 3" (operator Land, notice queue, real COMMAND_ACK, OxiDeck fixes, status bar) | Both PRs merged, firmware flashed, boot clean | code, board |
| A2 | Re-check the IMU axes after the rotation rename | Tilt right roll +, nose up pitch +, clockwise yaw rate + | board |
| A3 | Safety switches | Kill switch high refuses every arm and stops armed motors; Return switch does not fire at arming | board |
| A4 | RC loss while armed | Motors follow the failsafe chain and disarm; the event is in the log | board |
| A5 | Ground station arming and disarming | OxiDeck Arm asks first and arms; Disarm on the ground works; forced disarm works; refused commands show as refused | board |
| A6 | Land from the ground station | Refused while disarmed with a sensible text; accepted while armed | board |
| A7 | `MOT_REV` and the motor test with every motor connected | A reversed motor turns the other way after Save; test order matches the frame picture | board, battery |
| A8 | VTX with a battery | Band, channel, power and pit mode change on the transmitter; the full power list is shown | board, battery |
| A9 | Status LED patterns | Each state in `board-image.md` shows its pattern | board |
| A10 | RC switch setup with Detect | A switch is found and assigned from OxiDeck; six mode slots follow the switch | board |
| A11 | Flight configuration | `BENCH_PROFILE` 0, the vehicle's own settings (the Crazyflie's in `docs/vehicles/crazyflie-2-1.md`, `DISARM_IDLE_T` 5 among them), calibration saved, parameters saved and reloaded after a power cycle | board |

Gate A: A2-A11 recorded with what was seen (on the GEPRC's bench page from 2026-11-26; earlier ones in `docs/work-packages.md`).

## Phase B - What a first flight needs

Goal: the things that are missing for a safe first hover.

| Id | Step | Done when | Who |
|---|---|---|---|
| B1 | Battery voltage (ADC) and current if the board has a sensor | Voltage in SYS_STATUS, shown in OxiDeck, checked against a multimeter. Code done 2026-11-18 (ADR-0023): `[adc]` in the board file, ADC1 task at 10 Hz, `BAT_V_SCALE`, `SYS_STATUS`. Seen on the GEPRC 2026-11-18 (bench notes): no battery on USB power, and on a 6S pack 22.26 V against 22.65 V on the meter (`BAT_V_SCALE` 11.19 would fit this board). Open: the OxiDeck display, the cell-count fix of that run with a battery; current not read | code, board |
| B2 | Low-battery handling | Warning and critical levels as parameters; critical forces a landing; arming refused under the warning level; SITL test. Done 2026-11-18 in SITL (ADR-0023): `BAT_CELLS` (0 counts, `BAT_DET_V`), `BAT_WARN_V`, `BAT_CRIT_V`, `BAT_CRIT_ACT` (default Land), 1 s filter + 2 s confirmation. Not verified on the board: the levels on a real discharge, and the corrected cell count (the first count read 2S on a 6S pack; fixed the same day, not yet seen with a battery) | code |
| B3 | Log download and decoding | A flight log comes off the board (MAVLink log transfer or USB mass read) and `logdec` / `replay` read it. Code done 2026-11-17: MAVLink `LOG_*` download (`logget`), `logdec` CSV, summary and gyro spectrum, tested end to end on the host and on the board over USB (15.5 MB in 97 s, about 155 KB/s, no repeats); seen again 2026-11-18 (208884 B in 1.2 s, 3.0 MB in 17.7 s, 0 dropped, `logdec` reads it); QGroundControl's log page is not tried | code, board |
| B4 | Replay of a board log on the host | `replay` reproduces the board's outputs from a `LOG_MODE` 2 log | code, board |
| B5 | Store the learned hover thrust (a thrust gain until ADR-0030) | What is learned in flight survives a restart (parameter written at disarm). Code done 2026-11-18 (ADR-0022): `THR_GAIN` (`THR_HOVER` since ADR-0030) written at disarm, the board saves it by itself 8 s later; SITL-tested, not yet on the board (not verified in the 2026-11-18 bench runs) | code |
| B6 | Level trim | A board not mounted flat is trimmed by one "level" calibration step; stored | code, board |
| B7 | Pre-flight checklist in OxiDeck | One card that goes green only when calibration, RC, switches, battery, estimator and outputs are ready. Vehicle side (B7a) done 2026-11-18; the boot line with reset cause, firmware CRC, the `prearm:` line and OxiDeck's card reading them were seen on the GEPRC the same day (bench notes). Contents: `SYS_STATUS` sensor, `AHRS` and `PREARM_CHECK` bits from the board image and the core's own arm check (`Autopilot::arm_refusal`), the load, a `prearm: <reason>` line every 2 s while an arm would be refused, the reset cause in every boot line. SITL parity 2026-11-18: `sim-runner` sends the same bits, the `prearm:` line and the boot line through `oxi_report`, the code the firmware uses; `SYS_STATUS` has its own frame slot (it no longer replaces a `GPS_RAW_INT`) | code |
| B8 | Arming checks review | Every refusal reason has a test, a STATUSTEXT and a line on the checklist. Done 2026-11-18 on the host: the book's arming table (reason, condition, text, test) stands in for the checklist until OxiDeck's B7; the arm switch high at start now says so (`ArmSwitchHigh`) | code |
| B9 | Step load with everything on | The gate is the average-load rule (arming refused while the last 1 s window averages 80 % of the period or more; a late step is a counted overrun) plus the measured worst step. Judged sufficient for the first flight: typical 205 us, about 20 % average; worst 603 us measured 2026-11-17 (the 1 s average measured on the board the same day: 24 % on the desk, highest window 37 % armed with the motors spinning). Re-measure when position flight (GNSS position, missions) is added. The average-load rule does not replace the principle that heavy work is spread so it does not meet in one step, and the worst-step line stays | code, board |
| B10 | Motor signal verified on the wire | ESC firmware is known (E14 on the board, 2026-11-17: Bluejay 0.19 on EFM8BB51); the DShot waveform checked with a logic analyser, or read back by timer capture; a timer + DMA output considered | code, board |
| B11 | Bidirectional DShot: motor speed from the ESC (moved earlier, ADR-0020 stage d) | The output pin reads the ESC's eRPM reply (Bluejay supports it); per-motor speed in telemetry and in `Inputs`; (INDI, which was to use the measured speed, is gone: ADR-0030); it feeds the RPM filter of the later filter package. Needs B10. Driver part code only 2026-11-18 (ADR-0025): inverted frames and the reply captured by DMA (`MOT_BIDIR` 1, default 0), decoded outside the control interrupt, per-motor speed in `Inputs::esc_rpm` (log schema 20), a status line and `ESC_STATUS`, arming refused until every ESC answered; host-tested, firmware builds for both boards, INDI and the RPM filter not started. Bench 2026-11-18: a build with the driver, flashed with `MOT_BIDIR` 0, runs as the plain path (load 25 %, worst step 489 us, motor segment 58 us, after fixing a compiler-inlining regression); **nothing bidirectional (`MOT_BIDIR` 1) was tried, it needs a battery** | code, board |
| B12 | PX4's rate loop on the board (ADR-0030, superseding ADR-0020's INDI) | Props off, bench profile, Stabilize, throttle raised: status slot 17 reads 0 Hz and a peak of a few deg/s (INDI's reference model gave a 35..45 Hz cycle). Host side done 2026-11-19 (simulation: the props-off bench holds its yaw on the base gains). Flashed on the Crazyflie the same day (boot clean, step max 868 us at rest, 1049 us worst in hops); the props-off slot-17 check itself is not recorded | code, board |
| B13 | The step's cost does not move with code that is switched off (ADR-0026) | Gate `hotpath`: the code reachable from the control interrupt against a committed baseline (instructions per function, out-of-line calls); no machine outliner; per-step driver code out of line with index loops. Host side done 2026-11-18: fails on the B11 regression, passes on the tree. Board check open: the worst-step line's motor segment of this build with `MOT_BIDIR` 0 against the 58 us of 385a178 | code, board |

Gate B: B1-B5, B7-B9 and B12 done; B6 if the board is not flat; B11 before C4 if it can be had.
State 2026-11-18, from the rows above: B3, B8 and B9 are done or measured as their rows say; B4 is open (`replay` of a downloaded `LOG_MODE` 2 log is not recorded); B1, B2, B5 and B7 are code done, with the board checks that were seen listed in each row and the battery-dependent ones open; B6 and B12 are not done on the board; B10 and B11 are code only (a battery test is open). Gate B is not met.

## Track CF - Crazyflie first flights (ADR-0024)

**Set aside on 2026-11-26 (DL296).** The first targets are the GEPRC bench
and the Cube. The code stays and keeps building; the table is the record
of where the track stopped and is not worked on until the owner takes it
up again.

Goal: a commanded take-off, a short hover and a landing on a borrowed
Bitcraze Crazyflie (about 30 g, harmless indoors), started from the
ground station, no pilot on the sticks. Runs beside the GEPRC path, which
stays as it is; Phase C on the GEPRC still follows Gate B. Primary model:
the brushed Crazyflie 2.1+; the 2.1 Brushless stays viable. The
decisions D1..D8 are in ADR-0024.

| Id | Step | Done when | Who |
|---|---|---|---|
| CF0 | Feasibility study, BMI088 and BMP388 drivers, `oxi-crtp` (syslink framing, CRTP codec, commander setpoint) | ADR-0024 written; drivers and crate host-tested. Done 2026-11-18 (host only) | code |
| CF1 | Owner answers D1..D8; the model, radio (Crazyradio or BLE only) and decks known | Answers in ADR-0024. D1..D8 answered 2026-11-18 (accepted with the recommendations); the model, radio and decks are still to be confirmed on the borrowed vehicle | owner |
| CF2 | Board schema: `brushed` protocol and `pwm_hz`, `syslink` UART function with its flow-control pin; `boards/crazyflie-2-1.toml` (and `-bl`) | boardlint green with the Crazyflie boards; the GEPRC image byte-identical. Done 2026-11-18 for the 2.1 (host only): also `flow_pull_up`, `baud`, `app_offset`, `loop_hz`, `[led.*]`, optional image records (version stays 4); GEPRC and `example-f405` images byte-identical; `-bl` not added (clock source and DShot pull-up unconfirmed) | code |
| CF3 | Link variant at 0x08004000 (D1) | Image builds, VTOR set, boot CRC over the right range; size row in work-packages. Done 2026-11-18, build only: `OXI_BOARD=<board.toml>` moves the link by the board's `app_offset` (`build.rs`, `link/memory.x`), VTOR and the boot CRC follow `layout.rs`, a mismatching image is a boot fault; never flashed | code |
| CF4 | IMU on I2C, syslink task (flow control, battery, RSSI, `RcInput` from setpoints and MANUAL_CONTROL), MAVLink over CRTP (D4) | Task logic host-tested; firmware builds. Done 2026-11-18 on the host, build only: `oxi_crtp::link` (session) and `oxi_crtp::tunnel` (port 10, 18-byte pieces, as OxiDeck's BLE plan) host-tested; firmware `syslink.rs` task, MAVLink on a `Transport` (USB or radio), `MANUAL_CONTROL` as virtual sticks when no receiver runs, battery over syslink into the existing battery path, I2C IMU in `setup_imu` with the bus shared with the loop; commander setpoints not mapped (MAVLink sticks instead); brushed battery compensation done after it (2026-11-18, see CF5); the board sends its height (`LOCAL_POSITION_NED`, 5 Hz, USB and radio, only with a valid height; radio telemetry about 655 B/s) and takes `SET_MODE` as `DO_SET_MODE`; the loop at the board's `loop_hz` moved to the next step and done there 2026-11-18 (host and build only: 500 or 1000 Hz from the board file, every step divisor rate-aware, GEPRC unchanged at 1 kHz); never run on a vehicle | code |
| CF5 | Brushed PWM output (2.1+) / DShot on TIM2 (brushless) | Duty mapping, battery compensation and safe states host-tested. Brushed part done 2026-11-18 on the host: `oxi_drivers::esc::brushed` (duty, timer period, tested), `platform_embassy::pwm` (build only), chosen by the image's protocol; battery compensation done 2026-11-18 on the host (duty x cells x 4.2 V / filtered voltage, 1..1.3, none without a plausible voltage, no parameter; `THR_GAIN`, `THR_HOVER` since ADR-0030, keeps the full-pack value), never on a motor; brushless open | code |
| CF6 | Nano vehicle model and SITL plant (D3); on-board take-off if D2 | SITL take-off, hover and land at 0.3 m and a link-loss landing pass. Done 2026-11-18 in simulation only: nano class below 2 inches (`VEH_PROP_IN` 1.77), nano plant, 500 Hz MAVLink-only hop (height error 0.064 m, touchdown 0.61 m/s) and link loss with `FS_HOLD_T` 0 (lands, 0.69 m/s), barometer-only height; charging/USB power refuses arming. D2 changed to B 2026-11-19 and done in simulation only: `RC_NEED` 0 (arming without RC, the ground station's 1 Hz heartbeat supervises, 3 s silence is the RC-loss failsafe), `Command::Takeoff` / `NAV_TAKEOFF` into AltHold clamped to `TKO_ALT_MAX` (2 m); SITL commanded hop to 0.3 m (hover error 0.046 m, touchdown 0.65 m/s) and landings after the ground station closed in the hover and in the climb; scenarios `scenarios/gcs/`; virtual sticks still work; nothing flown | code |
| CF7 | Desk: flash by DFU at 0x08004000, USB MAVLink, IMU, baro, battery over syslink, radio or BLE link, LEDs; restore stock once | Each item seen in OxiDeck; stock firmware restored and Oxipilot flashed again | board |
| CF7a | Log over the USB cable (ADR-0028): log destinations declared by the board file, `LOG_DEST`, the USB stream in LOGGING_DATA, `logget --stream` / `--tlog`; then the bench timing test without motors (disarmed, bench profile: the armed pace) | The capture of a tethered run decodes in `logdec`; the timing test passes as the [log page](book/src/subsystems/log-and-replay.md#bench-timing-test-no-motors-disarmed) says (`drop 0+0`, `wr` at most 5 ms, loop, worst and load as with the stream stopped, attitude 25/s). Code done 2026-11-19 on the host and in the firmware build (both boards); not run on a board | code, board |
| CF8 | Desk: motor order and direction (props off), PWM frequency and hover current, axis signs, kill, link-loss stops the motors on the ground; with `RC_NEED` 0 the commanded dry run (props off, bench profile: arm, `NAV_TAKEOFF`, motors to at most 50 %, `NAV_LAND`, disarm; ground station closed: landed and disarmed by itself) | Each check logged | board |
| CF9 | Desk: barometer offset with props on, vehicle restrained, at 5/20/50 cm | Offset measured; decides barometer-only or ToF for CF10 | board |
| CF9b | Level take-off (ADR-0029, ADR-0030): PX4's rate loop and take-off handling on the bench error plant; the board file states the motor order and spin (`[out.motor] positions`, `spin`, image record 8); the Crazyflie's PX4 airframe values set (`RATE_RP_P` 0.07, `RATE_RP_D` 0.002, `GYRO_LPF_HZ` 100, `GYRO_DLPF_HZ` 70, `THR_HOVER` 0.7) | SITL with the bench's errors: hop tilt 3..5 deg, slide 0.2..0.3 m, yaw 10 deg (INDI: 18 deg, 0.75 m, 28 deg); on the vehicle, tethered and logged: hops with the yaw sign checked from the log (yaw torque against yaw acceleration). Code done 2026-11-19 on the host and in the firmware build. First hops on the Crazyflie 2026-11-19 (work-packages): weighted down the outputs stayed together; free, 0.70 lifted and landed straight, the yaw sign is not shown yet (heading changes of 24, 41 and 62 deg in both directions, no rate data) | code, board, flight |
| CF9a | Thrust hop (ADR-0024 6.7): an open-loop hop without a height in the loop, `Command::ThrustHop` (MAVLink 31012), level by the rate loop (PX4's since ADR-0030; the take-off study is ADR-0029), ends by itself or on Land, link loss, critical battery; the tilt cut-off for every multirotor; bench cap 50 % (was 30 %, owner 2026-11-19); OxiDeck's hop panel defaults to it. Then on the Crazyflie, tethered by the USB cable, bench profile: first weighted down from a low ceiling, then free, ceiling raised in small steps from below the hover | SITL scenarios `thrust_hop*` pass (nano: up 5.5 cm at ceiling 0.72, the plant hovering at 0.70); on the vehicle: weighted down the four outputs stay together and nothing winds up; free, it leaves the ground by a few centimetres level and disarms by itself. Code done 2026-11-19 on the host and in the firmware build (both boards); run on the Crazyflie the same day, weighted down and free (work-packages, bench notes of 2026-11-19) | code, board, flight |
| CF10 | First hop: tethered or netted, 0.3 m, 3 s hover, Land; then 0.5 m; by command (`NAV_TAKEOFF` 0.3, `NAV_LAND`, D2 B) | Landed by itself three times, telemetry kept, and the log captured over the USB cable (CF7a; ADR-0028 replaces ADR-0024 D6 for a tethered hop) | flight |
| CF11 | Range sensor height (Flow deck v2, D5) and longer hovers | 20 s hover at 1 m | code, flight |
| CF12 | Sticks from a radio on USB: `extras/stick-bridge` (ADR-0038, DL46), outside the main workspace; stages SB1 monitor, SB2 serial link and UDP router, SB3 Bluetooth and its measured delay, SB4 arm switches | SB1 done 2026-11-21 (the owner's Boxer mapped with the window). SB2 done the same day: on the Crazyflie over USB (battery out) the board's `RC_CHANNELS` follow the radio's sticks, 102 parameters answered through the bridge. SB3 done the same day: over Bluetooth the vehicle's RC input stays healthy on the stream (17 to 20 stick frames a second written, 9 to 14 with yaw), the downlink is the narrow side (a parameter round trip of 0.5 s median). SB4 (arm and stop switches, throttle limit) built the same day on the owner's word (DL50); arming and both disarms seen on the weighted vehicle at idle (DL51), throttle from the radio at 30 % on the weighted vehicle with a good response and one unexplained SafetyOverride (DL52); start rule and default throttle limit removed and a Connect button added to the mapping window on the owner's word (DL53), not flown yet. Each later stage checked on the bench as the ADR's table says; nothing armed before SB4. 2026-11-26: the tool left the repository for the licences of its dependencies (DL248); it is kept on the branch `archive/stick-bridge` and returns as a separate structure | code, bench |

Gate CF: CF10 done three times with a landing by itself and a clean
link-loss landing on the desk (CF8).

## Phase C - First flights without GNSS

Goal: the vehicle flies in Stabilize and Manual, and the logs prove the
controller.

| Id | Step | Done when | Who |
|---|---|---|---|
| C1 | Restrained test with propellers | Held or tied down: throttle up, each stick moves the frame the right way, no oscillation (status slot 17 0 Hz; the yaw term is unverified with propellers until here) | flight |
| C2 | First hover in Stabilize | 30 s hover at low height, landing detected, auto-disarm | flight |
| C3 | Thrust gain check | The learned gain settles; hover throttle in the log matches the estimate | flight |
| C4 | Rate-loop tuning from logs (ADR-0030) | Step responses in roll, pitch, yaw read from the log; gains adjusted by parameter only (`RATE_RP_P/I/D`, `RATE_Y_P/I`, `GYRO_LPF_HZ`, `GYRO_DLPF_HZ`, the [tuning page](book/src/guides/first-flight-tuning.md)). **Tooling ready** (2026-11-18): `logdec --steps` (63 %, 10..90 %, overshoot, settling, steady error per step and axis), proven on SITL logs only; in `LOG_MODE` 1 an RC frame is logged on a stick or switch move (schema 19, 2026-11-18), so the command times are exact unless a logged frame came under 40 ms before the step (then a range under 40 ms), and the rate setpoint is in the outputs (see the log page) | flight, code |
| C4b | Rate gains identified in flight (ADR-0030, PX4's autotune) | On request in flight, per axis: injected torque steps, a second-order model from torque set point to body rate by recursive least squares, the PID gains from it for a rise time (PX4 `MC_AT_*`), applied after landing and stored as `THR_HOVER` is (B5). Needs flight logs (C4) | code, flight |
| C5 | Manual (rate) flight | Rates and expo feel right; a flip is not required | flight |
| C6 | AltHold on the barometer | Holds height within about a metre in calm air; ground effect handled at landing | flight |
| C7 | Failsafe in the air | RC off in a hover: the chain runs to a landing and disarm | flight |
| C8 | Vibration and filter check | Gyro and accel spectra from a log; filter settings justified. **Tooling ready** (2026-11-18): `logdec --vibration` (bands, lines, a `GYRO_LPF_HZ` line with its reasoning) and `--oscillation` (with the rate target against the measured rate since schema 19), proven on SITL logs and synthetic signals only; `LOG_MODE` 1 sees up to 125 Hz | flight, code |
| C9 | Start the flight-hour count | Each flight's duration and log name recorded | owner |

Gate C: repeated stable hovers and a clean failsafe landing, all with logs.

## Phase D - Position flight

Goal: the second half of the Phase 1 gate: position hold.

| Id | Step | Done when | Who |
|---|---|---|---|
| D1 | GNSS on the board (UBX task on a UART) | Fix, satellites and accuracy in telemetry; position in the estimator | code, board. Code done 2026-11-18 (host-tested, not on the board; D1 notes) |
| D2 | Compass driver and task | Heading from the magnetometer; rejected when inconsistent | code, board. Code done 2026-11-18 (QMC5883L, IST8310; host-tested, not on the board; D2 notes) |
| D3 | Compass calibration | A rotate-the-vehicle calibration in OxiDeck, stored as parameters | code, board. Core and MAVLink side done 2026-11-18 (host-tested; OxiDeck page and board run open; D3 notes) |
| D4 | Estimator with real GNSS and compass | Outdoor walk test: the position trace matches the path; no divergence | board |
| D5 | PositionHold flight | Holds position within a few metres in light wind | flight. Proven in SITL 2026-11-21 (`scenarios/position/`, D5-D7 notes); not flown |
| D6 | Return and Land | Return comes home and lands; Land lands where it is | flight. Proven in SITL 2026-11-21; not flown |
| D7 | Geofence in the air | Breach triggers the configured action; cannot be overridden by a mode change | flight. Proven in SITL 2026-11-21 (ADR-0035: Return cannot replace a forced landing either); not flown |
| D8 | Missions | Upload from OxiDeck, take-off, waypoints, landing | code, flight |
| D9 | Map ground in OxiDeck | A tile provider chosen by the owner; vehicle, home and plan on a real map | code, owner |
| D10 | Remote ID | A transmitter on the board or a decision recorded on how the requirement is met | code, owner |
| D11 | Magnetic declination from a world magnetic model at the GNSS position (PX4's way) | The heading is true, not magnetic. Reason, measured in SITL (`poshold_light_wind`): of the 4.57° heading error, 4.4° is the simulated field's declination, which the core never corrects (`mag_declination_rad` is 0) | code. Interim done 2026-12-15 (DL-new-decl): today's estimator takes the model's declination at the GNSS origin, `EKF_MAG_DECL` without one; the rest of decision 5 is ADR-0041 E5's |
| D12 | Geofence action and cylinder as parameters (PX4 `GF_ACTION` and its distances) | Set per vehicle from the ground station. Reason: they are a boot configuration (`ComplianceConfig`), so every board flies the 300 m / 120 m cylinder with Return | code |
| D13 | A yaw estimate from GNSS velocity that corrects a wrong heading (PX4's EKF-GSF) | A compass that is wrong in flight is corrected, not only bounded. Reason: after D7c a wrong heading ends position validity and the fence escalates, but with a compass turned 90 degrees one seed of six still landed farther from home than before (DL38). **Deferred by the owner on 2026-11-21 to much later: not to be started or proposed until asked.** | code |

Gate D = the plan's Phase 1 gate: stabilize and position-hold flight on
the F405, 20 hours cumulative, flash under budget. The Phase 1 open
questions are closed by measurement here: is the Embassy worst case enough
(or RTIC, ADR-0002), and how many drivers Tier 0 carries (ADR-0007).

## Phase E - Hardening and reach

Goal: other people can use it. Runs partly in parallel with C and D.

| Id | Step | Done when | Who |
|---|---|---|---|
| E1 | Power-safe parameter store | Two slots with a sequence number; a power cut during Save keeps the old table. Code done 2026-11-21 (ADR-0034): sectors 10 and 9, host-tested with a power cut at every erase and word, old single-slot store migrated; not yet on the board | code |
| E2 | Firmware flashing from OxiDeck: one first-install and update flow for every board | Firmware, board image and stamp check through DFU inside the app. Owner's requirement (2026-11-21, DL39): the same steps on every board, as Betaflight's and INAV's configurators do; no per-board procedure for the user. The DFU scripts and addresses used on the bench (a Crazyflie's firmware after Bitcraze's bootloader, a Cube's after its own) are what the flow has to hide, read from the board file | code |
| E3 | Vehicle identity | AUTOPILOT_VERSION with firmware version and board id; shown in OxiDeck | code |
| E4 | Parameter metadata for ground stations | Units, ranges and descriptions generated from the table for OxiDeck and QGC | code |
| E5 | QGroundControl compatibility pass | Connect, parameters, arming, missions and calibration checked against QGC; gaps listed | code, board |
| E6 | Log viewer | OxiDeck opens an `.oxl` log: timeline, charts, events | code |
| E7 | A second board | Another F405 board file, derived from the vendor's documents and the board itself, never from another project's board definition (DL290); rotation table verified on it; UART3/4/5, Tramp and SmartAudio 1/2 tried. The second board on the bench today is the Cube Orange (BC7), an H743 | board |
| E8 | MCU table verification | `mcu/stm32f405.toml` and `mcu/stm32h743.toml` checked against the datasheet revision and marked verified (the H743 table, on which the Cube's start rests, added 2026-11-26) | code |
| E9 | Driver set | SBUS, BMP280 on hardware, an I2C IMU and an SPI barometer (firmware types allow both buses) | code, board |
| E10 | In-air restart policy | Decision and ADR: what happens after a watchdog reset in flight | owner, code |
| E11 | HIL bench | `platform-hil` runs the firmware against the simulator | code, owner |
| E12 | Firmware build in CI | The F405 image is built and size-checked on every PR. State 2026-11-26: built and size-checked by the local gates `size` (F405) and `h7` (H743); since 2026-12-01 (ADR-0049) by `size` alone, every board file against its MCU's regions; run by the coordinator before a merge; not on every PR by a machine, since GitHub Actions is off (2026-11-20) | code |
| E13 | Translate the project plan | `docs/plan/project-plan.md` in English. Done: the file is in English (seen 2026-11-26) | code |
| E14 | ESC identification (ADR-0018) | On a ground-station command each ESC is asked over its motor wire (bootloader, read-only) and reported: firmware family, version, layout, MCU, one line per ESC; arming blocked during it and 5 s after; checked with a battery (bench procedure in the ESC link page) | code, board |
| E15 | Stock ESC tools over USB (ADR-0018) | esc-configurator and the AM32 configurator read and write ESC settings through our USB port (MSP 4-way passthrough); interlocks reviewed for writes | code, board |
| E16 | OxiDeck ESC card | OxiDeck shows E14's results per output (read-only); settings stay in the stock tools | code |
| E17 | Effectiveness-matrix allocation (ADR-0019) | The mixer built from B at boot flies the bench checks of A on the board (motor order, roll/pitch/yaw response) as the old mixer did; `AIRMODE` 0 and 2 checked props-off. Host side written 2026-11-17 (equivalent to the old mixer in the default airmode) | code, board |
| E18 | Yaw as a rate in Stabilize and AltHold | The yaw stick is a yaw rate and nothing holds the heading, as PX4's Stabilized; the `STAB_YAW_HOLD` option of 2026-11-17 was removed on 2026-11-24 (DL70). On the bench no heading error is left to drive the yaw after a yaw stick input or a hand turn (the yaw outputs are not quiet while the rate loop cycles; that is B12). Host side written 2026-11-17 | code, board |
| E21 | Analog OSD (ADR-0027) | The MAX7456 on the GEPRC draws battery, cell voltage, mode, armed state, the pre-arm reason, flight time, height, climb rate, throttle, RC link, satellites, heading, a horizon and a crosshair over the camera; PAL/NTSC from the camera; a brown-out of the chip is recovered; the layout is read and moved over MAVLink component 157 and kept by Save. Code done 2026-11-18 (host-tested, firmware builds for both boards, not on the board); the OxiDeck page is a separate job | code, board |

## Phase F - More than a quadcopter (plan Phase 2)

Goal: more vehicle classes on the same core, each a build feature chosen per board (DL71). Today the project is multirotor only; this phase is later (ADR-0046).

| Id | Step | Done when | Who |
|---|---|---|---|
| F1 | Other multirotor frames in the air | Hex and others fly, not only allocate | flight |
| F1b | Motor failure handling | A failed motor's column is removed and the mixer rebuilt (ADR-0019 motor-enable mask); a hexa or octo keeps flying and lands in SITL (a quad is not covered) | code, flight |
| F2 | Vehicle class by parameter | Rover, plane and VTOL selectable without reflashing; the abstraction holds for a rover first | code |
| F3 | Rover | Ackermann and differential drive on a real vehicle | code, flight |
| F4 | Fixed wing | Stabilized flight, then navigation. Started 2026-12-01: plan ADR-0052 (Proposed), stages FW1..FW9 | code, flight |
| F5 | VTOL transition | Transition logic and tests | code, flight |
| F6 | Surface vehicle | Estimator measurement models for water | code |
| F7 | H7 port and Tier 1 profile | Full estimator, room for TinyMPC. The port itself is track BC7 (ADR-0033); what is left here is the Tier 1 profile | code, board |
| F8 | Community boards | Board files contributed from outside; support levels applied | owner |

Gate F = the plan's Phase 2 gate.

## Track BC - The bus across cores (ADR-0031)

Goal: which task runs on which core is stated in the board file and built
at compile time; topics cross cores without a lock and without changing
the `Topic` API. Every step leaves the F405 binary unchanged (hotpath and
size gates equal) until BC7, which is the H7 port of F7. The steps are
the ADR's staged plan P1..P8; the mechanism is not limited to two cores.

| Id | Step | Done when | Who |
|---|---|---|---|
| BC1 | P1: `Topic<T, N, L: Lane = Local>`, today's critical-section ring as the `Local` lane | Bus tests unchanged and passing; hotpath and size equal without a new baseline. Done 2026-11-20 on the host and in the firmware build (both boards) | code |
| BC2 | P2: `tasks.toml` manifest, MCU `[[core]]` and `[placement_default]`, optional board `[placement]`, boardlint checks, `build.rs` generating executors and spawns (replacing `io_main`) | boardlint tests with good and bad tables; hotpath and size equal. Done 2026-11-20 on the host and in the firmware build (all three boards): F405 flash image byte-identical, deviations in ADR-0031 "Amendments" | code |
| BC3 | P3: the `Smp` lane in safe Rust (amended 2026-11-20): `oxi-plain`, a safe field-wise conversion to atomic words, with our own `#[derive(Plain)]` (no `bytemuck`, no new third-party dependency), and the sequence ring in `oxi-bus` under `forbid(unsafe_code)`; first planned as an unsafe `oxi-seqring` crate | loom (two and three readers, gate `loom`) and a stress run in CI; the bus contract tests pass on `Smp`; the conversion cost measured on the target (ADR-0031 "Amendments: the safe cell"). Done 2026-11-20 on the host; F405 hotpath and size unchanged | code |
| BC4 | P4: generated `topics.rs`, the firmware's topics typed from the placement | All `Local` on the F405; hotpath and size equal. Done 2026-11-21 on the host and in the firmware build: every topic `Local`, flash and RAM size and hotpath on the old baselines; an `Smp` alias so far only in host tests (no topic is `plain`, no multi-core executor), ADR-0031 "P4 as built" | code |
| BC5 | P5: inventory of the other shared state (atomics, `embassy-sync` statics, the log rings) | Each item a topic or declared single-core; a host lint that a static is touched by one image's tasks only. Done 2026-11-21 on the host: 207 statics, 16 topics and 191 in the `tasks.toml` `[[shared]]` inventory (34 single-core, 111 shared within an image, 43 single-core until reworked, 3 constant); boardlint rejects a single-core static across cores and any static across images, and checks the inventory against the source; F405 hotpath and size unchanged; ADR-0031 "P5 as built" | code |
| BC6 | P6: `Shm` lane: `#[repr(C)]` ring, shared header with a layout hash, linker section from the MCU's `[shared]`; the RP2350 question revisited | Host tests (layout hash, two images over one buffer). Done 2026-11-21 on the host: the ring as a word layout (no `#[repr(C)]` type), the region handed in at init, the hash from the manifest and the types' shape fingerprints, the fit in boardlint, the memory.x fragment generated but not linked; RP2350 deferred again by the owner; F405 hotpath and size unchanged; ADR-0031 "P6 as built" | code, owner |
| BC7 | P7: single-core H7 port, everything on the M7 (part of F7); plan and packages BC7a..BC7i in ADR-0033, whose status line is current (BC7a, design and data, done; BC7b, schema S1 on the host, done 2026-11-21; BC7c, build plumbing, done 2026-11-24: `mcu-*` features, the `h7/` stub skeleton, family constants from the table, gate `h7` type-checks the Cube Orange firmware, F405 code unchanged, hotpath and size equal, DL66; BC7d, the H7 platform on the host, done 2026-11-24: clock 400 MHz and link layout from the table, USART v4 with DMAMUX, SPI v4, I2C v2, the H7 firmware links and fits, F405 ELF byte-identical; nothing run on the board; BC7e to BC7i, boot under the shipped bootloader, sensors, the hand-over state, the sensors and the board compass on the Cube, done 2026-11-26 and 2026-11-27, DL229, DL231, DL312). The bench board is a Cube Orange (STM32H743, one core): BC7c..BC7f target `mcu/stm32h743.toml` and `boards/cube-orange.toml` first (ADR-0033 note of 2026-11-21) | Its own work package; the F405 untouched | code, board |
| BC8 | P8: the M4 image (link and log on the M4, the M7 runs the control step): second build, `init_secondary`, MPU, HSEM doorbell; and what BC7d left for the H757: the direct-SMPS supply, `init_primary`, the M4 park stub, an `mcu-stm32h757` feature | On a Cube Orange+ (H757) bench: no such board on the bench today; `mcu/stm32h757.toml` and `boards/cube-orange-plus.toml` are kept valid for it | code, board |

A separate measured package after BC1, not part of it: a one-call read of
a latest value and its number for the control interrupt (one critical
section instead of two per input; it changes the hotpath).

## Phase G - Certification and business (plan Phase 3, owner-led)

| Id | Step | Who |
|---|---|---|
| G1 | CLA text under Turkish copyright law (the linking exception is not needed since ADR-0040) | owner |
| G2 | Trademark application | owner |
| G3 | First contact with the civil aviation authority on the certification test scope | owner |
| G4 | İHATTYS adapter once the protocol is published | code, owner |
| G5 | Ferrocene, requirements traceability, structural coverage | owner, code |
| G6 | Commercial licence programme (no lever since ADR-0040: the code is BSD-3-Clause) | owner |
| G7 | `logdec` licence decision: closed by ADR-0040 (everything is BSD-3-Clause) | owner |

## Open decisions

Raised, not decided. Each is looked at when its step comes up; none is
work yet.

| Id | Question | Where it bites | Raised |
|---|---|---|---|
| OD1 | **Vehicle class. Decided 2026-11-24 (DL71; ADR-0016 "Amendment (2026-11-24)"): yes, the board file lists its classes and the firmware is built for a set of classes.** As raised: should a board carry only what its vehicle class uses? Today one firmware serves every frame (ADR-0016) and F2 says "class by parameter, without reflashing". The other way, as PX4 does with the modules a board file lists: every parameter carries a class tag (common, multirotor, plane, rover), the class is chosen at build time, and the board file says which classes the board is for, so a plane board holds no multirotor code or parameters. Measured today: 95 parameters cost 2005 B of flash, so the parameters are cheap; the code behind them and the parameter list the user sees are the real cost. The tag is cheap to add early; the split waits for a second class and a size measurement. | F2, F3, F4; the parameter table and `paramgen`; the ground station's parameter pages | 2026-11-20, owner |
| OD2 | **Overflow checks in the firmware's release image.** `crates/firmware/Cargo.toml` builds its release profile with `overflow-checks = true` (as the root workspace does; OxiBoot has `false`), with `panic = "abort"`: an integer overflow anywhere on the board stops it. Nothing records why, or what it costs in flash and step time. Keep it (a defect stops the board loudly) or turn it off (wrapping arithmetic, the core's no-panic rule carrying the safety), decided and written down. | the firmware's release profile; `size` and `hotpath` baselines; the panic path in flight | 2026-12-07, review of PR 185 |
| OD3 | **`LoopOverrun` is raised nowhere.** The event exists in `core-types`, the log codec and the scenario names, but neither the core nor the firmware raises it; the firmware reports overruns as a count in its loop status text only. Raise it from the loop's own count, or remove it. | A log or a ground station that waits for the event never sees an overrun | Review of 2026-12-06, PR 185 |
| OD4 | **A step stamped far ahead.** DL440 re-anchors the clock after 20 regressed steps, but the step that carries the jumped stamp is accepted as it is and acts as a real stall of that length would: in `scenarios/regression/clock_jump_10s_rc_loss.toml` AltHold drops to Stabilize at that step. The estimator also drops samples stamped before its last one until real time passes the jump. A monotonic stamp in the platform would close both; a rule in the core cannot tell a jump from a stall (DL269). | A clock source that jumps once in flight | Review of 2026-12-06, PR 185 |

## Gaps found against the references (2026-11-21)

`docs/reference-comparison-2026-11-21.md` lists what PX4, ArduPilot,
Betaflight and INAV guard against that the work of 2026-11-21 does not.
What blocks which step:

| Before | Close |
|---|---|
| Any board is flashed with the two-slot store (E1, E1b) | closed in E1b (P1, P2, P5); on the board: the bench checks of ADR-0034 |
| The next Crazyflie hop (CF track) | H1 and H4 closed in HL2 (no tip-over in seven hops up to 65 % on 2026-11-21). HL3 (Land on the floor) is **not confirmed on the vehicle**: one 65 % hop still spent 10.1 s in Land, with the height estimate metres off (DL45). Before more code: the six-side accelerometer calibration, then a 65 % hop logged in full |
| Position flight leaves simulation (D4, D5) | closed in simulation: F2, F13 (D7c), F1, F3, F4, F5, H2, H3 (D7b, HL2). Not closed: a wrong heading is bounded, not corrected (D13, deferred by the owner); five seconds of dead reckoning on a real IMU is not measured |
| A board uses a DRV1 driver (E9, BC7) | D1, D2, D3 and that driver's own items |
| The terrain check is relied on for a mission (D8) | closed in OxiDeck (T1, T2); open: the core reporting its path constants and fence parameters |
| A log is used to explain an incident | L1 (L2 closed in OxiDeck) |
| A ground station is used over USB | closed on the board (USB receive fix, DL43): host writes over 64 bytes; still to see: an OxiDeck session over USB with a parameter write and a log download, then the diagnostic lines go |
| The H7 port's first flash (BC7c to BC7e) | the bench Cube is a Cube Orange, STM32H743 (DL42): the MCU and its supply confirmed from the bootloader's board id before anything is written |

## Order and dependencies

```
GEPRC bench (A, B; docs/bench/geprc-f405-hd.md) -> C (first flights) -> D (position flight) = Phase 1 gate
Cube Orange bench (BC7; docs/bench/cube-orange.md) -> ADR-0044 stages on the Cube
E (hardening) in parallel from B onward
D -> F (more vehicle classes, later) -> G (certification); G1-G3 can start any time
CF (Crazyflie) set aside
```

The next steps (2026-11-26), in order: on the GEPRC the first run of
`main` (GP3), the rotation (GP1) and OxiBoot's hand-over once PR 93 is
merged (GP2); on the Cube the first run since PR 95 (CO1) and the chip
rotations (CO2), then the barometer out of the step (CO3), the on-board
compass (CO4) and the heater (CO5). In code, before any flight: the
anti-windup fix with the `RATE_*_I` defaults decided from simulation
(DL291). Then the GEPRC's battery-dependent checks (A3 to A8, B1, B2,
B11, B12), the flight configuration (A11), and C1 with propellers once
Gate B is closed.
