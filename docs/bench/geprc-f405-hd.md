<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Bench: GEPRC GEP-F405-HD v1

Board file `boards/geprc-f405-hd.toml` (STM32F405, ICM-42688-P, DPS310,
CRSF, DShot, MAX7456). The first target of the roadmap (DL296). What has
run is in [`../hardware-status.md`](../hardware-status.md); this page is
the list of checks still open, with ids that a pull request and a bench
run cite.

Every check: propellers off. **WRITES** marks a check that writes flash,
**MOTOR** one that spins a motor; each needs the owner's word at the
bench. A check is recorded by its id, the commit, the date and what was
seen; the cells of the status page change with it.

The generic sequence of a bench run (boot, timing, sensors, RC, motors,
storage, USB replug, watchdog, ESC identification, yaw oscillation,
battery, GNSS, compass and its calibration) is the book's
[On the board](../book/src/contributing/testing.md#on-the-board).

## Open

| Id | Check | Precondition | Source |
|---|---|---|---|
| GP1b | **`BRD_ROT` for the owner's frame.** GP1 kept `cw180` for the bare board; in the frame the board sits upside down, so before it flies there `BRD_ROT` is set for that mounting and the three signs are read again in the frame. | board in its frame, USB only | GP1 (Done), ADR-0045 part 5 |
| GP2b | **Firmware watchdog under the PR 93 OxiBoot** (ADR-0042 OB4b step 4): a stuck loop trips the firmware's own watchdog and the boot text says `reset: watchdog`. Needs a bench command that stalls the loop. | USB only | GP2 (Done) |
| GP4 | **OxiBoot first install without a power cycle.** The ROM loader's leave request after OxiBoot was written did not bring OxiBoot up; cause not established. | **WRITES**; a board to reinstall | OB4 notes, open 1; DL198 |
| GP5 | **Safety switches, RC loss, ground-station arming, Land, LEDs, switch setup** (roadmap A3 to A6, A9, A10). The kill switch is on channel 8 (`RC_KILL_CH` 8, saved; the owner saw it cut the motors on 2026-11-29); `RC_RTL_CH` is 0. Still to see: the kill and return bands (`RC_KILL_LO`/`HI`, `RC_RTL_LO`/`HI`, DL357) with the transmitter. | battery, **MOTOR** for A4 | roadmap Phase A |
| GP7 | **VTX** band, channel, power, pit mode (roadmap A8). | battery | roadmap A8 |
| GP8 | **Battery** levels on a real discharge and `BAT_V_SCALE` set to 11.19 (it is 11.0); the board restarted once when the battery was plugged in with USB connected: repeat and note. | battery | roadmap B1, B2, "Where we are" |
| GP9 | **Bidirectional DShot** (`MOT_BIDIR` 1): every ESC answers, per-motor speed in `ESC_STATUS`. | battery, **MOTOR** | roadmap B11 |
| GP10 | **Rate loop props off** (status slot 17 at 0 Hz, a few deg/s). | battery, **MOTOR** | roadmap B12 |
| GP11 | **GNSS** (book testing step 11) and **compass** with its calibration (steps 12, 13); the GEPRC has no compass of its own: the compass is the GNSS module's (`[sensor.mag0]`, probed from the `mag-small` set), so `MAG_ROT` is set to the module's mounting in the vehicle (ADR-0045; it does not depend on `BRD_ROT`, GP1b). | GNSS module; outdoors | roadmap D1 to D3 |
| GP12 | **Hover thrust save** survives a restart. | after a flight | roadmap B5 |
| GP13 | **OSD** draws over the camera. | camera, battery | roadmap E21 |
| GP17 | **Airmode and launch control** (PR 125, merged without a bench run on the owner's word): (a) with `AIRMODE` 2, `LAUNCH_CTL` 1, armed at the bottom of the stick, centred sticks keep every motor at idle; (b) a roll, pitch or yaw stick spins the motors that answer it, and centring it brings them back to idle with no integrator build-up; (c) `LAUNCH_CTL` 0: the motors stay at idle whatever the sticks do; (d) 8 s at the bottom of the stick latches landed (without a vertical estimate) and clears the integrator. The saved `ALLOC_AIRMODE` 0 is dropped on load and `AIRMODE` starts at its default 2. | battery, propellers off, **MOTOR** | DL351 |
| GP19 | **Crash guards** (DL355, merged after a USB-only boot): (a) runaway guard: armed props off, full sticks and throttle up, it never trips (the bench does not rotate); (b) with `CRASH_GND` 2, the board turned upside down on the bench, throttle at the bottom, disarms after 1 s with `UpsideDown`; (c) with `CRASH_GND` 1, armed and left at idle, disarms after 10 s with `NoTakeoff`; (d) each event's STATUSTEXT reaches OxiDeck. | battery, propellers off, **MOTOR** | DL355 |
| GP14 | **Flight configuration** (`BENCH_PROFILE` 0, calibrations saved). Last before Phase C. | owner's word | roadmap A11 |

## Done

| Id | Check | Seen |
|---|---|---|
| GP21 | Branch `claude/switch-ranges` (3ed9aa4: kill and return switch bands), USB only, loaded through OxiBoot (exit 74 as expected): `Oxipilot ready, reset: software`, loop worst step 447 us, 0 overruns, 0 IMU errors; `RC_KILL_LO` 1700, `RC_KILL_HI` 2100, `RC_RTL_LO` 1700 read back over MAVLink (defaults). `RC_KILL_CH` read 0: the kill channel the owner set earlier in the day was not saved. The bands with a transmitter are open (battery) | 2026-11-29 |
| GP20 | Branch `claude/small-fixes` (c523c49: one `DO_SET_MODE` decoder, explicit match arms in the safety logic), USB only, loaded through OxiBoot (exit 74 as expected): `Oxipilot ready, reset: software`, loop worst step 441 us, 0 overruns, 0 IMU errors; `prearm: no RC` (receiver unpowered). A refused mode number from a ground station was not sent on the board (host- and SITL-tested) | 2026-11-29 |
| GP19a | Branch `claude/crash-guards-add416` (ee51dfb, crash guards, `CRASH_AIR` and `CRASH_GND` at their default 0), USB only, no battery, loaded through OxiBoot (exit 74 as expected): `Oxipilot ready, reset: software`, loop worst step 442 us, 0 overruns, 0 IMU errors, `baro dps310 100452 Pa`; `prearm: no RC`. The guards' bench behaviour is GP19 (open) | 2026-11-29 |
| GP18 | Branch `claude/split-big-files` (9e80c20, the split of `core-autopilot` `lib.rs` and `firmware` `main.rs`, no behaviour change), USB only, no battery, loaded through OxiBoot (`dfu-util -a firmware`, exit 74 as expected): `Oxipilot ready, reset: software`, loop worst step 446 us, 0 overruns, 0 IMU errors, `baro dps310 100461 Pa`; `prearm: no RC` (receiver unpowered without the battery) | 2026-11-29 |
| GP6 | Motor test per output (ADR-0015), USB link with battery (22.3 V), propellers off, 8 % for 3 s, one owner yes per motor: every output ACCEPTED and spun. Seen by the owner: output 1 rear left counter-clockwise, 2 front left clockwise, 3 rear right clockwise, 4 front right counter-clockwise (in the ESC's printed M1..M4 order). That is the standard Betaflight layout mirrored, with every direction reversed: the stack seen from below or mounted reversed. Owner: the board file keeps the common layout, not this unit's. Read back afterwards through OxiDeck's Actuators page: this vehicle already had `OUT1_FUNC`..`OUT4_FUNC` = 2, 3, 4, 1 (set in an earlier session), which is exactly the order seen, so its mapping is right for its own wiring; the owner kept those values (DL344). `MOT_REV` 0: every direction matches its position. `ALLOC_AIRMODE` set from 1 to 0 afterwards (idle raised on the ground after stick moves), read back 0 after the reboot (DL345); idle test with the battery to repeat. Arming with this mapping not seen | 2026-11-28 |
| GP16 | ADR-0048 AO2 output stage, branch `feat/ao1-ao2-outputs` (40890c4), board image and firmware through OxiBoot: `MAV_CMD_REQUEST_MESSAGE` 397 answered ACCEPTED and `COMPONENT_METADATA` uri `general.json`, CRC 0x0406a5a3 (the build's); `motors 4`, DShot frames running, `SERVO_OUTPUT_RAW` 1000 on every output, 0 overruns, worst step 451 us. Motor test per output not run (needs battery, GP6) | 2026-11-27 |
| DM2 | Branch `feat/dm2-board-driver-sets` (03026f7), board image and firmware through OxiBoot: the barometer probe (dps310, then bmp280, 0x76 then 0x77) found the DPS310: `baro dps310 99889 Pa`, err 0; loop 1 kHz, 0 overruns, worst 433 us. The BMP280 path is host-tested only | 2026-11-27 |
| GP15 | DPS310 temperature: the barometer reads about 22 C below the IMU while the pressure is right. The driver does what the datasheet says (host test `coefficient_source_0x2e_selects_the_internal_sensor_and_compensates`); `COEF_SRCE` reads 0x2E, so the chip uses its internal sensor, which reads low on this unit. Closed by the owner: the test stays, no override | 2026-11-27 |
| GP2 | OxiBoot hand-over (PR 93, ADR-0042 OB4b), installed through the ROM loader, `main`'s firmware in slot A: the ROM loader stayed up 73 s with no reset; a reboot came back in about 6 s through the DFU wait (`reset: software`); a USB replug came back by itself (`reset: power-on`). `STAY` (param 1 = 3) has no timeout by design. The firmware watchdog step is GP2b | 2026-11-27 |
| GP3 | First run of `main` (ec14aeb, after PR 95 to PR 110) loaded through OxiBoot (`dfu-util -a firmware`, exit 74 as expected): `firmware crc ok; L1 slot A`, params from flash, loop 1 kHz, 0 overruns, 0 IMU errors, worst step 497 to 502 us (OB4: 498 us), `step max us baro 496 plain 502`, DShot frames out (ESCs unpowered). The IMU loss handling of PR 99 was not provoked | 2026-11-27 |
| GP1 | Board rotation: the bare board flat, top up, arrow forward, `BRD_ROT` 0: roll right read roll +87 deg (rate +117 deg/s), nose up pitch +78 deg (rate +153 deg/s), a clockwise turn from above yaw rate up to +219 deg/s with yaw increasing. `cw180` is the chip's placement; the file keeps it. The frame's upside-down mounting is GP1b | 2026-11-27 |
| - | OxiBoot install, update, parameters kept (OB4 items 1 to 6) | 2026-11-26, `main` 190f492 (ADR-0042 OB4 notes) |
| - | IMU axes after the rotation rename (roadmap A2) | 2026-11-26: right tilt roll +36 deg, nose up pitch +35 deg, clockwise yaw rate positive |
| - | Battery voltage against a meter (roadmap B1) | 2026-11-18: 22.26 V against 22.65 V |
| - | RC link, cell count | 2026-11-26: 16 channels at 100 %, 6S at 21.92 V |
