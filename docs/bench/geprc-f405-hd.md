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
| GP1 | **Board rotation `cw180`.** The bare board flat, top up, arrow forward, `BRD_ROT` 0: read `ATTITUDE` and the accelerometer; roll right, nose up, clockwise. The table of ADR-0045 part 5 says whether the file keeps `cw180` or becomes `cw0_flip` or `cw180_flip`, and which `BRD_ROT` the frame then needs. | USB only | DL287, ADR-0045 part 5 |
| GP2 | **OxiBoot hand-over (PR 93, ADR-0042 OB4b).** **WRITES.** With the PR's OxiBoot: the firmware starts after a reboot and after a power cycle; the DFU wait runs out with no download and the firmware starts; the ROM loader stays up longer than 70 s (no watchdog started by OxiBoot); the firmware's own watchdog test. | PR 93 built; USB only | PR 93 text, ADR-0042 OB4b notes |
| GP3 | **First run of `main` after PR 95 to PR 101.** **WRITES.** Boot text, loop line (worst step against the 498 us of OB4), no overruns; the IMU loss handling of PR 99 is not provoked on the bench. | USB only | DL289 |
| GP4 | **OxiBoot first install without a power cycle.** The ROM loader's leave request after OxiBoot was written did not bring OxiBoot up; cause not established. | **WRITES**; a board to reinstall | OB4 notes, open 1; DL198 |
| GP5 | **Safety switches, RC loss, ground-station arming, Land, LEDs, switch setup** (roadmap A3 to A6, A9, A10). `RC_KILL_CH` and `RC_RTL_CH` are 0 today. | battery, **MOTOR** for A4 | roadmap Phase A |
| GP6 | **Motor test and `MOT_REV`** (roadmap A7) with every motor connected. | battery, **MOTOR** | roadmap A7 |
| GP7 | **VTX** band, channel, power, pit mode (roadmap A8). | battery | roadmap A8 |
| GP8 | **Battery** levels on a real discharge and `BAT_V_SCALE` set to 11.19 (it is 11.0); the board restarted once when the battery was plugged in with USB connected: repeat and note. | battery | roadmap B1, B2, "Where we are" |
| GP9 | **Bidirectional DShot** (`MOT_BIDIR` 1): every ESC answers, per-motor speed in `ESC_STATUS`. | battery, **MOTOR** | roadmap B11 |
| GP10 | **Rate loop props off** (status slot 17 at 0 Hz, a few deg/s). | battery, **MOTOR** | roadmap B12 |
| GP11 | **GNSS** (book testing step 11) and **compass** with its calibration (steps 12, 13); the compass needs `MAG_ROT` after GP1. | GNSS module; outdoors | roadmap D1 to D3 |
| GP12 | **Hover thrust save** survives a restart. | after a flight | roadmap B5 |
| GP13 | **OSD** draws over the camera. | camera, battery | roadmap E21 |
| GP14 | **Flight configuration** (`BENCH_PROFILE` 0, calibrations saved). Last before Phase C. | owner's word | roadmap A11 |

## Done

| Id | Check | Seen |
|---|---|---|
| - | OxiBoot install, update, parameters kept (OB4 items 1 to 6) | 2026-11-26, `main` 190f492 (ADR-0042 OB4 notes) |
| - | IMU axes after the rotation rename (roadmap A2) | 2026-11-26: right tilt roll +36 deg, nose up pitch +35 deg, clockwise yaw rate positive |
| - | Battery voltage against a meter (roadmap B1) | 2026-11-18: 22.26 V against 22.65 V |
| - | RC link, cell count | 2026-11-26: 16 channels at 100 %, 6S at 21.92 V |
