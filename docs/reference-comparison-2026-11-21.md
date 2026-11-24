<!-- SPDX-License-Identifier: BSD-3-Clause -->
# What the other flight controllers guard against that we do not (2026-11-21)

A review of the work merged on 2026-11-21 (hop landing HL1, common drivers
DRV1, the two-slot parameter store E1, position flight D5-D7, and OxiDeck's
terrain elevation and log viewer) against PX4, ArduPilot, Betaflight and
INAV. Their sources were read for behaviour and design only; the reads are
in the reading log (`docs/temiz-oda-politikasi.md`). Ground-station
statements marked *(memory)* were not read from a page.

**Result: the work is not without gaps.** Nothing found is a regression
against main before today, but several items are things the references
foresaw and we did not. None is fixed by this document; each has an id so a
work package can name it. Severity: **A** could lose a vehicle or its
parameters, **B** degrades or misleads, **C** cosmetic.

Where our design is ahead: the parameter store survives a power cut at any
point (Betaflight and INAV erase their one sector and then write it;
ArduPilot's flash storage has no checksum), and the fence's speed limiter
prevents a breach instead of predicting one.

## Parameter store (E1, ADR-0034)

The on-flash format has not been written by any board yet; P1, P2 and P5
change it and are cheapest to fix before a board is flashed.

| Id | Sev | Gap | What the references do | Direction |
|---|---|---|---|---|
| P1 | A | The trailer sits at an offset that is a build constant (`MAX_LEN + OSD_MAX_LEN`) and the slot does not record its layout. A firmware that raises the capacity sees no valid slot, reads slot 0 as an old store (possibly the older table), loses the OSD record, and its next Save erases the newest table. | Betaflight checks each group's size and version and reports a mismatch; ArduPilot keeps its backup away from storage that may change size. | Trailer at a fixed place from the sector's end; capacity and record offsets written in it. |
| P2 | A | Downgrade, Save under the old firmware, upgrade: slot 1's trailer wins over the newer old-format store in sector 10; the changes vanish silently and the next Save erases them. | PX4 treats a legacy record as the newest state, since only old firmware writes one. | The trailer records the CRC of the old store it replaced; a different old store at boot is newer. |
| P3 | B | Every value is stored, defaults included, so after one Save (or one automatic hover-thrust save) a corrected default in a later firmware never takes effect. | ArduPilot and PX4 do not store a value equal to its default; Betaflight and INAV reset on a version change. | Store only values that differ from the default. |
| P4 | B | A renamed, retyped or narrowed parameter silently returns to its default; the boot ignores the skipped count. No rename table. | ArduPilot converts old parameters by key with scaling; PX4 translates on import and warns. | Report the skipped count at boot; a rename table when the first rename happens. |
| P5 | B | The buffer that carries a Save across the reset has no checksum, and `save` commits without checking the record. Garbage there gets a valid trailer, becomes the newest slot, fails as a record ("defaults", arming refused), and the next Save erases the good slot. | Betaflight and INAV re-validate the content after writing; PX4 verifies its own parse. | Validate the record before the erase; `select` falls back when the chosen slot's record does not decode. |
| P6 | B | No factory reset (only `PREFLIGHT_STORAGE` param1 1); the way back to defaults is a chip erase, which also removes the board image. | ArduPilot erases all parameters on param1 2. | Handle the reset request while disarmed. |
| P7 | B | One attempt per flash operation; a transient error is "SAVE FAILED" and arming refused. | Three to five attempts everywhere. | Retry the save into the same target slot. |
| P8 | C | A store that is neither erased nor readable is reported as "nothing stored" and arming is allowed. | PX4 and Betaflight tell empty from corrupt. | A separate boot outcome. |
| P9 | A (latent) | Not portable to H7 or G4 internal flash: four programs into one 256-bit flash word, and reading a torn word is a bus fault. Not reachable today (the H7 keeps parameters in FRAM, ADR-0033). | ArduPilot writes whole rows and scans for ECC errors in the bootloader. | Stated in ADR-0034 as a limit of the F4 implementation. |
| P10 | C | The F4 data-cache errata is avoided only by boot order. | ArduPilot turns the cache off around flash operations. | An explicit check before the commit. |
| P11 | C | Saving an unchanged table still erases and restarts. | Betaflight compares a hash first. | Compare before saving. |

Accepted differences: Save refused while armed; no autosave of a changed
parameter; one backup generation; no wear counter.

Status (work package E1b, ADR-0034 revised, before any board wrote the
two-slot format):

- **P1: closed.** The trailer is the last 48 bytes of the erase unit
  (length from the MCU table) and records format version 2, payload
  length, the offset and room of the core and OSD records and its own
  length; readers take the record places from it. A slot of an unknown
  version is reported ("newer format in flash", arming refused) and only
  the operator's Save erases it. Tests:
  `a_store_written_with_one_capacity_is_read_by_a_build_with_another`,
  `the_trailer_is_found_at_the_end_of_any_slot_length`,
  `a_newer_format_is_reported_and_kept_unless_the_save_is_deliberate`.
- **P2: closed.** Each slot records slot 0's fingerprint (FNV-1a of the
  old layout's 2560 B; a CRC-32 cannot tell records apart that end in
  their own CRC-32); an old-format store in slot 0 that differs from the
  newest slot's record, with no open mark, is the newest state. The open
  mark, programmed first, tells a cut save of ours in slot 0 from older
  firmware's store. Left: older firmware saving exactly the bytes slot 0
  held when the newest slot was written is not told apart. Tests:
  `a_save_under_older_firmware_wins_after_the_upgrade_in_every_arrangement`,
  `a_cut_save_under_older_firmware_gives_a_whole_core_table`,
  `a_torn_erase_of_slot_0_that_keeps_its_records_does_not_win`.
- **P5: closed.** The carry-over buffer (`store::Carry`) has a CRC;
  `save` checks the records before the erase; `select` falls back when
  the chosen slot's core record does not decode and reports it
  ("newest slot unreadable, older loaded"). Tests:
  `a_garbage_carry_buffer_is_refused_and_erases_nothing`,
  `a_save_with_a_broken_record_erases_nothing`,
  `a_slot_with_a_valid_trailer_and_a_broken_record_falls_back`.
- **P4: half closed.** The boot reports the skipped count
  (`params: N stored values not applied`, every other turn of the
  parameter status slot). No rename table yet.
- P3, P6, P7, P8, P10, P11: open. P9: stated in ADR-0034 as a limit of
  the F4 implementation.

## Position flight and the geofence (D5-D7, ADR-0035)

| Id | Sev | Gap | What the references do | Direction |
|---|---|---|---|---|
| F1 | A | Arming is allowed with no home or position; the fence is then off for the whole flight, the ceiling included, with no warning. A position that arrives in the air never becomes home. | PX4 and ArduPilot refuse to arm ("Fence requires position"); ArduPilot's altitude fence works without a horizontal position. | Refuse arming when a fence is configured and there is no position; evaluate the ceiling from the height above the arming point alone. |
| F2 | A | The fence action is raised once and never re-evaluated: no escalation if the vehicle keeps going outward, no progress check in Return, no heading check against GNSS velocity. A disturbed compass or too much wind makes a forced Return fly away. | ArduPilot sets a backup fence 20 m further and lands beyond 100 m; INAV and Betaflight check progress toward home; PX4 and ArduPilot reset yaw from GNSS velocity. | A backup fence that forces the landing; a progress check in Return. |
| F3 | A | An estimator position or heading reset is not carried into the setpoints: the vehicle flies at up to 3 m/s to a point offset by the jump, or yaws by the heading change. | PX4 adds the reset delta to the position and yaw setpoints. | The estimator reports the delta; the autopilot shifts its setpoints. |
| F4 | A | Losing the position while outside clears the breach memory: either every mode change stays refused until disarm, or the action restarts again and again as the fix flickers. | PX4 and ArduPilot keep the last result while the position is invalid. | Keep the verdict while it is unknown. |
| F5 | A | During a forced action the pilot has no input at all, not even a stick nudge; a forced Return toward an obstacle or a forced landing onto a road can only be stopped by cutting the motors. ADR-0035 did not consider the nudge. | ArduPilot's equivalent option still allows repositioning by stick in Land and in Return's descent; PX4 allows a takeover; INAV bounds its avoidance by a timeout. | A nudge limited to inward and sideways (the limiter already knows the direction); ADR-0035 amended. |
| F6 | B | A Return that cannot complete has no way out: the climb has no timeout, arrival needs 1 m and 0.5 m/s, and a critical battery does not turn a stuck Return into Land. | Betaflight accepts the reached height after a failed climb. | Timeouts that end in Land. |
| F7 | B | No battery-aware Return and no wind limit. | PX4 estimates the time to return and has a wind limit. | With the hover and wind estimates; roadmap. |
| F8 | B | No GNSS quality check before arming: home can come from a poor fix; satellites and drift at rest are unused. | PX4 checks fix type, satellites, accuracy and drift at rest; INAV a maximum accuracy. | An arming check on accuracy and drift. |
| F9 | B | One landing speed (0.7 m/s) from any height: about three minutes from the default ceiling. | ArduPilot descends fast above a low altitude, then slow. | Two-stage descent. |
| F10 | C | The land detector does not look at horizontal motion or rotation (sliding on a slope, hanging on an obstacle). | PX4 and ArduPilot require both. | With H1 below. |
| F11 | C | Home is kept between flights; carrying the vehicle further than the radius refuses arming. | - | Clear home on disarm. |
| F12 | C | The fence configuration is not validated; matters when D12 makes it parameters. | ArduPilot rejects a radius under the margin. | With D12. |
| F13 | A | Found while closing F3: the position-valid flag drops one second after the gate starts refusing GNSS, four seconds before the estimator resets to it; PositionHold has fallen back to AltHold by then and the vehicle drifts with the wind (83 m in 30 s at 3.4 m/s in a probe run), with nobody on the sticks in a Return or a mission. | PX4 stays valid on dead reckoning from the fused velocity until the reset. | An estimator package of its own: how long a position may be held on dead reckoning, and the scenarios that bound it. |

Accepted differences: the fence action is not overridable by a mode change
(ArduPilot offers the same as an option); Return always climbs to the
return altitude; heading held in Return; no rally points; the fence uses
the fused estimate only.

**Status (D7b, 2026-11-21; ADR-0035 amendment; SITL only, not flown):**

- **F1 closed, differently from the direction above** (owner: a pilot
  with no computer must be able to arm). Arming without a position is
  allowed in the modes that need none and says so (`no position:
  horizontal fence and Return off`, and `no position` on the OSD); the
  ceiling works from the arming point; a position in the air sets home
  there (`home set in the air, not the take-off point`); `ARM_POS_REQ` 1
  refuses as PX4 (Return action) and ArduPilot do. Read in the sources:
  PX4 refuses only with a Return action and otherwise allows with a
  warning (`COM_ARM_WO_GPS` 1); INAV refuses with navigation modes unless
  the yaw stick bypasses it.
- **F3 closed.** The estimator reports the delta of a position and a
  heading reset; the held points, hold heights and the yaw setpoint move
  with it, home and waypoints do not. In PositionHold our estimator drops
  the position before it resets it, so PositionHold has fallen back to
  AltHold by then (finding in the D7b notes).
- **F4 closed.** A breached zone stays breached while it cannot be
  evaluated; restore when it is inside again.
- **F5 closed.** A stick nudge sideways and inward during the forced
  landing and Return's climb, sideways only in a forced Return's cruise,
  in every Return's descent; it yields to a suspected touchdown; mode
  changes stay refused.
- F2 open (not nearly free after F4: see the D7b notes).

**Status (D7c, 2026-11-21; ADR-0035 amendment D7c, ADR-0037; SITL only,
not flown):**

- **F13 closed (ADR-0037), as PX4's EKF2.** The horizontal position and
  velocity stay valid while a GNSS position or horizontal velocity fused
  within 5 s (`EKF2_NOAID_TOUT`): a refused position flies on its fused
  velocity, a silent receiver leaves 5 s on the IMU; a receiver whose
  position and velocity are both refused ends it after 1 s (ArduPilot's
  EKF failsafe, PX4's yaw-reset delay); the uncertainty under 3 m to
  become valid, 7.5 m to stay (PX4's 2.5); the reset to GNSS 7 s after the
  last position fused (`reset_timeout_max`). Fallbacks unchanged (PX4's).
  A 15 m jump of 2, 6 or 20 s in a 3.4 m/s wind: PositionHold drifts 0.60,
  0.60, 1.88 m (130 m before), Return lands 0.75, 0.74, 1.41 m from home
  (27 m before), a mission goes on (it was abandoned). A permanent loss
  buys 5 s, not a position (PositionHold about the same, Return 31 m
  instead of 50 m). Read in the sources: PX4 `ekf_helper.cpp`,
  `gps_control.cpp`, `estimatorCheck.cpp`, `failsafe/framework.cpp`;
  ArduPilot `AP_NavEKF3_Control.cpp`, `AP_NavEKF3_PosVelFusion.cpp`,
  `ekf_check.cpp`; INAV `navigation_pos_estimator.c`.
- **F2 closed (ADR-0035 amendment D7c), what the references have in
  common.** ArduPilot's backup fence 20 m beyond the breach: crossing it
  turns a forced action into the forced landing, the next one 20 m further
  into its level descent; never a motor cut. A breach during a landing no
  longer starts Return (PX4). Betaflight's progress check in every Return:
  10 s of no climb or 20 s of no approach to home (counted up and down
  once a second) ends it in a landing where it is. A compass turned 180
  degrees during a forced Return: 119 m from home at most instead of 207
  (six seeds: 92 to 119 against 164 to 207 m; at 90 degrees 62 to 244
  against 81 to 264 m, one seed of six worse); a wind beyond the vehicle:
  lands 84 m out (before: still in Return 217 m out). The heading against
  the GNSS velocity (PX4's and ArduPilot's EKF-GSF yaw reset) is a second
  estimator: open, not started (ADR-0037).
- **F6 mostly closed** by the progress check: a stuck climb and a cruise
  that cannot arrive (the 1 m / 0.5 m/s arrival included) land after 10 s
  or 20 s. Remains: a critical battery during a progressing Return lets it
  go on (as PX4 and ArduPilot), and a failed climb lands rather than going
  home lower (Betaflight).

## Landing and ground handling (HL1)

| Id | Sev | Gap | What the references do | Direction |
|---|---|---|---|---|
| H1 | A | While a touchdown is suspected the horizontal controller keeps full tilt authority and its integrators; only the collective is ramped. This fits the three tip-overs of 2026-11-21 better than anything found so far. | PX4 empties the setpoint and resets the integrators at ground contact and limits the tilt until take-off is complete; ArduPilot resets the horizontal targets "to prevent tipping over". | Level setpoint and cleared horizontal integrators from the touchdown suspicion on. |
| H2 | B | Accelerometer clipping is neither flagged nor handled; a hard touchdown above the sensor's range gives a false vertical speed, which can un-land the vehicle and bring thrust back on the floor. | PX4 flags clipping per axis and distrusts the accelerometer; ArduPilot logs it and has a vibration failsafe. | An `accel_clipped` flag next to `gyro_clipped`; the estimator and the land detector use it. |
| H3 | B | The ground-effect expectation covers the hop, a commanded take-off and landing descents only; a stick take-off or stick landing in AltHold or PositionHold is not covered. | ArduPilot expects take-off whenever landed, in any mode. | Set it whenever armed and landed, and in a slow descent near the take-off height. |
| H4 | A | Land without a vertical estimate holds 0.9 of hover thrust forever ("the operator disarms"); in a link-loss failsafe nobody can. | ArduPilot's land detector does not need the height estimate; PX4 falls back to a timed minimum thrust. | The hop's slow ramp for every landing without a vertical estimate. |
| H5 | B | The crash check is tilt above 60 degrees only; a vehicle propped at 20 to 55 degrees with the motors fighting is not caught. | ArduPilot: attitude error above 30 degrees for 2 s while not moving. | An attitude-error check. |
| H6 | B | No runaway take-off prevention for a wrong motor order or direction. | Betaflight disarms on a large correction with rotation before take-off. | With the first-flight checks. |
| H7 | C | No thrust-loss check. | ArduPilot: level, full throttle and descending. | Later. |

**Status (HL2, ADR-0036, branch `fix/landing-ground-handling`; on the
host, not on the vehicle):**
- **H1 closed in code.** From the touchdown suspicion on (the 0.3 s
  confirm passed) in every landing with an automatic throttle: level
  target, horizontal integrators cleared and the position target on the
  vehicle, rate integrator frozen, airmode off; 12 degrees of tilt in the
  last metre of a landing descent and through a commanded take-off's
  ramp; a suspicion that was not one resumes from where the vehicle is.
  F10 decided there: no horizontal-speed or rotation gate (it would keep
  the lean and the torque on when the feet are held); a rotation check is
  left to H5. Whether it prevents the Crazyflie's tip-over is not shown:
  the hop's Land without a position was level already.
- **H4 closed.** Every landing without a vertical estimate (the link-loss
  failsafe included) is the blind descent: a sink thrust holding
  `FS_DESCENT_VEL` on the dead-reckoned vertical speed within 2 sigma of
  the hover estimate, the floor found by a thrust probe the accelerometer
  answers (1 g on the floor, less in the air), a time bound from the last
  height; it ends by itself and is softer than before (SITL nano from
  2.5 m 2.5 -> 0.63 m/s, from 10 m 4.3 -> 0.54 m/s; the first version's
  slow ramp to idle, 4.1 and 9.4 m/s, was not accepted).
- **H3 closed.** Ground effect is expected whenever armed and landed, and
  in a slow stick landing near the ground in AltHold and PositionHold.
- **H2 closed.** `ImuSample::accel_clipped` from the drivers; the
  estimator trusts such a sample less (PX4's 4.9 m/s^2) and does not take
  it as still; the land detector does not act on the vertical speed for
  0.3 s after a clip. Log schema 26 (it also fixes `gyro_clipped`, which
  the board's block-mode log did not carry). L6's accelerometer half is
  closed with it; sensor error counts remain.

## Drivers written from datasheets (DRV1)

None of these drivers has run on hardware; only the MS5611 is in the F405
image. The gaps below are to be closed before a board uses the driver.

| Id | Sev | Gap | What the references do |
|---|---|---|---|
| D1 | A | No periodic register check and no re-initialisation: an IMU that browns out comes back at its reset range (an 8x scale error) or asleep, with no recovery. This also holds for the verified drivers. | PX4 checks a register every 100 ms and resets the chip; ArduPilot has checked registers. |
| D2 | A | No stuck-value or floating-bus detection: all-ones reads as valid near-zero motion; the MS5611 accepts 0xFFFFFF and the estimator takes its reference from the first sample. | Betaflight, ArduPilot and PX4 reject these and stale repeats. |
| D3 | A (latent) | SPI clock limits are not enforced: one fixed 10.5 MHz; the MPU-6000 allows 1 MHz for register writes, the ICM-20948 and ICM-20649 7 MHz. | Separate configuration and data speeds per chip. Must come from the driver manifest, not the code. |
| D4 | B | ICM-20602: the I2C interface is probably never disabled (the MPU-6000's bit is written, which this chip does not have). | PX4 writes the chip's own register right after reset. |
| D5 | B | ICM-20602 quirks not handled (an undocumented register write, an offset register that changes in flight). | ArduPilot handles them. |
| D6 | B | MPU-6000 product id not read (two revisions have half the accelerometer sensitivity). | ArduPilot and Betaflight read it. |
| D7 | B | An MS5607 passes the PROM check and gets MS5611 compensation (pressure about half); no pressure range check. | ArduPilot offers a setting. |
| D8 | C | AK09916 identity byte and overrun flag not checked. | - |

Covered: the MS5611 PROM CRC agrees with ArduPilot's on 20,000 random PROMs;
reset delays; bank handling; overflow flags of the compasses.

## Terrain elevation in OxiDeck

| Id | Sev | Gap | Direction |
|---|---|---|---|
| T1 | A | The clearance check draws a straight line between waypoints, but the core takes the new height at once, climbs or descends at up to 1 m/s and flies horizontally independently: a descending leg is low early, a steep climbing leg arrives before it has climbed. The check can pass a leg the vehicle flies lower than drawn. | Model the core's real path in the check, or make the core fly the line (ArduPilot's terrain look-ahead takes the climb ratio). Until then the check must say so. |
| T2 | B | No model-error term; the errors of the two points add with distance and barometer drift is not counted. `docs/map.md` says the difference is "better", which holds only near home. | A stated model margin added to the user's clearance; correct the text. |
| T3 | C | Bilinear interpolation smooths ridges; the highest of the four pixels is the conservative choice for a clearance check. | - |
| T4 | C | The docs call the model bare earth; SRTM partly returns from canopy and buildings *(memory)*. | Correct the text. |

**Status (oxideck PR 26, 2026-11-21; seen in a browser, not in the app
window):** T1 closed: the check and the profile use the path the core
flies, modelled from the core's rates, the lower of two runs per leg. T2
closed as three levels: below the clearance is a failure, inside the
model's stated error is a caution, not a failure. T3 and T4 closed. Open:
the model uses today's core constants and the default fence ceiling until
the core reports them over MAVLink.

## Flight log and its viewer

| Id | Sev | Gap | What the references do |
|---|---|---|---|
| L1 | A | The log header has no firmware version, build hash, board name or sensor identities; a replay must run the same core and cannot know which. | ULog and DataFlash carry version and board. |
| L2 | A | A second header in one file (a capture across a reset) is ignored by the viewer: times restart and are merged, the reset cause is dropped. An in-flight reset, the key incident, is hidden. | - |
| L3 | B | Time gaps are not shown; charts join across skipped or damaged frames. | ULog has a dropout record; Flight Review a sampling-regularity plot. |
| L4 | B | The format is not self-describing: every schema change breaks the viewer (refused, not misread). | ULog and DataFlash describe their own records. |
| L5 | B | The viewer drops logged inputs: accelerometer, barometer, compass, GNSS quality, estimator validity, position. Raw barometer against the estimate is exactly the HL1 diagnosis. | Flight Review shows them. |
| L6 | B | The firmware does not log accelerometer clipping or sensor error counts. | ArduPilot logs both. |
| L7 | C | No UTC anchor. | ULog has one. |

**Status (oxideck PR 26 and PR 27, 2026-11-21):** L2 closed: a second
header starts a segment with its own reset cause and parameters, the
reset is an event and a gap. L3 closed: damaged frames, lost-frame notes
and time gaps are drawn as bands and lines do not join across them. The
viewer reads schema 26 (which also carries `accel_clipped`, part of L6).
Open: L1, L4, L5, the sensor error counts of L6, L7.

## What follows

Closed on the same day, on the host and in simulation only (nothing was
flashed or flown): P1, P2, P5 and half of P4 (E1b, PR 48); F1, F3, F4, F5
(D7b, PR 49); H1, H2, H3, H4 (HL2, PR 50); T1 to T4, L2, L3 (oxideck PR
26, 27). F13 was found while closing F3.

Closed afterwards in D7c (host and SITL only): F2, F13 and most of F6
(ADR-0035 amendment D7c, ADR-0037).

Found on the bench the same day and closed: a Land on the floor that
took 11.7 s after a 65 % hop (HL3, PR 55: an IMU ground cue and thrust
probe in every automatic landing; in simulation only, the hop is to be
repeated), and a USB receive stall on host writes over 64 bytes (PR 54,
checked on the Crazyflie). Neither was in this review: the references'
land detectors (ArduPilot's reads no EKF height) would have pointed at
the first.

Still open, most serious first: the heading against the GNSS velocity
(left open by F2 and ADR-0037: a disturbed compass in flight is bounded,
not corrected; roadmap D13, deferred by the owner); D1, D2 and D3 before a board uses a DRV1 driver;
L1 (no firmware version or board identity in the log header); then P3,
P4's rename table, P6, P7, F6 to F9, H5, H6, T's open note, L4, L5; the
rest are cosmetic. The roadmap says which open item blocks which step.
