<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Decision log

Decisions taken while the work runs. Only an architectural change gets
its own ADR (`docs/adr/`); any other decision is one row here and nothing
more (DL300). This log records what was decided, by whom, and
where the reasoning is written, so that nothing decided in a working
session lives only in that session.

This file is the index. The rows themselves are in `docs/decisions/`, one
file per hundred ids (DL294):
[`dl-000-099.md`](decisions/dl-000-099.md),
[`dl-100-199.md`](decisions/dl-100-199.md),
[`dl-200-299.md`](decisions/dl-200-299.md),
[`dl-300-399.md`](decisions/dl-300-399.md),
[`dl-400-499.md`](decisions/dl-400-499.md),
[`dl-500-599.md`](decisions/dl-500-599.md). To read one row, search its id
in that folder: `grep -h "^| DL155 " docs/decisions/*.md`.

**Who decides.** Until 2026-11-21 every design question and every merge was
the owner's. On 2026-11-21 the owner delegated the decisions of the running
work packages (position flight in simulation, the power-safe parameter
store, the OxiDeck log viewer, terrain elevation in OxiDeck) to the
assistant doing the work, on the condition that each decision and the
resulting structure is written down here and in the documents it touches.
Not delegated: anything on hardware (flashing, arming, motor commands) and
new work packages.

**How an entry is written.** One row per decision: what was chosen, the
alternative that was not, the reason in a sentence, and where the full text
is (ADR, book page, PR). A decision that is later changed gets a new row
that names the one it replaces; rows are not edited away.

**Rules for the files (DL294).**

1. Ids never change. A row goes into the file of its hundred, in id order,
   and gets one line in the index below (id, date, who, and the
   decision: up to DL310 the start of the row, from DL311 a short summary
   written with the row; a line names the rows its row corrects or
   changes). A new hundred starts a new file and a new index section.
2. A working session does not choose ids (DL300; until 2026-11-27
   the coordinator handed out blocks of ids, and an id that was not used
   stays unused, "not used" in the index). It writes `DL-new` in its row,
   in the row's index line and in every reference; a branch with more than
   one new row labels each, `DL-new-<label>` (lower-case letters and
   digits, no hyphen; anything else after `DL-new-` is refused), the same in all three places. The row goes at the end of the
   newest file, its index line at the end of the index. Before the merge
   the coordinator runs `bash tools/ci/dl-assign.sh` (base `origin/main`),
   which gives each placeholder row, in order, the next free id, replaces
   the placeholders in every file the branch changed and moves the rows to
   their hundred's file and section; the `docs` gate with `DOCS_FINAL=1`
   then refuses any placeholder left. A placeholder right after a backtick
   is prose about it and is never replaced.
3. A row is short (about 600 characters at most); the reasoning lives where
   its last column points. Older rows are longer and stay as they are.
4. A package id is never written bare: "roadmap E7" or "ADR-0041 E7", since
   both series start at E1.

**Where the structure is written.** The developer book
(`docs/book/`) describes the system as it is; a work package updates its
page in the same PR. This log only points there.

## Index

The date and who columns are taken from the start of each row; a row
that does not open with them (most of DL1 to DL77, written from 2026-11-21
on) shows them empty: the row itself or its last column says more. An id
marked "not used" was not used on `main` when the log was split
(2026-11-26); an open branch may still hold rows in that range.

## DL1 to DL99: [`decisions/dl-000-099.md`](decisions/dl-000-099.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL1 |  |  | Work that needs no board goes first while the owner is away from the ... |
| DL2 |  |  | Missions (D8) are not part of the position-flight package. |
| DL3 |  |  | Terrain elevation is built in the ground station first (elevation under the cursor and ... |
| DL4 |  |  | Elevation sources follow the owner's rule for map tiles: only open sources whose terms ... |
| DL5 |  |  | The log viewer reads the schema version from the file and refuses a version ... |
| DL6 |  |  | The parameter store's slot logic (choose, encode, validate, migrate) is host-tested behind a small ... |
| DL7 |  |  | A delegated package is merged by the assistant once it has read the diff ... |
| DL8 |  |  | E1: the second parameter slot is sector 9 (128 KB), next to the existing ... |
| DL9 |  |  | E1: "last Save did not complete" is reported as a status text and does ... |
| DL10 |  |  | E1: after a downgrade to a firmware older than the two-slot store, that firmware ... |
| DL11 |  |  | The board-image sector (sector 11), still a constant in platform_embassy::board, moves into the MCU ... |
| DL12 |  |  | D7: while the vehicle is outside the fence, no mode replaces the fence's action, ... |
| DL13 |  |  | D7: a forced fence landing lands where the vehicle stops braking (under 0.5 m/s), ... |
| DL14 |  |  | Magnetic declination (D11) and the fence's action and size as parameters (D12) are open ... |
| DL15 |  |  | Position-flight scenario limits are set from the measured spread over nine seeds (hold 3 ... |
| DL16 |  |  | OxiDeck terrain: "Terrain Tiles" on AWS Open Data is the one default elevation source, ... |
| DL17 |  |  | OxiDeck terrain: the vehicle's height above ground is shown only when the home reference ... |
| DL18 |  |  | OxiDeck log viewer: its own .oxl reader written from the documented format, not Oxipilot's ... |
| DL19 |  |  | OxiDeck log viewer: the attitude chart shows the estimate alone; the firmware does not ... |
| DL20 |  |  | Drawn user interface that could not be seen in the running app (screen access ... |
| DL21 |  |  | The day's work was reviewed against PX4, ArduPilot, Betaflight and INAV after it was ... |
| DL22 | 2026-11-21 | Project position | Oxipilot sits between hobby and industry. A safety fix must not ground a pilot ... |
| DL23 |  |  | E1b: the store's trailer moves to the end of the sector and records its ... |
| DL24 |  |  | E1b: a slot of a newer, unknown format refuses arming until the operator saves ... |
| DL25 |  | D7b | arming without a position stays allowed in the modes that need none, with a ... |
| DL26 |  | D7b | during a forced fence action the pilot keeps a stick nudge that cannot move ... |
| DL27 |  | D7b | an estimator position or heading reset shifts the setpoints that mean "here" and the ... |
| DL28 |  |  | Found while closing F3 and recorded as F13, not fixed in D7b: the position-valid ... |
| DL29 |  | HL2 | once a touchdown is suspected, in every landing with an automatic throttle, the attitude ... |
| DL30 |  | HL2 | a landing without a height estimate holds a sink of 0.7 m/s on the ... |
| DL31 |  | HL2 | the IMU sample carries accel_clipped next to gyro_clipped; the estimator trusts a clipped sample ... |
| DL32 |  | OxiDeck terrain check | the check models the path the core flies, not the line between waypoints, and ... |
| DL33 |  | OxiDeck log viewer | a second header starts a segment and is never merged; gaps are drawn, lines ... |
| DL34 |  |  | After the day's fixes the open items of the review stay recorded and are ... |
| DL35 |  | D7c | the horizontal position and velocity stay valid on dead reckoning as PX4's EKF2 does: ... |
| DL36 |  | D7c | a fence action that does not bring the vehicle back escalates on ArduPilot's backup ... |
| DL37 |  |  | D7c: every Return has a progress check (Betaflight's rescue sanity check, as INAV's): 10 ... |
| DL38 |  |  | D7c leaves the heading check against GNSS velocity open: a wrong heading is now ... |
| DL39 | 2026-11-21 | Owner's requirement | one standard first-install and update flow for every board, as Betaflight and INAV have; ... |
| DL40 | 2026-11-21 | Bench, Crazyflie 2.1, firmware 94cb832 | the parameter store's migration is proven on the board (old format loaded, saved, reloaded ... |
| DL41 | 2026-11-21 | Bench | a single host write longer than one 64-byte USB packet times out on the ... |
| DL42 |  |  | The owner's "Cube Orange+" identifies itself on the bench as a Cube Orange: STM32H743 ... |
| DL43 |  | USB receive stall | a task of its own reads the CDC OUT endpoint and re-arms it within ... |
| DL44 |  |  | HL3: the 11.7 s Land on the floor (DL40) is explained in simulation by ... |
| DL45 | 2026-11-21 | Bench | HL3 is not confirmed on the vehicle. Of four hops, the 65 % hop ... |
| DL46 |  |  | Optional host tools live in extras/, each its own workspace outside the gates; the ... |
| DL47 |  |  | Stick bridge, after the owner tried it: the mapping is made in a small ... |
| DL48 | 2026-11-21 | Bench | stage SB2 of the stick bridge works on the board. The stream started only ... |
| DL49 | 2026-11-21 | Bench | stage SB3 of the stick bridge. The bridge opens the Bluetooth link itself and ... |
| DL50 |  | Stick bridge stage SB4 built, on the owner's word after SB3's numbers | the radio's arm switch going on asks the vehicle to arm (once per edge, ... |
| DL51 | 2026-11-21 | Bench | the radio's arm switch arms the vehicle (Stabilize, about 1 s after the switch), ... |
| DL52 | 2026-11-21 | Bench | the owner judged the response to the sticks good; arms of 9 s and ... |
| DL53 |  |  | On the owner's word ("remove the 65 % limit, I want full control"; "remove ... |
| DL54 |  | Whether arming needs Remote ID is a parameter, RID_REQUIRED | no motor cap, no time limit, the USB-power hold stays, a warning every other ... |
| DL55 | 2026-11-21 | Bench | firmware of ADR-0039 written at 0x08004000 (328080 B, crc 87e76e04; board image untouched), RID_REQUIRED ... |
| DL56 | 2026-11-24 | Owner | the whole of Oxipilot moves to BSD-3-Clause, the core included (today GPL-3.0-or-later plus a ... |
| DL57 | 2026-11-24 | Owner | PX4 is the project's single reference. The controller may match PX4 input for output; ... |
| DL58 | 2026-11-24 | Owner | Embassy does for this project what NuttX does for PX4, and below that line ... |
| DL59 | 2026-11-24 | Owner | its states, its fusion and reset behaviour, its parameters and what it reports. Today's ... |
| DL60 | 2026-11-24 | BC7c | the H7 firmware feature is mcu-stm32h743 (the bench Cube Orange's table); a mcu-* feature ... |
| DL61 |  |  | BC7c: the family constants of the shared modules are written by platform-embassy's own build.rs ... |
| DL62 |  |  | BC7c: the h7/ files carry the F4 modules' public surface with stub bodies that ... |
| DL63 |  |  | BC7c: the lines of main.rs that differ by family use cfg(oxi_family = "..."), set ... |
| DL64 |  |  | BC7c: an MCU table without [param_store] gives two empty PARAM_SLOTS ("no store"), and the ... |
| DL65 |  |  | BC7c: the new gate is h7, a cargo check --release of the firmware for ... |
| DL66 | 2026-11-24 |  | Owner (2026-11-24, to the coordinator: "Evet, değiştir"): BC7c and every later MCU-family package are ... |
| DL67 | 2026-11-24 | Owner | the vehicle does not present itself as PX4. What is taken from PX4 is ... |
| DL68 | 2026-11-24 | Owner | parameter names stay Oxipilot's own; from PX4 a parameter takes its meaning. This corrects ... |
| DL69 | 2026-11-24 | Owner | where a parameter has a PX4 counterpart of the same meaning, its unit and ... |
| DL70 | 2026-11-24 |  | Owner (2026-11-24), the five application-side parameters docs/px4-parity.md found without a PX4 counterpart, each as ... |
| DL71 | 2026-11-24 | Owner | a board file says which vehicle classes the board is for (a large board: ... |
| DL72 | 2026-11-24 | BC7d | the H7 runs at 400 MHz at VOS1 (open question 4 as the ADR ... |
| DL73 |  |  | BC7d: schema S1 gains [clock], [link] and a per-peripheral clock (all optional); a table ... |
| DL74 |  |  | BC7d: .data, .bss and the DMA buffers in AXI SRAM, the stack in DTCM; ... |
| DL75 |  |  | BC7d: the H7 I2C file keeps its own copy of the F4's two interrupt-hold ... |
| DL76 |  |  | BC7d: gate h7 builds the Cube Orange firmware in release and measures flash and ... |
| DL77 |  |  | BC7d leaves to BC7e the board image's place on the Cube, the ROM DFU ... |
| DL78 | 2026-11-24 |  | Owner (2026-11-24), the eight questions of ADR-0041 (the estimator that follows EKF2, DL59), numbered ... |
| DL79 | | | not used |
| DL80 | 2026-11-24 | Worker session | three PX4 defaults are not taken yet, each held at ours because the PX4 ... |
| DL81 | 2026-11-24 | Worker session | RC_MAP_ROLL, RC_MAP_PITCH, RC_MAP_THR, RC_MAP_YAW, RC_ARM_CH, RC_MODE_CH keep their defaults (1, 2, 3, 4, 5, ... |
| DL82 | 2026-11-24 | Worker session | where a test or scenario was tuned to an old default, the vehicle or ... |
| DL83 | 2026-11-24 | Worker session | a take-off command without a height is one whose height is NaN (MAVLink's "not ... |
| DL84 | 2026-11-24 | Worker session | the storage image's magic carries the format version (OXP1 until now, OXP2 written from ... |
| DL85 | 2026-11-24 | Worker session | the other unit and encoding rows of DL69 are not changed in this change. ... |
| DL86 | 2026-11-24 | Owner | the project has a bootloader of its own, working name OxiBoot, fitted to the ... |
| DL87 | 2026-11-24 |  | Owner (2026-11-24), the nine questions of ADR-0042 (the project's own bootloader, OxiBoot, DL86), numbered ... |
| DL88 to DL89 | | | not used |
| DL90 | 2026-11-24 | Worker session | the board bench of the new filter is a firmware feature of its own, ... |
| DL91 | 2026-11-24 | Worker session | the filter's arithmetic is generic over the number of error states N (const generic, ... |
| DL92 | 2026-11-24 | Worker session | the placeholder magnetic tables are i16, declination and inclination in 1e-4 rad, strength in ... |
| DL93 | 2026-11-24 | Worker session | test 1 checks the attitude-from-gyro-bias block -R dt within the ADR's tolerance plus abs(dtheta)/2 ... |
| DL94 | 2026-11-24 | Worker session | the covariance prediction runs in place with no scratch matrix (A = F P ... |
| DL95 | 2026-11-24 |  | Worker session (2026-11-24), ADR-0041 package E4 (owner's decision 5, DL78; the download permitted by ... |
| DL96 | 2026-11-24 | Worker session | the scalar fusion follows EKF2's conventions as the worker understands them (innovation = predicted ... |
| DL97 | 2026-11-25 |  | Bench (2026-11-25, GEPRC F405 over USB, battery out, propellers off as confirmed by the ... |
| DL98 to DL99 | | | not used |

## DL100 to DL199: [`decisions/dl-100-199.md`](decisions/dl-100-199.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL100 | 2026-11-25 | Worker session | our identity TLVs take MCUboot's vendor range: 0x00A0 device id, 0x00A1 layout id, 0x00A2 ... |
| DL101 | 2026-11-25 | Worker session | the header's ih_load_addr holds the layout's slot A start (flag IMAGE_F_RAM_LOAD never set); ih_hdr_size ... |
| DL102 | 2026-11-25 | Worker session | the H743's parameter slots (bank 2 sectors 6 and 7) are listed in [boot_layout] ... |
| DL103 | 2026-11-25 | Worker session | the board file's [boot] goes into the board image as its own block (OXBT, ... |
| DL104 | 2026-11-25 | Worker session | SHA-256 is written in oxi-board (crates/board/src/sha256.rs, from FIPS 180-4, checked by the standard's examples), ... |
| DL105 | 2026-11-25 | Worker session | the two USB id pairs (ADR-0042 Decision 3) are placeholders 0x0000:0x0000 (OxiBoot) and 0x0000:0x0001 ... |
| DL106 | 2026-11-25 | Worker session | [boot] keys are rom_entry (button, pads, coprocessor, none), led, led_active_low, button, button_level, vbus, wait_ms ... |
| DL107 to DL109 | | | not used |
| DL110 | 2026-11-25 | Worker session | the accelerometer's clipped axes come from the one ImuSample::accel_clipped flag: the axes at the ... |
| DL111 | 2026-11-25 | Worker session | the schedule. The delayed half starts when the IMU queue holds the horizon's entries ... |
| DL112 | 2026-11-25 | Worker session | a refused update (innovation variance below the observation variance, or a variance that would ... |
| DL113 | 2026-11-25 | Worker session | E1's process noise now follows EKF2's caps (bias, field and wind noise only below ... |
| DL114 | 2026-11-25 | Worker session | left out of E2 until a package needs them: the barometer bias estimator (inactive ... |
| DL115 to DL119 | | | not used |
| DL120 | 2026-11-25 | Worker session | every automatic landing with a height (Land, the failsafe's descent, Return's last phase, a ... |
| DL121 | 2026-11-25 | Worker session | the fence's outward speed limit (limit_velocity_ne) is the speed from which the vehicle stops ... |
| DL122 | 2026-11-25 | Worker session | the cause of the slow stop at 45 deg, measured: the velocity PI clamped ... |
| DL123 | 2026-11-25 | Worker session | DL80's three held defaults are carried out: RTL_RETURN_ALT 60 m (DL120), POS_VEL_MAX 10 m/s ... |
| DL124 | 2026-11-25 | Coordinator | the parameter store's core record grows from 2048 to 4096 bytes (param_flash::MAX_LEN, F4 and ... |
| DL125 | 2026-11-25 |  | Bench (2026-11-25, GEPRC F405 over USB, battery out as confirmed by the owner, no ... |
| DL126 | 2026-11-25 | Bench | ADR-0042's checks G1, G4 and G5 answered (G2 and G3 are DL97). G1 passes: ... |
| DL127 to DL129 | | | not used |
| DL130 | 2026-11-25 | Worker session | the packer copies the protected TLV area, byte for byte, into the header's padding ... |
| DL131 | 2026-11-25 | Worker session | until the registry pair is assigned (usb_id::OXIBOOT.assigned), OxiBoot enumerates with the firmware's present test ... |
| DL132 | 2026-11-25 | Worker session | the request word is RTC backup register 0 with STAY 0xB007B007, BOOT 0xB0070002, OFF ... |
| DL133 | 2026-11-25 | Worker session | DFU through embassy-usb's dfu_mode::DfuState, wrapped (Regions) to give one interface three alternate settings (firmware, ... |
| DL134 | 2026-11-25 | Worker session | without a crystal value in the board image OxiBoot measures it: TIM11 input 1 ... |
| DL135 | 2026-11-25 | Worker session | an OxiBoot image is told apart by its load address (OxiBoot's region, 0x08000000), not ... |
| DL136 | 2026-11-25 | Worker session | the chip's own VBUS sense pin is an MCU-table key, [periph.usb_otg_fs] vbus (F405 PA9), ... |
| DL137 | 2026-11-25 | Worker session | the write path erases each sector just before the first 1024-byte chunk that reaches ... |
| DL138 to DL139 | | | not used |
| DL140 | 2026-11-25 | Worker session | the GNSS scalars are spread over the control steps, the fuse is not changed. ... |
| DL141 | 2026-11-25 | Worker session | PX4's GNSS quality checks (strict and relaxed sets, GNSS_CHECK, GNSS_REQ_* with PX4's defaults, the ... |
| DL142 | 2026-11-25 | Worker session | not carried in E3: GNSS height (GPS_CTRL bit 1), the antenna lever arm, receiver ... |
| DL143 | 2026-11-25 | Worker session | the local origin is fixed by the first GNSS position reset, EKF2's rule (with ... |
| DL144 | 2026-11-25 | Worker session | EKF2's fake position (controlFakePosFusion, valid fake position at rest, the reset to the last ... |
| DL145 | 2026-11-25 | Worker session | ADR-0037 restated against the new filter: the dead reckoning is EKF2's (NOAID_TOUT after the ... |
| DL146 | 2026-11-25 | Worker session | until the magnetometer package (E5) the heading is given to the filter by the ... |
| DL147 | 2026-11-25 | Worker session | the GNSS delay is PX4's SENS_GNSS0_DELAY (110 ms, removed by PX4's sensors module before ... |
| DL148 to DL149 | | | not used |
| DL150 | 2026-11-25 | Worker session | parameters are declared beside the module that reads them, as a typed group (a ... |
| DL151 | 2026-11-25 | Worker session | the parameters only the platform reads (VTX_*, SERn_FUNC, LOG_*, BENCH_PROFILE, MOT_BIDIR, MOT_POLES, MAG_ROT, BAT_V_SCALE, ... |
| DL152 | 2026-11-25 | Worker session | saved values. A saved name the build does not have (removed, or its group ... |
| DL153 | 2026-11-25 | Worker session | two kinds of selectable implementation. Not built (a cfg group, DL71's classes, ADR-0041's estimator ... |
| DL154 | 2026-11-25 | Worker session | the ground station's metadata is parameters.json in MAVLink's component metadata parameter schema version 1 ... |
| DL155 | 2026-11-25 | Worker session | the MAVLink param_index becomes per boot (the store and the log are name-keyed), so ... |
| DL156 | 2026-11-25 | Owner | ADR-0043 is accepted with the four recommendations of its part 9. PM1 and PM2 ... |
| DL157 to DL159 | | | not used |
| DL160 | 2026-11-25 | Worker session | a group's definition is oxi_params::Def, a ParamDef plus the group's name and Flags, instead ... |
| DL161 | 2026-11-25 | Worker session | the group! grammar is field: TYPE = DEFAULT as "NAME" [, range MIN..=MAX] [, ... |
| DL162 | 2026-11-25 | Worker session | Flags are DISARMED_ONLY (sets ParamDef::disarmed_only), READ_ONLY, REBOOT_REQUIRED and DL71's class tags MULTIROTOR, FIXED_WING, ROVER, ... |
| DL163 | 2026-11-25 | Worker session | the checks of a group and a table are const assertions the macros emit ... |
| DL164 | 2026-11-25 | Worker session | Table carries DEFS and INDEX as associated constants and len, def, index_of, set, encoded_len, ... |
| DL165 | 2026-11-25 | Worker session | the "saved before the move" fixture is crates/params/tests/fixtures/core-table-pm1.oxp, today's 100-parameter core table in storage ... |
| DL166 | 2026-11-25 | Owner | the old parameter structure is removed, not kept beside the new one. PM2 removes ... |
| DL167 to DL169 | | | not used |
| DL170 | 2026-11-25 | Worker session | E1's placeholder magnetic tables ekf/magtable.rs and ekf/magmodel.rs are removed and ekf::magmodel becomes a re-export ... |
| DL171 to DL179 | | | not used |
| DL180 | 2026-11-25 | Worker session | the new filter's horizontal position accuracy threshold is PX4's 5 m (COM_POS_FS_EPH), kept up ... |
| DL181 | 2026-11-25 | Worker session | package E3b is added to ADR-0041 part 7 after E3 (the row DL142 asked ... |
| DL182 | 2026-11-25 | Worker session | the height biases are kept in the local frame (the reading less the local ... |
| DL183 | 2026-11-25 | Worker session | the bias estimator's innovation-sequence low-pass runs with the filter period at every fusion (alpha ... |
| DL184 | 2026-11-25 | Worker session | the GNSS height scalar and its reset are queued operations decided in the Height ... |
| DL185 | 2026-11-25 | Worker session | EKF2's falling-likelihood check counts the GNSS height and the GNSS down velocity beside the ... |
| DL186 to DL189 | | | not used |
| DL190 | 2026-11-25 | Worker session | one rule gives the firmware's place, oxi_board::layout::firmware_link: on a chip with a [boot_layout] the ... |
| DL191 | 2026-11-25 | Worker session | a board with [boot.interim] (the Cube under its shipped bootloader) links at slot A's ... |
| DL192 | 2026-11-25 | Worker session | the board image's address reaches platform_embassy::board as the link script's symbol __oxi_board_image (the layout's ... |
| DL193 | 2026-11-25 | Worker session | MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN param 1 = 3 writes the request word STAY (under an interim bootloader ... |
| DL194 | 2026-11-25 | Worker session | the firmware confirms its start (clears OxiBoot's trial mark, only a trial mark) once ... |
| DL195 | 2026-11-25 | Worker session | a board without OxiBoot gets OxiBoot first through the ROM loader, then the board ... |
| DL196 | 2026-11-25 | Worker session | the rotating firmware line names where the firmware runs (firmware crc ok; L1 slot ... |
| DL197 | 2026-11-26 | Coordinator | OxiBoot unmasks interrupts just before it branches to the firmware, after disabling and clearing ... |
| DL198 | 2026-11-26 | Coordinator | the first install tells the user to replug after OxiBoot is written through the ... |
| DL199 | 2026-11-26 | Coordinator | OB4 is done on the GEPRC F405: installed through the ROM loader, updated through ... |

## DL200 to DL299: [`decisions/dl-200-299.md`](decisions/dl-200-299.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL200 | 2026-11-26 | Worker session | the core's 100 parameters are 21 groups beside their readers: core-control (rate loop with ... |
| DL201 | 2026-11-26 | Worker session | EKF_DRAG stays in core-autopilot (EstimatorParams) until E7, not in core-estimator/src/ekf/params.rs. |
| DL202 | 2026-11-26 | Worker session | the parameters only the platform reads are groups of the core's table in core-autopilot/src/params/platform.rs ... |
| DL203 | 2026-11-26 | Worker session | parameters that were index runs (OUTn_FUNC, RC_MAP_*, RC_MODEn, SERn_FUNC, ACC_*, MAG_*) are scalar fields ... |
| DL204 | 2026-11-26 | Worker session | the log decoder keeps a header whose table names parameters this build does not ... |
| DL205 | 2026-11-26 | Worker session | paramgen turns on oxi-params/meta and writes the reference page in one section per group; ... |
| DL206 | 2026-11-26 | Worker session | the firmware changes only to compile (nine files, field reads); ports::choice for a UART ... |
| DL207 | 2026-11-26 | Worker session | the replay check of PM2's "done" used the main checkout's target/jsbsim.oxl (written 2026-11-26 by ... |
| DL208 to DL209 | | | not used |
| DL210 | 2026-11-26 | Worker session | the Cube Orange's .apj carries board id **140**, not 1063; boards/cube-orange.toml [boot.interim] board_id is ... |
| DL211 | 2026-11-26 | Worker session | the stay value stays 0xB0070001 in RTC backup register 0 (ArduPilot's bootloader's hold word, ... |
| DL212 | 2026-11-26 | Worker session | the .apj is written by fwstamp apj (tools/fwstamp/src/apj.rs): the stamped firmware at slot A's ... |
| DL213 | 2026-11-26 | Worker session | the H7's USB kernel clock is HSI48 with the clock recovery system synced to ... |
| DL214 | 2026-11-26 | Worker session | under [boot.interim] the ROM-loader command (PREFLIGHT_REBOOT_SHUTDOWN param1 97) is refused (UNSUPPORTED); the board is ... |
| DL215 | 2026-11-26 | Worker session | no H7 hotpath baseline is written: the gate compares only the default (F405) build ... |
| DL216 to DL219 | | | not used |
| DL220 | 2026-11-26 | Worker session | the Cube Orange's sensors are read with the chips it carries (ICM-20602 and ICM-20948 ... |
| DL221 | 2026-11-26 | Worker session | before any bus is probed the H7 firmware switches the image's rails in file ... |
| DL222 | 2026-11-26 | Worker session | the IMUs are probed in key order and the first whose init passes is ... |
| DL223 | 2026-11-26 | Worker session | every flag wait of the H7's SPI and the I2C reset wait are bounded ... |
| DL224 | 2026-11-26 | Worker session | the mcu-stm32h743 feature enables the firmware's tier1, which now forwards to oxi-drivers/tier1; the F405 ... |
| DL225 | 2026-11-26 | Worker session | the MS5611 on SPI is a second module of the same manifest entry (spi_module, ... |
| DL226 | 2026-11-26 | Worker session | the H7 sensor bring-up is its own module (sensors_h7.rs) under cfg(oxi_family = "stm32h7"); the ... |
| DL227 | 2026-11-26 | Worker session | the Cube's external compass is [sensor.mag0] on I2C2 (the GPS1 connector), ist8310 first, then ... |
| DL228 | 2026-11-26 | Worker session | still no H7 hotpath baseline (the gate builds the F405 only); not done in ... |
| DL229 | 2026-11-26 | Coordinator session | the firmware assumes nothing about the core and clock state a bootloader hands over. ... |
| DL230 | 2026-11-26 | Worker session | OxiBoot hands the core over as a reset leaves it, on every path into the firmware (OB4b). ... |
| DL231 | 2026-11-26 | Coordinator session | the H7 SPI start-up sets CR1.SSI before it writes CFG2 with MASTER, and clears ... |
| DL232 | 2026-11-26 | Coordinator session | the firmware turns CPU cycles into microseconds by dividing by SYSCLK_HZ / 1 MHz, ... |
| DL233 | 2026-11-26 | Coordinator session | a parameter Save on a board without a parameter store is answered FAILED. |
| DL234 | 2026-11-26 | Coordinator session | a save committed at boot whose table then does not load is a store ... |
| DL235 | 2026-11-26 | Coordinator session | a failsafe does not hand control back to the mode before it when the ... |
| DL236 | 2026-11-26 | Coordinator session | arming also needs a plausible IMU sample within the gyro-loss time. |
| DL237 | 2026-11-26 | Coordinator session | a MANUAL_CONTROL axis of INT16_MAX is read as the stick let go, not as ... |
| DL238 | 2026-11-26 | Coordinator session | the MAVLink stream parser refuses a frame with an incompatibility flag other than the ... |
| DL239 | 2026-11-26 | Coordinator session | a replay that compared no step is not clean: it says so on its ... |
| DL240 | 2026-11-26 | Audit package 2 worker | the lisans gate reads every committed Cargo.lock entry by entry and takes each licence ... |
| DL241 | 2026-11-26 | Audit package 2 worker | a lock entry whose source is not in the offline cache is printed by ... |
| DL242 | 2026-11-26 | Owner | the accepted licence list is not widened for extras/stick-bridge; the tool will leave this ... |
| DL243 | 2026-11-26 | Audit package 2 worker | bagimlilik reads each core crate's dependency tree for every target and with all its ... |
| DL244 | 2026-11-26 | Audit package 2 worker | yasakli scans every local crate the core links (from cargo tree: core-*, oxi-params, oxi-plain) ... |
| DL245 | 2026-11-26 | Audit package 2 worker | the lint gate denies a panic lint of clippy in the library code of ... |
| DL246 | 2026-11-26 | Audit package 2 worker | crates/firmware and crates/platform-embassy each carry an empty [workspace] table, as crates/oxiboot does, so boyut, ... |
| DL247 | 2026-11-26 | Audit package 2 worker | the same commit built in two folders gives the same hotpath functions (183), instructions ... |
| DL248 | 2026-11-26 | Owner | the stick bridge, extras/stick-bridge, the only tool under extras/, leaves this repository for now ... |
| DL249 | | | not used |
| DL250 | 2026-11-26 | Audit package 5 | the frame reader counts erased flash (0xFF from a frame's end) apart from damage; ... |
| DL251 | 2026-11-26 | Audit package 5 | replay stops at a NOTE record (frames dropped, inputs off, or an unknown reason), ... |
| DL252 | 2026-11-26 | Audit package 5 | replay stops at a second header (another boot in one file) the same way ... |
| DL253 | 2026-11-26 | Audit package 5 | a reader decodes records only under a header of its own schema. logdec refuses ... |
| DL254 | 2026-11-26 | Audit package 5 | replay compares rate_sp_rps; compare names every field of Outputs, State, ActuatorSet and Wrench without ... |
| DL255 | 2026-11-26 | Audit package 5 | a scenario run checks after every step that the motor and servo commands and ... |
| DL256 | 2026-11-26 | Audit package 5 | a scenario run has three verdicts. It is invalid (exit 2), not passed, when ... |
| DL257 | 2026-11-26 | Audit package 5 | eight scenarios get positive-evidence checks; no existing check or bound is changed. Five passed ... |
| DL258 to DL259 | | | not used |
| DL260 | 2026-11-26 | Worker session | the IMU is silent after 50 ms without a usable sample (max_imu_gap_us), counted on ... |
| DL261 | 2026-11-26 | Worker session | a sample after an IMU gap longer than 50 ms raises the attitude's variance ... |
| DL262 | 2026-11-26 | Worker session | the autopilot checks the attitude by its level on every armed step in every ... |
| DL263 | 2026-11-26 | Worker session | the core raises SensorTimeout for the IMU once per loss, as the first event ... |
| DL264 | 2026-11-26 | Worker session | with a silent IMU every armed mode flies on with a defined output: no ... |
| DL265 | 2026-11-26 | Worker session | IMU samples back in the air: when they find the attitude invalid (a long ... |
| DL266 | 2026-11-26 | Worker session | the barometer, the compass and the GNSS receiver get no SensorTimeout in this package. |
| DL267 | 2026-11-26 | Worker session | the IMU's loss is acted on by the attitude's age as in PX4: valid ... |
| DL268 | 2026-11-26 | Worker session | in SafetyOverride a change of the RC mode switch's position is a SetMode through ... |
| DL269 | 2026-11-26 | Worker session | the IMU's health is observable. Disarmed, SensorTimeout is raised once a silence passes 1 ... |
| DL270 | 2026-11-26 | Worker session | a sensor's SensorId is the number in its board-file key and does not depend ... |
| DL271 | 2026-11-26 | Worker session | selection and health sit in the core (core-autopilot/src/sensors.rs), and the estimator is handed sub-slices ... |
| DL272 | 2026-11-26 | Worker session | the primary is the highest board-file priority (1 to 100, default 50, carried in ... |
| DL273 | 2026-11-26 | Worker session | health by evidence in the inputs: IMU time-out on audit package 3's one constant, ... |
| DL274 | 2026-11-26 | Worker session | one mechanism with audit package 3: a silent, stale or withheld primary reaches the ... |
| DL275 | 2026-11-26 | Worker session | consistency is the reference's quantity: per IMU the low-passed (0.1 s) difference to the ... |
| DL276 | 2026-11-26 | Worker session | a sensor is compared only with a measured rotation in the board file and ... |
| DL277 | 2026-11-26 | Worker session | barometers are read, health-checked and logged but not compared; one compass is read in ... |
| DL278 | 2026-11-26 | Worker session | not in stage one, each with what it needs first: fail-over in flight (S2), ... |
| DL279 | 2026-11-26 | Worker session | where the research report of 2026-11-26 and the reference's source differ, the source stands: ... |
| DL280 | 2026-11-26 | Coordinator session | the Cube's order is imu0, imu2, imu1 and baro1 before baro0 (R0's noise figures ... |
| DL281 | 2026-11-26 | Worker session board-alignment | a board file's rotation is the chip's placement on its board only: the board ... |
| DL282 | 2026-11-26 | Worker session board-alignment | the board's mounting in the vehicle is four user parameters, BRD_ROT (0..=7, the board ... |
| DL283 | 2026-11-26 | Worker session board-alignment | the four parameters take effect at the next boot (disarmed only); after a change ... |
| DL284 | 2026-11-26 | Worker session board-alignment | MAG_ROT -1 means the compass is fixed to the board and follows BRD_*; a ... |
| DL285 | 2026-11-26 | Worker session board-alignment | the alignment tool computes in the ground station from ATTITUDE (two poses: level, then ... |
| DL286 | 2026-11-26 | Worker session board-alignment | the Cube Orange's chip rotations are cw0_flip (ICM-20602), cw270_flip (ICM-20948), cw0 (ICM-20649); the Orange+'s ... |
| DL287 | 2026-11-26 | Worker session board-alignment | the GEPRC F405's cw180 stays, marked under review; a bench observation of the bare ... |
| DL288 | 2026-11-26 | Worker session board-alignment | the four parameters sit at the end of SensorParams (the table's last group) until ... |
| DL289 | 2026-11-26 | Owner | pull request 95 (the audit's 17 short fixes, rows up to DL239) is merged ... |
| DL290 | 2026-11-26 | Owner | another project's board definition files (ArduPilot's hwdef, Betaflight's targets) are never opened, not even ... |
| DL291 | 2026-11-26 | Owner | the rate integrator's anti-windup is fixed to act on the allocator's saturation flag per ... |
| DL292 | 2026-11-26 | Owner | docs/hardware-status.md (per board: what runs, what was measured, what has not been seen on ... |
| DL293 | 2026-11-26 | Owner | docs/work-packages.md is frozen as the record up to 2026-11-21; nothing moves out of it, ... |
| DL294 | 2026-11-26 | Owner | the decision log becomes an index (docs/decision-log.md) plus one file per hundred ids (docs/decisions/dl-000-099.md, ... |
| DL295 | 2026-11-26 | Owner | the project is multirotor only today; plane, rover and boat are later classes, built ... |
| DL296 | 2026-11-26 | Owner | the Crazyflie track (ADR-0024) is set aside; its code stays and is not removed. ... |
| DL297 | 2026-11-26 | Owner | the public repository starts from one squashed root commit, made on release day. Nothing ... |
| DL298 | 2026-11-26 | Owner | a signed MAVLink frame, whose signature is not verified today, is accepted or rejected ... |
| DL299 | 2026-11-26 | Owner | the Turkish file and gate names (ADR files 0000..0014, docs/lisanslama.md, docs/temiz-oda-politikasi.md, kapilar.sh and its ... |

## DL300 to DL399: [`decisions/dl-300-399.md`](decisions/dl-300-399.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL300 | 2026-11-27 | Owner | an ADR is written only for an architectural change; every other decision is one decision-log row. Workers write ... |
| DL301 | 2026-11-27 | Owner | no test holds a hand-kept total of statics or a count per class; the boardlint and placement tests compare ... |
| DL302 | 2026-11-27 | Owner | tools/ci/kapilar.sh takes tier names: quick (bicim lint test), one per area (core, firmware, boot, boards, ... |
| DL303 | 2026-11-27 | Owner | a worker whose change runs on a board reports as soon as its area gates pass, so the coordinator tests on ... |
| DL304 | 2026-11-27 | Owner | one bench command for the Cube, tools/bench/cube-flash.sh: board image, H7 build, pack (fwstamp apj, raw ... |
| DL305 | 2026-11-27 | Owner | consecutive jobs in the same area go to the same worker session rather than a new one. |
| DL306 | 2026-11-27 | Worker session cube-fram | the Cube's parameters go to the FRAM on SPI2 with the F405's two-slot store, slots at the chip's start ... |
| DL307 | 2026-11-27 | Worker session cube-fram | on the H7 a Save still goes across a reset, every FRAM write read back ... |
| DL308 | 2026-11-27 | Worker session cube-fram | the FRAM is identified by its id (FM25V, MB85RS), size from the chip, 30 MHz then slower; none: no store ... |
| DL309 | 2026-11-27 | Worker session cube-fram | on the H7 a Save is written into the FRAM at once, then the board resets; nothing carried across the reset ... |
| DL310 | 2026-11-27 | Worker session cube-fram | on the H7 the cut-save text needs our open mark, not foreign data; "loaded from FRAM"; foreign data written only by the operator's Save ... |
## DL311 to DL399: [`decisions/dl-300-399.md`](decisions/dl-300-399.md)

| Id | Date | Who | Decision (short summary) |
|---|---|---|---|
| DL311 | 2026-11-27 | Worker session | the AK09916 inside the ICM-20948 is read over SPI through the chip's I2C master, ... |
| DL312 | 2026-11-27 | Worker session | the external compass comes first: the board's compass is published only while none ... |
| DL313 | 2026-11-27 | Worker session | the board file lists the compass as its own sensor ([sensor.mag1] type = "ak09916", ... |
| DL314 | 2026-11-27 | Worker session | the board compass's start follows PX4's sequence on this chip: LP_CONFIG left at ... |
| DL315 | 2026-11-27 | Owner | ADS-B scope: observation only, for now; no burden on a user without a receiver, permanent ... |
| DL316 | 2026-11-27 | Owner | board defaults: a board's file carries the defaults for what the board or its standard carrier brings; the user overrides by parameter ... |
| DL317 | 2026-11-27 | Worker session adsb | a port role for an ADS-B receiver (Role::Traffic 6); SER7_FUNC and SER8_FUNC ... |
| DL318 | 2026-11-27 | Worker session adsb | the traffic port is receive only, 57600, MAVLink 1 and 2; reports forwarded at 5 Hz / 1 Hz ... |
| DL319 | 2026-11-27 | Worker session adsb | the receiver's presence follows PX4's rule but is not announced ... |
| DL320 | 2026-11-27 | Worker session adsb | the Cube Orange and Orange+ give UART7 the traffic role by default ... |
| DL321 | 2026-11-27 | Worker session adsb | the receiver's code is built only for a board with a traffic port (cfg(oxi_traffic)) ... |
| DL322 | 2026-11-27 | Owner | other projects' board definition files may be read for facts, one file at a time, logged; lifts DL290 ... |
| DL323 | 2026-11-27 | Owner | ArduPilot and Betaflight sensor driver files may be read for facts, one file at a time, logged; widens DL322 ... |
| DL324 | 2026-11-27 | Owner | drivers follow PX4: one driver per chip, measurements separate, bus an adapter, two dies two instances, accel and gyro paired by the board file; an image compiles the board's chips and named external sets; the tier goes (ADR-0047, Proposed) ... |
| DL325 | 2026-11-27 | Coordinator | GEPRC keeps cw180 as the chip placement (bench GP1); the frame mounting goes into BRD_ROT; Cube imu0 cw0_flip verified ... |
| DL326 | 2026-11-27 | Worker session | the InEKF follows PX4's EKF2 for a missing heading: yaw starts at 0 without a compass, ... |
| DL327 | 2026-11-27 | Worker session | heading_valid needs the alignment, so without a compass the position modes are refused ... |
| DL328 | 2026-11-27 | Worker | driver manifest: sensor entries become `[[chip]]` with `buses` and `measures`, family derived; generated code unchanged (ADR-0047 DM1) ... |
| DL329 | 2026-11-27 | Worker | `measures` is what the driver returns; `dies` unused before DM6; `hosts` only where read through (ADR-0047 DM1) ... |
| DL330 | 2026-11-27 | Worker | manifest sets `mag-small`, `mag-common`, `baro-common` (no MS5837); compass and barometer only; unused until DM2 ... |
| DL331 | 2026-11-27 | Owner | actuator outputs the PX4 way: any output any function, per-output values, protocol per timer group, actuator metadata for OxiDeck (ADR-0048, accepted) ... |
| DL332 | 2026-11-27 | Owner | ADR-0048 accepted: section 10 answered with every recommendation ... |
| DL333 | 2026-11-27 | Worker | an image compiles its board file's chips and `[drivers] external` sets; tiers gone (replaces DL224's `tier1` forwarding); host builds every driver (ADR-0047 DM2) ... |
| DL334 | 2026-11-27 | Worker | `[bus.*] external` (I2C only), boardlint set checks; GEPRC `mag-small`, Cubes `mag-common` + `baro-common` (ADR-0047 DM2) ... |
| DL335 | 2026-11-27 | Owner + worker | chips that change by batch: `type` then `alternatives`, probed by chip id at boot; GEPRC `baro0` dps310, bmp280 (ADR-0047 DM2) ... |
| DL336 | 2026-11-27 | Worker | `hotpath` baseline rewritten once: fewer IMU variants in the GEPRC step, 2479 to 2319 insns (ADR-0047 DM2) ... |
| DL337 | 2026-11-27 | Worker | `actuators.json` and `general.json` written at build from the board image; `COMPONENT_METADATA` on request with the general CRC (ADR-0048 AO1) ... |
| DL338 | 2026-11-27 | Worker | optional `[out.*] labels` (Cube AUX1..AUX6); one protocol per timer across groups, said in boardlint's refusal (ADR-0048 AO1) ... |
| DL339 | 2026-11-27 | Worker | output stage as a boot-time table: one DShot and one timer-PWM driver; PWM pulses 1000 us disarmed, Cube AUX now driven (ADR-0048 AO2) ... |
| DL340 | 2026-11-27 | Worker | `OUT1_FUNC`..`OUT16_FUNC` with motor codes 1..12; `Config::board_functions`; log schema 28 (ADR-0048 AO2) ... |
| DL341 | 2026-11-27 | Worker | `hotpath` baseline rewritten once: GEPRC step 39942 to 40218 instructions (ADR-0048 AO2) ... |
| DL342 | 2026-11-28 | Owner | GEPRC outputs keep the common layout and default `MOT_REV`; motor test over USB on a propeller-less bench (bench GP6) ... |
| DL343 | 2026-11-28 | Owner | rate integrator as PX4's rate loop: frozen while maybe landed, cleared only at disarm; ground wind-up kept ... |
| DL344 | 2026-11-28 | Owner | corrects DL342: the GEPRC keeps its OUT1..4_FUNC 2/3/4/1, which match its wiring; the board file keeps the common layout ... |
| DL345 | 2026-11-28 | Owner | GEPRC `ALLOC_AIRMODE` 0 (was 1): idle stays at `MOT_IDLE` on the ground (bench GP6; changes DL82's props-off bench value of 1 for the GEPRC) ... |
| DL346 | 2026-11-28 | Worker | `OUT_TIM1..8` protocol and rate per timer group, one DShot instance per rate, OneShot125 on APB1 timers (ADR-0048 AO3) ... |
| DL347 | 2026-11-28 | Owner | ADR-0045 accepted: board mounting in the vehicle, code merged and used on the bench (GP1, GP1b) ... |
| DL348 | 2026-11-28 | Owner | ADR-0033 accepted: second MCU family, BC7a to BC7i done; status line only ... |
| DL349 | 2026-11-28 | Owner | changes DL293: `docs/packages/` removed; package notes go to the bench pages and the ADRs' status lines and notes sections ... |
| DL350 | 2026-11-28 | Owner | Turkish file, folder and gate names renamed to English: `gates.sh`, gates `fmt licence forbidden size scenarios deps`, docs, ADR-0000..0014 slugs, `example-f405` ... |
| DL351 | 2026-11-28 | Owner | changes DL343 (ground) and the `AIRMODE` default: `LAUNCH_CTL` 1 (integrator at zero, P/D and airmode on while landed), `AIRMODE` 2, 8 s manual landing path ... |
| DL352 | 2026-11-28 | Owner | exception to DL57: Betaflight flight code read in a separate-reader, separate-writer clean room ... |
| DL353 | 2026-11-29 | Owner | yaw torque low-pass at a fixed 2 Hz (PX4 `MC_YAW_TQ_CUTOFF` default) against the small vehicle's yaw limit cycle ... |
| DL354 | 2026-11-29 | Owner | `core-autopilot` `lib.rs` and firmware `main.rs` split into topic modules, code moved only ... |
| DL355 | 2026-11-29 | Owner | crash protection: runaway take-off guard always on, `CRASH_AIR` (tilt cut-off, default 0: off, a change) and `CRASH_GND` (no take-off, impact, upside down; default 0) ... |
| DL356 | 2026-11-29 | Owner | one mode-number contract (`FlightMode::code`) and one `DO_SET_MODE` decoder for board and SITL; a malformed request is DENIED, never a disarm ... |
| DL357 | 2026-11-29 | Owner | kill and return switch bands `RC_KILL_LO`/`HI`, `RC_RTL_LO`/`HI` (default 1700..2100, HI 2100 open above; LO >= HI refuses arming; inactive without fresh RC); the return switch loses its hysteresis ... |
| DL358 | 2026-11-29 | Owner | arm switch band `RC_ARM_LO`/`HI` (default 1700..2100, HI 2100 open above; LO >= HI refuses arming); the arm switch loses its 1300/1700 hysteresis ... |
| DL359 | 2026-11-29 | Owner | gyro RPM notches (ADR-0021 stage 3): `GYRO_RPM_EN` (default 0), `GYRO_RPM_HMC` 3, `GYRO_RPM_MIN` 25 Hz; bypassed without a fresh reply (100 ms), below the minimum or near Nyquist ... |
| DL360 | 2026-11-29 | Coordinator | firmware version 0.1.0 from Cargo.toml plus git hash: `AUTOPILOT_VERSION` (148/520), a version line with the board image uid on connect, `fwstamp pack/apj --version` ... |
| DL361 | 2026-11-29 | Coordinator | `extras/esp32-sih`: the core with the simulated vehicle on an ESP32 (Xtensa), one core, two cores over `Smp` (its first run on silicon) and paced as a flight controller; all bit for bit the host's flight; outside the workspace and the gates ... |
| DL362 | 2026-11-29 | Owner, worker session | OxiBoot as the ESP32's second-stage bootloader (ADR-0042 "ESP32 family"): layout LE1, MCUboot container with a re-laid ESP app payload, a load plan in place of the vector check, `fwstamp esp-boot`; F405 OxiBoot unchanged ... |
| DL363 | 2026-11-29 | Worker session | ESP32 under OxiBoot: a firmware header asking for 80 MHz gets the CPU on the PLL at 80 MHz before the jump, as ESP-IDF's bootloader leaves it, with ESP-IDF's 80 MHz flash timing, each step read back and undone on a mismatch, the extra dummy cycles by read-back; QIO 80 paced at 1000 us as under ESP-IDF (ES7) ... |
| DL364 | 2026-12-01 | Worker session | Firmware family clean-up plan: 11 chip-family cfg lines into `platform-embassy`, 37 board-feature lines chosen by the board (image data or a board-file cfg); one sensor bring-up; F4 clocks in the MCU table; FRAM store out of the H7 `param_flash`; stages FC1..FC6 (ADR-0033) |
| DL365 | 2026-12-01 | Owner | Files are split by topic, not by line count: two topics, two files, however short; 800 lines is a warning to look again, not a limit (replaces DL354's 800-line trigger) |
| DL366 | 2026-12-01 | Owner, worker session | OxiBoot for the H7 family prepared without a board (BOOT-button H743, ROM DFU install, no option bytes, not the Cube): HSI48 USB, table-driven sectors, 32-byte held word, double ECC refuses, ECC-fault mark, caches off at the hand-over; F405 byte-identical (ADR-0042 "H7 family") |
| DL367 | 2026-12-01 | Worker session | Gates over every board file: `h7` folded into `size` (every board, its own regions), `hotpath` per board, `oxiboot` per family from the tables (absorbs OB-E3), bench script by board; stages G1..G6 (ADR-0049) |
| DL368 | 2026-12-01 | Worker session | One firmware build path (`tools/fw-build.sh <board>`) and a real `sizecheck` (ELF sections against `memory.x` or a layout region); numbers identical to the old gates (ADR-0049 G1) |
| DL369 | 2026-12-01 | Worker session | `size` builds every board file and checks it against its MCU's regions (F405: slot A); `FLASH_BUDGET_B`, `RAM_BUDGET_B` and the `h7` gate removed, 16 gates (ADR-0049 G2) |
| DL370 | 2026-12-01 | Worker session | `hotpath` per board: every building board against `tools/hotpath/baseline/<board>.txt` (GEPRC's moved unchanged, three new), `HOTPATH_BOARDS` removed (ADR-0049 G3) |
| DL371 | 2026-12-01 | Worker session | `nostd` and `oxiboot` take target and toolchain from each MCU table's `[[core]]`; ESP32 core entry with `toolchain = "esp"`, OxiBoot feature `xtensa-esp32` renamed `mcu-esp32`, OB-E3 absorbed (ADR-0049 G4) |
| DL372 | 2026-12-01 | Coordinator | OxiBoot H7: APB prescalers halved at voltage scale 3 (an `embassy_stm32::init` panic reset the chip in a loop); first bench on the Kakute H7 v1.5, H7-B0..B4 (ADR-0042) |
| DL373 | 2026-12-01 | Worker session | Holybro Kakute H7 board file from PX4's configuration, under OxiBoot (H7-AB), IMU and barometer by probe order; H7 table pins added; bench KH1..KH10 |
| DL374 | 2026-12-01 | Coordinator, worker session | H7 sensor setup tries a sensor's `alternatives` (IMU and barometer) as the F4 does; Kakute H7 v1.5 lists the chips measured first (ICM-42688-P, SPA06); BMI270 driver dropped |
| DL375 | 2026-12-01 | Worker session | One parameter store over media chosen by data: board file `[storage.params]` first, else the MCU table's internal flash (H7 sectors 15 and 14); save timing from the store's bank; format 3 written on every medium with the medium's unit, format 2 read only; background erase of the spare slot where it does not stall; stages PS1..PS5, FC5 absorbed (ADR-0050, Proposed) |
| DL376 | 2026-12-01 | Worker session | Store `Flash` gains the program unit, a fallible read and unit programs; format 3 written (48 B trailer with a 4-byte unit, 96 B with 32), format 2 read only; torn ECC word = incomplete save; `erase_spare` for the background erase (ADR-0050 PS1) |
| DL377 | 2026-12-01 | Worker session | Parameter defaults from the board file: `[params]` compiled into the board's firmware and checked at build; firmware < board < stored; a Save writes only changes (`OXP3`); reset to board defaults; safety lines flagged and listed; stages BD1..BD5 (ADR-0051, Proposed) |
| DL378 | 2026-12-01 | Owner | ADR-0051 answers: safety parameters allowed in a board file, flagged and listed on the bench page; boot line "N board defaults changed since the last Save" (BD1); OxiDeck shows only the board's default |
| DL379 | 2026-12-01 | Worker session | Battery cell count fixed from the first arming: counted and raised only disarmed and before the first arming; a voltage above the count is `SensorRejected` (new `SensorKind::Battery`), not a recount (first flight) |
| DL380 | 2026-12-01 | Worker session | Manual take-off by the IMU's lift-off cue (roll-pitch rate above 8 deg/s for 0.2 s) beside the old paths; manual landing not while rotating above 20 deg/s or in free fall, PX4's maybe-landed conditions (first flight) |
| DL381 | 2026-12-01 | Worker session | changes DL343 (ground): rate integrator held at zero while landed in every mode and at any throttle, integrating from the detected take-off (first flight) |
| DL382 | 2026-12-01 | Worker session | Fixed wing as the second class and the board/vehicle split: `[board] classes` with class features and a boot check, the vehicle as parameters (`FRAME_CLASS`, `FW_AIRFRAME`), class tag per parameter group, Manual then Stabilize, no airspeed sensor at first; stages FW1..FW9 (ADR-0052, Proposed); amends ADR-0046 |
| DL383 | 2026-12-01 | Owner | ADR-0052 answers: the conventional airframe is the standard (default `FW_AIRFRAME`, first SITL plant); an extensible airframe structure is required, a layout being a table entry chosen by data (FW2); the other recommendations accepted as starting points |
| DL384 | 2026-12-01 | Worker session | ADR-0052 FW1: `[board] classes` (absent = multirotor) checked by boardlint (names only), one `class-<name>` firmware feature per class from `fw-build.sh`, image record only when not multirotor alone, boot fault for a class not built; `group!` class tag, multirotor groups tagged, paramgen class column |
| DL385 | 2026-12-01 | Owner | ADR-0052 FW1: no refusal or warning for a class because of the output count ("limiting by outputs can block experimental work"); unknown and repeated names still refused; several classes switch by parameter on a capable board, a small board needs a new build |
| DL386 | 2026-12-01 | Worker session | USB re-attach (soft disconnect, 250 ms) when the IN direction stays stopped 3 s while a host is there; the IN cancel clears a stale NAK-effective flag first |
| DL387 | 2026-12-01 | Worker session | ADR-0052 FW2: `Vehicle::Plane` behind the `plane` / `class-plane` features, airframe as a table entry (conventional default, flying wing, V-tail) mixed by the allocation; Manual, glide in other armed modes, kill stops the motor only; `FW_AIRFRAME`, `FW_TRIM_*`, `FRAME_CLASS` -1; `MAV_TYPE` 1; multirotor code still in every build |
| DL388 | 2026-12-01 | Worker session | A refused compass resets the heading only when believable: a consistency window (innovation, strength, yaw swept), distrust after an inconsistent one until a tested turn, reset to the window's mean only when slow, with GNSS only at rest on the ground; every reset announced with its size (`HeadingReset { delta_deg }`), a compass kept out reported once (`CompassInconsistent`) |
| DL389 | 2026-12-02 | Owner, through the coordinator | Release files per board: without the bootloader, and with it from address 0 where the board is on an OxiBoot layout (`tools/release.sh`, `target/release/<uid>/`, manifest); local board pages generated into `site/boards/` (`tools/release/site.pl`) |
| DL390 | 2026-12-02 | Owner, coordinator | ADR-0053: the later classes' layout fixed, not started: rover (boats a rover frame), sub, VTOL each a skeleton folder behind an off feature, a reserved board bit outside `NAMES`, prefixes `RV_`, `SUB_`, `VT_`, stages R1.., S1.., V1..; helicopter and airship candidates; amends ADR-0046 |
| DL391 | 2026-12-02 | Coordinator | The `docs` gate fails on merge-conflict markers left in `docs/`, `*.md` or `*.toml` (`git grep` over tracked files) |
| DL392 | 2026-12-02 | Worker session | The Cube's ICM-20948/AK09916 driver checked against the datasheet and PX4: right; the strength following the attitude is a chip-fixed hard iron offset (~0.67 G); overflows now counted on the status line (`err N/M`), raw-word tests |
| DL393 | 2026-12-02 | Worker session | On the ground without GNSS (PX4 EKF2): ungated zero velocity and zero gyro rate at rest, fixed position 0.5 m with a reset when refused, accelerometer bias limit 0.4 m/s², no bias learning in hard manoeuvres, tilt reset to gravity at rest, a distrusted compass not fused; restarts announced with reason and count, GNSS position resets as `PositionReset` |
| DL394 | 2026-12-03 | Owner | ADR-0054 (proposed, rewritten): an open door for neural networks, not a plan of use cases (owner's direction 2026-12-03): OxiBus snapshot and result topics, a standard versioned observation vector, bounded ports, results as logged inputs, zero cost without NN as a gate; `core-nn`/`nngen` an optional reference runner; stages NN1, NNa..NNd |
| DL395 | 2026-12-03 | Worker session | ADR-0054 NNa built behind the cargo feature `nn` (off: images unchanged) and `NN_ENABLE` (0: one branch): observation vector schema 1, `NnResult`, five ports with `port_tests!`, the `NN` group, port events as status bits, log schema 31 tails; `--nn-recompute` and feature extraction later |
| DL396 | 2026-12-03 | Worker session | `nngen` reads `model.onnx` with its own protobuf reader (no new crate), only the runner's subset (Gemm, MatMul+Add, Relu, Clip -1..1, Identity, Flatten); metadata from a `model.json` without `layers` |
| DL397 | 2026-12-03 | Worker session | ADR-0054 NNb: NN-capable images from the `[nn]` budget (feature `nn` by `fw-build.sh`, `when = "nn"` manifest entries), the NN executor on the second `swi` at 0x80 (F405 `UART5`, H743 `CEC`), the reference runner there, `NN_<PORT>_SRC`, ports out of line, hashes on 24 bits |
| DL398 | 2026-12-03 | Worker session | ADR-0054 NNc: `OXI_NN_SNAPSHOT` #54600 and `OXI_NN_RESULT` #54601 (own dialect), sent at `NN_TX_HZ`, results as instance 1, the same on `sim-runner --mavlink`; Python client as text in the guide |
| DL399 | 2026-12-03 | Worker session | Hardware in the loop (ADR-0055, proposed): build feature `hil` with no motor output code (checked on the ELF), sensors from `platform-hil` behind the existing IMU device and topics, `common.xml` HIL messages, the board's loop the clock with a fixed host delay and a jitter buffer, `sim-runner --hil`; stages HL1..HL7 |

## DL400 to DL499: [`decisions/dl-400-499.md`](decisions/dl-400-499.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL400 | 2026-12-03 | Owner | HIL (ADR-0055) kept as a decision, not coded for now; optional vehicle profile (HL8, motors still off); PX4 comparison in the ADR |
| DL401 | 2026-12-03 | Worker session | F405: CPU-only zero-initialised statics (`log::RING`, `log::STREAM`) in the CCM RAM through `[[memory]] cpu_statics`, zeroed in `__pre_init`; stack room 19 -> 43 KB |
| DL402 | 2026-12-04 | Worker session | Navigation (ADR-0056, proposed): a vehicle-independent navigator module in the step, owning home, mission execution, Return, Land, hold/loiter, take-off and the fence reaction's routing, output a PX4-like previous/current/next set-point triplet (local NED and `_1e7`, no `f64`), class differences by a `NavProfile`; today's multirotor code moved behind it with bit-identical scenario logs; stages NV1..NV7 |
| DL403 | 2026-12-04 | Owner | ADR-0056 accepted with its six recommendations; conditions: strict simulation testing of every stage (7a) and every choice documented and changeable (7b) |
| DL404 | 2026-12-04 | Worker session | ADR-0052 FW4: the plane plant in the SITL (layout table equal to the core's, trainer and flying wing), hand launch, `--vehicle plane`, Manual scenarios |
| DL405 | 2026-12-04 | Coordinator | Plane pitch stick: forward is nose down, as on the multirotor and in PX4 (FW2 had it reversed) |
| DL406 | 2026-12-04 | Coordinator | Firmware builds share one target directory per MCU across checkouts (`target/fw-cache/<mcu>`); outputs copied per board |
| DL407 | 2026-12-04 | Worker session | ADR-0056 NV1: navigator module holding home, mission progress and Return, moved without a behaviour change (80 scenario logs byte-equal); scenario `mission` event and two mission scenarios |
| DL408 | 2026-12-04 | Worker session | ADR-0052 FW5: plane Stabilize in PX4's fixed-wing shape (attitude P, turn coordination, rate PI+FF), 22 `FW_*` parameters, no rate limits (store 193/194) |
| DL409 | 2026-12-04 | Worker session | ADR-0052 FW5: plane AltHold/PositionHold fly Stabilize; failsafe modes fly hold, circle, glide; Land on the circle's timer, battery glides at once |
| DL410 | 2026-12-04 | Worker session | ADR-0052 FW5: an armed plane counts as in the air (`landed` cleared, no plane landed detection until navigation); no attitude: motor off, surfaces at trim |
| DL411 | 2026-12-04 | Worker session | ADR-0052 FW5: Stabilize and failsafe scenarios on both airframes; one estimator reset allowed in bank scenarios; kill tested in the core only |
| DL412 | 2026-12-04 | Worker session | ADR-0052 FW5: the multirotor tilt cut-off does not run for a plane |
| DL413 | 2026-12-04 | Worker session | Log frame limits grow for the FW5 parameters (stopgap): `RECOMMENDED_BUF` 5120, `MAX_FIRMWARE_FRAME` 4096 / 5120 with the network door |
| DL414 | 2026-12-04 | Worker session | Log schema 33: the header's parameter table in `PARAMS` frames of 23 entries; the largest firmware frame no longer grows with the table; replaces DL413 |
| DL415 | 2026-12-04 | Coordinator | dl-assign refuses a malformed placeholder (a label with a hyphen) in every mode, so the docs gate catches it |
| DL416 | 2026-12-04 | Worker | The `size` gate checks the stack room of every board against one minimum (`STACK_MIN_B`, 32 KiB) and prints it |
| DL417 | 2026-12-04 | Owner | HIL is PX4's HITL: ADR-0055 accepted with `SYS_HITL` (0/1, 2 reserved for SIH) in one image, outputs off, vehicle as it flies, battery simulated on the board; replaces DL399's build feature and DL400's profiles; HL1 messages done |
| DL418 | 2026-12-04 | Owner, coordinator | Navigation to cover PX4's capabilities: plan ADR-0057 (proposed), stages NP1..NP13 on the ADR-0056 navigator, five open questions |
| DL419 | 2026-12-04 | Owner | ADR-0057 accepted with its five recommendations; implementation starts with NP1 |
| DL420 | 2026-12-04 | Worker session | ADR-0052 FW7: the JSBSim flying wing `oxiwing` (FW4 numbers, servo lag, hand launch in the adapter) and the plane profile in the `jsbsim` gate, checked by sim-runner on the true attitude |
| DL421 | 2026-12-04 | Worker session | ADR-0056 NV2: set-point triplet and `NavProfile` in `core_types::nav`; the multirotor takes `current` as its target when the navigator sets a new point; 95 scenario logs byte-equal |
| DL422 | 2026-12-04 | Worker session | NP1: the core's mission in storage its owner lends at init, sized from the MCU table's `[plans]` (firmware static, SITL allocation); `MAX_MISSION_ITEMS` gone, `Autopilot` no longer `Clone` |
| DL423 | 2026-12-04 | Worker session | NP1 capacities: F405 256 mission / 64 fence / 16 rally, H7 1000 / 128 / 32; the medium may lower them (Cube FRAM: 458 mission items) |
| DL424 | 2026-12-04 | Worker session | NP1: plans kept in the Cube's FRAM after the parameter slots, two slots per plan, header last; none on the F405 yet; SITL `--plans FILE` |
| DL425 | 2026-12-04 | Worker session | NP1: one mission protocol for board and SITL in `oxi_report::plans`, types 0, 1, 2; `AUTOPILOT_VERSION` announces the mission, fence and rally bits |
| DL426 | 2026-12-04 | Worker session | ADR-0052 FW8: the plane's AltHold, an energy controller without airspeed (pitch on the height, throttle around `FW_THR_TRIM` plus the climb's energy, climb and pitch capped at low throttle), and launch detection off by default |
| DL427 | 2026-12-04 | Worker session | ADR-0052 FW8: the JSBSim plane profile adds launch detection and an AltHold hold and climb; the gate's wing run is 72 s |
| DL428 | 2026-12-04 | Worker session | ADR-0054: `NN_STRICT` 1 refuses an arm for an active port that is not fed, fed by another model or over its budget (`NnModelMismatch`, `NnBudget`, `NnNoSource`); 0, shadow and off never refuse |
| DL429 | 2026-12-04 | Worker session | ADR-0054 NNe part: the per-port boot check in the core over the image's runner and budget; the firmware routes no result to a failing port and says `NN off: <port> <why>` once |
| DL430 | 2026-12-06 | Worker session | ADR-0058 RC1: memory regions say what they offer (`offers = ["cpu_only"]`); CPU-only statics placed by attribute, falling back to the data region; replaces `cpu_statics` (DL401), placement unchanged |
| DL431 | 2026-12-04 | Worker session | NP4: modes 9 Hold and 10 Takeoff, the Mission branch without items; position and home needed; Mission's failsafes |
| DL432 | 2026-12-04 | Worker session | NP4: the Takeoff mode climbs to `TKO_ALT_MAX` (or holds a higher height), then Hold; `NAV_TAKEOFF` unchanged |
| DL433 | 2026-12-04 | Worker session | NP4: `DO_REPOSITION`, `DO_CHANGE_ALTITUDE` enter Hold; refused on the ground (`OnGround`), below home, beyond the fence; `COMMAND_INT`; one decoder |
| DL434 | 2026-12-04 | Worker session | NP4: log wire tags appended for the modes, the reason and the two commands; schema version kept |
| DL435 | 2026-12-05 | Worker session | NP6: fence plan polygons and circles, inclusion and exclusion, measured in `core_compliance::zones` as a third zone slot; PX4's rule; cylinder kept |
| DL436 | 2026-12-05 | Worker session | NP6: the fence plan reaches the core as `Inputs::fence` into lent storage; firmware `try_lock` on a version flag; whole polygons checked at upload; STEP tag bit 1 |
| DL437 | 2026-12-05 | Worker session | NP6: `GF_PREDICT` 1 judges the plan where the vehicle would stop; a plan breach ends a margin back inside; cylinder not predicted |
| DL438 | 2026-12-05 | Worker session | NP6: arming outside the fence refused as `OutsideFence` (29), before `ComplianceDenied` |
| DL439 | 2026-12-07 | Coordinator | A geofence breach first seen armed on the ground is acted on at take-off; on the ground the event only |
| DL440 | 2026-12-07 | Coordinator | 20 consecutive regressed stamps re-anchor the step's clock and pull the kept times back; a forward jump no longer freezes the step |
| DL441 | 2026-12-07 | Coordinator | The ROM loader's address from the MCU table through `layout.rs`; no section, no ROM-loader command |
| DL442 | 2026-12-07 | Coordinator | F4 SPI flag waits bounded (20 000 polls), `SpiTimeout` as on the H7 |
| DL443 | 2026-12-07 | Coordinator | `fmt` and `lint` cover the firmware and platform crates; `size` and `hotpath` fail when nothing was measured |
| DL444 | 2026-12-07 | Coordinator | `core-autopilot` `tests.rs` split by topic into `tests_<topic>.rs` (moves only) |
| DL445 | 2026-12-08 | Owner | Gemstone O1 (TI AM67A) as a third MCU family: flight controller on the MAIN R5F, Linux as flight computer, MCU R5F supervisor later (ADR-0059) |
| DL446 | 2026-12-09 | Worker | K3 pins are pads (named in the MCU table, coded by index); EPWM modules are output timers; a table without `[dma]` places no DMA (ADR-0059 K1) |
| DL447 | 2026-12-09 | Worker | K3 absence files on the STM32 surface (ADR-0059 K2) |
| DL448 | 2026-12-09 | Worker | The K3 board image is linked into the firmware (ADR-0059 K2) |
| DL449 | 2026-12-09 | Coordinator | MAVLink transports in family files; K3 refuses reboot commands (ADR-0059 K2) |
| DL450 | 2026-12-09 | Worker | K3 sensors through the H7's bring-up, now shared; the compass beside the IMU (ADR-0059 K3) |
| DL451 | 2026-12-09 | Worker | LPS22DF SPI driver from ST's datasheet (ADR-0059 K3) |
| DL452 | 2026-12-09 | Worker | Log destination `host`: the log over its own RPMsg endpoint into Linux files (ADR-0059 K6) |
| DL453 | 2026-12-09 | Worker | H757: USB kernel clock from PLL3 Q (48 MHz), not HSI48 (D+ never came up with HSI48 on the Cube Orange+) |
| DL454 | 2026-12-09 | Worker | Cube Orange+ stage P7: the H757's M7 image (`init_primary`, direct SMPS from the board image, option-byte line), loaded through the shipped bootloader (board id 1063) |
| DL455 | 2026-12-09 | Worker | P8a: the M4 image from its own manifest `crates/firmware-m4`, released by the M7, `SharedData` in SRAM4; bench-only `bench-rescue` |
| DL456 | 2026-12-09 | Worker | H757 `[shared]`: the first 1 KB is the HAL's (`hal_bytes`: embassy's `SharedData`, the M4 alive word, the core time), the bus starts after it |
| DL457 | 2026-12-09 | Worker | ICM-45686 driver (polled, 1600 Hz, data registers read directly, filter off); the Cube Orange+'s IMUs are ICM-45686 |
| DL458 | 2026-12-09 | Worker | The `ak09916` driver also takes the AK09918 (`WIA2` 0x0C); the Cube Orange+'s internal compass is `mag0` on I2C4 |
| DL459 | 2026-12-09 | Worker | P8b: the Cube Orange+'s GNSS task on the M4, its four topics over the `Shm` lane; `gnss_health` replaces four statics on every board; the M7 formats the region, publishes its core time, says when its pins are set up |
| DL460 | 2026-12-09 | Coordinator | `k3-bridge` sends a first non-MAVLink message up so a listening ground station gets frames |
| DL461 | 2026-12-09 | Coordinator | The Gemstone O1 starts oxipilot and `k3-bridge` at boot through a systemd user unit |
| DL462 | 2026-12-11 | Worker | RC back in Mission resumes the item it was on |
| DL463 | 2026-12-11 | Worker | Armed, a battery reading under 2.5 V is ignored, the cell count kept |
| DL464 | 2026-12-11 | Worker | A 2D GNSS reset keeps the height |
| DL465 | 2026-12-11 | Worker | Arm and return switches forgotten while RC is lost |
| DL466 | 2026-12-11 | Worker | A mode change ends the take-off ramp; climb integrator reset from manual modes |
| DL467 | 2026-12-11 | Worker | A fence breach after the pilot left the battery action is acted on |
| DL468 | 2026-12-11 | Worker | Compliance holds a breach per zone slot |
| DL469 | 2026-12-11 | Worker | EKF delta velocity rotated with the updated attitude |
| DL470 | 2026-12-11 | Worker | Saturated horizontal velocity integrator may unwind |
| DL471 | 2026-12-11 | Worker | Re-anchor reaches the estimator, Remote ID, gyro calibration and plane timers |
| DL472 | 2026-12-11 | Worker | An all-ones IMU read (SPI MISO stuck high) is `BusStuckHigh`, not a sample |
| DL473 | 2026-12-11 | Worker | H7 USART with `OVRDIS`; H7 DMA stream flags cleared before `EN` |
| DL474 | 2026-12-11 | Worker | A K3 RTI watchdog that does not start is a boot fault: arming refused |
| DL475 | 2026-12-11 | Coordinator | Core layout: `step()` tests in `tests/`, the multirotor control step in `multirotor/`, `core-control` and `core-estimator` roots split by topic (code moved only) |
| DL476 | 2026-12-11 | Worker | Platform layer: one MCU family per folder (`f4/`, `h7/`, `k3/`), the root only family-neutral; a capability the MCU lacks is absent at build time, first bidirectional DShot capture (`oxi_dshot_capture` from `gpio_dma`) |
| DL477 | 2026-12-11 | Worker | The platform layer never depends on `oxi-drivers`: the H7 FRAM parameter store moves to the firmware (`param_fram.rs`) |
| DL478 | 2026-12-11 | Worker | Firmware `src/`: thin crate roots, one folder per target mounted as `crate::target`, explicit imports, `build.rs` split into `build/memory.rs` and `build/placement.rs` |
| DL479 | 2026-12-15 | Owner | Comparison with PX4 SITL (SIH, WSL) in a harness outside the repository; confirmed bugs fixed without waiting |
| DL480 | 2026-12-15 | Owner | A 2D GNSS fix keeps the horizontal position in use (PX4 refuses it): a deliberate difference |
| DL481 | 2026-12-15 | Worker | Interim ahead of ADR-0041 E5: the heading is true; declination from the world magnetic model at the GNSS position, `EKF_MAG_DECL` without one |
| DL482 | 2026-12-15 | Worker | A frozen compass (unchanged while the gyro turns) is not fused; what it taught the filter is undone; the gyro bias limit stays |
| DL483 | 2026-12-15 | Worker | In a GNSS-aided hover a consistent compass that agrees with the world model and comes back after silence may reset the heading |
| DL484 | 2026-12-15 | Worker | A barometer or GNSS height refused for long is reset or re-anchored to GNSS, so the height never loses both sources; continuous baro bias left to the EKF2 port |
| DL485 | 2026-12-15 | Worker | `NAV_TAKEOFF` with a position climbs in place in the Takeoff mode, then Hold; AltHold without one |
| DL486 | 2026-12-15 | Worker | An automatic take-off request not seen leaving the ground within 5 s, with no climb asked, is landed again (idle disarm, ground link loss) |
| DL487 | 2026-12-15 | Worker | `LAND_CRAWL_ALT`/`LAND_CRAWL_VEL`: PX4's crawl band with a valid downward range sample (`Inputs::range`); nothing feeds it yet |
| DL488 | 2026-12-15 | Worker | The blind descent does not go to idle on its time bound while the IMU shows the air (finding 005) |
| DL489 | 2026-12-16 | Worker | Missions fly at `MIS_VEL_CRUISE` (5 m/s) and take `DO_CHANGE_SPEED` as an item and a command (-1: no change), within `POS_VEL_MAX` and `POS_ACC_HOR` |
| DL490 | 2026-12-16 | Worker | `BAT_EMERG_V`: a battery emergency level under critical lands in place (Return included) and refuses arming on that pack |
| DL491 | 2026-12-16 | Worker | A refused barometer that agrees with refused GNSS heights resets the height at once, before its validity lapses |
| DL492 | 2026-12-16 | Worker | The F4 parameter store keeps 5120 B for the core's table (243 parameters): a plane image with the NN door (209) now builds within the F405 stack minimum; the H7 FRAM keeps 4096 (finding 006) |
| DL493 | 2026-12-18 | Worker | The mavlink, log, plain, logdec and sim-runner files over 900 lines are split by topic, moves only; public paths kept by re-exports |
| DL494 | 2026-12-18 | Worker | Board, driver and firmware files split by topic (lint, image, placement, mcu, mcuboot, link; two test files moved beside their modules), code moved only; `build/gen.rs` and the ICM-20948 compass driver stay whole |
| DL495 | 2026-12-18 | Worker | Eleven large core files split by topic, code moved only: core-autopilot `battery`, `lib`, `params`, `tests/fence`; core-estimator `lib`, `tests`, `ekf/filter`, `ekf/tests_e3`; core-vehicle `lib`; params `store`, `store/tests` |
| DL496 | 2026-12-18 | Worker | A plane fixture board (`example-wing`) in the gates' board set; the STM32 firmware reports its stack high-water mark (painted stack, bounded scan in an I/O task) |
| DL497 | 2026-12-18 | Worker | Plane navigation (ADR-0060 PN1): NPFG-shaped guidance on the ground velocity, Hold/Mission/Return as circles and legs through the navigator profile, RC loss with a position to Return |
| DL498 | 2026-12-18 | Worker | `logdec` and `replay` are built with the plane class, so a plane log decodes and replays (it was refused as "a header does not decode") |
| DL499 | 2026-12-18 | Worker | CPU-only statics with an initial value (`.data.oxi_cpu.*`) go to the CPU-only region, copied at start-up; the F405 log step queue and plans storage move to CCM (+28.6 KB stack) |

## DL500 to DL599: [`decisions/dl-500-599.md`](decisions/dl-500-599.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|

## DL500 to DL599: [`decisions/dl-500-599.md`](decisions/dl-500-599.md)

| Id | Date | Who | Decision (start of the row) |
|---|---|---|---|
| DL500 | 2026-12-18 | Worker | Plane take-off and landing (ADR-0060 PN2, PN3): the take-off waits for the throw and climbs out on its heading, a straight or circling landing with a flare, landed detection and disarm, Return descends to `RTL_DESCEND_ALT`, a critical battery returns |
| DL501 | 2026-12-18 | Worker | A fixed wing without GNSS: no drag model, and in the air faster than 5 m/s the fixed position taken where it is (it only bounds the variance); the trainer no longer flies into the ground in Stabilize |
| DL502 | 2026-12-18 | Worker | Plane navigation fixes after the PX4 comparison: a bounded circle trim holds `NAV_LOITER_RAD`, the landing's ground is home less `FW_LND_HOME_AGL`, the flare's sink law does not balloon; the 90-degree turn is left (PX4's switching, the speed differs) |
| DL-new | 2026-12-21 | Owner | The oxipilot, oxideck and embassy-k3 repositories are public with their history as it is; embassy-k3 is Apache-2.0 alone |
