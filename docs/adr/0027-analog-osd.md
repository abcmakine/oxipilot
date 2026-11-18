# ADR-0027: Analog OSD on a MAX7456, its settings as a MAVLink component of their own

**Status:** Accepted
**Date:** 2026-11-18

## Context

Roadmap E21. The GEPRC F405 has a MAX7456 character-overlay chip between
the camera and the video transmitter (SPI1: PA5/PA6/PA7, chip select PA4,
nothing else on that bus; INAV's target for the board, reading log
2026-11-18). An FPV pilot needs the flight data in the goggles: battery,
mode, armed state, why arming is refused, flight time, height, climb
rate, throttle, RC link, satellites, a horizon and a crosshair. The ground
station (OxiDeck) must be able to read and move the layout.

Constraints from what exists:

- **The control step must not change** (ADR-0002, ADR-0026). Everything
  the OSD shows is already published by the control loop (`OUTPUTS`) or by
  the I/O tasks (battery, RC, GNSS, the pre-arm answer).
- **Board facts only in the board file** (ADR-0008): bus, chip select,
  clock and the chip's presence come from `boards/*.toml` and the board
  image; a board without the chip is unaffected.
- **The core's parameter table is nearly full** (work-packages, "Room left
  in the parameter stores"): the log header holds 1905 of 2048 B (about six
  more parameters), the flash store 93 of 97 entries. A layout of 15
  elements plus two settings does not fit and should not: the core
  computes nothing from it.
- **No font upload in this version.** The chip keeps the font it was
  loaded with (on this board Betaflight's).

## Decision

1. **Driver** `oxi_drivers::osd::max7456` (GPL, with the other drivers)
   against the HAL `SpiDevice`: detect by OSDM's reset value `0x1B`,
   software reset, configure (standard, OSD on, automatic black level with
   the factory trim kept), a periodic check (VM0 as configured, STAT), and
   `flush`: writes only the cells that differ from what the chip shows, in
   auto-increment runs, at most `TX_MAX` = 128 bytes per chip-select period
   and a byte budget per call. Host-tested on a trace and on a model of the
   chip fed by the byte stream.
2. **Layout and settings** in a new crate `oxi-osd` (GPL, `no_std`, no
   allocation, host-tested): the settings table, the glyph rules and the
   renderer from a `Snapshot` of published data into a 30 x 13/16 screen.
3. **Board record** `[osd] type = "max7456", bus, cs, spi_hz` (default and
   maximum 10 MHz); boardlint requires a known chip, an SPI bus that no
   sensor shares (the OSD is written from an I/O task that a sensor read
   could interrupt mid-transfer) and a free chip-select pin. The image gets
   an optional record `TAG_OSD` (bus index, cs, chip, clock in kHz; 5
   bytes), present only on a board with the section, as `TAG_BDSHOT_CAPTURE`
   (ADR-0025). Adding `[bus.spi1]` to the GEPRC file left every existing
   solver pick unchanged (motor DMA, both bidirectional DShot captures).
4. **Firmware task** `firmware::osd` on the I/O executor: probe (again every
   5 s while the chip does not answer, no retry loop), reset, configure;
   then 10 frames a second: render into RAM, flush at most 4 x 128 bytes
   with a yield between the calls. Once a second the check: VM0 no longer
   reads back (brown-out, the chip reset alone) starts over and repaints;
   with `OSD_VIDEO` 0 a camera of the other standard seen in two checks in
   a row reconfigures (no camera: PAL, the chip's internal sync keeps the
   overlay on a black screen). The longest flush call is measured and shown.
5. **Settings storage (the constraint): a table of the platform's own.**
   `oxi_osd::settings` is an `oxi_params::ParamSet` with its own
   definitions, not part of the core's table and not in the log header. It
   is stored in its own record in the parameter sector, right after the
   core's (`param_flash::OSD_BASE` = 0x080C0800, 512 B kept, 367 B used),
   with the same blob format. The sector is erased as a whole, so every
   Save writes both records, from the same reset-surviving pending buffer
   (grown by 516 B). A record that is missing or damaged loads defaults.
6. **Ground-station contract:** the standard MAVLink parameter protocol
   addressed to **component 157** (`MAV_COMP_ID_OSD`) of the vehicle's
   system; see below.
7. **Status line** in the 1 Hz rotation on a board with an OSD record:
   `osd pal auto cam frames N re R spi Mus`.

### Ground-station contract (MAVLink 2)

- **Addressing.** `PARAM_REQUEST_LIST`, `PARAM_REQUEST_READ` and
  `PARAM_SET` with `target_system` 1 and `target_component` **157** go to
  the OSD table; the replies are `PARAM_VALUE` from system 1, component 157.
  A broadcast (`target_component` 0) is answered by the autopilot
  (component 1) only, as before. Component 157 sends no `HEARTBEAT`: a
  ground station that takes the first heartbeat's component as the vehicle
  must not pick the OSD. A ground station must keep parameters per
  component (OxiDeck today keys `PARAM_VALUE` by index alone: the OSD's
  index 3 would overwrite the autopilot's index 3).
- **Parameters** (all `MAV_PARAM_TYPE_INT32`, the integer C-cast into
  `param_value` like the core's; `param_count` 18):

  | Index | Name | Range | Default | Meaning |
  |---|---|---|---|---|
  | 0 | `OSD_VIDEO` | 0..2 | 0 | 0 the camera's standard (PAL without a camera), 1 PAL, 2 NTSC |
  | 1 | `OSD_FONT` | 0..1 | 0 | 0 ASCII glyphs only; 1 also the Betaflight font's horizon bars `0x80..0x88` and crosshair `0x72..0x74` |
  | 2 | `OSD_NAME_POS` | packed | (11, 1) shown | `OXIPILOT` |
  | 3 | `OSD_BATV_POS` | packed | (1, 1) shown | pack voltage `16.4V` |
  | 4 | `OSD_CELLV_POS` | packed | (1, 2) shown | cell voltage `4.10V` |
  | 5 | `OSD_MODE_POS` | packed | (1, 10) shown | flight mode while armed |
  | 6 | `OSD_ARM_POS` | packed | (1, 11) shown | `ARMED` / `DISARMED` |
  | 7 | `OSD_WARN_POS` | packed | (1, 12) shown | warning line (28 characters) |
  | 8 | `OSD_TIME_POS` | packed | (24, 1) shown | armed time `MM:SS` |
  | 9 | `OSD_ALT_POS` | packed | (22, 10) shown | height `A 12.3M` |
  | 10 | `OSD_VSPD_POS` | packed | (22, 11) shown | climb rate `VS 1.2` |
  | 11 | `OSD_THR_POS` | packed | (1, 9) shown | throttle stick `THR 45` |
  | 12 | `OSD_LINK_POS` | packed | (22, 2) shown | `RC 100`, `RC OK`, `RC LOST`, `NO RC` |
  | 13 | `OSD_GPS_POS` | packed | (1, 3) shown | `SAT 12 3D` (blank without a GNSS port) |
  | 14 | `OSD_HDG_POS` | packed | (22, 3) shown | `HDG 123` |
  | 15 | `OSD_AHI_POS` | packed | (14, 6) shown | horizon centre (9 columns, rows -4..+4) |
  | 16 | `OSD_CROSS_POS` | packed | (14, 6) shown | crosshair centre (3 columns) |
  | 17 | `OSD_STATUS` | read-only | - | 0 no OSD on this board, 1 starting or the chip does not answer, 2 drawing without a camera, 3 over a PAL camera, 4 over an NTSC camera |

  Positions are (column, row).
- **Packing.** `value = shown * 1024 + row * 32 + column`: bits 0..4
  column 0..29, bits 5..9 row 0..15, bit 10 shown; 0..1535. A value with a
  column past 29, a row past 15 or any bit above 10 is refused. Rows count
  on PAL's 16; on NTSC (13 rows) a row past 12 is drawn on row 12. The
  default layout uses rows 1..12 only, so it is the same on both.
- **Changes** take effect at once (the next frame, within 100 ms). The
  answer to every `PARAM_SET` is the `PARAM_VALUE` in effect: a refused
  value comes back unchanged. `OSD_STATUS` is answered and never changed.
  Unknown names are not answered.
- **Save** is the autopilot's: `COMMAND_LONG` `MAV_CMD_PREFLIGHT_STORAGE`
  (245) with param1 1 to component 1 (also accepted addressed to 157; the
  `COMMAND_ACK` comes from component 1). It saves the core's table and the
  OSD table together across a reset, refused while armed, as today. Without
  a Save the OSD settings are lost at the next power cycle.

## Options weighed

**(a) Core parameters, one per element.** 17 entries: the log header
would need about 360 B it does not have (143 B left), and the store 17
entries it does not have (4 left). Rejected: it would force restructuring
both stores, and it puts settings the core never reads into every log and
replay.

**(b) Core parameters with several elements packed per value** (three
elements in 30 bits). Six or seven entries: still all of the header's
room, and a ground-station page that must unpack mixed values. Rejected.

**(c) A separate OSD record on the external log flash** (W25Q). Not every
board has one (the Crazyflie has none), a log erase would have to spare
it, and it would be written by the log writer in thread mode. Rejected.

**(d) Its own flash sector.** Sector 11 holds the board image; the
firmware region is sectors 0..9. A second 128 KB sector for 367 bytes,
and a second erase path. Rejected for the same sector with two records.

**(e) A custom MAVLink message or a `PARAM_EXT` table.** OxiDeck already
speaks the plain parameter protocol; a second component reuses it with a
different target. Rejected.

## Consequences

- Flash +11408 B, RAM +2620 B (GEPRC, default build; work-packages size
  row). The control step's code: the `hotpath` gate passes with the
  baseline unchanged; `TIM6_DAC` itself is 15 instructions longer (2260 to
  2275, inside the gate's 2 %), register allocation only: the step's
  instructions are the same, the data layout moved (shown by disassembly;
  removing the task's render, outputs read and ticker did not remove it).
- One Save writes both records. Roadmap E1 (two slots with a sequence
  number) must cover the OSD record too.
- The OSD is not replayed and not logged: it changes nothing the core
  computes, so ADR-0006 is untouched.
- Font upload (CMM/CMAH/CMAL/CMDI), blinking, a configurable craft name
  (MAVLink has no string parameter), units other than metric and the
  stick menu are not in this version.
- The next OxiDeck job: an OSD page that requests component 157's list,
  keeps those parameters apart from the autopilot's, moves elements on a
  30 x 16 grid and saves with the existing Save.
