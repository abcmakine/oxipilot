# Analog OSD (MAX7456)

ADR-0027, roadmap E21. A character-overlay chip (MAX7456 or the AT7456E
clone) between the camera and the video transmitter draws flight data
into the analog picture: 30 columns by 16 rows on PAL, 13 on NTSC, each
cell one glyph from the chip's own font memory.

**State:** code done 2026-11-18, host-tested, firmware builds for the
GEPRC and the Crazyflie. On the GEPRC the chip answers and the control
step's cost is unchanged (2026-11-18); the picture on a camera and the
settings save are not verified.

## Pieces

| Piece | Where | What |
|---|---|---|
| Chip driver | `oxi_drivers::osd::max7456` | detect (OSDM reads `0x1B`), software reset, `configure` (standard, OSD on, automatic black level), `check` (VM0 as configured, STAT), `flush` (only the changed cells) |
| Settings table | `oxi_osd::settings` | `OSD_VIDEO`, `OSD_FONT`, one packed value per element; served as MAVLink component 157 |
| Glyphs and screen | `oxi_osd::screen` | ASCII rules, `Screen`, number formatting without float formatting |
| Layout | `oxi_osd::render` | `Snapshot` of published data to a screen |
| Task | firmware `osd.rs` | chip life, 10 frames a second, the status line, the MAVLink parameter side |
| Board | `[osd]` in `boards/*.toml`, image record `TAG_OSD` | bus, chip select, clock ([Board image](board-image.md#analog-osd-osd)) |

## What it shows

Default layout (column, row), the same on PAL and NTSC (rows 1..12):

```text
 16.4V     OXIPILOT     00:00
 4.11V                RC 100
 SAT 12 3D            HDG 000

          ----+----

 THR   0
 ALTHLD               A 1.3M
 ARMED                VS -0.4
 THROTTLE NOT LOW
```

| Element | Text | From |
|---|---|---|
| Name | `OXIPILOT` | fixed |
| Battery | `16.4V`, `--.-V` without a reading | `battery::voltage_v` |
| Cell | `4.10V` | pack / `BAT_CELLS`, or the count from the voltage (`BAT_DET_V`, the core's rule) |
| Mode | `MANUAL`, `STAB`, `ALTHLD`, `POSHLD`, `MISSN`, `RTL`, `LAND`, `FAILSF`; blank while disarmed | `OUTPUTS` |
| Armed | `ARMED` / `DISARMED` | `OUTPUTS` |
| Warning | `FAILSAFE`, `LOW BATTERY`, else the pre-arm reason while disarmed (the `prearm:` words up to the first `(`, `:` or `,`), else `NO POSITION` while a GNSS receiver is fitted and the estimate has no horizontal position, armed or not (ADR-0035 amendment: the horizontal fence and Return are off) | outputs, `BATTERY_LOW`, the pre-arm answer, `gnss::INSTANCE` and the state flags |
| Time | armed time of this flight `MM:SS` (99:59 at most) | `OUTPUTS` |
| Altitude | `A 12.3M` (`A 123M` from 100 m), `A ---M` without a height | `Outputs::height_m` (above the ground reference: zero while disarmed), `vertical_valid` |
| Climb | `VS 1.2` m/s | estimate |
| Throttle | `THR 45` (%, from `RC_MAP_THR`'s channel, 1000..2000 us) | RC |
| RC link | `RC 100` (link quality), `RC OK`, `RC LOST`, `NO RC` | RC task |
| GNSS | `SAT 12 3D` / `2D` / `NO`; blank without a GNSS port | GNSS task |
| Heading | `HDG 123` | estimate |
| Horizon | 9 columns around its position, rows -4..+4; nose up moves it down, roll right lifts its right end; pitch clamped to 20 deg, roll to 40 deg | estimate, `attitude_valid` |
| Crosshair | 3 columns | fixed |

Nothing is computed for the OSD in the control step: everything above is
already published (ADR-0026).

## Glyphs

The font is never written. Text uses only codes that the common OSD
fonts map to the ASCII character itself: `A`-`Z`, `0`-`9`, space, `.`,
`:`, `-`, `+`, `/` (lower case becomes capitals, anything else a space).
With `OSD_FONT` 1 the horizon uses the Betaflight font's nine bar heights
`0x80`..`0x88` (`0x80` the top line of a cell) and the crosshair its
`0x72`, `0x73`, `0x74`; with 0 (default) the horizon is `-` in the
nearest row and the crosshair `-+-`. A chip loaded with another font
shows the ASCII text right in either case; only the two symbol elements
would look wrong with `OSD_FONT` 1.

## The task

- **Start:** 500 ms after boot, probe: end any auto-increment (`0xFF`),
  read OSDM. Not `0x1B`: status `not answering (OSDM 0x..)`, probe again in 5 s.
  Else software reset (VM0 bit 1, polled for up to 10 ms), read STAT for
  the camera's standard, configure.
- **Frames:** every 100 ms render the screen from the latest data and
  flush: at most 4 calls of at most 128 bytes, a yield between calls.
  The first frames after a (re)start repaint every cell (the `shown`
  buffer is set to `0x00`, a code that is never drawn).
- **Once a second:** `check`. VM0 not as configured (the chip lost its
  settings: a brown-out, its own reset) counts a re-init and starts over.
  With `OSD_VIDEO` 0 a camera of the other standard seen twice in a row,
  or a changed `OSD_VIDEO`, configures again. Loss of sync is shown
  (`no cam`), the drawing goes on (the chip's internal sync keeps the
  overlay on a black picture).
- **Cost:** one call is at most 128 bytes on a 5.25 MHz bus (SPI1 at
  APB2/16, the fastest at or under the board's 10 MHz): about 0.2 ms of
  wire time, plus the byte loop; the task measures the longest call and
  shows it (`spi Nus`). A frame where three values change writes about
  40 bytes. The task runs on the I/O executor (priority `0x70`), below the
  control interrupt: the control step never waits for it.

## Settings and the ground station

The table is the platform's own (not the core's, not in the log header):
see ADR-0027 for the full contract. In short: MAVLink parameter protocol
to **system 1, component 157**; INT32 values; an element is
`shown * 1024 + row * 32 + column` (column 0..29, row 0..15); changes
apply at the next frame; `OSD_STATUS` (index 17) is read-only; the
autopilot's Save (`MAV_CMD_PREFLIGHT_STORAGE` param1 1) keeps both tables.
Stored in the parameter sector right after the core's table
([Parameters](parameters.md#on-the-f405-saving-across-a-reset)).

## Status line

In the 1 Hz STATUSTEXT rotation on a board with an OSD record:

| Line | Meaning |
|---|---|
| `osd pal auto cam frames 1234 re 0 spi 210us` | drawing; standard; `auto` (`OSD_VIDEO` 0) or `set`; `cam` = camera sync seen, `no cam` without; frames drawn; re-inits after lost settings; longest flush call |
| `osd spi1: starting, settings loaded` | before the first configure (`defaults`: nothing stored, `damaged (defaults)`: the record failed its CRC) |
| `osd spi1: not answering (OSDM 0xff), tries 3` | OSDM did not read `0x1B` (no chip, wrong bus or chip select); with `0x1b` the chip answered but its reset or VM0 did not; probes so far, one every 5 s |

## Bench check (not done yet)

1. Flash firmware and the board image together (the image has a new
   record; an older firmware rejects it).
2. Without a camera, VTX on, goggles on its channel: the default layout on
   a black (internal sync) picture; status `osd pal auto no cam`.
3. With the camera: the layout over the picture, `cam`, the camera's
   standard; tilt the board: the horizon moves against the tilt; frames
   count up, `re 0`, `spi` a few hundred us at most.
4. `OSD_ALT_POS` to another value from OxiDeck (component 157): the
   element moves within 100 ms; Save, power cycle: it stays.
