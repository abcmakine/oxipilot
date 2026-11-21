<!-- SPDX-License-Identifier: Apache-2.0 -->
# Decision log

Decisions taken while the work runs, in the order they were taken. An
architecture decision still gets its own ADR (`docs/adr/`); this file is the
index of what was decided, by whom, and where the reasoning is written, so
that nothing decided in a working session lives only in that session.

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

**Where the structure is written.** The developer book
(`docs/book/`) describes the system as it is; a work package updates its
page in the same PR. This log only points there.

## 2026-11-21

| Id | Decision | Not chosen | Why | Written in |
|---|---|---|---|---|
| DL1 | Work that needs no board goes first while the owner is away from the bench: position flight in simulation (D5-D7), the power-safe parameter store (E1), the OxiDeck log viewer (E6); the HIL bench (E11) follows them. | Continuing the H7 port (BC7b onward) without the board. | An untested platform layer is half a job; the three chosen can be proven on the host. | `docs/roadmap.md`, this row |
| DL2 | Missions (D8) are not part of the position-flight package. | One package for D5-D8. | PositionHold, Return, Land and the geofence must be proven before a mission can be judged; a smaller package is reviewable. | this row |
| DL3 | Terrain elevation is built in the ground station first (elevation under the cursor and the vehicle, a profile along the plan, a clearance warning). Vehicle-side terrain (MAVLink `TERRAIN_*`) waits for position flight in simulation and needs its own ADR. | Both sides at once. | The ground-station side needs nothing from the vehicle and reuses the map's cache and provider files; the vehicle side changes the core's inputs. | OxiDeck `docs/map.md` |
| DL4 | Elevation sources follow the owner's rule for map tiles: only open sources whose terms were read ship by default, each as a data file; anything else is the user's own configuration. | Shipping a keyed commercial source. | Same rule as the map (owner, 2026-11-21). | OxiDeck `docs/map.md` |
| DL5 | The log viewer reads the schema version from the file and refuses a version it does not know. | Best-effort decoding of unknown versions. | A misread log is worse than an unread one; the schema changed from 24 to 25 on this date. | OxiDeck docs (log viewer page) |
| DL6 | The parameter store's slot logic (choose, encode, validate, migrate) is host-tested behind a small flash trait with a fake flash that cuts power at every point; the platform side stays thin. A store in the old single-slot format is still read. | Slot logic inside the platform crate, tested only on the board. | "Power cut during Save keeps the old table" can only be shown by cutting at every point; a board in the field must not lose its parameters. | the E1 ADR and the book's parameter page (in that PR) |
| DL7 | A delegated package is merged by the assistant once it has read the diff and run every gate of `tools/ci/kapilar.sh` locally; the PR text says so. | Waiting for the owner's yes per PR, as before. | Owner's delegation of 2026-11-21, for the four packages above only. | this row |
| DL8 | E1: the second parameter slot is sector 9 (128 KB), next to the existing store in sector 10; the firmware region shrinks from 768 KB to 640 KB. | The 16 KB sectors 1-2 (faster erase). | They would put a hole in the firmware's link region and make reading an old store harder; the firmware is 312 KB, so 327 KB stay free. Sector numbers are data in the MCU table, so another MCU chooses its own. | ADR-0034 |
| DL9 | E1: "last Save did not complete" is reported as a status text and does not block arming. | A pre-arm block until the next Save. | The table in effect is a complete, checksummed one that was saved before; blocking would ground a vehicle whose parameters are sound. | ADR-0034, book *Parameters and storage* |
| DL10 | E1: after a downgrade to a firmware older than the two-slot store, that firmware reads sector 10 only and may load the table before the last Save. Accepted and documented; no compatibility code. | Writing every Save to both layouts. | It would bring the single point of loss back; a downgrade is a deliberate bench action. | ADR-0034 |
| DL11 | The board-image sector (sector 11), still a constant in `platform_embassy::board`, moves into the MCU table with the H7 flash work (BC7), not in E1. | Moving it in E1. | E1 stays one reviewable change; the H7 port has to describe flash layout as data anyway. Until then it is a known exception to "hardware facts live in the definition files". | this row; ADR-0033 plan |
| DL12 | D7: while the vehicle is outside the fence, no mode replaces the fence's action, Return included (a Return during a forced fence landing was accepted before; found by flying it in SITL). | PX4's behaviour, where a mode change clears a Return or Land fence action. | The roadmap's D7 condition is "cannot be overridden by a mode change"; a fence that the pilot's Return switch cancels is not a limit. | ADR-0035 |
| DL13 | D7: a forced fence landing lands where the vehicle stops braking (under 0.5 m/s), outside the fence, and the fence's speed limiter does not act during it. | Flying back to the breach point and landing on the boundary (what the code did). | PX4's behaviour, the project's reference; flying back makes the vehicle count as inside again before touchdown. Measured: touchdown 36.7 m from home with a 30 m fence, no restore event. | ADR-0035, book *Modes and failsafe* |
| DL14 | Magnetic declination (D11) and the fence's action and size as parameters (D12) are open roadmap steps, not part of D5-D7. | Doing both in the position-flight package. | Each is its own change (a magnetic model in the core; two free parameter slots left). Measured reasons: 4.4 of 4.57 degrees of heading error are declination; every board flies 300 m / 120 m with Return. | `docs/roadmap.md` D11, D12 |
| DL15 | Position-flight scenario limits are set from the measured spread over nine seeds (hold 3 m, Return touchdown 3 m from home, heading 6 degrees), with GNSS wander in the model. | Tighter limits with white GNSS noise only. | A white-noise receiver makes a hold look better than a real one allows; the limit must fail on a regression, not on a seed. | book *Testing*, `scenarios/position/` |
| DL16 | OxiDeck terrain: "Terrain Tiles" on AWS Open Data is the one default elevation source, capped at 5,000 tiles per offline download and 4 per second; 30 m default clearance; heights read at zoom 13. | No default source; Copernicus GLO-30 through a GeoTIFF reader; a keyed Terrain-RGB service. | The data is open with attribution and needs no key; its usage page states no limit, so ours is conservative and one file removes it. Copernicus' licence text was not read. | OxiDeck `docs/map.md`, oxideck PR 24 |
| DL17 | OxiDeck terrain: the vehicle's height above ground is shown only when the home reference is trustworthy (the vehicle's HOME_POSITION, or the first fix while disarmed at about zero height); otherwise nothing. A planning home without a vehicle is not built. | Always showing a number. | A wrong height above ground is worse than none. | OxiDeck `docs/map.md` |
| DL18 | OxiDeck log viewer: its own `.oxl` reader written from the documented format, not Oxipilot's log crate. Schemas 24 and 25 are read; others are refused. | Linking `oxi-log` (the licence would allow it). | The contract between the repositories is formats (ADR-0011); the crate pulls in the core crates. Cost: a schema change needs a matching change in OxiDeck. | OxiDeck `docs/log-viewer.md`, oxideck PR 25 |
| DL19 | OxiDeck log viewer: the attitude chart shows the estimate alone; the firmware does not log an attitude setpoint. A read-only MCP tool for the open log is an open item. | A new log field; rebuilding the setpoint in the viewer. | The log is input-complete by design (ADR-0006): what the core computed is recovered by replay, not stored; rebuilding it in the viewer would copy the core's logic. | OxiDeck `docs/log-viewer.md`, its roadmap |
| DL20 | Drawn user interface that could not be seen in the running app (screen access was declined in this session) is merged when its back end is tested and the page was seen in a browser or its request path was observed; the PR says what was not seen. Applies to oxideck PR 24 (nothing drawn was seen) and PR 25 (seen in a browser). | Holding both until the owner is at the screen. | The owner is remote and asked for the work to continue; the gap is stated, and both are plain pages on tested back ends. First check at the screen: the terrain rows and the LOG tab. | oxideck PR 24, PR 25 |
| DL21 | The day's work was reviewed against PX4, ArduPilot, Betaflight and INAV after it was merged, and the gaps found are recorded with ids, not fixed in the same step. Three of the delegated decisions are marked incomplete by it: ADR-0035 left the pilot no stick nudge (F5), ADR-0034's format does not survive a capacity change or a downgrade-and-save (P1, P2), and the terrain check draws a path the core does not fly (T1). | Fixing silently; leaving the findings in a session. | The owner asked whether the references foresaw what we did not; the answer is yes, and what to fix first is the owner's call. | `docs/reference-comparison-2026-11-21.md`; ADR-0034 and ADR-0035 "Known gaps" |
