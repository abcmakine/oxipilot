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
