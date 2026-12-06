# Missions

Crates: `core-mission` (the stored mission, the checks, the plans'
stored form), `oxi-report` (`plans`: the mission protocol, shared by the
board and the SITL); flown by `core-autopilot` in Mission mode, its
execution by the navigator ([Navigation](navigation.md)).

## The plans

A vehicle keeps three plans (ADR-0057 NP1): the mission, the fence and
the rally points, each uploaded and downloaded over the MAVLink mission
protocol by its `MAV_MISSION_TYPE` ([MAVLink: Plans](../reference/mavlink.md#plans-mission-fence-rally)).
The fence is enforced since NP6 ([Compliance](compliance.md#the-fence-plan-adr-0057-np6):
handed to the core as `Inputs::fence`, kept in storage it lends, 24 B an
item); the rally points are stored and served only, Return to a rally
point is NP5.

- **Items:** mission waypoint, take-off, land, return (`MissionItem`);
  fence polygon vertex, circle, return point (`FenceItem`); rally point
  (`RallyPoint`). Latitude and longitude as `_1e7` integers, heights above
  home, no `f64`.
- **Capacity per MCU:** the MCU table's `[plans]` (`mission`, `fence`,
  `rally`): 256 / 64 / 16 on the F405, 1000 / 128 / 32 on the H7. A count
  above it is refused with `NO_SPACE`.
- **Atomic:** an upload goes into a room of its own and replaces the plan
  only when it is complete and accepted; a partial, refused or abandoned
  upload leaves the plan in force as it was. A clear empties only its plan.

## How the size reaches the core

The core stays MCU-independent and allocates nothing: its mission is kept
in storage its owner **lends** at init (`Autopilot::lend_mission_storage`,
`core_mission::Mission::lend`). The firmware declares the storage as a
static sized from the MCU table (`plans.rs`, `layout::PLAN_MISSION`, from
`[plans]` by `build.rs`), the SITL allocates it once per core
(`SITL_MISSION_ITEMS`), replay as large as a count can be. A core with no
storage lent takes only an empty mission. The mission still arrives as a
whole through `Inputs::mission`, so it is in the log and a replay flies
the same mission; the core checks every item and refuses a mission while
it is being flown (`MissionRejected`), as before.

The core's copy is the only copy of the mission in force: a download
reads its items from the core (on the board, one at a time through the
control interrupt, `plans::serve`). The ground station's side
(`oxi_report::plans::Shelf`) holds the fence and the rally points in
force and one upload room the three plans share (an upload is one plan
at a time). A fence item or rally point waits there as a mission item
that carries its fields without loss (`oxi_report::plans::staging`), so
the room is one typed buffer and a mission upload is handed to the core
as it is. RAM: two mission-sized buffers (24 B an item), the fence (16 B)
and the rally points (12 B): about 13 KB on the F405 (GEPRC: 38 KB left
for the stack, 32 KB required), 49 KB on the H7. Since NP6 the core's
copy of the fence adds 24 B an item (1.5 KB on the F405: the GEPRC keeps
36244 B for the stack; 3 KB on the H7).

## Kept across a reboot

Each plan is saved where the parameter store keeps the parameters
(ADR-0050) when it is put in force, and loaded at boot; the mission
loaded is handed to the core at the first step. The stored form
(`core_mission::record`) is a 16-byte header (magic `OXPL`, format, plan
type, count, sequence, CRC-32) and the items, in two slots per plan: a
save writes the slot not current, items first and header last, so a power
cut at any byte leaves the plan saved before. Fence and rally slots come
first, the mission takes the rest of the medium up to its capacity, and a
medium that holds fewer items lowers the capacity the vehicle announces,
so an accepted plan is always kept.

| Where | Medium | Kept |
|---|---|---|
| Cube Orange | the FRAM after the two parameter slots (23 KB) | yes: 458 mission items, 128 fence items, 32 rally points |
| F405 boards | none yet: the store is in the code's flash bank, whose erase stalls the loop (ADR-0050 item 4) | no, until the power cycle |
| SITL | the file of `--plans FILE` | yes |

The FRAM area after the parameter slots may hold another autopilot's data
on a board that ran one: it loads as no plan and is overwritten by the
first plan uploaded.
