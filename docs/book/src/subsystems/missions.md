# Missions

Crate: `core-mission`; flown by `core-autopilot` in Mission mode, its
execution by the navigator ([Navigation](navigation.md)).

- A mission is a fixed array of at most `MAX_MISSION_ITEMS` items (no
  allocation). An upload replaces it **atomically**: either every item is
  valid and the whole list is stored, or nothing changes and the reason is
  reported (`MissionRejected`).
- Items: waypoint, take-off, land, return (MAVLink `MISSION_ITEM_INT`
  with latitude and longitude as `_1e7` integers, no `f64`).
- The upload arrives through `Inputs::mission`, so it is in the log and a
  replay flies the same mission.
- The MAVLink mission protocol (count, request, item, ack, clear) is
  implemented in the SITL link; on the board it comes with GNSS.

Persistence across a reboot, geofence and rally items over the mission
protocol are open items (`docs/work-packages.md`).
