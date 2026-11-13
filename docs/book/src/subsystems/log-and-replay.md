# Input-complete log and replay

Crates: `oxi-log` (schema and encoder), tools `replay`, `logdec`.
ADR-0006, ADR-0013.

The log records **inputs**, not just outputs: the header carries the
whole `Config` (loop rate, RNG seed, vehicle, compliance configuration
including the bench profile, start-up parameters, reset cause), then each
step's time and `Inputs`, optionally its `Outputs` for comparison. Since
the core is pure, `replay` rebuilds the same core and re-runs every step;
the JSBSim gate requires the replay to be identical with a tolerance of
zero.

| Frame | Content |
|---|---|
| `HEADER` (0) | Magic, schema version, `Config` |
| `STEP` (1) | Time and `Inputs` of one `step()` |
| `OUTPUTS` (2) | That step's `Outputs` (may be thinned) |
| `BLOCK` (3) | Consecutive steps in one frame, lossless (ADR-0013): one sync/length/CRC, times as deltas, a bit mask instead of empty-list lengths; the following `OUTPUTS` belongs to its last step |

Blocks halve the input data (76.5 -> 39 B per step in SITL); with
outputs every 50th step (`sim-runner --log-out-every 50`) a flight costs
~44 KB/s, about 6 minutes on a 16 MB flash, and still replays exactly.

**Schema version** (`oxi_log::SCHEMA_VERSION`, now 10) changes with any
field added to the header or to `Inputs`; a different version is refused,
never misread.

`logdec` (log to CSV/JSON) is planned but **not implemented yet**. An on-board flight log (the GEPRC
board has 16 MB of SPI flash) is an open item; until then the ground
station records its own log (OxiDeck, `.tlog`).
