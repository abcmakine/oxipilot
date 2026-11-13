# Input-complete log and replay

Crates: `oxi-log` (schema and encoder), tools `replay`, `logdec`.
ADR-0006.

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

**Schema version** (`oxi_log::SCHEMA_VERSION`, now 9) changes with any
field added to the header or to `Inputs`; a different version is refused,
never misread.

`logdec` turns a log into CSV/JSON. An on-board flight log (the GEPRC
board has 16 MB of SPI flash) is an open item; until then the ground
station records its own log (OxiDeck, `.tlog`).
