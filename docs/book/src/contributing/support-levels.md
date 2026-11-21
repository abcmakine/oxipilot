# Support levels

Plan §6.7. Every board, driver and port is to carry a `support` and a
`maintainer` field:

| Level | Condition | Promise |
|---|---|---|
| **Core** | Tested by the team, on the HIL bench | Regression guarantee; blocks a release |
| **Community** | Conformance tests pass, has a maintainer | Built in CI; the maintainer is told when it breaks |
| **Experimental** | Builds, tests missing | Shipped with a warning; does not block a release |
| **Deprecated** | 12 months without maintenance | One release with a warning, then removed |

**Not implemented yet:** the board and driver files do not have these
fields, and `boardlint` does not check them. Until then two boards have
run on hardware (2026-11-21): the GEPRC GEP-F405-HD v1 (bench, propellers
off) and the Crazyflie 2.1+ (`boards/crazyflie-2-1.toml`, ADR-0024;
flashed, thrust hops, no real flight yet); `boards/ornek-f405.toml` is an
example. `boards/cube-orange.toml` (the owner's Cube Orange, STM32H743,
ADR-0033) is data only: linted with schema S1 and complete for what the
schema carries (its header lists the rest), its wiring from ArduPilot's
hwdef and matched with a read-only USB read of the board under ArduPilot,
and no firmware is built for it yet. `boards/cube-orange-plus.toml`
(STM32H757) is the same kind of data, kept for the dual-core work, with no
such board on the bench.
