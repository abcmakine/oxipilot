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
fields, and `boardlint` does not check them. Until then the GEPRC
GEP-F405-HD v1 is the only board run on hardware; `boards/ornek-f405.toml`
is an example; `boards/crazyflie-2-1.toml` (ADR-0024) is described and
linted, and the firmware builds for it, but it has not run on a vehicle.
