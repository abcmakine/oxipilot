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
fields, and `boardlint` does not check them. What runs on which board,
what was measured and what has never been seen on it is kept in
`docs/hardware-status.md`, and the open checks of each board in
`docs/bench/<board>.md` (DL292). Until then three boards have
run the firmware (state of 2026-11-26): the GEPRC GEP-F405-HD v1 (bench,
propellers off; since 2026-11-26 under OxiBoot, ADR-0042 OB4), the
Crazyflie 2.1+ (`boards/crazyflie-2-1.toml`, ADR-0024; flashed, thrust
hops, no real flight yet) and the owner's Cube Orange
(`boards/cube-orange.toml`, STM32H743, ADR-0033). On the Cube the
firmware is built by the `size` gate (every board, ADR-0049) and started for the first time on
2026-11-26 (ADR-0033 "BC7g notes", DL229): USB, the 1 kHz loop, the
heartbeat and a reboot through the bootloader were seen. Since the SPI
start-up fix of the same day (ADR-0033 "BC7h notes", DL231) the
ICM-20602 on SPI4 passes its probe and gives samples and the MS5611 on
SPI1 gives a pressure, both with no errors. The other two IMUs and the
second barometer were not exercised, and the compass is not read (no
external one was attached; the firmware does not read the board's own
yet). Its board file was
written when no firmware existed for it, from another project's board
definition and a read-only USB read of the board; by DL290 it is derived
again from PX4's board support and bench measurement. The Crazyflie is set
aside (DL296).
`boards/example-f405.toml` is an example; `boards/example-wing.toml` is an invented F405 plane board, the gates' plane image (DL-new). `boards/cube-orange-plus.toml`
(STM32H757) is the same kind of data, kept for the dual-core work, with no
such board on the bench. `boards/kakute-h7.toml` (Holybro Kakute H7, STM32H743) is written from PX4's configuration for the board and has not run yet (`docs/bench/kakute-h7.md`).
