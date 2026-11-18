# Licensing layers

Full policy: `docs/lisanslama.md` and ADR-0004. In short:

| Layer | License | Why |
|---|---|---|
| Core (`core-*`), drivers, log, params, bus, platform, firmware | GPL-3.0-or-later | The autopilot itself stays open, including its use on hardware (GPLv3 section 6) |
| Interfaces: `oxi-hal`, `oxi-board`, `oxi-mavlink`, `oxi-esc`, `oxi-simlink` | Apache-2.0 | Board makers, ground stations and simulators can use them without copyleft |
| Simulation models: `sim-physics`, `sim-sensors`, `sim-vehicles` | Apache-2.0 | Reusable outside the project; they carry their own small vector types |
| Tools that link the core or the log crate: `sim-runner`, `replay`, `paramgen`, `msp-bench`, `logdec` | GPL-3.0-or-later | They link GPL code |
| Tools that do not: `boardlint`, `fwstamp`, `hotpath`, `logget`, `sizecheck` | Apache-2.0 | |

**The direction matters:** an Apache crate must never depend on a GPL
crate. This is why the HAL uses `u64` microseconds instead of the core's
`Timestamp` (ADR-0010), and why it has its own `ResetCause` that the
firmware maps to the core's. The `bagimlilik` and `lisans` CI gates check
it.

Every source file starts with an SPDX header naming its license.
