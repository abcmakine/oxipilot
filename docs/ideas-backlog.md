<!-- SPDX-License-Identifier: BSD-3-Clause -->
# Ideas backlog: external review (2026-11-14)

An experienced engineer heard a short description of the project and
proposed six directions. Each is weighed here against the plan
(`docs/plan/project-plan.md`) and against what exists today. This
is a backlog, not a decision: anything taken up gets an ADR first.

**A correction to the premise.** The review assumes RTIC/Embassy,
typestate, Wasm and `no_std` ML are already in place. Today: Embassy only
for I/O (ADR-0002); no RTIC, no typestate API, no Wasm, no ML runtime. The
plan has an ML *policy runtime* for Tier 2 (§3.4), not today.

"State today" was last checked on 2026-11-21.

| # | Idea | Fits the plan | State today | Verdict |
|---|---|---|---|---|
| 1 | Formal verification (Kani / Verus) of the core; Ferrocene for DO-178C | Yes: plan §3.5 Ferrocene, Phase 3 certification; binding rule 6 (no panics in the core) | Rules enforced by gates and tests, not proofs; one model check (loom) of the bus's cross-core cell (ADR-0031) | **Take, early and small** |
| 2 | Factor-graph / sliding-window navigation, tightly coupled fusion, GNSS spoofing detection | Partly: the plan's estimator is the InEKF (§3.1), which the review itself names as the alternative to EKF | InEKF running; loosely coupled GNSS; innovation gates; GNSS-free flight with pseudo-measurements | **Take the spoofing check; keep InEKF** |
| 3 | Zero-trust bus: Cyphal/DroneCAN with authenticated nodes, secure boot, encrypted blackbox | Yes: plan §5.7 DroneCAN/Cyphal for peripherals; compliance by design | No CAN yet; firmware CRC check at boot; plain-text flight log | **Take later, in steps** |
| 4 | Heterogeneous SoC (Cortex-A + Cortex-M), shared-memory IPC instead of UART/MAVLink | Yes: Tier 2 is Linux/Cortex-A (§5.5); the core is platform-free (ADR-0003), so a shared-memory platform is a new `platform-*` | STM32F405 boards only; ADR-0031 prepares the bus and a build-time task placement for more cores and images | **Keep for Tier 2** |
| 5 | Swarm consensus and mesh routing in the flight controller | Partly: the plan wants two autopilots side by side for swarm simulation (rule 3), not swarm logic in the core | Rule 3 holds; no inter-vehicle link | **Park** |
| 6 | Dynamic control allocation (embedded QP / active set), motor-out reconfiguration | Yes: plan §5.1 "allocation + vehicle plug-in", §3.2 fault tolerance (written for INDI, which ADR-0030 replaced), TinyMPC (§3.3) | Pseudo-inverse of the frame's effectiveness matrix (quad, hexa, octo; ADR-0016, ADR-0019) with PX4's sequential desaturation and airmode; no motor-out reconfiguration | **Take, Phase 2** |

## What to do with each

1. **Formal verification.** The fitting first step is cheap: Kani harnesses
   (bounded model checking) on the pure, small functions the CI rules
   already target - "no panic, no overflow, NaN goes to the safe side" for
   `core-math`, the parameter checks, the compliance verdicts, the log
   block decoder. This turns binding rule 6 from "tested" into "proved for
   all inputs within bounds". Verus (full proofs) and Ferrocene stay in
   Phase 3 as the plan says. Caution on claims: "formally verified flight
   core" is only true for what the harnesses cover; say exactly that.
2. **Navigation under jamming and spoofing.** The plan already chose the
   InEKF for its state-independent error dynamics; a factor graph is a
   larger, Tier 1+ change (memory, time) and would need its own ADR with
   measurements. What fits now: a **GNSS consistency monitor** - reject or
   flag GNSS when it disagrees with the IMU-propagated state over a window
   (innovation history, jump and drift tests), and log it. Tightly coupled
   (raw pseudorange) fusion needs raw measurements from the receiver and
   is a Tier 1 item.
3. **Bus security.** Order that matches the plan: DroneCAN/Cyphal
   peripherals first (§5.7), then authenticated nodes; a signed firmware
   image and a secure-boot chain build on the existing `fwstamp` CRC; log
   encryption (ChaCha20-Poly1305) is an option of the log writer (ADR-0013)
   once keys have a home. Export-control and military use are a separate
   process (plan §2.3); keep this generic, not "military".
4. **Heterogeneous SoC.** Exactly what the core's design allows: the same
   `Autopilot::step` on the M core, a shared-memory platform for inputs and
   outputs, ROS 2 / Zenoh on the A core. Tier 2 work; a board choice
   (STM32MP2, i.MX93) is the first decision.
5. **Swarm.** Out of the core by design (the core is one vehicle, pure).
   A swarm layer would sit beside it like the compliance module, as its
   own crate fed through `Inputs`. Revisit after Phase 2.
6. **Control allocation.** The plan's allocation layer is the place: an
   embedded QP (active set) with actuator limits and a motor-out mode,
   still bounded in time for Tier 0, measured on the board like the
   estimator. Fits Phase 2 (multi-vehicle) and the plan's fault-tolerance
   story (§3.2 told it for INDI; the rate loop is PX4's PID since
   ADR-0030).

## Positioning

The review's advice to pick **one** headline (certification, jamming
resilience, or SoC autonomy) matches the plan's pillars; the plan's own
headline is "one core for every vehicle, compliance by design,
replayable". Certification (idea 1) strengthens that headline most
directly and is the cheapest to start.
