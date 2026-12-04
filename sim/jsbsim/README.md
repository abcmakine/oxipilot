# JSBSim bridge

Flies Oxipilot with [JSBSim](https://github.com/JSBSim-Team/jsbsim). JSBSim
is a standalone flight-dynamics engine: rigid-body integration, WGS84
gravity and geodesy, the standard atmosphere and spring-damper ground contact. The rotor and
motor model lives in this adapter (`oxi_jsbsim.py`); the aircraft definitions are
`aircraft/oxiquad/oxiquad.xml` (the 2 kg quad) and `aircraft/oxiwing/oxiwing.xml`
(the 0.8 kg flying wing of ADR-0052 FW7: the FW4 plant's numbers as JSBSim
aerodynamics, elevons with a 25 ms servo lag; its propeller and the hand that
throws it are in the adapter). Both are written for this project; neither is
taken from JSBSim's bundled aircraft.

Protocol: `sim/simlink` (`oxi-simlink`). The autopilot side is the same for every
simulator: `sim-runner --external`.

## Running

    python -m venv target/simvenv
    target/simvenv/Scripts/python -m pip install jsbsim==1.3.3   # Linux: bin/python

    cargo build --release -p sim-runner
    target/release/sim-runner --external 127.0.0.1:9002 --expect-hover --log target/jsbsim.oxl
    target/simvenv/Scripts/python sim/jsbsim/oxi_jsbsim.py --duration 40   # second terminal

    cargo run --release -p replay -- target/jsbsim.oxl --tol 0

The flying wing (Stabilize, AltHold, launch detection):

    target/release/sim-runner --external 127.0.0.1:9002 --vehicle flying-wing --expect-plane --log target/jsbsim_wing.oxl
    target/simvenv/Scripts/python sim/jsbsim/oxi_jsbsim.py --vehicle wing --duration 72

Or both with a single command, as in CI: `bash tools/ci/gates.sh jsbsim`.

Profile: 5 s on the ground → arm → climb to 5 m in PositionHold → hold 15 s → descend → disarm.
`--expect-hover` criteria: 80% of the target altitude, hold deviation < 0.5 m, horizontal < 1 m,
tilt < 5°, touchdown speed < 2 m/s, disarmed at the end.

Wing profile: held level 1.8 m up, armed in Stabilize with launch detection on
(`FW_LAUN_DETCN_ON` 1), 60 % throttle at 5.5 s, thrown at 11 m/s at 6 s → level
→ full right roll 14-20 s → level → pitch stick 30 % back 24-28 s → AltHold at
30 s → full back pitch stick 40-43 s (a 6 m climb) → transmitter off at 52 s
(the failsafe circle). `--expect-plane` criteria (true state): motor stopped in
the hand, started within 0.15 s of the throw; level roll within ±5°, pitch
-3..10°; bank 35..50°; level again within ±5°; pitch 4.5..10.5° for 7.5° asked;
AltHold height within ±1.5 m of the height it was entered at, 4..8 m above it
after the climb; circle bank 11..19° for `FW_FS_BANK` 15°, in a failsafe mode;
never below 0.3 m after the throw.

## Licence

The files in this directory are BSD-3-Clause, like the rest of the repository. JSBSim is LGPL-2.1 and runs as a **separate process**,
talking over UDP; it does not enter any Oxipilot crate as a dependency
(docs/licensing.md §3 is not affected).

## Limits

- The rotor model (thrust ∝ command², first-order lag, yaw moment) and the vehicle
  parameters are the same as the core's; robustness to model error has not been
  tried yet.
- The wing's coefficients are the FW4 plant's rules of thumb, not a measured
  airframe; the conventional trainer has no JSBSim file yet.
- There are no gusts, vibration or propeller aerodynamics; sensor noise is simple
  Gaussian.
