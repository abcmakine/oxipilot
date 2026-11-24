# JSBSim bridge

Flies Oxipilot with [JSBSim](https://github.com/JSBSim-Team/jsbsim). JSBSim
is a standalone flight-dynamics engine: rigid-body integration, WGS84
gravity and geodesy, the standard atmosphere and spring-damper ground contact. The rotor and
motor model lives in this adapter (`oxi_jsbsim.py`); the aircraft definition is in
`aircraft/oxiquad/oxiquad.xml`.

Protocol: `sim/simlink` (`oxi-simlink`). The autopilot side is the same for every
simulator: `sim-runner --external`.

## Running

    python -m venv target/simvenv
    target/simvenv/Scripts/python -m pip install jsbsim==1.3.3   # Linux: bin/python

    cargo build --release -p sim-runner
    target/release/sim-runner --external 127.0.0.1:9002 --expect-hover --log target/jsbsim.oxl
    target/simvenv/Scripts/python sim/jsbsim/oxi_jsbsim.py --duration 40   # second terminal

    cargo run --release -p replay -- target/jsbsim.oxl --tol 0

Or with a single command, as in CI: `bash tools/ci/kapilar.sh jsbsim`.

Profile: 5 s on the ground → arm → climb to 5 m in PositionHold → hold 15 s → descend → disarm.
`--expect-hover` criteria: 80% of the target altitude, hold deviation < 0.5 m, horizontal < 1 m,
tilt < 5°, touchdown speed < 2 m/s, disarmed at the end.

## Licence

The files in this directory are BSD-3-Clause, like the rest of the repository. JSBSim is LGPL-2.1 and runs as a **separate process**,
talking over UDP; it does not enter any Oxipilot crate as a dependency
(docs/lisanslama.md §3 is not affected).

## Limits

- The rotor model (thrust ∝ command², first-order lag, yaw moment) and the vehicle
  parameters are the same as the core's; robustness to model error has not been
  tried yet.
- There are no gusts, vibration or propeller aerodynamics; sensor noise is simple
  Gaussian.
