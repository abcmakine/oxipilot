# Testing and measuring

- **Host tests first.** Everything in the core is tested on the host:
  behaviour tests, Jacobians against numeric derivatives, equivalence of an
  optimised path with the plain one.
- **SITL for behaviour in flight**, JSBSim for an independent physics
  engine, replay for determinism ([Validation](../architecture/validation.md)).
- **Fault injection** is part of the tools: corrupted IMU, gusts, a hung
  core, a lost RC link, a geofence breach.
- **Measure on the board, do not estimate from the host.** Host timings do
  not carry over to the F405 (FPU, flash wait states, no cache model).
  The firmware times its own steps with the DWT cycle counter and reports
  the typical and worst step, with and without a barometer sample, and
  runs a boot bench of the estimator's parts. A performance change is
  accepted on the board's numbers.
- **One-off experiments on the board** (a register flipped to test a
  hypothesis) are flashed, measured and reverted; only the conclusion is
  committed.
- Every board measurement and size change goes into `docs/is-paketleri.md`.
