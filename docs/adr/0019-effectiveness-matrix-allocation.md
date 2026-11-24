<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0019: Control allocation from an effectiveness matrix

**Status:** Accepted (2026-11-17). Amended by ADR-0030 (2026-11-19): the effectiveness is built from the frame table alone (unit lever and thrust, the rotors' yaw sign) and normalised as PX4 does; the actuators are motor commands (linear thrust model). "Not taken: column normalisation" below is taken now.

## Context
Since ADR-0016 one mixer, `allocate_quad_x`, flew every multirotor frame:
a closed-form least-squares inverse of the frame's roll/pitch geometry,
an equal yaw share by spin, and a hand-written saturation order
(roll/pitch, collective, yaw). It works for balanced multirotors and
nothing else. Plan §5.6 already foresees the general form, a vehicle
plug-in that gives an effectiveness matrix (`effectiveness(...) ->
Matrix<CTRL_DIM, ACT_DIM>`) and an `allocate(wrench, sat)`. Motor
failure handling, tilted rotors, servos and fixed wing all need that
form, and PX4 has flown it for years (`control_allocator`: an
effectiveness matrix per vehicle, its pseudo-inverse, sequential
desaturation, a status back to the controllers). The owner decided on
2026-11-17 to move to it now.

## Decision
1. **The vehicle gives B.** `core_vehicle::Effectiveness` is a fixed
   6 x `MAX_ALLOC_ACTUATORS` matrix (rows: torque roll, pitch, yaw in N·m,
   force x, y, z in N, body FRD; one column per actuator; 8 today, sized
   so 12 motors and 8 servos can follow). `MultirotorParams::effectiveness`
   builds it from the `Frame` preset and the arm and yaw moment per
   thrust; the presets stay the only geometry source (ADR-0016). Dispatch
   stays an enum (`Vehicle::effectiveness`, ADR-0007). B holds geometry
   only: the learned thrust gain changes the actuator limits, never B.
2. **The pseudo-inverse once, at boot.** `core_allocation::Mixer::new`
   computes `M = Bᵀ (B Bᵀ)⁻¹` over the axes B can produce, with our own
   Gauss-Jordan elimination with partial pivoting in f32. Rows are taken
   in PX4's priority order (thrust z, roll, pitch, thrust x, thrust y,
   yaw); a row that depends on the rows before it is dropped, so a frame
   that cannot produce an axis still gets an inverse for the others. A
   NaN entry, a dead column, a missing required axis (a multirotor needs
   roll, pitch, yaw and thrust z) or a singular matrix is a `MixerError`,
   never a panic; the autopilot keeps the result and refuses every arm on
   an error (`RejectReason::MotorOutputs`; not reachable with the
   presets). The mixer lives inside `Autopilot`, not in a static.
3. **Sequential desaturation every step.** `Mixer::allocate` mixes the
   per-axis contributions separately (roll/pitch with the horizontal
   forces, collective, yaw) and resolves saturation in a fixed order:
   the roll/pitch spread is scaled to fit the common range (direction
   kept), the collective is shifted along its own column with PX4's
   two-pass per-actuator gain, then yaw is scaled into the room left.
   Limits are never exceeded; non-finite demands count as zero.
4. **Airmode** (`ALLOC_AIRMODE`, PX4 `MC_AIRMODE`): 0 thrust is only
   lowered and roll/pitch gives way at low thrust; 1 thrust moves up or
   down for roll/pitch and yaw never raises it; 2 thrust moves for yaw
   too. **The default is 1** because it is exactly what the old mixer did:
   20 000 seeded demands per frame give the same motor thrusts within
   6e-6 N and the same saturation flags, saturated or not, so nothing
   that has flown changes.
5. **Feedback.** `SaturationFlags` and the achieved wrench stay;
   `Allocation::unallocated` adds the signed wrench that saturation left
   out (demanded minus achieved). The climb PI freezes on the thrust flags
   as before. Neither the allocation nor the new field is logged; the
   logged outputs (actuators with their flags, demanded wrench) keep their
   form, so the log schema does not change.

## Taken from PX4, and not
Taken (structure and behaviour, clean-room log 2026-11-17): the
effectiveness matrix per vehicle, the pseudo-inverse recomputed only when
the matrix changes, the axis priority for dependent rows and its 1e-2
independence threshold, the sequential desaturation order, the
`k_min + k_max` gain with a second half-gain pass and the 0.2 weak-share
cut, the three airmode behaviours, an unallocated wrench as feedback.

Not taken:
- **Column normalisation.** PX4 scales M so its controllers' unitless
  demands map to a full actuator range. INDI outputs torque in N·m and the
  thrust loop newtons, so M stays metric and the reported wrench is
  physical. The desaturation direction is normalised locally instead,
  which is all the 0.2 cut needs.
- **The 15 % yaw margin** above full thrust (`MINIMUM_YAW_MARGIN`) and the
  thrust-only reduction after it. The old mixer had no margin and the
  default must not change; to be judged with flight data.
- **`CA_ROTOR*` geometry parameters.** The presets know the geometry; a
  "custom" frame with parameters can come later (ADR-0016 alternatives).
- **Heap objects and runtime polymorphism** (`ControlAllocation`
  subclasses, a module per method). One mixer type, fixed-size arrays,
  enum dispatch.
- PX4 mode 0 desaturates roll and pitch one after the other; ours scales
  them together, so the direction of the roll/pitch demand is kept in
  every mode.

## Consequences
- ADR-0016 §2 is replaced by this ADR. ADR-0007 (enum dispatch) and
  ADR-0015 (output roles) are unchanged.
- Motor failure is a rebuilt `Mixer` with that motor's column removed (a
  motor-enable mask), and fixed wing is a second `Vehicle` variant with
  its own B; neither is built yet.
- The roll/pitch fitting step assumes every actuator takes the same share
  of the collective (true for every preset, a test enforces it). An
  actuator set where that is false (motor failure, tilted rotors) falls
  back to the per-actuator thrust shift and the final clamp, which keeps
  the limits but may not keep the roll/pitch direction; that work comes
  with motor failure handling.
- RAM: B and M are 2 x 6 x 8 f32 (384 bytes) in the autopilot. Per step:
  about 6 x 8 multiply-adds to mix, a few passes over the motors to
  desaturate, 6 x 8 to report the achieved wrench.

## Alternatives
- Keep the closed-form mixer and add special cases: every new vehicle
  class (failure, tilt, servos, wings) would be another hand-derived
  inverse.
- Invert B every step: no gain (B does not change in flight) and an
  inversion in the control step's time budget.
- Weighted least squares or a QP allocator: better use of saturated
  actuators, but iterative, with a step time that depends on the input;
  sequential desaturation is fixed-cost and flies in PX4.
