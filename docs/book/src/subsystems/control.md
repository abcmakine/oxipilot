# Control and allocation

Crates: `core-control`, `core-allocation`, `core-vehicle`. Plan §3.2, §5.6.
Since ADR-0030 (2026-11-19) the rate loop, the mixer normalisation, the
take-off handling and the hover thrust estimate are **PX4's**, in our own
code; INDI (ADR-0020) is gone.

## Chain

```text
setpoint (sticks / hold / mission) -> attitude P -> angular rate PID -> normalised torque + collective
                                                                                 |
                                                      normalised mixer  <--------+
                                                                                 |
                                                                         motor commands [0, 1]
```

- **Attitude P** (`AttitudeController::rate_setpoint`): the quaternion
  error times 6.5 / 6.5 / 2.8 (PX4's `MC_ROLL_P`, `MC_PITCH_P`,
  `MC_YAW_P`), limited to 220 / 220 / 200 deg/s.
- **Rate PID** (`AttitudeController::update_rate`), PX4's
  `mc_rate_control`: `τ = P e + ∫ I e − D dω_f/dt` per axis, `τ` a
  **normalised torque** (1 is the full demand of the normalised mixer, not
  newton-metres). Nothing in it knows the vehicle's mass, inertia or
  motors: the gains depend on the vehicle class, which is the price of
  needing no vehicle numbers (ADR-0030). Defaults are PX4's.
- **Yaw as a rate only** (`AttitudeController::update_yaw_rate`): roll
  and pitch rates from the attitude error, the yaw rate target is the
  stick's feed-forward alone, so no heading error reaches the yaw torque.
  Stabilize and AltHold always use it, as PX4's Stabilized
  ([Heading in Stabilize and AltHold](modes-and-failsafe.md#heading-in-stabilize-and-althold)).
- **Outer loops** for AltHold and PositionHold set the attitude and the
  collective: `collective = THR_HOVER-estimate · (1 + a_up / g) / cos(tilt)`.
- **Allocation** maps torque and collective to the motors of the frame
  through the normalised inverse of the frame's effectiveness matrix, with
  saturation handling: roll/pitch first, then collective, then yaw
  ([Allocation](#allocation-adr-0019-adr-0030)).

The user is not asked for mass, arm, motor thrust or propeller size (the
parameters `VEH_MASS`, `VEH_ARM`, `VEH_THRUST_MAX` and later `VEH_PROP_IN`
existed and were removed). What a vehicle the base values do not fit needs
is in [First flight and tuning](../guides/first-flight-tuning.md).

### PositionHold: stick, velocity and tilt (DL122)

PX4's acceleration-based Position mode (`MPC_POS_MODE` 4), its
behaviour in our code (`StickAccelerationXy` in `core-control`, used by
`position_attitude_setpoint`):

- The roll and pitch sticks ask for an acceleration, `2 POS_ACC_HOR` at
  full stick, in the yaw frame. A drag proportional to the velocity set
  point settles full stick at `POS_VEL_MAX` (10 m/s; time constant
  `POS_VEL_MAX / (2 POS_ACC_HOR)`, 1.7 s). Released, the drag is boosted
  to `max(2, √POS_VEL_MAX)` through a 0.8 s low-pass and grows as a
  square root below 1 m/s, so the set point reaches exactly zero; it is
  never reversed. The acceleration changes at most at `POS_JERK_MAX` and
  stays inside the tilt limit, and the velocity set point is its integral.
- While the set point moves the position target follows the vehicle; when
  it reaches zero the position is held where the vehicle is. Before DL122
  the stick set the velocity directly and the release point became the
  target, so a vehicle at speed was pulled back to it at up to 3 m/s.
- The velocity PI (`HorizontalVelocityController`) gets the shaped
  acceleration as feedforward and has no acceleration limit of its own:
  the tilt limit (`POS_TILT_MAX`, 45 deg, and the take-off cap) bounds it,
  and its saturation stops the integrator from growing; an axis whose
  error unwinds it still takes the step (DL-new-velint). Before DL122 a fixed 5 m/s²
  (27 deg) limit cut the output without stopping the integrator, which
  is why at 45 deg the integrator wound up during a stop and the vehicle
  was still moving at 0.4 m/s 5 s later (DL80).
- The geofence's outward limit acts on the shaped set point and removes
  the acceleration that pushed into it ([Compliance](compliance.md)).

Not taken from PX4: the stick expo (`MPC_XY_MAN_EXPO`), the separate side
and back speeds (`MPC_VEL_MAN_SIDE`, `MPC_VEL_MAN_BACK`), PX4's velocity
gains (`MPC_XY_VEL_P_ACC` 1.8, `_I_ACC` 0.4, `_D_ACC` 0.2; ours P 2.0,
I 0.6, no D) and the thrust share kept for the horizontal
(`MPC_THR_XY_MARG`). Measured in SITL on the 2 kg reference at PX4's
defaults (`poshold_moves_with_the_stick_and_stops_on_release`): 9.24 m/s
after 5 s of full stick; released, under 0.3 m/s for good after 2.5 s,
11.5 m past the release point (at `POS_VEL_MAX` 5: 2.1 s, 4.3 m).

### Rate PID (ADR-0030)

| Term | Roll, pitch | Yaw | Parameter (PX4) |
|---|---|---|---|
| P, per rad/s | 0.15 | 0.2 | `RATE_RP_P`, `RATE_Y_P` (`MC_*RATE_P`) |
| I, per rad | 0.2 | 0.1 | `RATE_RP_I`, `RATE_Y_I` (`MC_*RATE_I`) |
| D, per rad/s² | 0.003 | 0 | `RATE_RP_D` (`MC_*RATE_D`) |
| Integrator limit | 0.3 | 0.3 | fixed (`MC_*_INT_LIM`) |

Roll and pitch share one value (PX4's default and Crazyflie airframes do
too). The D term acts on the derivative of the filtered gyro (no kick on a
set-point step) through its own first-order low-pass, `GYRO_DLPF_HZ`
(PX4 `IMU_DGYRO_CUTOFF` and its default, 20 Hz; the Crazyflie 70). The integrator, as PX4's:

- its gain falls for large errors (`1 − (e / 400 deg/s)²`);
- it does not grow towards the side the mixer could not deliver on the
  previous step (the signed unallocated torque);
- it is **frozen while maybe landed**: the thrust set point at most idle +
  0.01 with a manual throttle or in a thrust hop, at most idle + 10 % of
  the way to the hover thrust with an automatic throttle (PX4's land
  detector thresholds); it keeps its value while frozen;
- in a thrust hop it is **held at zero until the hop leaves the ground**
  (the level at 90 % of hover, HL1): the rate I terms are reset every
  step while still landed;
- a reset (disarm, idle on the ground, the start of a hop) clears it.

**Yaw torque low-pass (DL353).** The yaw torque the rate loop hands
to the mixer passes a first-order low-pass at a fixed 2 Hz
(`YAW_TORQUE_LPF_HZ`, PX4's `MC_YAW_TQ_CUTOFF` default; no parameter here).
A rotor that speeds up or slows down pushes the frame the other way, so a
fast change of yaw command turns the vehicle at once through that reaction
rather than through the slower drag torque. On a vehicle whose rotor momentum
is large against its yaw inertia (the 3-inch SITL vehicle: about 28 per
second, against 6.6 for the 5-inch and 5.3 for the nano), the unfiltered yaw
loop closed a fast limit cycle: motors swinging between idle and full and
the yaw rate up to 6.5 rad/s in a Stabilize hover. With yaw airmode that
swing also raised the thrust and climbed the vehicle away. Filtered, the
hover holds below 0.3 rad/s, and a full yaw stick still gives more than half
of `STAB_YAW_RATE` within 1 s on the 3-inch quad and on the 2 kg one
(`tests_flight::the_yaw_torque_low_pass_stops_the_small_vehicles_yaw_limit_cycle_and_keeps_the_stick`).

**Landed, the integrator is held at zero (DL381, first flight).** While
`landed` is latched (before the take-off is detected and after the
landing), in every mode and at any throttle, the rate integrator is
cleared every step; P and D still act. It runs from the step the
take-off is detected. PX4's rate loop freezes it while landed or maybe
landed and clears it only at disarm, and PX4's land detector leaves landed
as soon as a manual throttle is above idle + 0.01, so in PX4 a ground run
winds it up (DL343 had kept that). Here `landed` lasts through a manual
spool-up until the vehicle has left its feet ([take-off](#take-off-adr-0030)),
and the first real flight (GEPRC F405 HD 5", 2026-12-01) showed what a
ground run does then: four seconds at 0.1..0.2 collective on a floor that
read 1 degree of pitch built up the pitch integrator (rear motors
0.22..0.27 against 0.06..0.15), and with the stick back at the bottom
airmode kept delivering it (rear motors at 0.22..0.25 for 3 s, cut with
the kill switch). A frozen value is still wound; a cleared one is not.
The GP6 bench case (raised, uneven idle after a stick test on the ground,
2026-11-28) is gone for the same reason. In the air at the bottom of the
stick the frozen-not-reset rule of DL343 stands (maybe landed).

**Launch control (DL351).** On the ground the vehicle can yaw,
hop or tilt to take off, with airmode in the mixer. Since 2026-11-28 the
ground rule depends on `LAUNCH_CTL` (launch control), read only with a
manual throttle (Stabilize, Manual) while `landed` is latched:

- **1 (the default)**: P and D act on the sticks and airmode stays on in
  the mixer, also
  at the bottom of the stick (`idle_on_ground` then sends the P and D
  torque, not none). A stick leans the vehicle on its feet at zero
  throttle; centred, with no rotation, nothing is asked and every motor is
  back at `MOT_IDLE` within a few steps. Nothing builds up against the
  feet, so the GP6 raised idle cannot happen. A stick moved on the ground
  spins motors up: keep clear of the propellers.
- **0**: airmode is off while landed, so at the bottom of the stick the
  motors stay at idle whatever the sticks do.

With both values the integrator is held at zero while landed (above).
With a manual throttle the stick at the bottom for 8 s (PX4's
minimum-thrust time) latches landed also without a vertical estimate,
unless the estimate measures a fall of 1 m/s or more, or the vehicle
rotates or falls freely (below): a bench or baro-less vehicle cannot stay
unlatched at idle. In Stabilize on a slope a centred stick asks for level,
so with 1 the motors on the low side rise a little at zero throttle; Manual
(rate) asks for nothing then.

### Gyro filter (ADR-0021)

The gyro passes a second-order low-pass before the rate loop; the cutoff
is `GYRO_LPF_HZ` (default 40 Hz, PX4's `IMU_GYRO_CUTOFF`; 10..200, read
at boot; small, stiff frames fly higher, the
Crazyflie 100). Too high passes motor
noise into the motors (they run hot), too low costs phase and the vehicle
wobbles: the simulated 5-inch on PX4's base gains is in a roll limit cycle
at 60 Hz, diverges at 40, and is clean at 80 or at half the gains. The
right value for an airframe comes from its gyro spectrum
(`logdec --gyro-spectrum`). The dynamic notch of ADR-0021 (stage 2) is
not implemented yet.

**RPM notch (ADR-0021 stage 3, DL359).** With bidirectional DShot
(`MOT_BIDIR` 1) every ESC reports its motor's speed, and
`core_control::rpm_notch` puts a narrow notch on the gyro at each motor's
rotation frequency and its multiples, after the low-pass: rotor frequency
`f = eRPM / (MOT_POLES / 2) / 60` Hz, harmonic `h` notched at `h · f`,
15 Hz wide (PX4's `IMU_GYRO_DNF_BW` default, a constant here). Three
parameters, all PX4's ESC-RPM dynamic notch by behaviour and defaults:

| Parameter | Default | PX4 | Meaning |
|---|---|---|---|
| `GYRO_RPM_EN` | 0 | `IMU_GYRO_DNF_EN` bit 0 | 1: the notches run (disarmed only) |
| `GYRO_RPM_HMC` | 3 | `IMU_GYRO_DNF_HMC` (3, up to 7) | harmonics per motor, 1..3 (disarmed only) |
| `GYRO_RPM_MIN` | 25 Hz | `IMU_GYRO_DNF_MIN` (25) | a harmonic below it is not notched |

A notch is bypassed, and the gyro passes it unchanged, when the bank is
off, when its motor has not answered for 100 ms (PX4 keeps the last
speed 3 s; a notch at a speed the motor no longer turns at only adds
lag), when its frequency is below `GYRO_RPM_MIN` (a stopped or idling
motor; PX4 instead holds the notch at the minimum) or above 0.45 of the
loop rate (near Nyquist). A motor without a reply keeps only its own
notches out. A notch that comes back in starts from its input, so it
does not kick the gyro, and a NaN through the bank settles every notch
and passes the input. `MOT_POLES` must be right: a wrong pole count puts
every notch at the wrong frequency.

Cost on the F405 (release build, the control interrupt): an active notch
is about 90 instructions per step for the three axes, a bypassed one
nothing once its motor row is past the last active one; following one
motor's new reply (one `sincosf`, three coefficient sets, one division
each) about 200. Four motors at three harmonics are 12 notches, roughly
1 900 instructions, about 1.5 % of the 1 ms step at 168 MHz; eight
motors double it. The bank is fixed at 8 motors × 3 harmonics (no
allocation, 1.6 kB of state); off (the default) it costs a few tests.

### Hover thrust: learned in flight (ADR-0030, ADR-0022)

`THR_HOVER` (default 0.5, PX4's `MPC_THR_HOVER`) is the motor command that
holds a hover; AltHold, the landing detector and the maybe-landed rule
use it. PX4's one-state hover thrust estimator learns it in flight
(`core_autopilot::hover`): measurement `a_up = g T / h − g` from the
accelerometer rotated to the world and the collective the mixer delivered,
3-sigma gate, variance bump when the innovations stay on one side, noise
learned from the residuals, the estimate kept within `THR_HOVER` ± 0.2. It
runs only in the air and **1 m above where the vehicle stood** (PX4's
rule), not under the bench profile, not in a thrust hop. When the
estimate has been converged for 2 s in a flight it is written to
`THR_HOVER` at disarm (`HoverThrustLearned`), so the next flight starts
from it; `THR_HOVER_SAVE` 1 makes the board save it by itself.

Consequences of the base value 0.5: a vehicle that hovers at 0.7 (the
Crazyflie, the 2 kg reference at 0.64) takes off slowly in AltHold, and
one outside 0.3..0.7 cannot be learned from 0.5 at all: set `THR_HOVER`
near the truth, or fly the first flight in Stabilize above 1 m.

### Take-off (ADR-0030)

A commanded take-off (`NAV_TAKEOFF` into AltHold) ramps PX4's way: the
upward climb set point rises over 3 s (`MPC_TKO_RAMP_T`) from `−g / k_p`
(no thrust) to what AltHold asks for, so the thrust rises from zero; the
climb integrator is held at zero meanwhile (a deviation: our ramp ends at
the small climb a 0.3 m take-off asks). A pilot's take-off in Stabilize and
a thrust hop need no ramp: the throttle or the hop's own profile is the
ramp. All three fly the same rate loop with the same maybe-landed rule.

**A pilot's take-off and landing (manual throttle, DL380).** Leaving
`landed` needs the stick above the bottom and one of:

- **the IMU's lift-off cue** (`multirotor/liftoff.rs`): the roll-pitch
  rate, low-passed at 0.1 s, above 8 deg/s for 0.2 s. A vehicle on its feet
  cannot turn about roll or pitch; one that has left them wobbles at once.
  Measured on the first flight (GEPRC F405 HD 5", 2026-12-01): 2..3.8 deg/s
  through four ground runs with propellers up to a quarter throttle,
  7..12 deg/s within half a second of both lift-offs. The logged rates are
  the test (`liftoff/tests.rs`, flight 35 seen at 20.2 s for a lift-off at
  about 19.5 s, flight 37 at 12.7 s for 12.45 s);
- the collective at 90 % of the (learned) hover thrust;
- a climb above 0.15 m/s, or a rise of 0.5 m over the height it last idled
  at (upward only: rotor wash pulls the baro down at spool-up, which never
  fakes a take-off);
- no vertical estimate at all (the stick above the bottom is then a
  take-off: losing the torque in the air is the worse mistake).

The cue is what does not depend on `THR_HOVER` or the barometer. On that
flight the quad hovered at 0.20..0.22 under the 0.27 that 0.9 x
`THR_HOVER` 0.3 asked for, and the wash pulled the height estimate down
1..4 m at every spool-up, so neither the thrust nor the climb path fired:
the vehicle stayed "landed" for its whole flight and `CRASH_GND`'s
no-take-off guard disarmed it 10 s after arming, in the air. PX4 takes
the same decision from the thrust alone (its land detector leaves landed
once a manual throttle is above idle + 0.01) and keeps a vehicle landed
only while its roll-pitch rate stays under 50 deg/s (`LNDMC_ROT_MAX`
20 deg/s, 2.5 times once landed). Here landed is kept until the vehicle has
left its feet, so the integrator does not wind up on the ground (above),
and the rotation threshold is lower, held for a time instead of widened.

Landing with the stick at the bottom (0.3 s still with a vertical
estimate, or 8 s without one) also needs, as PX4's maybe-landed state, the
roll-pitch rate under 20 deg/s and no free fall (specific force under
2 m/s² for 0.3 s): a vehicle rocking in a limit cycle or dropping with the
stick at the bottom is in the air, and latching landed there would clear
its integrator and arm the ground guards (the pre-flight review's S4).

### How a thrust hop ends (HL1)

The hop's ramp up and hold are open loop. Its end (the hold over, Land,
the supervising link lost, a critical battery) depends on whether the core
counts it as off the ground and on the estimate. "Off the ground" is the
level, not a measurement: the level reached 90 % of `THR_HOVER` (a vehicle
whose real hover is above the estimate may still be standing):

| Case | End |
|---|---|
| Level stayed under 90 % of hover (counted on the ground) | The hop's own ramp down at the ramp-up rate, the disarm at idle: nothing can fall. |
| Level reached 90 % of hover, attitude and vertical estimate valid (a barometer is enough) | **Land**: the staged descent ([landing descent](modes-and-failsafe.md#landing-descent)) on the climb controller, the touchdown detected and the thrust ramped away before it is believed, then idle with no torque and the rate integrator cleared, the disarm 1 s later. The mode reads Land. |
| Level reached 90 % of hover, no vertical estimate | The hop's ramp down, from at most the thrust that sinks the vehicle at 0.3 m/s² (PX4's descent without a vertical speed) and from hover to idle in no less than 5 s; the disarm at idle. |

Before HL1 every hop ramped down open loop at the ramp-up rate: below
hover the vehicle fell rather than descended, and after touchdown the
attitude loop and its integrator kept acting on a vehicle standing on its
feet. On the simulated nano (hover 0.70, OxiDeck's 1.5 s ramp and 1 s
hold) 0.72 rose 0.39 m and landed at 2.0 m/s; through Land it rises
0.29 m and lands at 0.70 m/s, disarmed 2.7 s after the hold
(`scenarios/gcs/thrust_hop_hard_touchdown.toml`). 0.65 does not leave
the floor, but its level is above 90 % of `THR_HOVER` 0.7 (0.63), so the
core counts it as off the ground: it ends through Land (the second row),
which finds it still on the floor and disarms within 3 s
(`thrust_hop_no_liftoff.toml`). Without a barometer the slow ramp lands
the 0.72 hop at 1.5 m/s: softer than the fall, not soft
(`thrust_hop_no_height.toml`).

The simulated floor cannot tip a vehicle over, so the bench case (2026-11-21,
three tip-overs of three at 70 % on the Crazyflie, none at 65 %) is not
reproduced, only its precondition: the touchdown speed. Whether Land's
touchdown stops the tip-over is to be seen on the bench. One known
difference from PX4 stays: PX4 drops to the minimum thrust once ground
contact has held for a third of a second; our touchdown confirm (0.3 s)
and thrust ramp (0.7 s) keep the attitude loop acting on the ground for
about a second.

**Touchdown handling (HL2, ADR-0036).** In that second the core now does
what PX4 does at ground contact, from the moment the confirm has passed
(the touchdown is suspected) in every landing with an automatic throttle
(Land and so the hop's Land, the failsafe's, Return's, a mission's, a
stick landing in AltHold or PositionHold): a level attitude target at the
held heading, the horizontal velocity integrators cleared and the
position target on the vehicle every step, the rate integrator frozen,
and no airmode in the mixer (the torque comes down with the thrust). Near the ground
(within 1 m of the arming height in a landing descent, and through a
commanded take-off's ramp) the tilt is limited to 12 degrees, PX4's
`MPC_TILTMAX_LND`. What the simulated floor shows (it holds the vehicle
still, so this is the precondition of a tip-over, not one): in a 3 m/s
wind on the 2 kg reference the commanded tilt from the suspicion on goes
from 11 degrees to level and the lateral share of the thrust from 0.078
to zero (`land_touchdown_in_wind.toml`); at the contact itself, before
the 0.3 s confirm, it still leans (9.9 degrees). On the hop's Land
without a position the target was level already; there the frozen
integrator and the airmode off are what change (torque on the floor
2.5e-4 to 2.3e-4 N·m, `thrust_hop_touchdown_torque.toml`). A suspicion
that was not one (`poshold_touch_and_go.toml`: the stick raised during
the ramp) resumes from where the vehicle is, the wind's share learned
again: 0.44 m of drift against 0.22 m before.

Without a vertical estimate every other landing (the failsafe's, a link
loss included) is now the blind descent (modes page): a sink thrust that
holds `FS_DESCENT_VEL` on the dead-reckoned vertical speed until the
accelerometer shows the floor (a thrust probe the floor answers and the
air does not) or a time bound passes, then idle and the disarm; before, it
held 90 % of hover until someone disarmed it.

**Barometer in the propeller wash (HL1).** The hop exists because the
bench of 2026-11-19 found the Crazyflie's barometer unusable near the
ground: the pressure rises with thrust under the propellers (0.8..1.2 m
low at 25..29 %), and a Land on the desk did not end in 5 s. A hop that
left the ground now lands on that height, so the estimator has PX4's
ground-effect handling (estimator page): while the core
expects ground effect (armed and landed in any mode, a hop, a commanded
take-off, a landing descent, a slow stick landing near the ground, and
10 s after), a barometer reading below the estimate is not believed
within a 4 m dead zone. The simulator's barometer can carry a wash model
(`[scenario.plant] baro_wash_pa`, off by default; since HL3 with an
optional lag behind the motors, `baro_wash_tau_s`, and a motor-vibration
shift and noise on the accelerometer, `accel_vib_bias_mps2` and
`accel_vib_noise_mps2`), fitted to that one
bench observation. With it, before the dead zone: a take-off to 0.3 m
climbed to 1.75 m and a Land from there never ended (the estimate 3.5 m
under the floor, the thrust at hover on the floor), and the 0.72 hop's
Land was still on the floor at hover thrust 8 s later; with it, the
take-off peaks at 0.77 m and the Land disarms 2.8 s after the command,
the hop disarms 2.7 s after its hold (`land_low_baro_wash.toml`,
`thrust_hop_baro_wash.toml`). Whether the real wash is as the model
says is the bench's to show.

### Drag fusion (ADR-0030)

Without GNSS the estimator can use a multirotor's drag to observe its
velocity and its tilt; it needs the drag over the mass, `EKF_DRAG` (1/s;
PX4's `EKF2_MCOEF`, fused only with `EKF2_DRAG_CTRL`). Default 0, off, as
PX4's. Roughly 0.05 for 5- to 10-inch quads, 0.2 for a 30 g nano; a wrong
value is worse than none (the nano with 0.05 never disarmed after a
failsafe landing in simulation).

### Frames (ADR-0016)

One firmware flies every multirotor frame; `FRAME_TYPE` picks it at boot:

| Code | Frame | Motor order (`OUTn_FUNC` position n) |
|---|---|---|
| 0 | Quad X | front right, rear left, front left, rear right (the core's original order) |
| 1 | Quad + | rear, right, left, front |
| 2 | Hexa X | rear right, front right, rear left, front left, right, left |
| 3 | Hexa + | rear right, front right, rear left, front left, front, rear |
| 4 | Octo X | mid-front left, front right, mid-rear right, rear left, front left, mid-front right, rear right, mid-rear left |
| 5 | Octo + | front left, front right, rear right, rear left, front, right, rear, left |

The geometry (unit-arm positions and spin) lives in
`core_vehicle::Frame::geometry`; every frame except quad X follows
Betaflight's motor order and spins, so `OUTn_FUNC = -1` means "output n
drives motor n" for them (quad X keeps the Betaflight printed numbering
mapping of ADR-0015). The allocation builds its effectiveness matrix
from these tables ([Allocation](#allocation-adr-0019)); the simulator
flies the same tables
(`sim_vehicles::frames`, checked equal by a test) and
`every_frame_takes_off_holds_height_and_lands` flies each frame in SITL.
A new frame: [Add a frame type](../guides/add-frame.md).

## Allocation (ADR-0019, ADR-0030)

`core_vehicle::Effectiveness` is the matrix B: six rows (torque roll,
pitch, yaw; force x, y, z; body FRD) and one column per actuator
(`MAX_ALLOC_ACTUATORS`, 8 today). Since ADR-0030 it is built from the
frame table alone, on a unit vehicle (`unit_vehicle`): a column is
`(-right, forward, spin, 0, 0, -1)`, with `spin` the frame's yaw sign
flipped when the rotors turn the other way (the board file's `spin`,
ADR-0024). Nothing of the vehicle's size reaches it.

`core_allocation::Mixer::new` inverts B once, in `Autopilot::new`:
`M = Bᵀ (B Bᵀ)⁻¹` over the axes B can produce (Gauss-Jordan with
pivoting, f32). Rows go in PX4's priority order (thrust z, roll, pitch,
thrust x, thrust y, yaw); a dependent row is dropped (a multirotor has no
x/y force rows; a frame with all propellers spinning one way would lose
yaw). An error (NaN entry, dead motor column, a required axis missing,
singular) refuses every arm with `MotorOutputs`; the presets always
invert. M is then normalised PX4's way (`authority`): roll and pitch by the
larger of `sqrt(Σ m² / (k/2))` of their columns (k non-zero entries), yaw
by its largest entry, so a roll demand of 1 moves each motor of a quad X
by about 0.71 and a yaw demand of 1 by up to 1; the collective is the
motor command times the motor count.

Every step the autopilot calls `Mixer::allocate` with the motor limits
idle .. 1 (motor commands: PX4's default linear thrust model,
`THR_MDL_FAC` 0):

1. roll/pitch contributions (`M · torque`): if their spread does not fit
   in the motor range, they are scaled down together (direction kept),
   flags `roll`/`pitch`;
2. collective: shifted along its column to bring the motors inside,
   PX4's two-pass gain; raised is `thrust_lower`, lowered `thrust_upper`;
3. yaw: added last and scaled into the room left (flag `yaw`).

`AIRMODE` picks how far step 2 may go: 0 only down
(roll/pitch gives way at low thrust instead, no authority at zero
throttle; PX4's default, and this project's from 2026-11-24 to
2026-11-28), 1 up or down for roll/pitch, yaw never
raises thrust (PX4's Crazyflie airframe's), **2 the collective moves for
yaw too (yaw is scaled to fit the spread first; the default since
2026-11-28, DL351: full authority at zero throttle on every
axis, the behaviour of Betaflight's default mixer)**. With 2 a large yaw
demand is given before the collective: the thrust rises to deliver it,
whatever the climb loop or the stick asks for. Every mode keeps
the limits and roll/pitch before yaw. PX4's 15 % yaw margin above full
thrust is not used. Airmode is off during a suspected touchdown and, with
`LAUNCH_CTL` 0, while landed (rate loop section above).
`zero_throttle_flip_airmode.toml` rolls the nano through a full turn in
Manual at zero throttle and recovers in the air; with airmode 0 it does
not turn at all.

PX4 refuses stick arming (a yaw gesture) with airmode 2, because the held
yaw stick would spin the motors up at arming. Here arming is by switch or
command only, whatever `AIRMODE`, with the throttle at the bottom (`RC_ARM_CH`); there is no
stick gesture, so no such refusal is needed.

The result carries the motor commands, the saturation flags (the climb
PI freezes on the thrust flags, `ActuatorSaturated` on a torque flag), the
achieved wrench and `unallocated`, the signed wrench that saturation left
out (the rate integrator's anti-windup). The crate's tests check the
saturation order and every airmode directly on `Mixer::allocate`.

The vehicle type lives **only** here (vehicle plug-in and allocation):
the estimator and the rest of the core are vehicle-independent. TinyMPC
and the safety filter of plan §5.1 are not implemented yet.

## Output guarantees

Actuator outputs are sanitised unconditionally (no `NaN` reaches an ESC);
disarm writes zero to every motor channel; a clock fault holds the last
command for that step instead of cutting the motors.
