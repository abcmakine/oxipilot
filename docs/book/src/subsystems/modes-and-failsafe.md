# Modes, arming and failsafe

Crate: `core-autopilot` (`crates/core-autopilot/src/`, the `Autopilot` methods split by topic). The
failsafe lives there too (`supervise.rs`, `failsafe.rs`); `core-failsafe`
holds only the failsafe's parameter group (`FailsafeParams`). Every
safety decision over the mode (`control`, `handle_command`, the landing
descent, the estimator-reset follow, the mission step) lists each mode,
with no `_` arm, so a new mode is decided at each of them. Where each rule is decided:
[Code map](../reference/code-map.md).

![Arming, modes and the failsafe chain](../diagrams/modes-failsafe.svg)

The state diagram is drawn from `FlightMode` and from `supervise` and the
functions it calls. An accepted arm always enters Stabilize; the operator
modes (Manual, Stabilize, AltHold, PositionHold) and the automatic ones
(Mission, Land, Return) change by the mode switch or a command, each with
its own entry checks. A lost supervising link (RC, or the ground station
with `RC_NEED` 0) sends an operator mode or Mission into SafetyOverride
with a hold of `FS_HOLD_T` when there is a height estimate; the link back
in the hold returns the previous mode, the hold over returns home when
home and position are known, else the vehicle descends where it is. Other
losses go to SafetyOverride without the hold, a lost position in
PositionHold falls back to AltHold, a lost height in AltHold to Stabilize
when RC frames are fresh. A critical battery lands (or returns), an
emergency battery lands, a fence
breach returns or lands. Every armed mode ends in Disarmed: a detected
landing, a disarm on the ground, the kill switch, a forced disarm, a
crash guard or idling on the ground. The sections below give each rule
with its tests.

*Text version:* Disarmed -(arm accepted)-> Stabilize. Operator modes <->
automatic modes (mode switch, SetMode). Operator mode or Mission -(link
lost)-> SafetyOverride/Hold -(link back)-> previous mode; Hold -(over,
home and position known, in the air)-> Return, else descend in place.
Attitude lost (not Manual; a silent IMU is a lost attitude), IMU silent
(every mode, Manual too; disarmed after 1 s of it), position lost (Return,
Mission; after 5 s of dead reckoning, 1 s while the receiver contradicts
the estimate, ADR-0037), height lost (Land; AltHold/PositionHold without
RC) -> SafetyOverride. Battery critical -> Land or Return; battery
emergency -> Land (Return included). Fence breach ->
Return or SafetyOverride (a landing under way is kept); 20 m further out
than the breach -> the forced landing (SafetyOverride), 20 m more -> its
level descent. Return without progress (20 s) or climb (10 s) -> Land (the
forced landing while the fence forces it). Any armed mode -> Disarmed.

## Modes

| Mode | Needs | Behaviour |
|---|---|---|
| Disarmed | - | Motors at zero |
| Manual | RC | Rate mode: sticks give body rates (`ACRO_RATE` roll/pitch, `ACRO_YAW_RATE` yaw, shaped by `ACRO_EXPO` / `ACRO_EXPO_Y`: `(1 - e) x + e x^3`, PX4's curve) and collective thrust, passed straight through (no tilt compensation); nothing levels the vehicle (PX4's Acro). Flies on the gyro alone: losing the attitude estimate does not force it out, losing the gyro (no usable IMU sample for 50 ms, see [IMU loss](#imu-loss)) does |
| Stabilize | attitude, RC | Sticks give tilt, yaw rate and collective thrust. The yaw stick is a rate, no heading is held, see [Heading in Stabilize and AltHold](#heading-in-stabilize-and-althold). Every arm enters it; without fresh RC frames (`RC_NEED` 0) no stick is the throttle at the bottom: motors at idle on the ground, see [Without an RC transmitter](#without-an-rc-transmitter-rc_need-0). A [thrust hop](#thrust-hop) runs inside it |
| AltHold | + vertical estimate | Throttle stick is a climb rate; tilt and yaw as in Stabilize. Also the mode a [take-off command](#commanded-take-off) flies in, sticks centred when there are none |
| PositionHold | + horizontal position (real GNSS) | Holds position and altitude |
| Mission | position, a valid mission | Flies the uploaded items ([Missions](missions.md)) |
| Return | position, home | Back to home, hover, land, disarm |
| Land | attitude, vertical estimate | "Land here, now" (PX4 Land), see [below](#land) |
| Hold | position, home | Loiters at the point where it was selected (PX4's AUTO_LOITER), or where a take-off or a `DO_REPOSITION` put it; see [Hold, Takeoff and "go here"](#hold-takeoff-and-go-here) |
| Takeoff | position, home | Climbs in place to `TKO_ALT_MAX` above home, then Hold there (PX4's AUTO_TAKEOFF); see [below](#hold-takeoff-and-go-here) |
| SafetyOverride | - | Level attitude and controlled descent when RC or attitude is lost (in Manual: when the gyro is lost); with a silent IMU a sink thrust without torque, see [IMU loss](#imu-loss) |

The MAVLink `custom_mode` numbers are in the [MAVLink contract](../reference/mavlink.md).
They are `FlightMode::code` (`core-types`), written once; a mode request
(`DO_SET_MODE` on the board and in SITL, an `RC_MODEn` position) is
decoded by `FlightMode::from_set_mode` / `from_selected_code`, which
accept only the modes `FlightMode::is_selectable` lists (Manual ..
Land, Hold, Takeoff). A request that is not a number, negative, a
fraction, 0 or 8 is refused: a malformed mode request never disarms and
never asks for SafetyOverride. `RC_MODEn` may name 9 and 10 as any other
mode.

PositionHold, Return and Land are flown together in SITL by
`scenarios/position/` (roadmap D5, D6): 3.4 m/s wind with 1 m/s gusts,
a draggy frame and a GNSS that wanders by 1 m. Measured on the committed
seeds: PositionHold holds within 1.34 m of its point for 80 s; Return
from 36 m touches down 0.23 m from the take-off point at 0.72 m/s; Land
stays within 0.55 m of where it was asked and touches down at 0.69 m/s.
Over eight other seeds each: PositionHold within 2.1 m, Land within
0.75 m, the Return touchdown within 2.4 m of home (the receiver's wander
moves where the core believes home is), which is why that criterion is
3 m.

### Heading in Stabilize and AltHold

In the two modes the pilot flies attitude with, the yaw stick does one
thing (as in PX4's Stabilized; DL70 removed the heading-hold option
`STAB_YAW_HOLD`):

- **Yaw is a rate only**, as PX4's Stabilized. The yaw stick commands a body yaw rate (`STAB_YAW_RATE` at full
  stick); with the stick centred the yaw rate is only damped to zero, no
  heading is held. Roll and pitch still come from the attitude error
  (`AttitudeController::update_yaw_rate`). The heading target
  (`yaw_sp`) follows the measured heading every step, so a mode that
  holds a heading starts from the current one, without a jump. On the bench (the airframe
  cannot turn, or is turned by hand) no heading error is left to drive
  the yaw once the stick is centred. A limit cycle of the rate loop itself
  would still show on the yaw outputs; status slot 17 (`yaw osc ...`)
  shows its frequency on the board. (History: on the GEPRC, 2026-11-17,
  props off, the INDI rate law of that time cycled at about 35..45 Hz from
  its model's wrong yaw inertia, aliased by the 8 Hz motor telemetry into
  a steady-looking 100..150 us diagonal difference; since ADR-0030 the
  rate loop is PX4's PID, [Control](control.md#rate-pid-adr-0030).)
- Since ADR-0030, with the throttle above idle while still landed (a
  pilot's take-off in Stabilize or AltHold) the heading target follows the
  measured heading every step, as it already does at idle,
  so the heading held after lift-off is where the vehicle points when it
  leaves the ground (PX4 resets the yaw target on the ground
  too). That target matters only when the mode changes to one that holds
  a heading.

PositionHold, Mission, Return and Land (and the failsafe landing) always
hold the heading: they fly in a frame tied to it. Manual is a rate mode
on all three axes.

### Land

The operator's landing: `Command::Land` or `SetMode(Land)`, from the
ground station (`DO_SET_MODE` 7, `NAV_LAND`), the mode switch (an
`RC_MODEn` slot set to 7) or any other source. A plane lands its own
way (a descending circle, the flare; [the plane](plane.md), ADR-0060
PN3); the rest of this section is the multirotor's.

- **Entry** from any armed mode, a failsafe hold included
  (`enter_land`). Refused while disarmed (`NotArmed`), without attitude
  (`EstimatorNotReady`) or height (`MissingSensorForMode`: neither the
  descent nor the touchdown could be known), and while a geofence action
  is in force (`ComplianceDenied`).
- **Descent** where it is, at the [landing descent](#landing-descent)
  rate, with the same code as the
  failsafe landing (the SafetyOverride branch of `control`, without its
  hold): the horizontal position is held when the estimate supports
  position control, otherwise the attitude is levelled. While RC is
  there the sticks nudge it (velocity with a position, tilt as in
  Stabilize without one) and the yaw stick turns it; the throttle stick
  does nothing. Touchdown: the [landing detection](#landing-detection)
  with the thrust ramp, then a disarm 1 s on the ground.
- **Exit**: the pilot leaves it with another mode, by moving the mode
  switch (its current position is taken at entry, so only a change acts)
  or by a command. A landing the fence or a failsafe started is
  SafetyOverride, not Land: the fence's cannot be left until the vehicle
  is back inside (Land included), a failsafe's follows the failsafe rules
  below.
- **Losses**: RC loss does not interrupt it (as in PX4); loss
  of attitude or of the height estimate hands over to SafetyOverride
  (rate damping, or the level open-loop descent); loss of position only
  stops the position hold (levelled instead).

### Landing descent

Every automatic landing with a height estimate (Land, the failsafe's
descent, Return's last phase, a mission's Land) descends in PX4's stages
(`land_descent_mps`, DL120): at `ALT_VEL_DOWN` (1.5 m/s, PX4
`MPC_Z_VEL_MAX_DN`, which PX4's landing uses the same way) above
`LAND_SLOW_ALT` (10 m, `MPC_LAND_ALT1`), at `FS_DESCENT_VEL` (0.7 m/s,
`MPC_LAND_SPEED`) below `LAND_FINAL_ALT` (5 m, `MPC_LAND_ALT2`), linear
in the height above home between the two. `LAND_SLOW_ALT` is read as at
least `LAND_FINAL_ALT`; `LAND_FINAL_ALT` above the flight gives one rate
all the way. A descent without a height (the blind descent) keeps
`FS_DESCENT_VEL`. PX4's third stage (DL487): while a valid
downward range sample (`Inputs::range`: quality above zero, a finite
positive distance, the ray within 30 deg of the vertical, at most 200 ms
old; `range.rs`) puts the ground at most `LAND_CRAWL_ALT` (1 m,
`MPC_LAND_ALT3`) below, the descent crawls at `LAND_CRAWL_VEL` (0.3 m/s,
`MPC_LAND_CRWL`; never faster than the landing rate). Without one the
landing rate holds to the ground, as in PX4. No board or SITL sensor
feeds `Inputs::range` yet (no driver, no log record, no terrain state in
the estimator), so today the band is only taken where a platform
supplies range samples. Tests:
`with_a_valid_range_the_landing_crawls_below_the_band`,
`without_a_range_the_landing_keeps_todays_speed` (`tests/land.rs`). Measured in SITL
(`rtl_command_climbs_returns_home_lands_and_disarms`): a Return from
PX4's `RTL_RETURN_ALT` of 60 m descends in 44.9 s (67.9 s from the
command, 30 m out); at one rate of 0.7 m/s the descent took 86 s.

### Hold, Takeoff and "go here"

ADR-0057 NP4, PX4's AUTO_LOITER, AUTO_TAKEOFF and its guided commands
(`core-autopilot/src/guided.rs`, the navigator's `loiter.rs` and
`reposition.rs`). Each needs what Return needs: the attitude, armed, a
valid position and home (`refused: no position, height or heading`
otherwise), and none is taken while the fence's action is in force.

- **Hold** (mode 9) holds the point and height where it was selected;
  a vehicle in motion brakes and comes back to it. The sticks do not
  move it (PX4 leaves Hold for Position on a stick, `COM_RC_OVERRIDE`;
  not yet here). On the ground it idles and disarms after
  `DISARM_IDLE`.
- **Takeoff** (mode 10) climbs where the vehicle stands to `TKO_ALT_MAX`
  above home (PX4's `MIS_TAKEOFF_ALT`; under the fence ceiling; already
  higher: its present height), then the mode becomes Hold at that
  point. Taken on the ground or in the air; refused while a thrust hop
  runs. `NAV_TAKEOFF` stays the AltHold take-off of
  [below](#commanded-take-off).
- **`DO_REPOSITION`** ("go here") flies to the point at the asked ground
  speed (slower than 3 m/s only, today's position hold limit) and holds
  it in Hold, the heading turned when one is given. A point or height
  not given keeps Hold's (or, from another mode, where the vehicle is).
  Refused on the ground (`on the ground: take off first`), below home,
  and beyond the fence: outside its radius or above its ceiling, each
  less its buffer (`compliance`).
- **`DO_CHANGE_ALTITUDE`** is a reposition with only a height.

Like Mission and Return, Hold and Takeoff go to the failsafe when the
position is lost (the level descent), when the attitude is lost, and
when the supervising link is lost (its hold, then Return). Flown in
SITL by `scenarios/guided/`: Takeoff ends within 0.11 m of its 5 m and
0.35 m from where it stood; a reposition 26.9 m out arrives and holds
within 0.1 m; Hold selected at speed holds within 0.21 m with the stick
still forward; and the faults (disarmed, on the ground, no position,
beyond the fence, the position lost in Hold).

### Commanded take-off

`Command::Takeoff { alt_m }` (MAVLink `NAV_TAKEOFF`, height in param7;
ADR-0024 D2 option B), for a flight without a pilot on the sticks:

- **Accepted** armed, on the ground (`landed`), in Stabilize or AltHold,
  with attitude and a height estimate. Refused with `EstimatorNotReady`,
  `NotArmed`, `MissingSensorForMode` (no height), `OutOfRange` (not a
  positive number; the board and the SITL bridge already refuse such a
  param7 with `DENIED`), `FailsafeActive`, `ModeUnsupportedForVehicle`
  (any other mode), `AlreadyInState` (in the air), `ComplianceDenied`
  (a fence action in force), in that order.
- **With a position** (a horizontal position and home, no hop running,
  a geofence that allows automatic flight: what the Takeoff mode needs),
  it is the [Takeoff mode](#hold-takeoff-and-go-here)'s climb, in place,
  to `alt_m` above home (`TKO_ALT_MAX` when no height is given), under the
  fence ceiling: the horizontal position is held against the wind (PX4's
  `NAV_TAKEOFF`; DL485: in 2 to 5 m/s of wind the AltHold take-off
  below drifted 16 to 43 m in the PX4 comparison, PX4 1.6 to 4.4 m). It
  is done 0.5 m under the height (half-way up for a take-off lower than
  1 m) and Hold takes over there. The failsafes act as in AltHold (the
  link-loss hold, the battery action); a lost position is the failsafe's
  descent, as in Hold. A link restored during the hold gives back
  Takeoff, which is then Hold at the height the hold kept.
- **Without a position** (indoors, no GNSS): AltHold with the height set point at the
  ground reference plus `alt_m`. The ground reference is `home_alt_m`,
  the estimate's height frozen at arming, where `Outputs::height_m`
  reads zero: 0.3 m means 0.3 m above the ground the vehicle stands on,
  as the ground station is shown. A command without a height (MAVLink
  NaN) climbs to `TKO_ALT_MAX` (default 2.5 m, PX4's `MIS_TAKEOFF_ALT`;
  DL70: no longer a ceiling); the geofence ceiling still clamps. **PX4's
  take-off ramp** (ADR-0030): the thrust rises from zero over 3 s (the
  climb set point ramps from `-g / k_p`), the climb integrator held at
  zero meanwhile; it stands on `THR_HOVER` (a vehicle hovering at 0.7
  against the default 0.5 is slow to leave the ground: set it, or fly in
  Stabilize first, [tuning](../guides/first-flight-tuning.md)). The
  climb is AltHold's own (`ALT_P` 1.5 /s on the height error, at most 1
  m/s, the fence's climb limit on top); the landing detection is
  AltHold's, with a take-off request held until the vehicle has left the
  ground (`takeoff_pending`: a low target, under 0.2 m, would otherwise
  ask too little climb to count as one).
  - **Attitude**: level, the yaw damped (sticks centred when there are none;
    with fresh RC frames the sticks act as in AltHold, the throttle stick
    included: at the bottom it is a descent). No horizontal position is
    used or needed: the vehicle drifts with its trim and the air (ADR-0024
    section 6.4).
  - **After it**: it stays in AltHold until another command (Land, a mode,
    a disarm) or the failsafe. There is no time limit in the core; the
    ground station sends Land.
- **Not left the ground** (DL486): with an automatic throttle
  the request ends the landed state, but the take-off counts only once
  the vehicle is seen leaving the ground (a climb above 0.15 m/s, the
  lift-off wobble, or a rise of 0.2 m). Without one 5 s after the
  request, with no climb asked any more (the throttle stick called the
  AltHold take-off off: its set point is back on the ground), the take-off
  ramp over and the vehicle still, it is landed again: the idle disarm
  (`DISARM_IDLE_T`) and the link loss on the ground (the disarm, not
  Return) apply as they do before a take-off. The position take-off is
  the Takeoff mode's, which reads no sticks: the stick does not call it
  off.
- **Bench profile** (props off): the take-off is accepted, the vehicle
  cannot climb, so the climb controller winds the motors up to the bench
  limit (50 %); Land brings them down and the landing detection disarms.
  The bench profile's 60 s arm limit still disarms.
- Tests: `takeoff_is_refused_with_the_reason_that_applies`,
  `takeoff_is_refused_without_a_height_estimate`,
  `takeoff_climbs_in_althold_to_the_ground_reference_plus_the_height_clamped`,
  `take_off_with_a_position_holds_the_point_against_wind`,
  `take_off_without_a_position_still_climbs_in_althold`,
  `take_off_ends_in_hold_at_the_requested_height`,
  `a_take_off_that_never_leaves_the_ground_disarms_after_disarm_idle_t`,
  `rc_loss_on_the_ground_after_an_aborted_take_off_disarms_and_never_climbs`
  (`crates/core-autopilot/src/tests/takeoff.rs`); SITL
  `nano_takes_off_by_command_hovers_and_lands_without_any_rc`; scenarios
  `scenarios/gcs/commanded_hop_and_land.toml` (no GNSS: AltHold) and
  `scenarios/guided/takeoff_command_in_wind.toml` (5 m/s wind: in place,
  then Hold).

### Thrust hop

`Command::ThrustHop { ceiling, ramp_s, hold_s }` (MAVLink 31012: param1
ceiling, param2 ramp s, param3 hold s; ADR-0024 6.7): the first flight
without a height estimate in the loop, because the barometer reads up to
1.2 m low under the propellers near the ground (measured on the
Crazyflie).

- **Accepted** armed, on the ground, in Stabilize, with a valid
  attitude. Refused with `NotArmed`, `EstimatorNotReady`, `AlreadyInState`
  (a hop running), `FailsafeActive`, `ModeUnsupportedForVehicle` (any
  other mode), `NotLanded` (in the air), `ComplianceDenied` (a fence
  action), `BatteryLow` (battery critical), `OutOfRange` (an argument not
  finite, or the ceiling not above zero), in that order. The board and
  the SITL bridge refuse such parameters before the core (`DENIED` and
  `refused: thrust hop needs param1 > 0, ramp, hold`).
- **Arguments** (`core_autopilot::hop::clamp_args`): the ceiling is the
  motor command every motor gets when level, the fraction of the motor
  range the ESCs receive, clamped to `MOT_IDLE` .. 1 and, under the bench
  profile, to its cap (50 %); the ramp to 0.2..5 s; the hold to 0..10 s.
  `ThrustHopStarted` carries the values in effect.
- **Profile**: from `MOT_IDLE` up to the ceiling over the ramp, the hold,
  then the end (HL1, [control](control.md#how-a-thrust-hop-ends-hl1)): a
  hop that never left the ground ramps down at the same rate and disarms
  at idle; one that left it lands through **Land** when the attitude and
  a vertical estimate are valid (the mode turns Land: the staged
  descent, touchdown, idle, disarm), and without a vertical
  estimate ramps down slowly from just under hover (0.3 m/s² of sink,
  hover to idle in at least 5 s) and disarms at idle. The collective is
  the level motor command itself (ADR-0030: the mixer's actuators are
  motor commands), no tilt compensation. Attitude target level, yaw rate
  zero, through the attitude P loop and the rate loop, the usual mixer;
  the sticks are not read.
- **Rate loop** (ADR-0030): PX4's PID, as in every mode. Its integrator is
  cleared at the start and held at zero until the level command reaches
  90 % of `THR_HOVER` (HL1: the rate I terms stay reset through a
  take-off until the vehicle has left the ground), then frozen again
  while the level is at most idle + 0.01 (PX4's maybe-landed rule for a
  manual throttle). Before HL1 it ran on the ground through the ramp and,
  near hover on a tilted floor, wound to its 0.3 limit.
  The hover thrust is not learned during a hop. `landed` turns false (no
  zero-speed hint to the estimator; a plain disarm is then refused, the
  forced one is not) once the level command reaches 90 % of `THR_HOVER`.
  Airmode is `AIRMODE`; with `LAUNCH_CTL` 0 it is off while
  the hop is still landed (DL351).
- **With the errors of a real vehicle** (SITL bench error plant, ADR-0029,
  ADR-0030): ceiling 0.72 on the nano tilts about 2 degrees, slides 0.07 m,
  turns about 13 degrees (since HL1; before it, with the integrator
  running on the ground and the fast ramp down: 3 degrees, 0.21 m, 14;
  scenario
  `thrust_hop_bench_errors.toml`); the hop of before (INDI's proportional
  law) tilted 18, slid 0.75 m and turned 28.
- **Ends early**, the same way as at the end of the hold (on the ground
  the ramp down, in the air Land or the slow ramp down): `Land` (or
  `SetMode(Land)`), the supervising link lost (ground station with
  `RC_NEED` 0, or RC once it supervises; no failsafe mode is entered, and
  Land carries on without the link), battery critical (whatever
  `BAT_CRIT_ACT`), attitude lost (the ramp down, rate damping only). A
  disarm, the forced disarm, the kill switch, the bench time limit or the
  tilt cut-off stop the motors at once; another mode (a mode command, a
  fence action) drops the hop and flies. A second hop and a take-off are
  refused while one runs (`AlreadyInState`).
- **Events**: `ThrustHopStarted { ceiling, ramp_s, hold_s }`,
  `ThrustHopEnded { reason }` (`Completed` at the end of the hold,
  `Land`, `LinkLost`, `BatteryCritical`, `AttitudeLost`, `Disarmed`,
  `ModeChanged`); the disarm follows as `ModeChanged`. Board and SITL
  lines: `thrust hop: to 45%, ramp 1.5 s, hold 2.0 s`, `thrust hop: <why>,
  ramping down`, `thrust hop ended: disarmed`.
- **Bench profile**: allocated within the cap and handed to the squeeze
  through its exact inverse ([compliance](compliance.md#bench-profile)).
- Tests: `crates/core-autopilot/src/tests/hop.rs`, `multirotor/hop.rs`; SITL
  `a_thrust_hop_is_acknowledged_said_and_ends_by_itself`; scenarios
  `scenarios/gcs/thrust_hop.toml` (nano: ceiling 0.72, the plant hovers at
  0.70; up 3 cm, level, Land, touchdown 0.4 m/s, disarmed by itself),
  `thrust_hop_hard_touchdown.toml` (OxiDeck's defaults: 0.29 m up, Land,
  0.70 m/s; 2.0 m/s before HL1), `thrust_hop_no_liftoff.toml` (0.65: stays on
  the floor, but above 90 % of `THR_HOVER`, so it ends through Land, which
  disarms it), `thrust_hop_baro_wash.toml` (the barometer in propeller
  wash: Land ends thanks to the ground-effect dead zone), `thrust_hop_no_height.toml` (no
  barometer: the slow ramp, 1.5 m/s), `thrust_hop_link_loss.toml`,
  `thrust_hop_tip_over.toml`, `thrust_hop_bench_errors.toml`.

## Arming

Every refusal leaves an `ArmRejected` event with a reason, and on the
board a WARNING STATUSTEXT `arm refused: <text>` (the texts are in
`crates/firmware/src/notices.rs`; a STATUSTEXT holds 50 characters). The
arm switch and the ground station get the same checks: the switch is
turned into the same `Command::Arm` (`rc_switches`). The checks run in
the order of the table (`arm_reject_reason`, `crates/core-autopilot/src/arming.rs`)
and the first failure is the reason given. An accepted arm always enters
**Stabilize**; the mode switch then selects its position once. The whole
path from the ground station is in
[Life of a ground-station command](../architecture/ground-command.md#arm).

| # | Reason (wire code) | Refused when | STATUSTEXT (`arm refused: ...`) | Test |
|---|---|---|---|---|
| 1 | `AlreadyInState` (5) | already armed | `already armed` | `arming_an_armed_vehicle_is_refused_as_already_armed` |
| 2 | `KillSwitch` (17) | the kill switch (`RC_KILL_CH`) is high, whoever asks | `kill switch is on` | `the_kill_switch_stops_the_motors_in_the_air_and_blocks_arming`, `the_kill_switch_refuses_a_ground_station_arm_too` |
| 3 | `UnexpectedReset` (14) | the last start was a watchdog or brown-out reset; a power cycle or the reboot command clears it | `unexpected reset, reboot` | `a_watchdog_or_brown_out_reset_refuses_arming_and_a_deliberate_one_does_not`; SITL `after_a_watchdog_reset_arming_is_refused` |
| 4 | `PlatformFault` (19) | the platform found a fault at boot (`Config::platform_fault`, see [Firmware boot](firmware-boot.md)) | one of `firmware CRC mismatch: reflash`, `board setup fault (boot message)`, `params reset to defaults: check, Save`, `param save failed: check, Save again` | `a_platform_fault_blocks_every_arm` |
| 5 | `OutputsHeld` (22) | an ESC link session runs or ended less than 5 s ago (`Inputs::motor_outputs_held`, [ESC link](esc-link.md)), or a syslink power co-processor reports the vehicle charging or on USB power (ADR-0024 section 8; kept until a report clears it) | `ESC link in use, wait 5 s` / `charging or on USB power: unplug` | `held_motor_outputs_refuse_every_arm_and_release_lets_it_through` |
| 6 | `SystemOverloaded` (23) | the last 1 s window's average step load is 80 % of the period or more (`Inputs::system_overloaded`, [Timing](../architecture/timing.md#load-rule)); an armed vehicle is not disarmed | `system overloaded` | `an_overloaded_loop_refuses_the_arm_switch`, `an_overloaded_loop_refuses_the_ground_station_arm` |
| 7 | `NoEscRpm` (26) | `MOT_BIDIR` is 1 and no sample in which every ESC output answered came within 500 ms (`Inputs::esc_rpm`, ADR-0025): an ESC without bidirectional DShot does not spin on inverted frames; a board that cannot read the replies is refused too | `no ESC rpm reply (MOT_BIDIR 1)` | `bidirectional_dshot_without_every_esc_answering_refuses_arming`, `unidirectional_dshot_needs_no_esc_reply_to_arm` |
| 8 | `MotorOutputs` (15) | a motor position of the frame has no output or two (`OUTn_FUNC`), an output beyond the board's, or no mixer for the frame | `motor outputs (OUTn_FUNC)` | `arming_is_refused_when_a_motor_position_has_no_output`, `a_vehicle_whose_motors_give_no_mixer_cannot_arm` |
| 9 | `EstimatorNotReady` (0) | the attitude estimate is not good enough for control; a silent IMU is that too (no usable sample for 50 ms drops the flag, and it comes back on the filter's own check after the samples do, see [IMU loss](#imu-loss)) | `estimator not ready` | `arming_is_refused_before_the_estimate_is_ready` |
| 10 | `NotLevel` (18) | tilted more than 30 degrees or upside down (`ARM_TILT_MAX_RAD`, fixed; not `STAB_TILT_MAX`, so a tuned-down stick tilt does not block arming on a slope); a wrong IMU rotation shows here first | `not level (or IMU rotation wrong)` | `arming_is_refused_upside_down_or_tilted_and_allowed_level`, `the_arming_tilt_limit_does_not_follow_the_stick_tilt_parameter` |
| 10a | `OutsideFence` (33) | outside the geofence: beyond the radius or the ceiling, outside every inclusion zone of the fence plan or inside one of its exclusion zones ([Compliance](compliance.md#the-fence-plan-adr-0057-np6), ADR-0057 NP6) | `outside the fence` | `arming_inside_an_exclusion_zone_of_the_fence_plan_is_refused_with_its_reason`; scenario `fence/prearm_outside_refused.toml` |
| 11 | `ComplianceDenied` (3) | Remote ID required and not broadcasting ([Compliance](compliance.md)) | `compliance (Remote ID/fence)` | `arm_conditions_are_checked_in_order_when_the_estimate_is_ready`; SITL `required_remote_id_gates_arming` |
| 11a | `NoPosition` (28) | `ARM_POS_REQ` 0 and no horizontal position (no GNSS fix yet); with 1 (default) the arm is accepted and says `no position: horizontal fence and Return off` (`Event::ArmedWithoutPosition`, ADR-0035 amendment) | `no position (ARM_POS_REQ 0)` | `the_strict_parameter_refuses_to_arm_without_a_position`; scenario `strict_arm_needs_position.toml` |
| 11b | `NnModelMismatch` (29), `NnBudget` (30), `NnNoSource` (31) | only in an NN-capable image with `NN_ENABLE` 1 and `NN_STRICT` 1, for the first port in active mode (`NN_<PORT>_MODE` 2) that fails its boot check (`NN off: ...`), whose last refused result was another model's, or that has no fresh valid result (the monitor: nothing watches); ports off or in shadow and `NN_STRICT` 0 never refuse ([Neural networks](../guides/add-neural-network.md#the-boot-check-and-nn_strict), ADR-0054 section 19) | `NN model mismatch (NN_STRICT 1)`, `NN over budget or late (NN_STRICT 1)`, `NN port has no result (NN_STRICT 1)` | `nn_strict_0_never_refuses`, `an_active_port_without_a_result_refuses_arming`, `another_models_result_refuses_arming`, `a_runner_of_another_model_refuses_arming`, `a_runner_over_the_budget_or_too_slow_refuses_arming`, `a_port_its_source_does_not_feed_refuses_arming`, `an_active_monitor_that_watches_nothing_refuses_arming`, `a_shadow_port_never_refuses` |
| 12 | `BatteryLow` (24) | a battery is known and its filtered voltage is under `BAT_WARN_V` a cell, or the pack reached the emergency level (`BAT_EMERG_V`; until it is replaced); never without a battery sample ([Battery](battery.md)) | `battery low (BAT_WARN_V)` | `arming_is_refused_under_the_battery_warning_level`, `arming_is_refused_on_a_pack_that_reached_the_emergency_level`, `no_battery_sample_or_usb_power_never_blocks_arming`; SITL `arming_is_refused_under_the_warning_level_and_allowed_on_a_charged_pack` |
| 13 | `RcMissing` (11) | `RC_NEED` 1 (default) and no RC frame within `RC_TIMEOUT_T`, or the receiver's failsafe flag | `no RC` | `arm_conditions_are_checked_in_order_when_the_estimate_is_ready` |
| 14 | `NoGroundStation` (27) | `RC_NEED` 0 and no ground-station HEARTBEAT within 3 s (`Inputs::gcs_heartbeat`): nothing would notice the supervising link go silent | `no ground station heartbeat` | `rc_need_0_arms_without_any_rc_and_needs_the_ground_station_instead` |
| 15 | `RcChannels` (16) | two RC functions share a channel (`RC_MAP_*`, `RC_ARM_CH`, `RC_MODE_CH`, `RC_RTL_CH`, `RC_KILL_CH`), or an assigned arm, kill or return switch has an empty band (`RC_ARM_LO` >= `RC_ARM_HI`, `RC_KILL_LO` >= `RC_KILL_HI`, `RC_RTL_LO` >= `RC_RTL_HI`) | `RC channel shared or switch LO >= HI` | `two_rc_functions_on_one_channel_refuse_arming`, `an_empty_switch_band_refuses_arming`, `an_empty_arm_band_refuses_arming_from_the_switch_and_the_ground_station` |
| 16 | `ThrottleNotLow` (12) | fresh RC frames (with `RC_NEED` 0 too, when a transmitter is there) and the throttle stick is not at the bottom (5 %) | `throttle not low` | `arm_conditions_are_checked_in_order_when_the_estimate_is_ready`, `the_arm_switch_refuses_with_throttle_up_and_does_not_retry_until_cycled`, `rc_need_0_with_a_transmitter_keeps_the_throttle_low_rule` |

Refusals outside `arm_reject_reason`:

| Reason | Refused when | STATUSTEXT | Test |
|---|---|---|---|
| `ArmSwitchHigh` (25) | the arm switch was already high at the first RC frame: it arms only on a low-to-high change; raised once, at that frame | `arm refused: arm switch was on: off, then on` | `the_arm_switch_arms_on_a_rising_edge_and_must_be_cycled_when_high_at_start` |
| (switch not cycled) | a refused arm leaves the switch high; the vehicle arms only after it is cycled; the reason was given at the refusal | the refusal's own text | `the_arm_switch_refuses_with_throttle_up_and_does_not_retry_until_cycled` |
| `ClockFault` (10, `CommandRejected`) | the step's clock went backwards: only stop commands are taken in that step | `refused: clock fault` | `other_commands_and_parameters_are_not_dropped_silently_when_time_goes_backwards` |
| `OutOfRange` (8, `CommandRejected`) | more commands in one step than the core takes (`MAX_COMMANDS_PER_STEP`) | `refused: out of range` | `commands_over_capacity_are_not_dropped_silently` |
| board: malformed command | `COMPONENT_ARM_DISARM` with param1 other than exactly 1 or 0: COMMAND_ACK DENIED, not handed to the core | `arm refused: param1 must be 1 (0 disarms)` | none on the host (firmware binary; not verified on the board) |
| board: ACK after 20 ms | the core's verdict is read 20 ms after the command was handed over; DENIED with the core's reason as STATUSTEXT | the core's reason | `arm_is_refused_and_reported_with_the_throttle_up` (SITL link, which answers from the same step); the 20 ms wait itself is not host-tested |

**Asking without arming (B7a).** `Autopilot::arm_refusal(t)` returns
what an arm request at `t` would get from the table above (`None`: it
would be accepted), read-only and without an event: it is
`arm_reject_reason` itself, so the pre-arm report cannot drift from the
real check (test `the_pre_arm_query_says_what_an_arm_request_would_get`).
The refusals outside it (`ArmSwitchHigh`, a clock fault in that step)
belong to one arm attempt and are not part of the answer. The board
reports the answer as the `SYS_STATUS` pre-arm bit and a `prearm:
<reason>` line ([MAVLink contract](../reference/mavlink.md#board-sys_status-sensor-bits-b7a)).

The ground station can arm, disarm and change mode on the board too
(`COMMAND_LONG`, see the MAVLink contract): the firmware hands the
command to the core through `COMMANDS`, where it gets the same checks.

### Disarm

- **On the ground** (`landed`) a disarm is accepted from every source.
- **In the air** a ground station or onboard disarm (`Disarm` or
  `SetMode(Disarmed)`) is refused with `NotLanded` (`CommandRejected`;
  MAVLink `COMMAND_ACK` DENIED), as PX4 does: it would drop
  the vehicle. A **forced** disarm, MAVLink `COMPONENT_ARM_DISARM` param1 0
  with param2 21196, is taken as a confirmed emergency stop and always
  works.
- The **RC switches** keep working in the air: the arm switch low (on the
  ground, or with a manual throttle at the bottom) and the kill switch are
  the pilot's own cut. Failsafe and compliance disarms are not refused
  either.
- A confirmed emergency stop (RC or ground station) is always accepted,
  also in a clock fault.

### Without an RC transmitter (`RC_NEED` 0)

`RC_NEED` 0 makes the ground station the supervising link (ADR-0024 D2
option B: commanded flight from the computer, no sticks streamed):

- **Arming** needs no RC frame and no throttle stick: `RcMissing` is not
  raised; a fresh ground-station HEARTBEAT is needed instead
  (`NoGroundStation`). A transmitter that is there keeps its rules
  (throttle low to arm, the switches, the sticks).
- **The link**: the platform sets `Inputs::gcs_heartbeat` in the step
  after each HEARTBEAT whose `MAV_TYPE` is GCS (6). The core counts the
  ground station lost after 3 s without one (`GCS_TIMEOUT`, a constant:
  the parameter table is nearly full, ground stations beat at 1 Hz, so
  that is three missed in a row; `RC_TIMEOUT_T` is the RC frame rate's).
- **Stick modes without sticks**: an RC stick is read only from a fresh
  frame (`stick()` is `None` once the last frame is older than
  `RC_TIMEOUT_T`; with `RC_NEED` 1 the RC loss has acted by then). Arming
  still enters Stabilize: with no stick the throttle is at the bottom, so
  the motors idle on the ground (`MOT_IDLE`, no moment) and the idle
  disarm runs (`DISARM_IDLE_T`, 2 s as PX4's `COM_DISARM_LAND`): a take-off must follow within it.
  Selecting Manual, Stabilize, AltHold or PositionHold is refused without
  fresh frames (`RcMissing`, unchanged), so no stick mode can be entered
  in the air with nobody on the sticks; the take-off command enters
  AltHold itself. A lost height estimate in AltHold (or in PositionHold
  with the position) falls back to Stabilize only with fresh RC frames;
  without them Stabilize would idle the motors in the air, so the
  failsafe's level descent instead.
- **RC still supervises when it was used**: a transmitter whose frames
  came while armed is supervised as with `RC_NEED` 1 (its loss is the RC
  failsafe); one never seen in this flight is not missed.
- Tests: `crates/core-autopilot/src/tests/gcs.rs`; SITL
  `sim/runner/src/tests_nano.rs`; scenarios `scenarios/gcs/`.

### From the transmitter (ADR-0015)

The firmware hands every receiver frame to the core (`rc::FRAME`), and
`Autopilot::rc_switches` turns two switches into the same commands a
ground station sends, so they get the same checks:

- **Sticks** come from `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_THR`,
  `RC_MAP_YAW` (1-based; default AETR, ExpressLRS/CRSF order).
- **Arm switch** `RC_ARM_CH` (default 5, AUX1; 0 none): high in its
  band (`RC_ARM_LO` .. `RC_ARM_HI`, see switch bands), low out of it.
  Low to high arms; a
  switch already high at the first frame, or after a refusal, must be
  cycled. Low disarms on the ground, or in Stabilize with the throttle at
  the bottom; in a height mode the stick at the bottom is a normal
  descent, so there only the ground counts. A bumped switch does not cut
  the motors in flight.
- **Mode switch** `RC_MODE_CH` (default 6, AUX2) with six positions, the
  mode of each in `RC_MODE1` .. `RC_MODE6` (1 Manual, 2 Stabilize,
  3 AltHold, 4 PositionHold, 5 Mission, 6 Return, 7 Land). The bands are the midpoints of the
  pulses six-position switches commonly send, so a 3-position switch gives
  positions 1, 4, 6: by default Stabilize, AltHold, PositionHold. It acts
  on a change of position and once after arming; a ground station mode
  stays until the switch moves; a mode that cannot start is refused and
  the old one stays. Not while the failsafe holds the vehicle.

- **Return switch** `RC_RTL_CH` (default 0, not used; ADR-0017): into its
  band asks for Return; out of it hands the mode back to the mode switch's
  slot. It is tracked on every frame, disarmed too, and the first reading
  is not an edge: arming with it already on does not start Return (cycle
  it). While Return flies the mode switch waits; a refused Return (no
  position or home) leaves the mode switch working.
- **Kill switch** `RC_KILL_CH` (default 0, not used): in its band stops
  the motors at once, also in the air (an emergency stop from the RC
  source), and every arm is refused while it is on (`KillSwitch`), a
  ground station's too.
- **Switch bands** (DL357, the arm switch DL358): the arm, the kill and
  the return switch are on while `RC_ARM_LO` <= pulse < `RC_ARM_HI` (and
  `RC_KILL_LO`, `RC_KILL_HI`; `RC_RTL_LO`, `RC_RTL_HI`), in
  us; a band ending at 2100 also takes every pulse above it, so the
  stick's end is never lost. The default 1700..2100 is "1700 us and
  above"; 1300..1700 is the middle of a three-position switch, 900..1300
  an inverted switch. No hysteresis at the edges (as Betaflight's ranges;
  OxiDeck sets them in 25 us steps, the firmware takes any value). An
  assigned switch with LO >= HI can never be on and refuses arming
  (`RcChannels`). Without a fresh RC frame the kill and return switches
  read off and the return switch's last position is forgotten, so the
  first frame after a loss is not an edge (PX4). The arm switch is
  forgotten the same way, in every step without a fresh frame
  (DL465): one raised during the loss does not arm when the link
  is back, it must be cycled; the failsafe has the vehicle meanwhile.

The channels are read every step, so a change applies at once. OxiDeck
finds a channel by watching which one moves when the user presses
*Detect* and moves the switch (VEHICLE → Radio).

The firmware reports an arm refusal, a refused command and a mode change
at once as STATUSTEXT (`crates/firmware/src/notices.rs`), for example
`arm refused: throttle not low`.

## Failsafe

RC loss (no frame for `RC_TIMEOUT_T`, or the receiver's failsafe flag) and
estimator loss in flight lead to SafetyOverride. After an RC loss with a
height estimate it first holds for `FS_HOLD_T` (RC coming back in that
time returns the previous mode; Mission starts the item it was on again,
with that item's own targets, DL462); then it returns home when home and
position are known (`can_return`), and otherwise stays in SafetyOverride
and descends where it is ([landing descent](#landing-descent)), mirroring PX4's failsafe
chain.

With `RC_NEED` 0 the **ground station's silence** (no HEARTBEAT for 3 s
while armed, `Event::GroundStationLost`) takes exactly the RC loss's path
(`link_lost`): from a mode the operator flies (the commanded AltHold
hover included) or Mission, the hold for `FS_HOLD_T`, then Return when
possible, otherwise the landing in place, or the level descent without a
height estimate; Land and Return carry on. On the ground (armed, idle) it
is SafetyOverride on the ground: disarmed 1 s later. A heartbeat in the
hold (`GroundStationRestored`) returns the previous mode, but only once
no supervising link is lost (`link_restored`: with a transmitter in use
both must be back). Tests:
`ground_station_loss_on_the_ground_disarms_and_in_the_air_lands`,
`a_returning_link_does_not_end_the_hold_while_the_other_is_lost`; SITL
`nano_lands_by_itself_when_the_ground_station_goes_silent_in_the_hover`,
`nano_lands_when_the_ground_station_goes_silent_in_the_climb`; scenarios
`link_loss_in_hover.toml`, `link_loss_on_the_ground.toml`.

A loss of attitude, or of position in Return and Mission, goes to
SafetyOverride without the hold; a silent IMU disarms after 1 s (IMU
loss, below). On the ground the vehicle disarms after `DISARM_IDLE_T` at
idle. The guards that cut the motors after a crash (the tilt cut-off, the
runaway take-off guard and the guards on the ground) are in
[Crash protection](#crash-protection).

### Crash protection

Three guards stop the motors after a crash, from the behaviour of
Betaflight and PX4 (clean room, DL355); all live in
`multirotor/guards/` (`mod.rs` the tilt cut-off and the wiring,
`crash.rs` the state machines, `params.rs` the two parameters). The
defaults are Betaflight's: **only the runaway guard acts**, so the tilt
cut-off, which acted the whole flight before DL355, is **off by
default**. PX4's behaviour is `CRASH_AIR` 1 and `CRASH_GND` 1.

The **runaway take-off guard** has no parameter and acts in every armed
mode, Manual too, under `BENCH_PROFILE` too. After the control step
(`Autopilot::crash_guards`) it reads the rate loop's torque before
allocation, normalised as the mixer's demand (1 is the full demand about
that axis, as Betaflight's PID sum of 1000), and the gyro. When on any
axis the torque is at least 0.6 and the vehicle turns faster than
15 deg/s (roll, pitch) or 50 deg/s (yaw) for 75 ms in a row, it disarms
with `Event::RunawayTakeoff { axis }` (critical; `runaway take-off (roll):
disarmed`). The rotation condition keeps a bench without propellers from
tripping it: there the rate loop may ask for its full torque, but the
vehicle does not turn. It deactivates for the rest of the arm after 0.5 s
of accumulated steady flight: a collective set point of at least 0.2 with
a stick (roll, pitch or yaw) deflected at least 15 %, or at least 0.4
alone, with every axis' torque under 0.1; from 0.75 the time counts
double. It never touches the integrator, and it sets no arming block: the
next arm is the normal one. Tests (`multirotor/guards/tests.rs`,
`tests/crash.rs`): `a_saturated_axis_that_turns_for_75_ms_is_a_runaway`,
`a_bench_without_propellers_never_trips_the_runaway_guard`,
`a_bench_without_propellers_holding_full_sticks_stays_armed`,
`a_vehicle_that_turns_against_full_torque_after_arming_is_disarmed`,
`steady_flight_switches_the_runaway_guard_off_for_the_arm`; scenario
`crash/runaway_dead_motor.toml` (a motor dies at lift-off). What it does
not catch: a fault after the deactivation (at full throttle 0.25 s of
steady climb), and a vehicle the simulated floor holds (it cannot tip
over in SITL).

The **tilt cut-off** (`supervise_tilt`) stops the motors of a multirotor
that tipped over: armed with a valid attitude, a tilt beyond 60 degrees
(or `STAB_TILT_MAX` + 20 degrees, if that is more) for 0.3 s in a row
disarms, with `Event::TiltCutoff { tilt_deg }` (critical; `TILT CUT-OFF:
87 deg, motors stopped`). 60 degrees is twice the default stick tilt and
above every commanded tilt (`POS_TILT_MAX` at most 45); 0.3 s keeps a
single wrong sample or an estimator transient from reaching it.
`CRASH_AIR` says when it acts. The self-levelling modes are every armed
mode but Manual, where the pilot may fly upside down; the launch window
runs from arming until 4 s after the take-off (the first time `landed`
clears in the arm; PX4 counts 3 s after its 1 s spool-up from arming):

| `CRASH_AIR` | Self-levelling modes | Manual |
|---|---|---|
| 0 (default) | never | never |
| 1 | launch window | never |
| 2 | the whole flight (the behaviour before DL355) | never |
| 3 | the whole flight | launch window |

Disarmed or without an attitude estimate it does nothing; arming already
refuses a tilt above 30 degrees. Tests:
`a_vehicle_on_its_side_is_stopped_after_the_cut_off_time`,
`a_tilt_under_the_limit_or_too_short_does_not_stop_the_motors`,
`the_tilt_cut_off_is_not_in_manual_nor_while_disarmed`,
`the_tilt_cut_off_is_off_by_default_and_each_level_names_its_modes`,
`the_launch_window_runs_until_4_s_after_the_take_off`; scenario
`thrust_hop_tip_over.toml` (`CRASH_AIR` 2: a motor dies in the hop,
stopped within a second).

**`CRASH_GND`** adds guards on the ground (`DISARM_IDLE_T` stays as it
is):

- 1: no take-off within 10 s of arming disarms, `Event::NoTakeoff`
  (`no take-off in 10 s: disarmed`; PX4's `COM_DISARM_PRFLT`).
- 2: as 1, and two more. An **impact** after the take-off, with the
  throttle stick at the bottom (5 %), the other sticks centred (5 %) and
  the vehicle not yet landed, latches landed at once and clears the rate
  integrator, so airmode does not bounce the vehicle back up; the idle
  disarm follows. The impact is the jerk of the specific force through a
  25 Hz low-pass above 1000 g/s (Betaflight's "relatively safe" landing
  disarm setting): a sudden change of 6 to 7 g; a touchdown whose force
  rises over 10 ms or more stays under it up to about 10 g. `Event::Impact
  { jerk_gps, disarmed: false }` (`impact: landed`). Lying **upside
  down**, a tilt beyond 90 degrees, turning slower than 20 deg/s, the
  specific force within 20 % of 1 g (on the ground, not falling) and the
  throttle stick at the bottom, all for 1 s, disarms in every mode,
  Manual too: `Event::UpsideDown` (`upside down: disarmed`). Arming then
  refuses it as not level.
- 3: as 2, but an impact disarms at once: `Event::Impact { disarmed:
  true }` (`impact: disarmed`).

The impact and upside-down guards read the RC sticks: without fresh RC
frames neither acts. In SITL, flight with the scenarios' strongest
vibration peaks at 132 g/s, but the simulated floor stops the vehicle at
15 g at any speed, so every SITL touchdown (about 2100 g/s) is an
impact; the soft-touchdown side is shown by
`a_normal_landing_is_no_impact_at_3` with a gradual touchdown profile, not by
the plant. Tests: `no_take_off_within_10_s_disarms_from_crash_gnd_1`,
`no_take_off_within_10_s_of_arming_disarms_at_crash_gnd_1`,
`an_impact_latches_landed_at_2_and_disarms_at_3`,
`an_impact_needs_a_take_off_the_sticks_at_rest_and_the_air`,
`lying_upside_down_for_1_s_disarms_from_crash_gnd_2`,
`lying_upside_down_with_the_throttle_down_disarms_at_crash_gnd_2`,
`a_flip_at_zero_throttle_in_manual_is_not_upside_down`; scenarios
`crash/hard_landing_crash_gnd_2.toml` (a fall from 3 m at 7.6 m/s:
landed at once, no bounce, the idle disarm 2 s later) and
`crash/zero_throttle_flip_crash_gnd_3.toml` (the airmode flip with every
guard at its strictest: none acts).

### IMU loss

The attitude is checked **by its level, on every step, in every mode**
(`supervise`; DL262): a mode that needs it (every mode but Manual and the
failsafe itself) is left for SafetyOverride on the step the flag is down,
whatever way that mode was entered. Arming asks the same flag and, in
addition, an IMU that is not silent. The flag is the estimator's: its
uncertainty (which a gap in the samples raises by what the gap may hide),
and a sample within the last second (see the estimator page).

A **silent IMU** (no usable sample for longer than 50 ms; a non-finite
sample, one beyond any gyro's range, one whose stamp does not advance or
lies after the step are not usable) is acted on by its age, as PX4 acts on
a stale attitude (DL267):

| Vehicle | 0 to 50 ms | 50 ms to 1 s | from 1 s |
|---|---|---|---|
| Disarmed | nothing | arming refused (`EstimatorNotReady`), no event | `SensorTimeout` once; arming refused as long as it lasts |
| Armed on the ground, any mode | nothing | `SensorTimeout`; the mode stays, motors at idle, no torque | disarmed |
| Any mode in the air (Manual, Stabilize, AltHold, PositionHold, Land, Return, Mission, SafetyOverride) | the mode flies on (the estimate is at most 50 ms old) | `SensorTimeout`; the mode flies on with **no torque** | disarmed (motors stop) |
| Thrust hop | carries on | `SensorTimeout`; the hop carries on with no torque | disarmed (`ThrustHopEnded { Disarmed }`) |

Samples back **before 1 s**: the step that brings them is flown on them.
After a short gap (at rest or in a steady turn up to about 350 ms) the
attitude is still valid and the flight goes on in its mode. After a longer
one, or one across which the rate changed (1 rad/s: past about 60 ms), the
attitude is invalid and the mode that needs it is left for SafetyOverride
on that step; the attitude is valid again on measurements, within about
100 ms in a turn.

- **The event** `SensorTimeout { id, kind: Imu }` (critical) is raised
  once per loss, naming the IMU that last answered: armed at 50 ms,
  disarmed only once the silence passes 1 s (a pause of the step or of a
  driver on the bench is no fault until it lasts), and once for an IMU
  that never answered within 1 s of the first step (PX4's preflight "no
  valid data from gyro"). It is read before the step's samples and is the
  first event of its step, also when that step's samples end the gap, so a
  queue filled by what follows cannot drop it (DL263, DL269).
- **A sample stamped after its step** is refused by the estimator, which
  counts it (`Estimator::imu_future_stamps`); the core says
  `SensorRejected { kind: Imu }` once per run of them, so the silence they
  make and its disarm are not unexplained (DL269).
- **Health is evidence** (`Autopilot::imu_lost`, read after the step's
  samples): lost from the start until the first usable sample, and after a
  loss until the next one.
- **The output while silent** (DL264) is defined and finite: the last gyro
  reading is not the vehicle's rate, so the rate loop does not run on it
  (it would hold one torque for ever): torque zero, the loop's state
  cleared. The thrust is the mode's own. The IMU's last readings are no
  ground cue, no sink speed and no vertical speed: nothing reads the floor
  from them, so the motors are not idled in the air on a frozen 1 g. The
  ground cues take plausible samples only: one bad sample does not restart
  a blind descent's settling.
- **After 1 s** of silence (`IMU_LOSS_CUT_US`) the vehicle is disarmed:
  nothing can fly it, and neither the tilt cut-off nor a ground cue is left
  to stop the motors of a crashed vehicle. In the air it falls: from a
  3 m hover the scenario `imu-loss-in-hover-for-good` hits the ground at
  about 7 m/s some 0.8 s after the disarm. PX4 terminates the flight at the
  same age. The disarm has no event of its own beyond `ModeChanged` (one
  would change the log format; DL269).
- **Re-arming after it** needs samples again and a valid attitude: after a
  second of silence the gap's uncertainty has made it invalid, and it comes
  back on measurements (on the ground, a few seconds), then the arm switch
  is cycled as after any disarm.
- **Samples back in the air with the attitude invalid** (DL265): the
  failsafe keeps the vehicle; it is never handed back to the mode it took
  over from by itself. The pilot takes it back by moving the RC mode
  switch, or with a ground station's mode command: either is a `SetMode`
  with its own checks, so a mode that needs the attitude is refused until
  the attitude is valid (Manual is not; PX4's takeover by the mode switch,
  DL268). A switch that has not moved since the failsafe began does
  nothing. Kept: the blind descent under way (its sink thrust and its time
  bound), the estimate itself. Reset: the rate loop (integrator, filter,
  derivative) on the step the first sample arrives, so it starts from that
  reading and not from a jump off the old one.
- **Other sensors** (DL266): the barometer, the compass and the GNSS
  receiver raise no `SensorTimeout`. Their flags already drop by time
  (`vertical_valid`, the dead reckoning time, the heading reset) and the
  modes act on those.

Reference behaviour and where we differ (DL267 to DL269, PX4):

| Case | PX4 | Here |
|---|---|---|
| Short gap, samples back healthy | no failsafe; EKF2 bounds each step's integration time, adds no uncertainty | no failsafe; the gap's uncertainty is added (stricter: a long gap or a change of rate across it is a failsafe) |
| Silence in the air | attitude and rates stale after 1 s: modes cannot run, flight termination (motors to failsafe values), never cleared | the mode flies on with no torque; disarm at 1 s |
| Back from a failsafe for a lost attitude | none: termination allows no takeover. Other failsafes: mode switch or sticks, the new mode must be able to run; a mode fallback clears by itself | the mode switch (moved) or a mode command, with that mode's checks; no stick takeover; nothing by itself |
| IMU never answered | preflight "Gyro sensor missing" / "No valid data from Gyro", arming refused | `SensorTimeout` once after 1 s, arming refused (`EstimatorNotReady`) |

Tests: `a_silent_imu_in_the_air_keeps_the_mode_without_torque_then_disarms_at_a_second`,
`a_silent_imu_in_position_hold_return_and_mission_keeps_the_mode_then_disarms`,
`a_silence_ending_just_under_a_second_does_not_disarm`,
`a_silence_just_over_50_ms_in_a_turn_keeps_the_flight`,
`a_silent_imu_on_the_ground_idles_the_motors_and_disarms`,
`an_imu_that_never_answers_is_reported_once_after_a_second`,
`disarmed_a_short_pause_is_no_fault_and_arming_is_accepted_at_once`,
`disarmed_a_silence_is_reported_after_a_second_and_arming_waits_for_the_attitude`,
`samples_stamped_after_their_step_are_refused_and_said_so_once`,
`after_a_disarm_in_the_air_arming_needs_samples_and_the_attitude_back`,
`the_imu_loss_is_reported_even_when_the_step_overflows_its_event_queue`,
`a_mode_that_needs_the_attitude_is_not_flown_without_it_however_it_was_entered`,
`samples_back_after_a_long_gap_in_the_air_are_a_failsafe_that_does_not_step_the_outputs`,
`a_moved_mode_switch_takes_the_vehicle_back_from_the_failsafe_once_the_mode_can_fly`,
`a_late_step_that_brings_good_samples_is_flown_on_them_and_reports_the_gap_first`,
`the_rate_loop_takes_the_first_sample_back_as_its_start_not_as_a_jump`,
`tests::hop::a_hop_rides_out_a_short_imu_gap_and_stops_at_a_second_of_silence`,
`tests::touchdown::one_bad_sample_does_not_restart_a_blind_landing`,
`blind::without_a_measurement_nothing_reads_as_the_ground`; scenarios
`imu-loss-in-hover-comes-back.toml` (0.2 s: the hover goes on),
`imu-loss-in-hover-long-gap.toml` (0.6 s: the failsafe on the return),
`imu-loss-in-hover-for-good.toml`, `imu-loss-on-the-ground.toml`,
`imu-loss-armed-on-the-ground.toml`.

A critical battery in the air (filtered voltage under `BAT_CRIT_V` a
cell for 2 s) lands where it is by default (`BAT_CRIT_ACT` 1; 2 returns,
0 only warns); a landing already under way is kept, an RC-loss Hold or a
Return is replaced, and neither RC loss nor a geofence breach replaces it
afterwards while its mode is flown. A pilot who left it (from the
battery's Return or Land to another mode) has a later fence breach acted
on as any other (DL467). Under `BAT_EMERG_V` a cell for 2 s (the
emergency level, PX4's `BAT_EMERGEN_THR`) it lands where it is whatever
the critical action chose, Return included (`BAT_CRIT_ACT` 0 still only
warns), once a flight; a pack that reached it is refused at arming until
it is replaced (DL490). A plane with a position returns at the critical
level whatever `BAT_CRIT_ACT` asks beyond a warning, and lands at the
emergency level (ADR-0060 Q4). Details: [Battery monitoring](battery.md),
ADR-0023.

A geofence breach in the air forces the configured action (Return, else
the SafetyOverride landing; or the landing directly with the action
Land). While it is in force no mode can be selected, Manual included,
and a forced landing is not swapped for a Return either (ADR-0035),
neither from the mode switch, the Return switch nor a ground station
(`ComplianceDenied`); back inside the fence, control is handed back on
request. The fence's forced landing brakes and lands where the vehicle
stopped, outside (PX4's Land): its position target follows the vehicle
until it is under 0.5 m/s, and the fence limiter does not pull it back
in, so it is not restored before the touchdown (ADR-0035; measured 36.7 m
from home at a 30 m fence). SITL: `tests_compliance.rs`; scenarios
`scenarios/position/geofence_breach_return.toml`,
`geofence_breach_land.toml`, `geofence_poshold_stops_inside.toml`. The
zones of the fence plan (polygons and circles, inclusion and exclusion,
ADR-0057 NP6) breach the same way and force the same action; they are
judged where the vehicle would stop (`GF_PREDICT`), so the action starts
before the boundary: `scenarios/fence/*.toml`.

A breach found while armed on the ground (a plan uploaded around the
vehicle, a home that moved) raises `GeofenceBreach` only. The breach is
an edge and the verdict stays outside, so at take-off, still outside,
the configured action is forced as on a fresh breach in the air (and the
backup fence escalates it from then on); with the action Warn nothing is
forced. Tests: `a_breach_first_seen_on_the_ground_is_acted_on_at_take_off`,
`a_warn_only_fence_does_not_act_at_take_off_either` (`tests/fence/plan.rs`).

**When the action does not bring the vehicle back** (ADR-0035
amendment D7c, review item F2). At the breach the compliance module sets
a backup fence 20 m beyond where the breach was found
(`FENCE_BACKUP_M`); crossing it while the action is forced in the air turns
the action into the forced landing, and a forced landing that crosses the
next backup, 20 m further, descends level without the position loop
(PX4's Descend: with a wrong heading the position loop flies it away).
`Event::GeofenceEscalated { zone, level }`, `fence: still going out,
landing` and `... landing level`; never a motor cut. A breach found while
a landing is under way does not start Return (PX4's "if already landing,
do not go into Return"). Measured: a compass turned 180 degrees during a
forced Return, 119 m from home at most (207 m before;
`fence_compass_return.toml`; since the compass reset gate, see the
estimator's [Compass heading reset](estimator.md#compass-heading-reset),
the compass is not believed in the air with GNSS and Return comes home:
38 m at most); a wind beyond the vehicle, lands 84 m from
home (before: still in Return 217 m out at 150 s;
`fence_strong_wind_return.toml`). Tests:
`a_return_that_keeps_going_out_becomes_the_forced_landing_then_a_level_one`,
`a_breach_found_during_a_landing_does_not_start_return`.

**Return's progress check** (D7c, review items F2 and F6), in every Return:
once a second in the climb a height gain under 0.2 m counts one up and a
larger one one down (never under zero), in the cruise an approach to home
under a fifth of the cruise speed (0.6 m) the same; at 10 (climb) or 20
(cruise) the Return gives up and lands where it is
(`Event::ReturnStalled { climbing }`, `Return: cannot climb, landing` /
`Return: no way home, landing`): Land, from which the pilot may take over,
or the forced landing while the fence forces the Return. Both hold the
position as they descend (in a wind beyond the vehicle a level descent
drifted twice as far). The arrival (1 m, 0.5 m/s) that gusts never let
happen now ends after 20 s near home in a landing there. Measured: a
Return against a wind beyond the vehicle lands 56 m from home (before:
94 m out at 120 s and drifting; `return_strong_wind_stalls.toml`); a
Return whose climb cannot complete gives up and disarms on the ground
(before: armed in Return on the ground; `return_climb_stalled.toml`).
Tests: `a_return_that_gets_no_closer_for_20_seconds_stalls` (the
count), `a_gusty_return_that_makes_progress_on_the_whole_does_not_stall`,
`a_climb_that_gains_nothing_for_10_seconds_stalls_and_a_slow_one_does_not`,
`a_stalled_return_lands_where_it_is_and_a_forced_one_in_the_forced_landing`.

**The stick during a forced action** (ADR-0035 amendment, D7b). Mode
changes stay refused, but with fresh RC frames the sticks nudge the
vehicle; the part of the stick's velocity that points away from home is
removed (`Compliance::limit_outward_ne`), so the nudge cannot undo the
action:

| Where | What the stick does | On release |
|---|---|---|
| forced landing (SafetyOverride) | sideways and inward; without a horizontal position it tilts the vehicle as in Land | brakes, lands where it stops |
| forced Return, climb | sideways and inward | brakes, holds where it stops |
| forced Return, cruise | sideways only (across the way home), added to the homing speed; the target stays home | goes home |
| Return's descent (any Return) | sideways and inward; not forced: the normal fence limiter | lands where it is |

The yaw stick turns the vehicle in all of them. A suspected touchdown
(the landing's confirm time running, `landing_since`) ends the nudge: it
yields to the touchdown handling. Tests (`tests/fence/setpoints.rs`):
`a_forced_landing_can_be_nudged_sideways_but_not_further_out`,
`the_nudge_yields_to_a_suspected_touchdown_and_needs_the_transmitter`,
`return_is_nudged_in_its_descent_and_sideways_only_in_a_forced_cruise`;
scenario `geofence_land_nudge.toml` (9 m across, 0.46 m further out,
lands outside).

**A position dropout outside** keeps the breach (PX4 keeps
its last result): the verdict stays `Outside`, a fix that comes back
still outside raises no second `GeofenceBreach`, and `GeofenceRestored`
comes when the breached zone is evaluated inside again. Scenario
`geofence_dropout_outside.toml` (one breach where there were two; an
inward nudge restores it and PositionHold is accepted in the air).

**Without a position** ([Compliance](compliance.md#without-a-position)):
the arm is accepted in the modes that need none (Stabilize, AltHold,
Manual; PositionHold, Return and Mission are refused with
`MissingSensorForMode` as before) and says `no position: horizontal fence
and Return off`. The ceiling acts from the arming point. A position that
arrives in the air sets home there (`HomeSetInAir`, `home set in the air,
not the take-off point`); the vertical reference stays the arming point.
`ARM_POS_REQ` 0 refuses the arm instead (`NoPosition`). Scenarios
`ceiling_without_position.toml`, `home_set_in_air.toml`,
`strict_arm_needs_position.toml`.

**An estimator reset** moves what the vehicle holds "here" with the
estimate (F3, [Estimator](estimator.md#resets-and-the-setpoints)).

### Landing detection

`Autopilot::update_landed` decides whether the ground is holding the
vehicle; the modes use it to idle the motors and start the disarm timer.
A plane has its own detection (`plane/landed.rs`, [the plane](plane.md));
the steps below are the multirotor's.

1. **Suspicion:** a descent is wanted (negative climb setpoint, or the
   throttle stick at the bottom in Stabilize and Manual) and the vertical speed stays within 0.15 m/s
   for 300 ms. This is not proof: a climb turning into a descent is just
   as still for a moment.
2. **Test (automatic throttle only):** the thrust is ramped to zero over
   0.7 s. In the air the vehicle sinks within centimetres, is no longer
   still, and the thrust comes back in 0.15 s. On the ground it stays
   still. Meanwhile (ADR-0036, PX4's ground contact) the vehicle is
   handled as if the floor held it: the attitude target is level at the
   held heading whatever the position loop or the sticks ask, the
   horizontal velocity integrators are cleared and the position target
   follows the vehicle every step, the rate integrator is frozen, and the
   mixer's airmode is off, so the torque comes down with the thrust
   instead of raising the motors on one side against the floor. If it
   was not a touchdown (it sinks, a take-off is asked, it bounced),
   control resumes from where the vehicle is: no old target to jump back
   to, no integrator to unwind (in wind the horizontal loop learns the
   wind's share again: a short downwind drift, as in PX4).
3. **Landed** when the ramp ends: motors idle, controllers reset, and the
   vehicle disarms after `DISARM_IDLE_T`.

**The IMU's way to the touchdown** (HL3, ADR-0036 amendment, `multirotor/ground.rs`).
Steps 1 and 2 read the height estimate's vertical speed. An uncalibrated
accelerometer on vibrating motors (the Crazyflie bench, 2026-11-21) shifts
it with the motors running: the estimate ran 1.6 m under the floor with
0.2 to 0.5 m/s of false sink, never "still", and Land took 11.7 s on the
floor. So there is a second way, as in PX4 (a ground-contact path, a
minimum-thrust time): in
a landing with an automatic throttle, when the estimate is 0.2 m or more
under the arming height or after 2 s of low thrust in a landing descent,
the accelerometer's cue (an impact, or a steady reading near 1 g with the
rotation quiet for 1 s) starts the thrust ramp of step 2 at once as a
probe. On the floor the reading stays where it was: landed when the ramp
ends, and a vertical speed does not un-land it (a take-off asked for
does). In the air the reading falls with the thrust: the probe is called
off within about a tenth of a second and the thrust comes back. In SITL
with the bench's fitted plant (`thrust_hop_bench_floor_land.toml`) Land
disarms 1.7 s after it starts (main: 21 s); every other landing is
unchanged.

Near the ground (ADR-0036): in a landing descent within 1 m of the height
the vehicle was armed at, and through a commanded take-off's ramp, the
tilt is limited to 12 degrees (PX4's `MPC_TILTMAX_LND`, which PX4 applies
through its take-off ramp), in the position modes and for the RC nudge in
Land alike. A mode change ends the take-off ramp (DL466): before,
a change within its 3 s kept the cap and the ground-effect hint for the
rest of the flight. Mission and Return entered from a manual-throttle mode
reset the climb integrator, as Land does. Flat ground is assumed (the height is the estimate above the
arming point).

The land detector does not look at horizontal speed or rotation (PX4 blocks
ground contact above 1.5 m/s and maybe landed above 20 deg/s): the
suspicion is what levels the vehicle and takes the torque away, so
blocking it on a sliding or rocking vehicle would keep the lean and the
torque on exactly when the feet are held, and the first vehicle has no
horizontal speed estimate (PX4 then skips the check too). A rotation check
is left to the attitude-error crash check (review item H5).

After an accelerometer clip (`ImuSample::accel_clipped`, a hard touchdown
above the sensor's range) the land detector does not act on the vertical
speed for 0.3 s: a landed vehicle does not un-land on the false climb the
clip leaves in the estimate (a take-off asked for still un-lands it), a
suspicion under way carries on, and none starts.

Under the bench profile (props off) landed does not zero the torque in
the stick modes (Manual, Stabilize, AltHold, PositionHold), so the sticks
can be checked on the desk ([bench profile](compliance.md#bench-profile)).

In Stabilize and Manual the pilot's hand is the thrust: no ramp, landed
after the 300 ms, and landed does not cut the motors. The stick is the
motor command (ADR-0030); with the stick above idle the rate loop runs on
the ground too (P and D; its integrator is held at zero while landed,
[control](control.md#rate-pid-adr-0030)). The
thrust is no guide to "below hover" until the hover thrust is learned (a
thrust-to-weight 6.5 quad hovers at a 39 % command against the default
`THR_HOVER` 0.5; a level hover used to latch landed in the air and cut the
torque), so with a manual throttle:

- **landing** needs the stick at the bottom and a vertical estimate
  (without one "still" means nothing, as in SafetyOverride), as PX4
  effectively requires; or the stick at the bottom for 8 s (PX4's
  minimum-thrust time), with or without a vertical estimate, unless the
  estimate measures a fall of 1 m/s or more (DL351); either way not while
  the roll-pitch rate is above 20 deg/s or the vehicle is in free fall
  (PX4's maybe-landed conditions, DL380);
- **take-off** needs the stick above the bottom and one of: the IMU's
  lift-off cue (roll-pitch rate above 8 deg/s for 0.2 s, which a vehicle on
  its feet cannot make; DL380, measured on the first flight), thrust at
  90 % of the learned hover, a climb above 0.15 m/s, or a rise of 0.5 m
  over the height the vehicle last idled at on the ground. Without a
  vertical estimate the stick above the bottom is a take-off: losing the
  torque in the air is the worse mistake. Details and the flight that
  asked for the cue: [control](control.md#take-off-adr-0030);
- the idle disarm timer runs only with the stick at the bottom.

The hover thrust estimate keeps learning while a manual-throttle
touchdown is only suspected; with an automatic throttle it pauses, because there the
suspicion is usually the ground already carrying the vehicle. PX4
(ground contact, maybe landed, landed) stages it the same way.

What SafetyOverride does depends on what the estimator still offers:

| Attitude | Height | Behaviour |
|---|---|---|
| valid | valid | level (or hold position), hold then descend at `FS_DESCENT_VEL`, disarm on the ground |
| valid | lost | level, the **blind descent** (ADR-0036, below): a sink thrust, never idle while it may be in the air, until the IMU shows the floor or a time bound passes; then a ramp to idle that the air calls off, and the disarm, a link-loss failsafe included. A height that comes back hands it to the closed-loop descent |
| lost | - | angular-rate damping only, the same blind descent |
| IMU silent | - | no torque, the blind descent's sink thrust with no ground cue read; disarmed after 1 s of silence ([IMU loss](#imu-loss)) |

**The blind descent** (`multirotor/blind.rs`). Without a height neither a descent
rate nor a touchdown can be read from one:

- The **sink thrust** starts just under hover (the thrust that sinks at
  0.3 m/s², PX4's descent without a vertical speed) and holds
  `FS_DESCENT_VEL` on the estimator's dead-reckoned vertical speed
  (`hover (1 + 3 (v - target) / g)`), coming down slowly, going up fast,
  kept within 2 sigma of a valid hover estimate (0.032, 4.5 % of a 0.7
  hover) below and above it: an estimate wrong by that much still
  descends and is still caught.
- The **ground**: an impact (above 1.5 g) or the specific force settled at
  1 g with the rotation quiet for 1 s starts a **probe**: the thrust is
  ramped to idle in 0.5 s. On the floor the accelerometer stays at 1 g
  (the floor carries what the thrust gives up): landed, the disarm 1 s
  later. In the air it falls with the thrust: the probe is called off at
  0.6 m/s² below 1 g and the sink thrust comes back (a sinking vehicle at
  its terminal speed also reads 1 g; a gust can start a probe, none can
  finish one).
- The **time bound**: 1.5 times the time to come down the last valid
  height at `FS_DESCENT_VEL`, plus 5 s, at most 60 s; with no height ever
  known 60 s. Then hover to idle in
  5 s and the disarm. The ramp is a slow probe (DL488): no idle while
  the IMU says airborne. When the specific force falls 0.6 m/s² under
  1 g the ramp is called off, the sink thrust comes back, and it is tried
  again 2 s later, until the floor carries the vehicle. The last valid
  height can be wrong by metres: a drifting barometer 8.8 m low ran the
  bound out 4 m up, and the ramp cut the thrust in the air (PX4
  comparison finding 005). With the IMU silent nothing says airborne,
  and the ramp goes on. There is no hard ceiling beyond the bound; the
  battery failsafes still apply. Tests (`tests/touchdown.rs`):
  `a_wrong_last_height_does_not_cut_the_thrust_in_the_air_when_its_bound_runs_out`,
  `a_landing_without_a_height_holds_a_sink_thrust_in_the_air_past_its_bound`.
- **On the ground from the start** (armed, never left it): the 1 g
  settles at once; disarmed about 2.5 s after the failsafe.

SITL, nano, touchdown speed and time to the disarm (before ADR-0036: 90 %
of hover for ever; its first version: the hop's slow ramp to idle):
barometer lost at 2.5 m 2.51 m/s, never -> 4.09 m/s, 4.8 s -> 0.63 m/s,
6.3 s; at 10 m 4.33 m/s, never -> 9.40 m/s -> 0.54 m/s, 18.8 s; no
barometer, RC lost at 2.5 m 2.68 -> 4.38 -> 0.67 m/s, disarmed 6.5 s after
the loss; the hover estimate one sigma high 0.31 m/s (it rises 0.4 m
first) and one sigma low 0.84 m/s; on the floor from the start disarmed
in 2.5 s (before, 90 % of hover lifted it off the floor to 3.85 m); in
gusts 0.72 m/s, no gust taken for the ground (`scenarios/regression/
baro_loss_at_{2m5,10m}.toml`, `rc_loss_no_height*.toml`). A thrust hop's
own end without a height keeps HL1's slow ramp.

Position modes (PositionHold, Return, Mission) need a valid **heading** as
well as position and velocity: a velocity command becomes a tilt in the
body frame, so with an unknown heading the vehicle accelerates the wrong
way. The heading counts only once a heading source has aligned it
(DL327, PX4's `heading_good_for_control`, [Estimator](estimator.md#heading-alignment));
today that is the compass. On a board without one the yaw starts at zero
and follows the gyro; GNSS velocity in motion corrects it but does not
align it (PX4 aligns it there with its yaw estimator, not here). So, as
PX4's "No heading reference" (disarmed, not aligned, a position there),
the position modes are refused (`MissingSensorForMode`, `refused: no
position, height or heading`) and nothing else is: arming, Stabilize,
AltHold, Manual, the commanded take-off (an AltHold climb here, not a
position mode as PX4's Takeoff) and Land stay allowed, so a pilot without
a compass is not grounded. Home is not set without a heading, so the arm
says `no position: horizontal fence and Return off`. No `SYS_HAS_MAG`-like
switch is needed: there is no compass arming check to skip. Test
`without_a_compass_a_pilot_arms_and_flies_stabilize_and_althold_but_no_position_mode`.

Parameter details: [Parameters](../reference/parameters.md).
