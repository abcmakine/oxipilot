# ADR-0022: Parameters the core writes, and how the platform keeps them

**Status:** Accepted. Amended by ADR-0030 (2026-11-19): what is learned and written is the hover thrust (`THR_HOVER`, PX4's estimator), not the thrust gain; `THR_GAIN_SAVE` is `THR_HOVER_SAVE`. Amended by ADR-0034 (2026-11-21): the store has two slots, so power pulled during a save keeps the table saved before it.
**Date:** 2026-11-18

## Context

Some values are learned or measured by the core itself and must survive a
restart: the accelerometer calibration (`ACC_OFF_*`, `ACC_SCALE_*`) and,
with roadmap B5, the thrust gain the core learns in flight. The core cannot
see storage (ADR-0003): it has no flash, no file and no clock. The board
(F405) can only save the parameter table across a reset, because a sector
erase stalls code fetch for 1-2 s (`platform_embassy::param_flash`,
F15g).

Until now the only writer of a core-learned value was the accelerometer
calibration: the core changed its own table (`params::set_vec3`), the
value was in effect at once, and it was kept only when the operator pressed
Save ("accel calibration done: Save to keep it").

## Decision

**The core writes a learned value into its own parameter table and says so
with an event; the platform decides when to save the table.** Nothing new
goes into `Outputs` and the core never asks for a save: the table in
effect, which the platform already reads every step (`Autopilot::params`,
the board's `params::TABLE`), is the only channel, and the event says that
it changed and why.

For the thrust gain (B5):

1. A parameter `THR_GAIN` (default 1, 0.3 .. 5, the in-flight bounds)
   holds the gain every arm starts from. `Autopilot::new` and every arm
   read it; a value outside the bounds or not finite is taken as 1.
2. At disarm (the one disarm path, `set_mode` to `Disarmed`), a flight that
   learned the gain for at least 3 s (three time constants; not under the
   bench profile and not on the ground, where it is not learned at all)
   writes the gain to `THR_GAIN` and raises
   `Event::ThrustGainLearned { gain }`.
3. Whether the board saves by itself is the operator's choice,
   `THR_GAIN_SAVE` (owner decision at the merge, 2026-11-18). 0, the
   default: the gain stays in effect until power-off and the notice ends
   `: Save to keep it`; nothing is erased and nothing restarts on its
   own. 1: the board saves automatically: 8 s after the event, if still disarmed,
   no ESC link session and no log download runs, and the gain differs from
   the stored one by 2 % or more, the table in effect is saved across a
   reset, as a ground station's Save. The pilot sees `thrust gain 1.123
   learned: saving, reboot in 8 s`. Arming in those 8 s drops the save;
   the next disarm writes the gain again.
4. SITL keeps the table in memory; a restart is an autopilot built from
   `Autopilot::params()` (`SimConfig::params`).

The accelerometer calibration keeps its manual Save: the operator is at the
vehicle and the change is a deliberate act.

## Consequences

- The core stays free of storage and the log stays input-complete: the
  write is a deterministic result of logged inputs, so a replay writes the
  same value at the same step.
- **The automatic save restarts the board after a flight** whose gain
  moved by 2 % or more; after the first flights it settles and the board
  stops restarting. A restart drops the USB link and starts a new log.
- **The automatic save stores the whole table in effect**, including
  `PARAM_SET` changes the operator made and did not save.
- **Power pulled during the 1-2 s erase loses the table** (the next boot
  loads defaults and refuses arming with `params reset to defaults: check,
  Save`). The same holds for a manual Save; the 8 s delay moves the erase
  away from the moment of landing but does not remove the risk.
- The flight log's tail is written in the 8 s before the reset (the log
  runs at the full rate for 5 s after a disarm, ADR-0013 amendment); what
  is still in the RAM ring at the reset is lost.

## Alternatives and why they were rejected

- **A save request in `Outputs`.** The core would then tell the platform
  how to handle storage; the event and the table carry the same
  information without a new contract field.
- **Manual Save only, as for the accelerometer calibration.** The gain is
  learned every flight without the operator doing anything; asking for a
  Save after every flight would be a question the vehicle can answer
  itself (and is usually forgotten, so B5 would not be met).
- **An append-only record after the table in the parameter sector**,
  programmed without an erase while the loop runs (a few words, tens of
  microseconds of stalled fetch): no reset and no erase, power-safe with a
  CRC per record. Better, and the likely next step, but new flash code
  that cannot be verified without the board; the reset path is the one
  verified on the GEPRC (F15g).
- **Saving at once at disarm.** The erase would fall in the seconds the
  pilot walks up and unplugs the battery, and the log tail would be lost.
