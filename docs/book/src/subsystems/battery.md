# Battery monitoring

Roadmap B1 (the voltage on the board) and B2 (what the core does with it);
the decision and its place in the failsafe chain: ADR-0023.

## Input

`Inputs::battery: &[BatterySample]` (`core_types::sensor`): pack voltage
in volts, current in amperes when the board measures it (`None`
otherwise). The platform applies the divider; the core sees pack volts.
It is in the log (schema 16) and in replay like every other input.

**No sample is no battery.** A board without the sensor sends none; a
divider without a pack (USB power on the bench) reads under 2.5 V
(`battery::PRESENT_V`); a sensor that stops sending is unknown after 1 s.
None of these refuses an arm or triggers anything.

## The monitor (`crates/core-autopilot/src/battery.rs`)

| Step | Rule |
|---|---|
| Filter | first-order low-pass, 1 s (`FILTER_TC_S`), restarted at the first sample of a pack |
| Cells | `BAT_CELLS`, or with 0 counted **disarmed** once the voltage has stood still for 0.5 s (each sample within 3 % of the filtered voltage): one more than the voltage over `BAT_DET_V` (4.25 V); 7, 9 and 11 taken for 8, 10 and 12 (INAV's rule). Raised, never lowered, if the voltage stands still above what the counted cells can hold **before the first arming on this pack** (a 6S pack counted 0.5 s after it appeared was taken for 2S at 7.86 V on the GEPRC F405, 2026-11-18). From the first arming on the count is fixed until the pack goes away (DL379). `BatteryDetected` once (`battery 4S, 16.42 V`) |
| Implausible | with the count fixed, a filtered voltage above cells x `BAT_DET_V` is a sensor or bus fault, not a new count: `SensorRejected { kind: Battery }` once per pack; the levels keep the fixed count |
| Warning | filtered voltage under `BAT_WARN_V` x cells for 2 s (`CONFIRM`): `BatteryWarning` once per pack (`battery low: 13.95 V`) |
| Critical | under `BAT_CRIT_V` x cells (at most the warning level) for 2 s: `BatteryCritical` once per pack (`BATTERY CRITICAL: 13.10 V`), and the action below |
| Emergency | under `BAT_EMERG_V` x cells (at most the critical level) for 2 s: latched once per pack, the warning and critical levels with it if not raised yet, and the action below. No event of its own yet: the Land it starts is the mode change (`ModeChanged`) |
| Arming | refused while the filtered voltage is under the warning level, without the 2 s, and on a pack that reached the emergency level (a pack recovers without a load; replace it) (`BatteryLow`, `arm refused: battery low (BAT_WARN_V)`) |

A pack that goes away (under 2.5 V) and comes back starts again: counted,
levels re-armed. Only disarmed: armed, a reading under 2.5 V is a glitch
and is ignored, since a pack cannot be pulled in flight (before DL463
one such sample set the count to 0 and turned the low and critical levels
off until disarm). NaN and negative readings are ignored. A sensor that goes
quiet for 1 s makes the battery unknown; disarmed it is counted again when
it is back, armed the count is kept (a count taken from a loaded pack would
be short).

**Why the count is fixed in flight (first flight, GEPRC F405 HD 5", 6S,
2026-12-01).** A roll limit cycle at 13.5 Hz made the motors' active
braking pump the battery bus: raw readings of 26.5..28.6 V on a pack full
at 25.2 V, the filtered voltage at 25.55 V. The old rule raised the count
at any time, armed included and without the settle check, so the pack
became 8S in the air, its critical level 26.4 V, and after the landing
arming was refused (`BatteryLow`) until a power cycle; only the
take-off-detection defect of the same flight kept the critical action
from landing it mid-cycle. PX4 takes the count from a parameter
(`BAT1_N_CELLS`) and never changes it in flight; here the automatic count
is a pre-flight act with the same result. Test:
`voltage_spikes_while_armed_never_change_the_count_or_raise_a_critical`
(a 6S at 24 V pumped to 29 V at 13.5 Hz for 5 s armed: no count, no level,
one implausible report, 6S and arming free after the landing).

**Counting cells has a known limit:** a pack plugged in deeply discharged
is counted one cell short (a 4S under about 3.19 V a cell reads as a full
3S, `count_cells`). Set `BAT_CELLS` when the vehicle always flies the
same pack size.

**Sag:** a throttle punch sags the pack for a fraction of a second; the
filter and the 2 s confirmation keep it from counting. In SITL
(`a_throttle_punch_does_not_trigger_a_battery_level`) a full-throttle
half second took the simulated pack to 2.99 V a cell and raised nothing.

## The critical action (`supervise_battery`)

In the air, once a flight, by `BAT_CRIT_ACT`:

| Value | Action |
|---|---|
| 0 | the event only |
| 1 (default) | Land where it is (`enter_land`); without a height estimate the failsafe descent |
| 2 | Return home (`enter_return`) when home and position are known, else as 1 |

A class that cannot land in place (a plane, `NavProfile::lands_in_place`
false) returns on 1 as on 2 (ADR-0060 Q4: PX4's fixed-wing Return); the
landing is the emergency level's (below). Without a position its forced
landing is the plane's gliding circle with the motor off
([the plane](plane.md)).

Place in the failsafe chain (most severe wins, PX4's order): a landing
already under way (Land, the SafetyOverride descent) is kept; the RC-loss
Hold, any Return and the operator modes are replaced. After it, RC loss
does not change it and a geofence breach does not replace it (the
operator modes stay locked out while outside the fence). The pilot can
take over with a mode change, as in PX4. On the ground nothing happens
(arming is refused under the warning level anyway).

## The emergency action (`battery_emergency`, DL490)

PX4's third level (`BAT_EMERGEN_THR`): with `BAT_CRIT_ACT` 1 or 2, the
emergency level in the air lands where it is (`enter_land`; without a
height estimate the failsafe descent), replacing Return or any other mode;
with 0 it only warns, as at critical. Once a flight, and it counts as the
critical action too (both can latch in one step, as on a pack that drops
fast). A landing under way is kept; the pilot can take over with a mode
change. PX4 sets its levels as a state of charge; here, as for the other
two, it is a voltage a cell (default 3.2 V, under `BAT_CRIT_V` 3.3 V).
Tests: `the_emergency_battery_level_during_return_lands_where_it_is`,
`an_unknown_or_unreadable_battery_never_triggers_the_emergency_landing`
(no sample, NaN, 0 V, negative: unknown is not empty),
`the_emergency_level_comes_after_critical_once_and_stays_latched`,
`the_emergency_level_is_never_above_the_critical_level`.

**Timing against PX4 (comparison D12).** In the comparison's drain-to-empty
case each level came exactly 2.0 s after PX4's (warning 114.3 against
112.3 s, critical 122.3 against 120.3 s). That is `CONFIRM`, the 2 s a
level must hold, which keeps a throttle punch out (see Sag above); the
filter alone would not give the same shift on both levels. It is kept.
PX4 then held its action for its failsafe delay before acting (Land at
125.3 s), while the critical action here acts at once (122.3 s).

## Simulation

`sim_vehicles::battery`: a LiPo whose open-circuit cell
voltage follows the charge drawn (3.0 V empty, 3.45 V at 10 %, 3.75 V at
half, 4.2 V full, linear between), a current of an idle draw plus a share
per motor with the cube of its speed, and a resistance sag; the default
`lipo_4s_5ah` (0.03 ohm, about 26 A and 0.8 V of sag in a hover of the
2 kg reference) is an assumption, not a measured pack. `SimConfig::battery`
turns it on (default off: no battery sensor), 10 Hz samples go to the core,
`Sim::battery_mut().set_charge()` changes the charge in a test, and a
scenario sets it in its header (`battery = { cells = 4, charge = 0.055 }`,
`scenarios/battery/`).

## On the board (B1)

The board file names the pins (`[adc] battery`, `current`; see
[Board image](board-image.md#battery-inputs)); `crates/firmware/src/battery.rs`
reads the battery pin with ADC1 (`platform_embassy::adc`, register level,
480-cycle sample, 3.3 V reference assumed) ten times a second in an I/O
task, eight conversions averaged, scales by `BAT_V_SCALE` (default 11, the
usual 11:1 divider, Betaflight's `vbat_scale` 110) and hands the sample to
the control loop through a topic. `SYS_STATUS` carries the voltage at 1 Hz
(see [MAVLink contract](../reference/mavlink.md)). The current input is in
the board image but not read. **Seen on the GEPRC F405 (2026-11-18):** on
USB power the pin reads 0.75 V and the monitor reports no battery; on a 6S
pack the board read 22.26 V against 22.65 V on a multimeter (a
`BAT_V_SCALE` of 11.19 would fit this board). **Not verified on the
board:** the corrected cell count with a battery, and the warning and
critical levels on a real discharge. The bench check is step 11 on
[Testing and measuring](../contributing/testing.md#on-the-board).

A board whose power co-processor measures the battery (the Crazyflie's
nRF51, over syslink; ADR-0024 §8) has no `[adc] battery` pin: the
syslink task publishes the co-processor's `PM_BATTERY_STATE` voltage on
the same topic, at most every 100 ms, so the core sees one battery either
way (1S: cells counted as 1 from the voltage). The co-processor's
charging and USB-power flags do not go through `BatterySample`: they hold
the motor outputs (`syslink::power_hold`, `Inputs::motor_outputs_held`),
so arming is refused with `charging or on USB power: unplug` until a
report clears them. Under the bench profile (`BENCH_PROFILE` 1) this
hold is waived: a bench run is on the cable by nature, with propellers
off, motors capped and a time limit (CF6, [modes and failsafe](modes-and-failsafe.md)).
1S warning and critical levels are parameter values to set on the desk
(ADR-0024 §8). On brushed outputs the filtered voltage also scales the
motor duty (battery compensation, see [drivers](drivers.md)). Seen on a
Crazyflie 2.1+ (2026-11-19): the battery state arrives over syslink
(`battery 1S, 3.83 V` on the status line). The warning and critical
levels on a real discharge are not verified there either.

Tests: `crates/core-autopilot/src/battery/tests.rs` (the monitor),
`crates/core-autopilot/src/tests/battery.rs` (arming, USB power, the
ground, the air), `sim/runner/src/tests_battery.rs`, the three
scenarios in `scenarios/battery/`, `oxi_mavlink` (`SYS_STATUS`),
`oxi_board` lint (`adc` pins).
