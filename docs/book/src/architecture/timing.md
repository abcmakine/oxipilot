# Timing: control loop and I/O

## The rule (plan §6.1, ADR-0002)

**The control loop is not async.** It runs in a hardware timer interrupt
at a fixed rate; async (Embassy) is used only for I/O. A slow USB transfer
or a sensor bus retry can therefore never delay a control step.

## On the F405

| Context | Priority | Work |
|---|---|---|
| TIM7 interrupt, 96 kHz, **only during an ESC identification session** | `0x00` (above the control loop) | one-wire software UART tick on one motor pin, a few dozen instructions ([ESC link](../subsystems/esc-link.md)); TIM5 (Embassy's time driver) shares priority 0 |
| TIM6 interrupt, 1 kHz | highest of the steady state (`0x10`) | read the IMU (SPI), take the newest baro sample, RC frame, parameter changes and commands, `Autopilot::step`, feed the flight log, keep the notices, send the DShot frames, publish outputs, feed the watchdog ([Life of a control step](control-step.md)) |
| USB (OTG_FS) interrupt | `0x60` | USB stack |
| I/O executor (interrupt `UART4` as software interrupt) | `0x70` | USB device (its bus-reset hook cancels stale USB packets), MAVLink link (every packet write gives up after 100 ms), RC, barometer, VTX tasks, ESC identification session |
| Thread mode | lowest | flight log writer: waits for the flash (a 64 KB erase ~150 ms) hold up nothing else (ADR-0013) |

The control state is owned by the interrupt (`IsrCell`): `main` writes it
once before the timer starts, then only the handler touches it. There is
no critical section around `step` (an early version had one and starved
USB). Tasks and the interrupt exchange data through `oxi-bus` topics:
fixed ring buffers with a cursor per subscriber, safe from an interrupt.

**Overrun guard:** if the next period already elapsed when a step ends,
that period is dropped and the one after is skipped, so I/O keeps
running and the overrun is counted and reported.

## Load rule

How Oxipilot judges load, the INAV and Betaflight way, without changing
the loop (ADR-0002 stays: a hard 1 kHz interrupt):

- **Sustained load refuses arming.** The control interrupt adds every
  step's duration to a window of 1000 steps (`oxi_board::load::LoadWindow`:
  one add, one increment and one compare a step, one division a second).
  The window's average, as a percentage of the 1000 us period, goes out
  as status slot 16 (`load 1s avg 20% max 23%, arm limit 80%`). A window
  at or above 80 % (`OVERLOAD_PERCENT`, a constant) sets
  `Inputs::system_overloaded`, and the core refuses every arm, the RC
  switch and the ground station alike (`SystemOverloaded`, "arm refused:
  system overloaded"); a window below 80 % clears it. INAV refuses at
  100 %; 80 % leaves margin. An armed vehicle is never disarmed by it.
  A period skipped after an overrun is not a step, so a loop whose every
  step outlasts the period reads above 100 %.
- **A single late step is jitter.** It is an overrun: counted
  (`overruns` in status slot 1; the board does not raise
  `Event::LoopOverrun` today), never a reason to refuse or disarm.
- **The worst step stays measured** (slots 1, 6 and 14).

The average rule does not replace the principle that heavy work is
spread so it does not meet in one step (ADR-0012 point 4, one fusion
source a step), and the worst-step line stays. The 1 s average has not
yet been measured on the board; from the typical step (~205 us) it should
read about 20 %.

## Measured cost (GEPRC F405, 168 MHz)

Measured on the board with the DWT cycle counter, never estimated from
host timings (see [Testing and measuring](../contributing/testing.md)).

| | Typical | Worst |
|---|---|---|
| Control step, IMU + 32 Hz baro (F15i) | ~200 us | ~700 us |
| + DShot600 to 4 ESCs (F15c) | ~250 us | ~750 us |
| + flight log feed (ADR-0013) | ~265 us | ~823 us |
| Later build: flash accelerator on, one fusion per step, 7/20 DShot duty; armed, motors spinning, battery | ~205 us | 603 us |

The estimator's covariance prediction runs every fourth IMU sample and
never in the same step as a fusion ([ADR-0012](../subsystems/estimator.md#rate-split)).
History of every measurement: `docs/work-packages.md`.
