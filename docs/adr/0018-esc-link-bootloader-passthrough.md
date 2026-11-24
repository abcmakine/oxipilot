<!-- SPDX-License-Identifier: BSD-3-Clause -->
# ADR-0018: ESC link: bootloader passthrough on the motor signal wire

**Status:** Accepted (2026-11-17)

## Context
The ESC firmware on the owner's quadcopter is not known (BLHeli_S or
Bluejay is inferred from behaviour, roadmap B10), and its settings (motor
timing, startup power, direction stored in the ESC, beacon) can only be
changed with a tool that talks to the ESC. Betaflight, INAV and ArduPilot
all do this the same way: the flight controller stops the motor signal,
lets the signal line float high so that every ESC enters its bootloader,
and then relays the BLHeli bootloader protocol between the motor wire and
a desktop tool (esc-configurator, BLHeliSuite, AM32 configurator) that
reaches the flight controller over USB (MSP passthrough, "4-way
interface"). The settings layouts of BLHeli_S, Bluejay and AM32 change
from release to release and belong to those tools, not to the vehicle.

The motor wire is a one-wire half-duplex UART at 19200 baud (52 us a
bit). Our DShot output is CPU-timed on plain GPIO from the 1 kHz control
interrupt (`platform_embassy::dshot`), the control step takes 200 to
600 us of every millisecond at its priority, and the watchdog (50 ms) is
fed by that interrupt; nothing may block it.

## Decision
1. **Option A overall: the stock tools.** Oxipilot speaks the ESC
   bootloader protocol on the motor wire. In a later step the stock tools
   reach it through our USB port (MSP for the passthrough only, for
   third-party tools). MAVLink 2 stays the contract with OxiDeck
   (ADR-0011); MSP on the USB port is an additional, third-party
   protocol, the same way ADR-0014 lets a port carry a role. Built in
   steps (roadmap Phase E):
   - **E14, ESC identification (read-only).** On a ground-station command
     the board asks each ESC "who are you" and reports firmware family,
     version, settings layout and MCU, one STATUSTEXT per ESC. Nothing is
     erased or written: the erase and write commands are not even encoded
     (`oxi_esc`).
   - **E15, stock ESC tools over USB.** MSP passthrough (`MSP_SET_4WAY_IF`)
     so esc-configurator and the AM32 configurator work through our USB
     port, read and write; its own interlocks review.
   - **E16, OxiDeck ESC card (read-only).** OxiDeck shows E14's results;
     settings are still edited in the stock tools.
2. **Layers.** `oxi_esc` (Apache-2.0, `no_std`, no HAL, host-tested): frame
   building, CRC-16/ARC, reply parsing, a sans-I/O client state machine
   (given received bytes and the time in microseconds, it yields bytes to
   send, waits and results; no clock, no blocking), identification
   decoding, and a simulated ESC bootloader for tests.
   `platform_embassy::onewire` (GPL): the software UART on one motor pin.
   The firmware runs a session task on the I/O executor.
3. **Software UART on TIM7 at five times the baud rate (96 kHz).** A
   bit-timed link cannot run in a task or below the control interrupt,
   which holds the CPU for up to 600 us. TIM7 is a basic timer (no pins,
   so no board file can claim it; TIM1/3/8 are the motor timers in the MCU
   table, TIM5 is Embassy's time driver, TIM6 the control loop). Its
   interrupt runs at the top priority (`0x00`, above TIM6 at `0x10`) only
   while a session is on; each tick reads the pin's IDR bit or writes its
   BSRR, with lock-free byte queues to the session task. Five ticks a bit
   because 84 MHz / (5 x 19200) is exactly 875 (no baud error), and a
   start bit found within the first fifth of the bit puts every data
   sample between 40 % and 60 % of its bit, centred, which leaves room for
   the ESC's internal oscillator (a few percent). Embassy's time driver
   (TIM5) also sits at priority 0 and can delay a tick by its own short
   handler; that is a few microseconds against a 10.4 us tick.
4. **No DShot during a session.** The control interrupt skips
   `Dshot::send` while the session owns the pins (so its 27 us masked
   section never meets a UART bit), and every motor pin is released to
   input with pull-up: every ESC sees its signal stop and the line high,
   and enters its bootloader (Betaflight does the same). The ESCs are then
   asked one after the other. Each one gets RUN at the end, answered or
   not, and its pin is driven low at once, so it starts its normal
   firmware and waits for a signal; after the last one the outputs go
   back to the control interrupt, which sends stop frames again (the ESCs
   arm on them as at power-up).
5. **Interlocks.** A session starts only while disarmed, with no motor
   test and no beep running, more than 10 s after boot, with no parameter
   save pending (a save stalls the CPU) and not while another one runs.
   The handover is decided in the control interrupt: the session asks, the
   interrupt grants it only after a step that ended disarmed. From the
   request until 5 s after the outputs are back, **arming is refused,
   whoever asks** (RC switch or ground station), by the core
   (`Inputs::motor_outputs_held`, `RejectReason::OutputsHeld`, "arm
   refused: ESC link in use, wait 5 s"). The session ends early and gives
   the outputs back when the USB link goes quiet (no telemetry written for
   0.5 s) or after a hard limit (6 s). While it runs, motor test, beep,
   parameter save and the bootloader and watchdog-test reboots are
   refused.
6. **`MOT_REV` is relative.** ADR-0015's `MOT_REV` reverses an output
   relative to the direction stored in the ESC. Changing the ESC's own
   direction setting in a tool (E15) flips that output again; the book
   says so where `MOT_REV` is described.

## Consequences
- New crate `oxi-esc` (Apache-2.0), new platform module, a core input
  (`Inputs::motor_outputs_held`) and reject reason (`OutputsHeld`, log
  wire code 22); log schema 13 (the step record carries the flag).
- TIM7 and its interrupt vector are taken by the platform; a board file
  cannot assign TIM7 (basic timer, no pins).
- Start: `COMMAND_LONG` 31011 (`MAV_CMD_USER_2`) param1 0, next to the
  beep's 31010; results as STATUSTEXT and in status slot 15.
- With USB only on the desk the ESCs are unpowered and every one reports
  "no answer". Identification was verified on the board with a battery on
  2026-11-17 (four Bluejay 0.19 ESCs answered); BLHeli_S and AM32 are
  verified only against the simulated bootloader.
- After a session an ESC that did not take RUN may stay in its
  bootloader until it is power-cycled; it then ignores DShot (no motor
  turns). The bench procedure checks that motors spin afterwards.

## Alternatives
- **Native OxiDeck ESC page** (settings decoded and edited in OxiDeck):
  every firmware family and layout revision would have to be followed in
  our code; the stock tools already do it and are what users know.
- **DShot commands only** (beeps, direction, save; extended telemetry for
  the version): needs no bootloader, but only some settings exist as
  commands, nothing identifies BLHeli_S, and bidirectional DShot is not
  done yet.
- **PX4's way** (AM32 settings over DShot/its own module, no 4-way
  passthrough): covers AM32 only.
- **A hardware UART or timer capture on the motor pins**: the motor pins
  are timer channels without a UART function on the F405; borrowing the
  motor timers would collide with a later DMA DShot.
