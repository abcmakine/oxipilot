# ESC link and identification

The board can talk to the ESCs over their motor signal wires, the way
Betaflight, INAV and ArduPilot do: it stops DShot, lets every signal line
float high so that each ESC enters its bootloader, and speaks the BLHeli
bootloader protocol (19200 baud, one wire, half duplex). Today this is
**read-only identification** (roadmap E14, [ADR-0018](../contributing/decisions.md)):
on a ground-station command each ESC is asked who it is, and the board
reports firmware family, version, settings layout and MCU, one line per
output. Nothing is ever erased or written on an ESC. Using the stock ESC
tools through our USB port is the next step (E15).

## How it works

```text
 ground station                I/O executor (0x70)             TIM6 (0x10)              TIM7 (0x00)
 COMMAND_LONG 31011 ------> handle_command
                             escid::try_start (interlocks)
                             session task:
                               REQUEST ---------------------> held -> core: arming refused
                                                              step ended disarmed:
                               <----------------------------- OWNED (no more Dshot::send)
                               all motor pins: input pull-up  (every ESC -> bootloader)
                               wait 2.5 s
                               per output:
                                 onewire::start(pin) -------------------------------------> 96 kHz tick:
                                 oxi_esc::Client:                                          IDR / BSRR,
                                   connect, set address, read, RUN  <-- byte queues -->    5 ticks a bit
                                 onewire::stop, pin low (ESC starts its firmware)
                                 STATUSTEXT "ESC1 ..."
                               pins low, hold 5 s, OWNED cleared --> DShot stop frames again
```

- **`oxi_esc`** (`crates/esc`, Apache-2.0, `no_std`, host-tested) holds the
  protocol: CRC-16/ARC, the requests (connect, set address, read,
  keep-alive, run; the erase and write requests do not exist in the
  crate), reply parsing, the identification decoding and its one-line
  text, and `Client`, a sans-I/O state machine. The firmware feeds it the
  bytes received and the time in microseconds; it answers with a frame to
  send, "wait", or the result. Timeouts: first reply byte within 20 ms of
  the frame leaving, then at most 5 ms between bytes; three connect
  attempts, two read attempts. RUN goes out at the end of every session
  that sent anything, answered or not. `oxi_esc::sim` is a simulated
  bootloader (Bluejay, BLHeli_S, AM32, silent, bad CRC, slow) that the
  tests drive byte by byte with simulated time.
- **`platform_embassy::onewire`** is the wire: a software UART on one
  motor pin, ticked by TIM7 at five times the baud rate (96 kHz, exactly
  84 MHz / 875) at the top interrupt priority, enabled only during a
  session. A start bit found within a fifth of a bit puts every data
  sample between 40 and 60 % of its bit. A bit-timed link cannot run in a
  task or below the control interrupt, which holds the CPU for up to
  600 us. TIM7 is a basic timer with no pins, so no board file can claim
  it. The tick handler's worst cost is measured (DWT) and reported.
- **`escid.rs`** in the firmware is the session task and the handover.

**ESC identification facts** (from the BLHeli_S, Bluejay and AM32 sources
and esc-configurator's layout tables; see the clean-room log):

| Class | Signature | Settings read |
|---|---|---|
| SiLabs EFM8 (BLHeli_S, Bluejay) | `E801..F8FF`; BB10 `E8B1`, BB21 `E8B2`, BB51 `E8B5` | 0x70 bytes at `0x1A00` (`0x3000` on BB51): revisions at +0..2, layout tag +0x40, MCU tag +0x50, name +0x60 |
| ARM (AM32, BLHeli_32) | low byte `06`, high byte below `90` | AM32: 17 bytes at `0x7C00` (32K parts) or `0xF800` (64K): layout +1, version +3/+4, name +5 (12) |
| Atmel (BLHeli) | `9307`, `930A`, `930F`, `940B` | not read |

A SiLabs ESC with a name starting `Bluejay`, or a layout revision above
200, is Bluejay; with a blank name it is BLHeli_S (as esc-configurator
decides). BLHeli_32 cannot be told apart beyond "ARM, firmware unknown".

## What the owner sees

`COMMAND_LONG` 31011 (`MAV_CMD_USER_2`), param1 0. Then, as STATUSTEXT:

```text
ESC identify: started, arming blocked
ESC1 Bluejay 0.19 L206 EFM8BB51 B_X_30
ESC2 Bluejay 0.19 L206 EFM8BB51 B_X_30
ESC3 Bluejay 0.19 L206 EFM8BB51 B_X_30
ESC4 Bluejay 0.19 L206 EFM8BB51 B_X_30
ESC identify done: 4/4 answered, 2895 ms
```

This is what the four ESCs on the bench board returned (2026-11-17). An
ESC that does not answer gives `ESCn no answer` instead, and the summary
counts one answer less. With USB only (ESCs unpowered) all four say `no
answer`.

The last results stay in status slot 15 (see the
[MAVLink contract](../reference/mavlink.md#board-statustext)), together
with a summary line that also gives the worst control step during the
session and the worst one-wire tick.

## Interlocks

- **Start** only while disarmed, with no motor test and no beep running,
  more than 10 s after boot, with no parameter save pending (a save
  stalls the CPU), and not while a session runs. Otherwise DENIED and
  `ESC identify refused: <reason>`.
- **Handover in the control interrupt.** The session only asks; the
  control interrupt grants the pins after a step that ended disarmed, and
  from then on sends no DShot at all (its frame masks interrupts for
  ~27 us, half a UART bit).
- **Arming is refused, whoever asks**, from the request until 5 s after
  the pins are back: the firmware sets `Inputs::motor_outputs_held` and
  the core refuses with `OutputsHeld` ("arm refused: ESC link in use,
  wait 5 s"). The arm switch's rising edge during that time is refused;
  move the switch again afterwards.
- **Early end.** When the USB link goes quiet (no telemetry written for
  0.5 s) or after 6 s, the ESC being asked gets RUN, every pin is driven
  low and the outputs go back (`ESC identify ended early`).
- While a session runs the board answers DENIED to motor test, beep,
  Save, a second identify, the bootloader reboot, the watchdog test and
  the USB replug test.
- **Read-only:** the crate cannot encode erase, program or set-buffer
  requests; the tests assert this over every byte the client emits.
- After a session an ESC that did not take RUN may stay in its bootloader
  until its power is cycled; it then ignores DShot, so its motor does not
  turn. Check that the motors spin afterwards (bench step b).

## Bench procedure (owner, battery in, propellers off)

1. **Disarmed, identify:** send the command (OxiDeck or a MAVLink
   console). Four `ESCn ...` lines arrive within about 3 s, then `ESC
   identify done: 4/4 answered`. Note the firmware lines.
2. **Then arm:** after the 5 s hold, arm as usual; the motors spin as
   before (they beep their normal arming tones after the session).
3. **Lose the link during identify:** start a session and close the
   host's port within 2 s (from a script; the 3 s window is too short to
   hit by hand). The session ends by itself (`ESC identify ended early`),
   arming works again, and the motors spin on the next arm. Seen on the
   bench: the port was closed 150 ms after the command and the session
   ended after 868 ms. Pulling the cable by hand inside the window was
   tried twice and missed both times. Pulling and re-plugging the cable
   outside a session is covered by the USB replug step in
   [Testing](../contributing/testing.md).
4. **Try arming during identify:** start a session and flip the arm
   switch (and/or arm from the ground station): refused, `arm refused:
   ESC link in use, wait 5 s`. Lower the switch.
5. **Power-cycle the battery and repeat** step 1: the same four lines.

Steps 1, 2, 4 and 5 were run on 2026-11-17 and gave the results above;
step 3 was run by closing the port, not by pulling the cable.

On the desk with USB only the ESCs have no power: every output reports
`no answer`, the session still ends in about 3 s, and DShot frames
resume (status slot 7's frame counter keeps counting).

## Not verified

Verified on the bench (2026-11-17, GEPRC F405 with four Bluejay 0.19
ESCs on EFM8BB51): identification, the return to the ESC firmware on RUN,
the arming refusal and the early end when the link goes quiet. Not
verified: BLHeli_S and AM32 on real ESCs (only against the simulated
bootloader; entry times from their sources: BLHeli_S ~15 ms, AM32 2 s);
a cable pulled by hand during a session; AM32 parts other than 32K and
64K (128K parts address in words) and Atmel ESCs are reported without
reading their settings.
