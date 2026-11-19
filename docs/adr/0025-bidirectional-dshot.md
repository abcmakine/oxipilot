# ADR-0025: Bidirectional DShot, reading the ESC's eRPM reply

**Status:** Accepted. Note (ADR-0030, 2026-11-19): the motor speeds no longer feed an INDI actuator state (INDI is gone); the RPM notch stays their use.
**Date:** 2026-11-18

## Context

Roadmap B11 (ADR-0020 stage d): the ESCs on the bench (four Bluejay 0.19,
E14) can answer every DShot frame with their measured motor speed on the
same wire. Later steps want it (INDI's actuator state, its rotor
acceleration term, an RPM notch filter); this package is the driver only:
read the reply, make the speed an input of the core (logged, replayable),
show it, and check it before arming. Nothing controls on it yet.

The protocol (public): in bidirectional mode the frame is sent inverted
(the line idles high) with an inverted checksum. About 30 us after the
frame the ESC drives the line for 21 bits at 5/4 of the DShot bit rate
(750 kbit/s at DShot600, 28 us): a start bit and 20 transition-coded bits
(a level change is a 1), four 5-bit GCR groups, one per nibble of 12 bits
of eRPM period (3-bit exponent, 9-bit mantissa, microseconds per
electrical revolution; `0xFFF` stopped) and a 4-bit inverted checksum.
Extended telemetry frames (temperature, voltage, current) reuse the 12
bits with an even type nibble.

What this firmware has today (`platform_embassy::dshot`): the frame is
CPU-timed GPIO from the control interrupt, all motors in parallel, 48
edges from a table at absolute cycle-counter times, interrupts masked for
the ~27 us of a DShot600 frame, 7/20 and 14/20 duty, measured on the
GEPRC F405 to a few cycles per edge. The owner's standing rule: heavy
work is spread across loop steps and no step may get heavier in the worst
case; the worst step today is about 600 us of the 1000 us period, and the
worst-step status line (slot 14) stays.

## Options weighed against this firmware

**(a) CPU sampling in the control interrupt, right after the frame.** The
interrupt would poll the port's input register until the reply has passed:
~30 us of waiting plus 28 us of reply at DShot600 (about 60 us), twice
that at DShot300, four times at DShot150, with interrupts masked so the
samples stay evenly spaced, and then the decoding. Every step, the worst
one included, gets ~60 us heavier (6 % of the period) and the masked time
grows from ~27 us to ~90 us. Rejected: it breaks the worst-step rule.

**(b) A timer-paced DMA stream copying the port's input register into a
buffer.** After the frame the pins become inputs and, per GPIO port of
the motor pins, one DMA stream copies the port's input register at every
request of a timer, 256 half-words at 5 times the bit rate (4 samples per
reply bit). The stream stops itself; no CPU while the reply arrives. The
buffer is decoded later, outside the control interrupt. Needs one DMA
stream per port (GEPRC: two, ports A and C) and a timer request on a DMA
controller that reaches the GPIO ports (STM32F4: DMA2 only).

**(c) Timer input capture per pin.** Each motor pin as a timer input
channel with its own DMA stream recording edge times. Decoding edges is
cheaper than decoding samples, but it needs one stream per motor (four on
a quad), every motor pin on a timer channel whose request lands on a DMA
the board can spare, and the pin switched between GPIO output and timer
alternate function around every frame. On the GEPRC the fourth motor
(PC8) has only TIM3/TIM8 channel 3, with TIM3's request on DMA1; many
boards cannot give four free streams next to their SPI DMA. Rejected for
its resource demand and per-board fragility.

## Decision

**(b)**, with everything board-specific in the board image and none in
Rust code:

1. **Resources from the board image.** The MCU table gains `gpio_dma`
   (the DMA controllers that reach GPIO; `[2]` on the F405) and the timer
   update requests `tim1_up`, `tim8_up` (RM0090; unverified like the rest
   of the table). For a DShot motor group, boardlint places one capture
   per GPIO port of the motor pins: any `timN_up` or `timN_chK` request on
   a `gpio_dma` controller, with a free stream, a timer no servo output
   uses. It is solved after the main assignment and leaves it unchanged;
   the motor outputs' own timer and DMA picks are not held against it
   (they belong to a timer-driven DShot that never runs together with the
   CPU-timed output). The result is an optional image record
   `TAG_BDSHOT_CAPTURE` (port, timer, request, DMA slot); a board that
   cannot be given one gets a boardlint warning, no record, and at boot
   with `MOT_BIDIR` 1 the status line "board has no reply capture, plain
   DShot". GEPRC: port A on TIM1 CH1 request, DMA2 stream 1; port C on
   TIM1 CH2 request, DMA2 stream 2.
2. **Parameters.** `MOT_BIDIR` (default 0; from the next boot) and
   `MOT_POLES` (default 14, display only). With 0 nothing new runs: the
   same edge table, the same frame code path, pins low between frames.
3. **Output.** With 1 the same 48-edge table with set and reset halves
   swapped (same times, inverted levels), the frames from the same
   `esc_frames` with the checksum nibble inverted.
4. **Capture.** Before the frame (outside the masked section) the last
   capture is closed and the pins become outputs driven high; right after
   the frame, still masked, the pins become inputs with the pull-up and
   the streams and the timer start. Two buffers: free, filling (DMA and
   the interrupt) or ready (the decoder); with no free buffer that frame
   is not captured and counted.
5. **Decoding** runs in an I/O-executor task (`firmware/src/bdshot.rs`,
   pure code in `oxi_drivers::esc::bdshot`, host-tested), never in the
   control interrupt: one capture a step at most, each output scanned
   once. The result is an `EscRpmSample` (per output the eRPM period in
   us, 0 = no valid reply) handed to the core through `Inputs::esc_rpm`,
   one step later; log schema 20.
6. **Shown:** a rotating STATUSTEXT slot while `MOT_BIDIR` is 1 (rpm of
   outputs 1..4, `-` for an output silent for a second, the share of
   rejected replies since the last line, skipped and cut captures) and
   MAVLink `ESC_STATUS` (#291) at 5 Hz over USB: it is the common.xml
   message with per-ESC rpm (four per message), which QGroundControl
   shows; ESC_INFO is about ESC identity and counters, not speed, so it
   is left out. Voltage and current are sent as 0.

### What is "safe" with an ESC that does not support it

An ESC that does not understand inverted DShot sees a line that is high
with short low pulses: it does not arm and does not spin. That must show
before arming, not on the first throttle: with `MOT_BIDIR` 1 the core
refuses to arm (`RejectReason::NoEscRpm`, "no ESC rpm reply (MOT_BIDIR
1)", also as the `prearm:` line) unless a sample in which every output
answered came within the last 500 ms. This includes a board that cannot
capture: the user asked for bidirectional DShot, did not get it, and is
told before arming, rather than silently flying something else. The
refusal is in the core, from logged inputs, so a replay refuses the same
arms.

Once armed nothing changes: replies lost in flight show only in the
status line and the log; the frames stay inverted (switching an ESC that
armed on bidirectional DShot back to normal frames in flight could make it
drop out). Nothing here writes to an ESC's settings or bootloader: no
extended-telemetry enable command, no save command; the only commands
are the existing beeps and spin-direction commands, now with the inverted
checksum.

### Numbers (computed from the code, not measured)

- **Added masked time:** the end of the frame turns two ports' pins to
  inputs (two read-modify-writes), arms two streams (flag clear, memory
  address, count, enable) and restarts one timer: about 16 register
  accesses, ~120 to 250 cycles, **under 1.5 us** at 168 MHz on top of the
  ~27 us frame. The plain path adds nothing (one never-taken branch
  before the masked section).
- **Added control-step time:** closing the last capture and making the
  pins outputs (~8 accesses), inverting four checksums, taking the
  decoded sample from its topic into `Inputs` (26 bytes), the core's
  check of it, and the log carrying it (normal mode: 26 more bytes per
  queued raw step at the IMU's pace; replay mode: ~17 bytes more per
  step block-encoded): **about 2 to 4 us** per step. The worst step goes
  from ~600 us to at most ~605 us. Nothing is decoded in the step.
- **Decoder task:** per capture and output it scans from the first low
  sample (~90 idle samples) through the reply (~84): about 1.5 k cycles
  an output, **~40 us per step for a quad** in the I/O executor, about
  4 % of the CPU at 1 kHz, preemptible by the control loop. The 1 s load
  rule counts only the control step, so it does not see this; the I/O
  executor's headroom is to be checked on the board.
- **Memory:** two buffers of four ports x 256 half-words, 4 KB of SRAM
  (the DMA cannot reach the CCM).
- **Log:** in `LOG_MODE` 1 the replies ride with the IMU's steps (250 Hz,
  ~19 bytes each). In `LOG_MODE` 2 every step carries one, ~19 KB/s more
  at 1 kHz; the 512-byte step block then fills before its ten steps and
  is closed early, so there are more block CRCs, each over at most the
  same 512 bytes as before: no step gets a heavier flush than today.

### Loop rate and bit rate

The capture window is 256 samples: 85 us at DShot600, 171 us at DShot300,
341 us at DShot150, always well inside a 1 ms (1 kHz) or 2 ms (500 Hz)
period, so a capture is closed long before the next frame. At 500 Hz the
speed simply comes at 500 Hz; the arm window (500 ms) holds 250 samples.
The sample timer period must divide the timer clock exactly (168 MHz:
56, 112, 224 ticks), checked at boot.

### Unverified until a battery test

- That the Bluejay 0.19 ESCs answer at all, and about 30 us after the
  frame (inside the 85 us window).
- That the inverted frames are accepted with the same 7/20 and 14/20
  timing that works uninverted.
- That the internal pull-up holds the idle line high enough, and that an
  ESC powered after the board (line high at its power-up) leaves its
  bootloader once frames come, as it does with other flight controllers'
  bidirectional DShot; Oxipilot never talks to the bootloader here.
- That DMA2 copies the port input register at the timer's compare
  requests as RM0090 describes, with no clash with the other DMA2 users.
- The reply error rate, the eRPM values against a known speed, the pole
  count of the owner's motors, and the decoder's load on the I/O
  executor.

## Consequences

- GEPRC and the example board images grow by the capture record (8 + 6
  per port bytes); the Crazyflie image is byte-identical. A firmware from
  before this change rejects the new images (unknown record), which is
  the safe answer; image and firmware are flashed together.
- `Inputs` has a new field and the log schema is 20; `logdec` writes
  `esc_rpm.csv`, `replay` re-runs it.
- The measured speed is available to the core for the later INDI and
  filter steps without another schema change.
- Lower-priority code that read-modify-writes the MODER register of a
  motor port while bidirectional DShot runs could undo the interrupt's
  pin switch; today only boot code and the ESC link session (which stops
  DShot first) touch those registers.
