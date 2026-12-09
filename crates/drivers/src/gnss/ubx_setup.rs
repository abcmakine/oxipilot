// SPDX-License-Identifier: BSD-3-Clause
//! Finding a u-blox receiver's baud rate and configuring it (sans I/O).
//!
//! The firmware task owns the UART; this state machine only says what to
//! do: which baud rate the UART should run at and which bytes to send. It
//! reads no clock (the time is an argument, in milliseconds that may wrap)
//! and is driven by the [`Message`]s the [`Driver`](super::Driver) decodes,
//! so the whole sequence is tested on the host.
//!
//! 1. **Detect.** Listen at each rate of [`BAUDS`] for [`DWELL_MS`]
//!    (115200 first: a receiver configured by an earlier boot is found at
//!    once; then the factory rates of M9/M10 and M8). Two valid frames, UBX
//!    or NMEA, prove the rate. A receiver that sends nothing at any rate (its
//!    output turned off) gets the baud change sent blind at every rate, then
//!    the cycle starts again. ArduPilot cycles its rates the same way and
//!    INAV sends the change at every rate (reading log).
//! 2. **Switch.** At the found rate, the change to [`TARGET_BAUD`] in all
//!    three forms: NMEA `PUBX,41`, legacy `CFG-PRT` and `CFG-VALSET`; then
//!    the UART follows and a `MON-VER` poll must be answered. If it is not,
//!    the UART goes back to the found rate and the receiver is used there.
//! 3. **Configure.** `MON-VER` gives the generation. `CFG-VALSET` (M9,
//!    M10, or unknown first) or `CFG-PRT`, `CFG-MSG`, `CFG-RATE` (M8, or
//!    when `CFG-VALSET` is refused); each waits for its `ACK`. A refused
//!    navigation rate falls back 10 -> 5 -> 1 Hz; a slow link starts lower.
//! 4. **Run.** Fixes flow. No `NAV-PVT` for [`SILENT_MS`] starts over at
//!    1 (the module was power-cycled and lost its RAM settings, or the cable
//!    came off).

use super::{
    CLASS_CFG, Generation, ID_CFG_MSG, ID_CFG_PRT, ID_CFG_RATE, ID_CFG_VALSET, Message,
    write_cfg_msg, write_cfg_prt, write_cfg_rate, write_mon_ver_poll, write_pubx41, write_valset,
    write_valset_baud,
};

/// The rate the receiver is moved to: 10 Hz `NAV-PVT` (1 kB/s) with room
/// for the acknowledgements; every generation since M8 supports it.
pub const TARGET_BAUD: u32 = 115_200;
/// Rates tried, in order.
pub const BAUDS: [u32; 7] = [115_200, 38_400, 9_600, 57_600, 230_400, 19_200, 460_800];
/// Listening time per rate: a receiver at factory settings sends its NMEA
/// set once a second.
pub const DWELL_MS: u32 = 1_200;
/// Wait for an acknowledgement (u-blox answers within about a second at
/// worst; usually tens of ms).
pub const ACK_MS: u32 = 500;
/// After a baud change was sent: time for the receiver to apply it.
pub const SETTLE_MS: u32 = 100;
/// No solution for this long while running: start over.
pub const SILENT_MS: u32 = 3_000;
/// Navigation periods tried, fastest first.
const RATES_MS: [u16; 3] = [100, 200, 1000];
/// Valid frames that prove a baud rate.
const PROOF: u8 = 2;
/// Tries per configuration message.
const TRIES: u8 = 2;

/// Where the setup is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum Phase {
    /// Looking for the receiver's baud rate.
    Detecting,
    /// Moving it to [`TARGET_BAUD`].
    Switching,
    /// Sending the configuration.
    Configuring,
    /// Solutions arrive.
    Running,
}

/// What the task must do after a [`Setup::poll`].
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Step {
    /// Run the UART at this rate from now on (after what is queued left).
    pub baud: Option<u32>,
    /// Send the first `send` bytes of the poll's buffer.
    pub send: usize,
}

/// For the status line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct SetupStatus {
    /// Phase.
    pub phase: Phase,
    /// UART rate in use.
    pub baud: u32,
    /// Receiver generation (from `MON-VER`).
    pub generation: Generation,
    /// Navigation rate configured, Hz (0: not configured).
    pub rate_hz: u8,
    /// Configured with `CFG-VALSET` (else the legacy messages).
    pub keys: bool,
    /// Times the receiver went silent and was searched again.
    pub restarts: u16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum S {
    /// Listening at `BAUDS[i]` until `until`; `polled` `MON-VER` polls
    /// sent at this rate (a receiver with its output off answers those).
    Listen {
        i: usize,
        until: u32,
        seen: u8,
        polled: u8,
    },
    /// Blind change sent at `BAUDS[i]`; next rate after the settle time.
    Blind { i: usize, until: u32 },
    /// Change to the target sent at `from`; wait, then follow.
    SwitchSent { from: u32, until: u32 },
    /// At the target: a `MON-VER` poll must be answered by `until`.
    SwitchCheck { from: u32, until: u32, polled: u8 },
    /// `MON-VER` asked; answer or not, configure after `until`.
    Version { until: u32, tries: u8 },
    /// `CFG-VALSET` sent, waiting for its ACK.
    Valset { until: u32, tries: u8 },
    /// Legacy message `k` (0 PRT, 1 MSG, 2 RATE) sent.
    Legacy { k: u8, until: u32, tries: u8 },
    /// Running; last solution at `last`.
    Run { last: u32 },
}

/// The setup state machine.
#[derive(Clone, Copy, Debug)]
pub struct Setup {
    s: S,
    started: bool,
    baud: u32,
    generation: Generation,
    rate: usize,
    rate_hz: u8,
    keys: bool,
    restarts: u16,
    /// Something to send on the next poll (the state was entered from a
    /// message, where no buffer is at hand).
    pending: bool,
}

impl Default for Setup {
    fn default() -> Self {
        Self::new()
    }
}

const fn due(now: u32, until: u32) -> bool {
    // Wrapping time: `until` is in the past when `now - until` is "small".
    now.wrapping_sub(until) < u32::MAX / 2
}

/// Fastest period this link carries: `NAV-PVT` is 100 bytes, 10 bits
/// each, with half the line left for the rest.
fn first_rate(baud: u32) -> usize {
    let per_s = baud / 10 / 2;
    RATES_MS
        .iter()
        .position(|&ms| 100 * 1000 / u32::from(ms) <= per_s)
        .unwrap_or(RATES_MS.len() - 1)
}

impl Setup {
    /// A setup that starts detecting on the first poll.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            s: S::Listen {
                i: 0,
                until: 0,
                seen: 0,
                polled: 0,
            },
            started: false,
            baud: BAUDS[0],
            generation: Generation::Unknown,
            rate: 0,
            rate_hz: 0,
            keys: false,
            restarts: 0,
            pending: false,
        }
    }

    /// Status for the ground station.
    #[must_use]
    pub const fn status(&self) -> SetupStatus {
        SetupStatus {
            phase: match self.s {
                S::Listen { .. } | S::Blind { .. } => Phase::Detecting,
                S::SwitchSent { .. } | S::SwitchCheck { .. } => Phase::Switching,
                S::Version { .. } | S::Valset { .. } | S::Legacy { .. } => Phase::Configuring,
                S::Run { .. } => Phase::Running,
            },
            baud: self.baud,
            generation: self.generation,
            rate_hz: self.rate_hz,
            keys: self.keys,
            restarts: self.restarts,
        }
    }

    fn rate_ms(&self) -> u16 {
        RATES_MS.get(self.rate).copied().unwrap_or(1000)
    }

    fn configure(&mut self, now: u32) {
        self.rate = first_rate(self.baud);
        self.s = if self.generation == Generation::Unknown {
            S::Version {
                until: now,
                tries: 0,
            }
        } else {
            self.start_config(now)
        };
        self.pending = true;
    }

    fn start_config(&self, now: u32) -> S {
        if self.generation == Generation::M8 {
            S::Legacy {
                k: 0,
                until: now,
                tries: 0,
            }
        } else {
            S::Valset {
                until: now,
                tries: 0,
            }
        }
    }

    fn running(&mut self, now: u32, keys: bool) {
        self.keys = keys;
        #[allow(clippy::cast_possible_truncation, reason = "10, 5 or 1")]
        let hz = (1000 / u32::from(self.rate_ms())) as u8;
        self.rate_hz = hz;
        self.s = S::Run { last: now };
    }

    /// A refused or unanswered rate: the next slower one, or run anyway
    /// when none is left (the receiver keeps whatever it does).
    fn slower(&mut self, now: u32, keys: bool) -> bool {
        if self.rate + 1 < RATES_MS.len() {
            self.rate += 1;
            true
        } else {
            self.running(now, keys);
            self.rate_hz = 0;
            false
        }
    }

    /// Acts on a decoded message.
    pub fn on_message(&mut self, m: &Message, now: u32) {
        match (self.s, m) {
            (S::Run { .. }, Message::Fix(_)) => self.s = S::Run { last: now },
            (_, Message::Version(g)) if *g != Generation::Unknown => self.generation = *g,
            _ => {}
        }
        match self.s {
            S::Listen {
                i,
                until,
                seen,
                polled,
            } => {
                let seen = seen.saturating_add(1);
                if seen >= PROOF {
                    if self.baud == TARGET_BAUD {
                        self.configure(now);
                    } else {
                        self.s = S::SwitchSent {
                            from: self.baud,
                            until: now,
                        };
                        self.pending = true;
                    }
                } else {
                    self.s = S::Listen {
                        i,
                        until,
                        seen,
                        polled,
                    };
                }
            }
            S::SwitchCheck { .. } => self.configure(now),
            S::Version { .. } if matches!(m, Message::Version(_)) => {
                self.s = self.start_config(now);
                self.pending = true;
            }
            S::Valset { .. } => match m {
                Message::Ack {
                    class: CLASS_CFG,
                    id: ID_CFG_VALSET,
                } => self.running(now, true),
                Message::Nak {
                    class: CLASS_CFG,
                    id: ID_CFG_VALSET,
                } => {
                    if self.generation.has_keys() {
                        // A known key receiver refused it: the rate.
                        if self.slower(now, true) {
                            self.s = S::Valset {
                                until: now,
                                tries: 0,
                            };
                            self.pending = true;
                        }
                    } else {
                        self.s = S::Legacy {
                            k: 0,
                            until: now,
                            tries: 0,
                        };
                        self.pending = true;
                    }
                }
                _ => {}
            },
            S::Legacy { k, .. } => {
                let id = [ID_CFG_PRT, ID_CFG_MSG, ID_CFG_RATE][usize::from(k.min(2))];
                match m {
                    Message::Ack {
                        class: CLASS_CFG,
                        id: a,
                    } if *a == id => {
                        if k >= 2 {
                            self.running(now, false);
                        } else {
                            self.s = S::Legacy {
                                k: k + 1,
                                until: now,
                                tries: 0,
                            };
                            self.pending = true;
                        }
                    }
                    Message::Nak {
                        class: CLASS_CFG,
                        id: a,
                    } if *a == id => {
                        if k == 2 {
                            if self.slower(now, false) {
                                self.s = S::Legacy {
                                    k: 2,
                                    until: now,
                                    tries: 0,
                                };
                                self.pending = true;
                            }
                        } else {
                            // The port or message setting is refused:
                            // carry on, the receiver may still deliver.
                            self.s = S::Legacy {
                                k: k + 1,
                                until: now,
                                tries: 0,
                            };
                            self.pending = true;
                        }
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }

    /// Advances the setup. `tx_idle`: everything sent earlier has left the
    /// UART (the setup waits for it before timing anything). Bytes to send
    /// go into `out` (128 bytes are enough).
    pub fn poll(&mut self, now: u32, tx_idle: bool, out: &mut [u8]) -> Step {
        let mut step = Step::default();
        if !tx_idle {
            return step;
        }
        if !self.started {
            self.started = true;
            return self.listen(0, now, out);
        }
        let pending = core::mem::replace(&mut self.pending, false);
        match self.s {
            S::Listen { i, until, .. } if due(now, until) => {
                if i + 1 < BAUDS.len() {
                    return self.listen(i + 1, now, out);
                } else {
                    // Nothing heard anywhere: the change, blind, at each rate.
                    self.baud = BAUDS[0];
                    self.s = S::Blind { i: 0, until: now };
                    step.baud = Some(self.baud);
                }
            }
            S::Blind { i, until } if due(now, until) => {
                if i < BAUDS.len() {
                    step.baud = Some(BAUDS[i]);
                    self.baud = BAUDS[i];
                    step.send = baud_change(out);
                    self.s = S::Blind {
                        i: i + 1,
                        until: self.after(now, step.send, SETTLE_MS),
                    };
                } else {
                    self.restarts = self.restarts.saturating_add(1);
                    self.started = false;
                }
            }
            S::SwitchSent { from, until } => {
                if pending {
                    step.send = baud_change(out);
                    self.s = S::SwitchSent {
                        from,
                        until: self.after(now, step.send, SETTLE_MS),
                    };
                } else if due(now, until) {
                    self.baud = TARGET_BAUD;
                    step.baud = Some(TARGET_BAUD);
                    self.s = S::SwitchCheck {
                        from,
                        until: now,
                        polled: 0,
                    };
                }
            }
            S::SwitchCheck {
                from,
                until,
                polled,
            } if due(now, until) => {
                if polled < 3 {
                    step.send = write_mon_ver_poll(out);
                    self.s = S::SwitchCheck {
                        from,
                        until: self.after(now, step.send, ACK_MS),
                        polled: polled + 1,
                    };
                } else {
                    // Not moved: use it where it was found.
                    self.baud = from;
                    step.baud = Some(from);
                    self.configure(now);
                }
            }
            S::Version { until, tries } if pending || due(now, until) => {
                if tries < TRIES {
                    step.send = write_mon_ver_poll(out);
                    self.s = S::Version {
                        until: self.after(now, step.send, ACK_MS),
                        tries: tries + 1,
                    };
                } else {
                    self.s = self.start_config(now);
                    return self.poll_config(now, true, out, step);
                }
            }
            S::Valset { .. } | S::Legacy { .. } => {
                return self.poll_config(now, pending, out, step);
            }
            S::Run { last } if due(now, last.wrapping_add(SILENT_MS)) => {
                self.restarts = self.restarts.saturating_add(1);
                self.rate_hz = 0;
                self.keys = false;
                self.started = false;
            }
            S::Listen {
                i,
                until,
                seen,
                polled: 1,
            } if due(now, until.wrapping_sub(DWELL_MS / 2)) => {
                step.send = write_mon_ver_poll(out);
                self.s = S::Listen {
                    i,
                    until,
                    seen,
                    polled: 2,
                };
            }
            _ => {}
        }
        step
    }

    /// Starts listening at `BAUDS[i]`, with a `MON-VER` poll at once.
    fn listen(&mut self, i: usize, now: u32, out: &mut [u8]) -> Step {
        self.baud = BAUDS.get(i).copied().unwrap_or(TARGET_BAUD);
        self.s = S::Listen {
            i,
            until: now.wrapping_add(DWELL_MS),
            seen: 0,
            polled: 1,
        };
        Step {
            baud: Some(self.baud),
            send: write_mon_ver_poll(out),
        }
    }

    /// `ms` after the `bytes` just queued have left the UART.
    fn after(&self, now: u32, bytes: usize, ms: u32) -> u32 {
        let bytes = u32::try_from(bytes).unwrap_or(u32::MAX);
        let tx_ms = bytes.saturating_mul(10_000) / self.baud.max(1) + 1;
        now.wrapping_add(tx_ms).wrapping_add(ms)
    }

    fn poll_config(&mut self, now: u32, pending: bool, out: &mut [u8], mut step: Step) -> Step {
        match self.s {
            S::Valset { until, tries } if pending || due(now, until) => {
                if tries < TRIES {
                    step.send = write_valset(self.rate_ms(), out);
                    self.s = S::Valset {
                        until: self.after(now, step.send, ACK_MS),
                        tries: tries + 1,
                    };
                } else if self.generation.has_keys() {
                    // Silent on a key receiver: slower, else run as it is.
                    if self.slower(now, true) {
                        self.s = S::Valset {
                            until: now,
                            tries: 0,
                        };
                        self.pending = true;
                    }
                } else {
                    self.s = S::Legacy {
                        k: 0,
                        until: now,
                        tries: 0,
                    };
                    self.pending = true;
                }
            }
            S::Legacy { k, until, tries } if pending || due(now, until) => {
                if tries < TRIES {
                    step.send = match k {
                        0 => write_cfg_prt(self.baud, out),
                        1 => write_cfg_msg(out),
                        _ => write_cfg_rate(self.rate_ms(), out),
                    };
                    self.s = S::Legacy {
                        k,
                        until: self.after(now, step.send, ACK_MS),
                        tries: tries + 1,
                    };
                } else if k < 2 {
                    self.s = S::Legacy {
                        k: k + 1,
                        until: now,
                        tries: 0,
                    };
                    self.pending = true;
                } else if self.slower(now, false) {
                    self.s = S::Legacy {
                        k: 2,
                        until: now,
                        tries: 0,
                    };
                    self.pending = true;
                }
            }
            _ => {}
        }
        step
    }
}

/// The change to [`TARGET_BAUD`] in the three forms; each receiver acts
/// on the one it knows. Fits 128 bytes.
fn baud_change(out: &mut [u8]) -> usize {
    let a = write_pubx41(TARGET_BAUD, out);
    let b = out
        .get_mut(a..)
        .map_or(0, |o| write_cfg_prt(TARGET_BAUD, o));
    let c = out
        .get_mut(a + b..)
        .map_or(0, |o| write_valset_baud(TARGET_BAUD, o));
    a + b + c
}
