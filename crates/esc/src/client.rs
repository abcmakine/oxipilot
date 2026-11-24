// SPDX-License-Identifier: BSD-3-Clause
//! One ESC's read-only session as a sans-I/O state machine.
//!
//! The caller owns the wire and the clock. In a loop it hands every byte
//! received to [`Client::receive`] and then calls [`Client::poll`] with
//! the current time in microseconds; `poll` answers with a frame to put
//! on the wire, "wait", or the result. Nothing here blocks or reads a
//! clock, so the same code runs on the board and against the simulated
//! bootloader in the tests.
//!
//! Sequence: connect (up to [`CONNECT_TRIES`]), set address and read the
//! settings block of the device class (up to [`READ_TRIES`]), then RUN.
//! RUN is sent at the end of **every** session that put anything on the
//! wire, answered or not, so an ESC that is in its bootloader leaves it.
//!
//! Timing: a frame's wire time is counted from the poll that returned it
//! ([`frame::BYTE_US`] a byte, plus [`TX_SLACK_US`] for the link's queue);
//! the first reply byte must come within [`FIRST_BYTE_US`] after that, and
//! each further byte within [`GAP_US`] of the one before (Betaflight allows
//! 2 ms a byte; ours is looser because bytes are polled, not timed).

use crate::frame::{self, CONNECT_REPLY, Frame, Request};
use crate::ident::{self, MAX_READ, Outcome, SettingsBlock};

/// Connect attempts before "no answer".
pub const CONNECT_TRIES: u8 = 3;
/// Set-address-and-read attempts after a good connect.
pub const READ_TRIES: u8 = 2;
/// Allowance for the link to start sending a frame, microseconds.
pub const TX_SLACK_US: u64 = 2_000;
/// The first reply byte must arrive this long after the frame is out.
pub const FIRST_BYTE_US: u64 = 20_000;
/// Longest gap between two reply bytes.
pub const GAP_US: u64 = 5_000;
/// Pause before a retry (lets a confused bootloader drop its input).
pub const RETRY_GAP_US: u64 = 20_000;

/// Largest reply: a read of [`MAX_READ`] bytes plus CRC and ACK.
const RX_MAX: usize = MAX_READ + 3;

/// What the caller should do next.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Step {
    /// Put these bytes on the wire now.
    Send(Frame),
    /// Nothing to send; poll again later.
    Wait,
    /// The session is over (RUN was sent if anything was); the result.
    Done(Outcome),
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    /// Next: send connect.
    Connect,
    /// Next: send set address.
    Address,
    /// Next: send read.
    Read,
    /// Next: send RUN.
    Run,
    /// Waiting for a reply.
    Await(Expect),
    /// Waiting until `until` before the next state (retry gap, RUN on the
    /// wire).
    Pause {
        until: u64,
        then: Next,
    },
    Done,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Next {
    Connect,
    Address,
    Done,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Expect {
    Connect,
    Address,
    Read,
}

/// One ESC's session.
pub struct Client {
    state: State,
    connect_tries: u8,
    read_tries: u8,
    /// Reply bytes so far, and how many the reply has.
    rx: [u8; RX_MAX],
    got: usize,
    want: usize,
    /// First byte due by; last byte seen at.
    first_by: u64,
    last_rx: u64,
    /// Something that was not a valid reply came back.
    garbage: bool,
    /// Anything was put on the wire (RUN is owed).
    sent: bool,
    info: Option<frame::BootInfo>,
    block: Option<SettingsBlock>,
    outcome: Option<Outcome>,
}

impl Default for Client {
    fn default() -> Self {
        Self::new()
    }
}

impl Client {
    /// A session that starts with connect at the first poll.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: State::Connect,
            connect_tries: 0,
            read_tries: 0,
            rx: [0; RX_MAX],
            got: 0,
            want: 0,
            first_by: 0,
            last_rx: 0,
            garbage: false,
            sent: false,
            info: None,
            block: None,
            outcome: None,
        }
    }

    /// A byte from the wire at `now_us`. Bytes outside a reply are noise
    /// and only mark the answer as bad if nothing valid follows.
    pub fn receive(&mut self, b: u8, now_us: u64) {
        if let State::Await(_) = self.state
            && let Some(d) = self.rx.get_mut(self.got)
        {
            *d = b;
            self.got += 1;
            self.last_rx = now_us;
        } else if self.state != State::Done {
            self.garbage = true;
        }
    }

    /// Ends the session early: RUN goes out next if anything was sent;
    /// the result is what was known, or [`Outcome::Aborted`].
    pub fn abort(&mut self) {
        if self.outcome.is_none() {
            self.outcome = Some(Outcome::Aborted);
        }
        match self.state {
            State::Done | State::Run => {}
            State::Pause {
                then: Next::Done, ..
            } => {}
            _ if self.sent => self.state = State::Run,
            _ => self.state = State::Done,
        }
    }

    /// Advances the session at `now_us`.
    pub fn poll(&mut self, now_us: u64) -> Step {
        match self.state {
            State::Connect => {
                self.connect_tries += 1;
                self.send(Request::Connect, CONNECT_REPLY, Expect::Connect, now_us)
            }
            State::Address => {
                self.read_tries += 1;
                let a = self.block.map_or(0, |b| b.address);
                self.send(Request::SetAddress(a), 1, Expect::Address, now_us)
            }
            State::Read => {
                let len = self.block.map_or(1, |b| b.read_len);
                let atmel = self.info.is_some_and(|i| {
                    ident::DeviceClass::of(i.signature) == ident::DeviceClass::Atmel
                });
                self.send(
                    Request::Read { len, atmel },
                    frame::read_reply_len(len),
                    Expect::Read,
                    now_us,
                )
            }
            State::Run => {
                let f = Request::Run.frame();
                self.state = State::Pause {
                    until: now_us.saturating_add(u64::from(f.wire_us()) + TX_SLACK_US),
                    then: Next::Done,
                };
                Step::Send(f)
            }
            State::Pause { until, then } => {
                if now_us < until {
                    return Step::Wait;
                }
                self.state = match then {
                    Next::Connect => State::Connect,
                    Next::Address => State::Address,
                    Next::Done => State::Done,
                };
                self.poll(now_us)
            }
            State::Await(e) => self.check(e, now_us),
            State::Done => Step::Done(self.outcome.unwrap_or(Outcome::NoAnswer)),
        }
    }

    fn send(&mut self, r: Request, want: usize, e: Expect, now_us: u64) -> Step {
        let f = r.frame();
        self.sent = true;
        self.got = 0;
        self.want = want.min(RX_MAX);
        self.first_by = now_us.saturating_add(u64::from(f.wire_us()) + TX_SLACK_US + FIRST_BYTE_US);
        self.state = State::Await(e);
        Step::Send(f)
    }

    fn check(&mut self, e: Expect, now_us: u64) -> Step {
        if self.got < self.want {
            let late = if self.got == 0 {
                now_us > self.first_by
            } else {
                now_us > self.last_rx.saturating_add(GAP_US)
            };
            if !late {
                return Step::Wait;
            }
            if self.got > 0 {
                self.garbage = true;
            }
            self.failed(e, now_us);
            return self.poll(now_us);
        }
        let reply = self.rx.get(..self.want).unwrap_or(&[]);
        match e {
            Expect::Connect => match frame::parse_connect(reply) {
                Ok(info) => {
                    self.info = Some(info);
                    self.block = ident::settings_block(info.signature);
                    if self.block.is_some() {
                        self.state = State::Address;
                    } else {
                        self.finish_identity(&[]);
                    }
                }
                Err(_) => {
                    self.garbage = true;
                    self.failed(e, now_us);
                }
            },
            Expect::Address => match frame::parse_ack(reply) {
                Ok(()) => self.state = State::Read,
                Err(_) => {
                    self.garbage = true;
                    self.failed(e, now_us);
                }
            },
            Expect::Read => {
                let len = self.block.map_or(1, |b| b.read_len);
                let mut copy = [0u8; MAX_READ];
                let n = match frame::parse_read(reply, len) {
                    Ok(d) => {
                        let n = d.len().min(MAX_READ);
                        copy[..n].copy_from_slice(&d[..n]);
                        Some(n)
                    }
                    Err(_) => None,
                };
                match n {
                    Some(n) => self.finish_identity(&copy[..n]),
                    None => {
                        self.garbage = true;
                        self.failed(e, now_us);
                    }
                }
            }
        }
        self.poll(now_us)
    }

    fn finish_identity(&mut self, settings: &[u8]) {
        if let Some(i) = self.info {
            self.outcome = Some(Outcome::Found(ident::decode(
                i.signature,
                i.boot_version,
                settings,
            )));
        }
        self.state = State::Run;
    }

    /// A reply was missing or bad: retry or give up (then RUN).
    fn failed(&mut self, e: Expect, now_us: u64) {
        let until = now_us.saturating_add(RETRY_GAP_US);
        match e {
            Expect::Connect if self.connect_tries < CONNECT_TRIES => {
                self.state = State::Pause {
                    until,
                    then: Next::Connect,
                };
            }
            Expect::Connect => {
                self.outcome = Some(if self.garbage {
                    Outcome::BadAnswer(None)
                } else {
                    Outcome::NoAnswer
                });
                self.state = State::Run;
            }
            Expect::Address | Expect::Read if self.read_tries < READ_TRIES => {
                self.state = State::Pause {
                    until,
                    then: Next::Address,
                };
            }
            Expect::Address | Expect::Read => {
                self.outcome = Some(Outcome::BadAnswer(self.info.map(|i| i.signature)));
                self.state = State::Run;
            }
        }
    }
}
