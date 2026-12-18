// SPDX-License-Identifier: BSD-3-Clause
//! Timer channel and DMA stream assignment: the constraint search, the
//! output timer groups and the bidirectional DShot capture.

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::Pin;
use crate::board::BoardDef;
use crate::mcu::McuDef;

use super::{Level, Report, Severity, bus_kind};

/// The resource held per option in the search.
#[derive(Clone, PartialEq, Eq)]
enum Res {
    /// Can have a single owner (timer channel, DMA stream).
    Exclusive(String),
    /// Can be shared, but only with the same value (timer -> protocol: all
    /// channels of a timer run at the same frequency).
    Shared(String, String),
}

pub(super) struct Choice {
    label: String,
    res: Vec<Res>,
}

pub(super) struct Request {
    pub(super) name: String,
    pub(super) options: Vec<Choice>,
}

/// Whether an AF name of the form `tim8_ch1` is a timer channel (not the complementary `_ch1n`).
pub(super) fn timer_of(af: &str) -> Option<&str> {
    let (tim, ch) = af.split_once('_')?;
    // An EPWM module (ADR-0059, the K3 family): one period for both of its
    // outputs, as a timer has one for its channels.
    if let Some(n) = tim.strip_prefix("epwm") {
        let ok = !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) && (ch == "a" || ch == "b");
        return ok.then_some(tim);
    }
    let ok = tim.len() > 3
        && tim.starts_with("tim")
        && tim[3..].bytes().all(|b| b.is_ascii_digit())
        && ch.len() > 2
        && ch.starts_with("ch")
        && ch[2..].bytes().all(|b| b.is_ascii_digit());
    ok.then_some(tim)
}

pub(super) fn build_requests(board: &BoardDef, mcu: &McuDef, r: &mut Report) -> Vec<Request> {
    let mut reqs = Vec::new();

    // A table that lists no DMA request at all moves its SPI transfers and
    // output frames without DMA (the K3 family's McSPI FIFO and EPWM bit
    // handler, ADR-0059): there is nothing to place.
    let no_dma = mcu.dma.is_empty();
    for name in board
        .bus
        .keys()
        .filter(|n| !no_dma && bus_kind(n) == Some("spi"))
    {
        for dir in ["rx", "tx"] {
            let req = format!("{name}_{dir}");
            let Some(d) = mcu.dma.get(&req) else {
                r.resource(format!(
                    "bus.{name}: DMA request {req} is not in the {} table",
                    mcu.mcu.name
                ));
                continue;
            };
            reqs.push(Request {
                name: req,
                options: mcu
                    .dma_choices(d)
                    .iter()
                    .map(|s| Choice {
                        label: s.label(),
                        res: std::vec![Res::Exclusive(s.stream_key())],
                    })
                    .collect(),
            });
        }
    }

    // With a request multiplexer nothing is fixed in the platform code: a
    // UART's receive stream comes from the pool too, so the solver
    // reserves it (schema S1). On fixed-slot tables (F4) the platform keeps
    // its own map until it moves into the table (ADR-0033 BC7b notes).
    if mcu.dma_mux.is_some() {
        for name in board
            .uart
            .iter()
            .filter(|(_, u)| u.rx.is_some())
            .map(|(n, _)| n)
        {
            let req = format!("{name}_rx");
            let Some(d) = mcu.dma.get(&req) else {
                r.resource(format!(
                    "uart.{name}: DMA request {req} is not in the {} table",
                    mcu.mcu.name
                ));
                continue;
            };
            reqs.push(Request {
                name: req,
                options: mcu
                    .dma_choices(d)
                    .iter()
                    .map(|s| Choice {
                        label: s.label(),
                        res: std::vec![Res::Exclusive(s.stream_key())],
                    })
                    .collect(),
            });
        }
    }

    for (name, o) in &board.out {
        // A timer is shared only by outputs with the same protocol and, for
        // timer PWM, the same frequency (one period register per timer).
        let proto = match o.pwm_hz {
            Some(hz) => format!("{:?} at {hz} Hz", o.protocol).to_lowercase(),
            None => format!("{:?}", o.protocol).to_lowercase(),
        };
        for (i, text) in o.pins.iter().enumerate() {
            let place = format!("out.{name}[{i}]");
            let Some(caps) = mcu.pin.get(text) else {
                continue; // The schema error was already written.
            };
            let mut options = Vec::new();
            let mut missing_dma = Vec::new();
            let timers: Vec<(&str, &str)> = caps
                .af
                .keys()
                .filter_map(|af| timer_of(af).map(|t| (af.as_str(), t)))
                .collect();
            for &(ch, tim) in &timers {
                let base = std::vec![
                    Res::Exclusive(ch.to_string()),
                    Res::Shared(tim.to_string(), proto.clone()),
                ];
                if !o.protocol.needs_dma() || no_dma {
                    options.push(Choice {
                        label: ch.to_string(),
                        res: base,
                    });
                    continue;
                }
                match mcu.dma.get(ch) {
                    None => missing_dma.push(ch),
                    Some(d) => {
                        for s in mcu.dma_choices(d) {
                            let mut res = base.clone();
                            res.push(Res::Exclusive(s.stream_key()));
                            options.push(Choice {
                                label: format!("{ch} + {}", s.label()),
                                res,
                            });
                        }
                    }
                }
            }
            if timers.is_empty() {
                r.resource(format!(
                    "{place} = {text}: the pin maps to no timer channel"
                ));
            } else if options.is_empty() {
                r.resource(format!(
                    "{place} = {text}: {proto} needs DMA, but the DMA request of the timer channels on the pin ({}) is not in the table",
                    missing_dma.join(", ")
                ));
            } else {
                reqs.push(Request {
                    name: format!("{place} {text}"),
                    options,
                });
            }
        }
    }
    reqs
}

fn compatible(held: &[(Res, usize)], res: &[Res]) -> bool {
    res.iter().all(|x| {
        held.iter().all(|(h, _)| match (h, x) {
            (Res::Exclusive(a), Res::Exclusive(b)) => a != b,
            (Res::Shared(a, va), Res::Shared(b, vb)) => a != b || va == vb,
            _ => true,
        })
    })
}

/// A conflict-free choice for the first `reqs.len()` requests; the option indices if one is found.
fn solve(reqs: &[Request]) -> Option<Vec<usize>> {
    fn go(reqs: &[Request], k: usize, held: &mut Vec<(Res, usize)>, pick: &mut Vec<usize>) -> bool {
        let Some(req) = reqs.get(k) else { return true };
        for (i, c) in req.options.iter().enumerate() {
            if !compatible(held, &c.res) {
                continue;
            }
            let mark = held.len();
            held.extend(c.res.iter().cloned().map(|x| (x, k)));
            pick.push(i);
            if go(reqs, k + 1, held, pick) {
                return true;
            }
            pick.pop();
            held.truncate(mark);
        }
        false
    }
    let mut pick = Vec::new();
    go(reqs, 0, &mut Vec::new(), &mut pick).then_some(pick)
}

pub(super) fn solve_and_report(reqs: &[Request], r: &mut Report) {
    if let Some(pick) = solve(reqs) {
        r.assignment = reqs
            .iter()
            .zip(&pick)
            .map(|(q, &i)| (q.name.clone(), q.options[i].label.clone()))
            .collect();
        return;
    }
    // Diagnosis: find the shortest unsolvable prefix; for each option of the
    // last added request, write who holds that resource in one solution of
    // the prefix.
    let Some(k) = (1..=reqs.len()).find(|&n| solve(&reqs[..n]).is_none()) else {
        return;
    };
    let bad = &reqs[k - 1];
    let prefix = &reqs[..k - 1];
    let pick = solve(prefix).unwrap_or_default();
    let mut held: Vec<(Res, usize)> = Vec::new();
    for (j, &i) in pick.iter().enumerate() {
        held.extend(prefix[j].options[i].res.iter().cloned().map(|x| (x, j)));
    }
    let detail: Vec<String> = bad
        .options
        .iter()
        .map(|c| {
            let who: Vec<&str> = held
                .iter()
                .filter(|(h, _)| !compatible(&[(h.clone(), 0)], &c.res))
                .map(|(_, j)| prefix[*j].name.as_str())
                .collect();
            format!("{} (held by: {})", c.label, who.join(", "))
        })
        .collect();
    // ADR-0048 2.4: the outputs on one timer share its counter, so its
    // protocol and rate, across the motor and servo groups.
    let hint = if bad.name.starts_with("out.") {
        " (the outputs on one timer share one protocol and rate, in every [out.*] group)"
    } else {
        ""
    };
    r.resource(format!(
        "{}: no timer/DMA choice without a conflict{hint}; choices: {}",
        bad.name,
        detail.join("; ")
    ));
}

/// ADR-0048 2.4: one `OUT_TIMk` per output timer, k = 1..8 in order of
/// the timer's first output. A ninth timer's outputs keep the board file's
/// protocol, which is a warning, not an error.
pub(super) fn check_timer_groups(r: &mut Report) {
    let mut timers: Vec<&str> = Vec::new();
    for (name, label) in &r.assignment {
        if !name.starts_with("out.") {
            continue;
        }
        if let Some(t) = label.split_whitespace().next().and_then(timer_of)
            && !timers.contains(&t)
        {
            timers.push(t);
        }
    }
    if timers.len() > crate::MAX_TIMER_GROUPS {
        let extra = timers[crate::MAX_TIMER_GROUPS..].join(", ");
        let text = format!(
            "out: {} output timers; OUT_TIM1..{} choose the first {}, the outputs on {extra} keep the board file's protocol",
            timers.len(),
            crate::MAX_TIMER_GROUPS,
            crate::MAX_TIMER_GROUPS
        );
        r.push(Severity::Warning, Level::Resource, text);
    }
}

/// The request name of the bidirectional DShot capture of GPIO port
/// `port` (`'A'`...), as it appears in [`Report::assignment`].
#[must_use]
pub fn capture_request(port: char) -> String {
    format!("capture.port{port}")
}

/// Bidirectional DShot capture (ADR-0025): for each GPIO port that holds a
/// DShot motor pin, a timer DMA request (`timN_up` or `timN_chK`) on a
/// controller the MCU table lists in `gpio_dma`, so the stream can copy
/// that port's input register while the ESCs reply.
///
/// Solved after, and without changing, the main assignment: every request
/// of it keeps its choice, except the motor outputs' own timer channel and
/// DMA picks, which belong to a timer-driven DShot that never runs together
/// with the CPU-timed output the capture serves. A capture that cannot be
/// placed is a warning, not an error: the board then has unidirectional
/// DShot only and says so at boot.
pub(super) fn solve_capture(board: &BoardDef, mcu: &McuDef, reqs: &[Request], r: &mut Report) {
    let Some(motor) = board.out.get("motor").filter(|o| o.protocol.needs_dma()) else {
        return;
    };
    let mut ports: Vec<char> = motor
        .pins
        .iter()
        .filter_map(|p| Pin::parse(p).map(|p| p.to_string()))
        .filter_map(|p| p.chars().nth(1))
        .collect();
    ports.sort_unstable();
    ports.dedup();
    let unavailable = |r: &mut Report, why: &str| {
        r.push(
            Severity::Warning,
            Level::Resource,
            format!("out.motor: no bidirectional DShot capture ({why}); MOT_BIDIR stays off"),
        );
    };
    if mcu.mcu.gpio_dma.is_empty() {
        unavailable(r, "the MCU table names no DMA that reaches GPIO (gpio_dma)");
        return;
    }
    // The main assignment, pinned (motor outputs left out).
    let mut all: Vec<Request> = Vec::new();
    for q in reqs.iter().filter(|q| !q.name.starts_with("out.motor[")) {
        let Some((_, label)) = r.assignment.iter().find(|(n, _)| *n == q.name) else {
            continue;
        };
        if let Some(c) = q.options.iter().find(|c| c.label == *label) {
            all.push(Request {
                name: q.name.clone(),
                options: std::vec![Choice {
                    label: c.label.clone(),
                    res: c.res.clone(),
                }],
            });
        }
    }
    let pinned = all.len();
    for &port in &ports {
        let mut options = Vec::new();
        for (name, d) in &mcu.dma {
            let tim = timer_of(name).or_else(|| {
                name.strip_suffix("_up")
                    .filter(|t| t.len() > 3 && t.starts_with("tim"))
                    .filter(|t| t[3..].bytes().all(|b| b.is_ascii_digit()))
            });
            let Some(tim) = tim else { continue };
            for s in mcu
                .dma_choices(d)
                .into_iter()
                .filter(|s| mcu.mcu.gpio_dma.contains(&s.dma))
            {
                options.push(Choice {
                    label: format!("{name} + {}", s.label()),
                    res: std::vec![
                        Res::Exclusive(s.stream_key()),
                        Res::Exclusive(name.clone()),
                        Res::Shared(tim.to_string(), "bdshot capture".to_string()),
                    ],
                });
            }
        }
        all.push(Request {
            name: capture_request(port),
            options,
        });
    }
    match solve(&all) {
        Some(pick) => {
            for (q, &i) in all.iter().zip(&pick).skip(pinned) {
                r.assignment
                    .push((q.name.clone(), q.options[i].label.clone()));
            }
        }
        None => unavailable(r, "no free timer DMA request on a GPIO-capable DMA"),
    }
}
