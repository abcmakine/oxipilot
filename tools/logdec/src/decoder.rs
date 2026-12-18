// SPDX-License-Identifier: BSD-3-Clause
//! Decoding a log: frames, gaps between them, and the decoded series.

use core_types::{
    BaroSample, GnssFix, ImuSample, MagSample, Outputs, ParamValue, RcInput, Timestamp,
};
use oxi_log::{
    Frames, HeaderReader, LogHeader, LoggedStep, decode_block, decode_note, decode_outputs, kind,
};

/// Magic of a storage unit head (`oxi_log::store::UNIT_MAGIC`).
const UNIT_MAGIC: [u8; 4] = oxi_log::store::UNIT_MAGIC;
/// Bytes of a unit head.
const UNIT_HEAD: usize = oxi_log::store::UNIT_HEAD as usize;

/// One row of the event table: an event, command, parameter change, note
/// or platform flag change, in log order.
#[derive(Clone, PartialEq, Debug)]
pub struct EventRow {
    /// When, µs (the record's own time; a note takes the last step's time).
    pub t: Timestamp,
    /// `event`, `command`, `param`, `note`, `held` or `overloaded`.
    pub kind: &'static str,
    /// Human-readable detail.
    pub detail: String,
}

/// Frame and byte counts.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Counts {
    /// `HEADER` frames.
    pub headers: u64,
    /// `PARAMS` frames: the header's parameter table (schema 33).
    pub param_frames: u64,
    /// `STEP` frames.
    pub step_frames: u64,
    /// `BLOCK` frames.
    pub blocks: u64,
    /// `OUTPUTS` frames.
    pub outputs: u64,
    /// `NOTE` frames.
    pub notes: u64,
    /// Frames of an unknown kind (a newer schema).
    pub unknown: u64,
    /// Frames whose CRC held but whose payload did not decode.
    pub undecodable: u64,
    /// Frames not read because no header of this build's schema stands
    /// before them (another schema's log, or a log without its header).
    pub refused_frames: u64,
    /// Steps (from `STEP` and `BLOCK` frames).
    pub steps: u64,
    /// Bytes of erased flash (`0xFF`) between frames.
    pub erased_bytes: u64,
    /// Storage unit heads between frames (raw dumps).
    pub unit_heads: u64,
    /// Other bytes that belong to no valid frame.
    pub corrupt_bytes: u64,
    /// Frames lost before storage (`NOTE` dropped counts, summed).
    pub dropped_frames: u64,
    /// Input frames not written after inputs went off (largest `NOTE`).
    pub inputs_off: u64,
}

/// A decoded log.
#[derive(Clone, Debug, Default)]
pub struct Decoded {
    /// Every header in the file (more than one: a dump of several flights).
    pub headers: Vec<LogHeader>,
    /// A header that was found but did not decode (another schema).
    pub bad_header: bool,
    /// The schema version each header in the file names, in file order
    /// (the log's own, whether this build reads it or not).
    pub schemas: Vec<u16>,
    /// IMU samples with the time of the step that carried them.
    pub imu: Vec<(Timestamp, ImuSample)>,
    /// Barometer samples.
    pub baro: Vec<BaroSample>,
    /// Battery monitor samples (schema 16).
    pub battery: Vec<core_types::BatterySample>,
    /// ESC motor speed replies (schema 20, bidirectional DShot).
    pub esc_rpm: Vec<core_types::EscRpmSample>,
    /// Magnetometer samples.
    pub mag: Vec<MagSample>,
    /// GNSS fixes.
    pub gnss: Vec<GnssFix>,
    /// RC frames.
    pub rc: Vec<RcInput>,
    /// Logged outputs.
    pub outputs: Vec<Outputs>,
    /// Neural-network results with the time of the step that took them
    /// (schema 32, ADR-0054).
    pub nn_results: Vec<(Timestamp, core_types::nn::NnResult)>,
    /// Events, commands, parameter changes, notes.
    pub events: Vec<EventRow>,
    /// Parameter changes in log order: time, name, new value.
    pub param_changes: Vec<(Timestamp, String, ParamValue)>,
    /// First step time.
    pub first_step: Option<Timestamp>,
    /// Last step time.
    pub last_step: Option<Timestamp>,
    /// Counts.
    pub counts: Counts,
}

impl Decoded {
    /// Whether part of the file was refused, not read: a header this build
    /// does not decode, or records with no accepted header before them.
    #[must_use]
    pub const fn refused(&self) -> bool {
        self.bad_header || self.counts.refused_frames > 0
    }

    /// Why ([`refused`](Self::refused)), for the user.
    #[must_use]
    pub fn refusal(&self) -> Option<String> {
        if !self.refused() {
            return None;
        }
        let ours = oxi_log::SCHEMA_VERSION;
        let n = self.counts.refused_frames;
        Some(
            match self.schemas.iter().find(|&&v| !oxi_log::reads_schema(v)) {
                Some(v) => format!(
                    "the log is schema {v}, which this build (schema {ours}) does not read: {n} records refused, not misread (read it with the build that wrote it)"
                ),
                None if self.bad_header => {
                    format!(
                        "a header of schema {ours} does not decode: {n} records after it refused"
                    )
                }
                None => format!(
                    "{n} records stand before any header, so their schema is not known: refused"
                ),
            },
        )
    }

    /// `LOG_MODE` of the first header (`None`: no header).
    #[must_use]
    pub fn log_mode(&self) -> Option<i32> {
        Some(self.headers.first()?.params.system.log_mode)
    }

    /// The time origin for `t_s` columns: the first step, else the first
    /// output, else zero.
    #[must_use]
    pub fn t0(&self) -> Timestamp {
        self.first_step
            .or_else(|| self.outputs.first().map(|o| o.state.t))
            .unwrap_or(Timestamp::ZERO)
    }
}

/// What `LOG_MODE` means.
#[must_use]
pub const fn log_mode_name(v: i32) -> &'static str {
    match v {
        0 => "off",
        1 => "normal (IMU 250 Hz, outputs 25 Hz; not replayable)",
        2 => "replay (every input of every step)",
        _ => "unknown",
    }
}

/// Classifies the bytes between two frames by the rule of
/// `oxi_log::Frames`: a run of `0xFF` is erased flash only where it starts
/// at a frame's end or a unit head; after a corrupt byte the rest of the
/// gap is corrupt, erased-looking bytes included.
fn classify_gap(gap: &[u8], c: &mut Counts) {
    let mut i = 0;
    let mut corrupt = false;
    while i < gap.len() {
        if gap[i..].starts_with(&UNIT_MAGIC) && gap.len() - i >= UNIT_HEAD {
            c.unit_heads += 1;
            i += UNIT_HEAD;
            corrupt = false;
        } else if gap[i] == 0xFF && !corrupt {
            c.erased_bytes += 1;
            i += 1;
        } else {
            c.corrupt_bytes += 1;
            corrupt = true;
            i += 1;
        }
    }
}

/// Decodes a whole log file. Never fails: what cannot be read is counted.
#[must_use]
pub fn decode(bytes: &[u8]) -> Decoded {
    let mut d = Decoded::default();
    let base = bytes.as_ptr() as usize;
    let mut prev_end = 0usize;
    let mut held = false;
    let mut overloaded = false;
    let mut last_events: Vec<(Timestamp, String)> = Vec::new();
    // Records are read only under a header this build decodes.
    let mut accepted = false;
    // A header whose `PARAMS` frames are being read (schema 33).
    let mut reader = HeaderReader::new();
    for f in Frames::new(bytes) {
        let start = (f.payload.as_ptr() as usize - base).saturating_sub(5);
        if let Some(gap) = bytes.get(prev_end..start) {
            classify_gap(gap, &mut d.counts);
        }
        prev_end = start + f.payload.len() + oxi_log::FRAME_OVERHEAD;
        if reader.waiting() && f.kind != kind::HEADER && f.kind != kind::PARAMS {
            // The header's table stopped short: no header.
            reader = HeaderReader::new();
            d.bad_header = true;
        }
        if f.kind != kind::HEADER && f.kind != kind::PARAMS && !accepted {
            // No header of this schema stands before the record: what
            // schema wrote it is not known, so it is not read.
            d.counts.refused_frames += 1;
            continue;
        }
        match f.kind {
            kind::HEADER => {
                d.counts.headers += 1;
                if let Some(v) = LogHeader::schema_of(f.payload) {
                    d.schemas.push(v);
                }
                accepted = false;
                match reader.header(f.payload) {
                    Ok(Some((h, _))) => {
                        d.headers.push(h);
                        accepted = true;
                    }
                    Ok(None) => {}
                    Err(_) => d.bad_header = true,
                }
            }
            kind::PARAMS => {
                d.counts.param_frames += 1;
                if reader.waiting() {
                    match reader.params(f.payload) {
                        Ok(Some((h, _))) => {
                            d.headers.push(h);
                            accepted = true;
                        }
                        Ok(None) => {}
                        Err(_) => d.bad_header = true,
                    }
                } else {
                    // A part of a table with no header waiting for it.
                    d.counts.refused_frames += 1;
                }
            }
            kind::STEP => {
                d.counts.step_frames += 1;
                match LoggedStep::decode(f.payload) {
                    Ok(s) => add_step(&mut d, &s, &mut held, &mut overloaded),
                    Err(_) => d.counts.undecodable += 1,
                }
            }
            kind::BLOCK => {
                d.counts.blocks += 1;
                match decode_block(f.payload) {
                    Ok(steps) => {
                        for s in &steps {
                            add_step(&mut d, s, &mut held, &mut overloaded);
                        }
                    }
                    Err(_) => d.counts.undecodable += 1,
                }
            }
            kind::OUTPUTS => {
                d.counts.outputs += 1;
                match decode_outputs(f.payload) {
                    Ok(o) => {
                        // The firmware writes the outputs of a step that
                        // raised an event at once, and the same step again
                        // when it is also the 25 Hz sample: its events
                        // count once.
                        let these: Vec<(Timestamp, String)> = o
                            .events
                            .iter()
                            .map(|(t, e)| (t, format!("{e:?}")))
                            .collect();
                        if these.is_empty() || these != last_events {
                            for (t, detail) in &these {
                                d.events.push(EventRow {
                                    t: *t,
                                    kind: "event",
                                    detail: detail.clone(),
                                });
                            }
                        }
                        last_events = these;
                        d.outputs.push(o);
                    }
                    Err(_) => d.counts.undecodable += 1,
                }
            }
            kind::NOTE => {
                d.counts.notes += 1;
                match decode_note(f.payload) {
                    Ok((reason, count)) => {
                        let detail = match reason {
                            1 => {
                                d.counts.inputs_off = d.counts.inputs_off.max(u64::from(count));
                                format!("inputs off ({count} input frames not written so far)")
                            }
                            2 => {
                                d.counts.dropped_frames += u64::from(count);
                                format!("{count} frames dropped before storage")
                            }
                            r => format!("unknown reason {r}, count {count}"),
                        };
                        let t = d
                            .last_step
                            .max(d.outputs.last().map(|o| o.state.t))
                            .unwrap_or(Timestamp::ZERO);
                        d.events.push(EventRow {
                            t,
                            kind: "note",
                            detail,
                        });
                    }
                    Err(_) => d.counts.undecodable += 1,
                }
            }
            _ => d.counts.unknown += 1,
        }
    }
    if let Some(gap) = bytes.get(prev_end..) {
        classify_gap(gap, &mut d.counts);
    }
    d
}

fn add_step(d: &mut Decoded, s: &LoggedStep, held: &mut bool, overloaded: &mut bool) {
    d.counts.steps += 1;
    if d.first_step.is_none() {
        d.first_step = Some(s.t);
    }
    d.last_step = Some(s.t);
    d.imu.extend(s.imu.iter().map(|i| (s.t, *i)));
    d.baro.extend_from_slice(&s.baro);
    d.battery.extend_from_slice(&s.battery);
    d.esc_rpm.extend_from_slice(&s.esc_rpm);
    d.nn_results.extend(s.nn_result.map(|r| (s.t, r)));
    d.mag.extend_from_slice(&s.mag);
    d.gnss.extend_from_slice(&s.gnss);
    d.rc.extend(s.rc);
    for c in &s.commands {
        d.events.push(EventRow {
            t: c.t,
            kind: "command",
            detail: format!("{:?} from {:?}", c.command, c.source),
        });
    }
    for p in &s.params {
        d.param_changes
            .push((p.t, p.id.as_str().unwrap_or("?").to_owned(), p.value));
        d.events.push(EventRow {
            t: p.t,
            kind: "param",
            detail: format!("{} = {:?}", p.id.as_str().unwrap_or("?"), p.value),
        });
    }
    if let Some(m) = &s.mission {
        d.events.push(EventRow {
            t: s.t,
            kind: "mission",
            detail: format!("{} items uploaded", m.len()),
        });
    }
    for (flag, now, name) in [
        (&mut *held, s.motor_outputs_held, "held"),
        (&mut *overloaded, s.system_overloaded, "overloaded"),
    ] {
        if *flag != now {
            *flag = now;
            d.events.push(EventRow {
                t: s.t,
                kind: name,
                detail: if now { "on" } else { "off" }.into(),
            });
        }
    }
}
