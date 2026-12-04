// SPDX-License-Identifier: BSD-3-Clause
//! Flight-log decoder (`.oxl`): CSV files per record kind, a summary and a
//! gyro spectrum.
//!
//! Reads every log the project writes: SITL replay logs (`sim-runner
//! --log`), board logs in `LOG_MODE` 1 (normal) and 2 (replay) as
//! downloaded over MAVLink (`logget`), and raw dumps of the log region.
//! Bytes between frames are classified: erased flash (`0xFF`, the end of a
//! storage unit), unit heads (`OXLU`, in a raw dump) or corrupt data.
//!
//! [`analysis`] judges a flight from the decoded log: step responses,
//! vibration, oscillation, motor outputs.

pub mod analysis;
pub mod spectrum;
pub mod thin;

use core_autopilot::params::Table as _;
use std::fmt::Write as _;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use core_math::QuatExt;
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

/// Seconds since `t0` (negative before it).
#[allow(
    clippy::cast_precision_loss,
    reason = "µs fit an f64 mantissa for any flight"
)]
fn secs(t: Timestamp, t0: Timestamp) -> f64 {
    (t.as_micros() as f64 - t0.as_micros() as f64) * 1e-6
}

/// A gap in a time series.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Gap {
    /// Time of the sample before the gap.
    pub at: Timestamp,
    /// Length, µs.
    pub len_us: u64,
}

/// The median sample interval of `times` (µs) and the gaps longer than
/// three intervals, longest first.
#[must_use]
pub fn gaps(times: &[Timestamp]) -> (Option<u64>, Vec<Gap>) {
    let mut dts: Vec<u64> = times
        .windows(2)
        .map(|w| w[1].as_micros().saturating_sub(w[0].as_micros()))
        .collect();
    if dts.is_empty() {
        return (None, Vec::new());
    }
    dts.sort_unstable();
    let median = dts[dts.len() / 2].max(1);
    let mut out: Vec<Gap> = times
        .windows(2)
        .filter_map(|w| {
            let dt = w[1].as_micros().saturating_sub(w[0].as_micros());
            (dt > 3 * median).then_some(Gap {
                at: w[0],
                len_us: dt,
            })
        })
        .collect();
    out.sort_by(|a, b| b.len_us.cmp(&a.len_us));
    (Some(median), out)
}

/// The `--summary` text.
#[must_use]
#[allow(clippy::too_many_lines, reason = "one linear report")]
pub fn summary(d: &Decoded) -> String {
    let mut s = String::new();
    let c = &d.counts;
    let mut seen = d.schemas.clone();
    seen.dedup();
    let log_schema = if seen.is_empty() {
        "unknown (no header)".to_owned()
    } else {
        seen.iter()
            .map(u16::to_string)
            .collect::<Vec<_>>()
            .join(", ")
    };
    let _ = writeln!(
        s,
        "schema        : log {log_schema}; this build reads {}",
        oxi_log::SCHEMA_VERSION
    );
    if let Some(why) = d.refusal() {
        let _ = writeln!(s, "refused       : {why}");
    }
    match d.headers.first() {
        Some(h) => {
            let _ = writeln!(
                s,
                "header        : {} Hz, seed {}, {:?}, reset {:?}, board outputs {}, platform fault {}",
                h.loop_rate_hz,
                h.rng_seed,
                h.vehicle.dof().domain,
                h.reset_cause,
                h.board_outputs,
                h.platform_fault
            );
            if let Some(m) = d.log_mode() {
                let _ = writeln!(s, "LOG_MODE      : {m} {}", log_mode_name(m));
            }
            let defaults = core_autopilot::params::Params::DEFAULT;
            let defs = core_autopilot::params::Params::DEFS;
            let changed: Vec<String> = (0..h.params.len())
                .filter(|&i| h.params.get(i) != defaults.get(i))
                .map(|i| format!("{} = {}", defs[i].param.name, value_text(h.params.get(i))))
                .collect();
            let _ = writeln!(
                s,
                "parameters    : {} ({} differ from the defaults)",
                h.params.len(),
                changed.len()
            );
            for p in &changed {
                let _ = writeln!(s, "  {p}");
            }
            if d.headers.len() > 1 {
                let _ = writeln!(
                    s,
                    "headers       : {} (several flights in one file)",
                    d.headers.len()
                );
            }
        }
        None if d.bad_header => {
            let _ = writeln!(
                s,
                "header        : present but not schema {} (refused, not misread)",
                oxi_log::SCHEMA_VERSION
            );
        }
        None => {
            let _ = writeln!(s, "header        : none");
        }
    }
    match (d.first_step, d.last_step) {
        (Some(a), Some(b)) => {
            let _ = writeln!(
                s,
                "duration      : {:.3} s (steps {:.3} .. {:.3} s since boot)",
                secs(b, a),
                secs(a, Timestamp::ZERO),
                secs(b, Timestamp::ZERO)
            );
        }
        _ => {
            let _ = writeln!(s, "duration      : no steps");
        }
    }
    let _ = writeln!(
        s,
        "frames        : header {} params {} step {} block {} outputs {} note {} unknown {} undecodable {} refused {}",
        c.headers,
        c.param_frames,
        c.step_frames,
        c.blocks,
        c.outputs,
        c.notes,
        c.unknown,
        c.undecodable,
        c.refused_frames
    );
    let _ = writeln!(
        s,
        "records       : steps {} imu {} baro {} battery {} esc rpm {} mag {} gnss {} rc {} outputs {} events {}",
        c.steps,
        d.imu.len(),
        d.baro.len(),
        d.battery.len(),
        d.esc_rpm.len(),
        d.mag.len(),
        d.gnss.len(),
        d.rc.len(),
        d.outputs.len(),
        d.events.len()
    );
    let _ = writeln!(
        s,
        "bytes         : erased {} unit heads {} corrupt {}",
        c.erased_bytes, c.unit_heads, c.corrupt_bytes
    );
    if c.dropped_frames > 0 || c.inputs_off > 0 {
        let _ = writeln!(
            s,
            "logger notes  : {} frames dropped before storage, {} input frames not written (inputs off)",
            c.dropped_frames, c.inputs_off
        );
    }
    let imu_t: Vec<Timestamp> = d.imu.iter().map(|(_, i)| i.t).collect();
    let out_t: Vec<Timestamp> = d.outputs.iter().map(|o| o.state.t).collect();
    for (name, times) in [("imu", imu_t), ("outputs", out_t)] {
        let (median, g) = gaps(&times);
        let Some(median) = median else { continue };
        #[allow(clippy::cast_precision_loss, reason = "a display value")]
        let rate = 1e6 / median as f64;
        let _ = writeln!(
            s,
            "{name:<14}: interval {median} us ({rate:.1} Hz), {} gaps over 3 intervals",
            g.len()
        );
        for gap in g.iter().take(5) {
            #[allow(clippy::cast_precision_loss, reason = "a display value")]
            let ms = gap.len_us as f64 / 1000.0;
            let _ = writeln!(s, "  {:.3} ms at {:.3} s", ms, secs(gap.at, d.t0()));
        }
    }
    s
}

fn value_text(v: Option<ParamValue>) -> String {
    match v {
        Some(ParamValue::I32(i)) => i.to_string(),
        Some(ParamValue::F32(f)) => f.to_string(),
        Some(ParamValue::Bool(b)) => b.to_string(),
        None => "?".into(),
    }
}

fn open(
    dir: &Path,
    name: &str,
    files: &mut Vec<PathBuf>,
) -> io::Result<io::BufWriter<std::fs::File>> {
    let p = dir.join(name);
    let f = std::fs::File::create(&p)?;
    files.push(p);
    Ok(io::BufWriter::new(f))
}

fn opt<T: ToString>(v: Option<T>) -> String {
    v.map(|x| x.to_string()).unwrap_or_default()
}

/// Writes one CSV file per record kind into `dir` (created if missing):
/// `imu.csv`, `baro.csv`, `battery.csv`, `esc_rpm.csv`, `mag.csv`, `gnss.csv`, `rc.csv`,
/// `outputs.csv` (a kind with no records is left out) and always `events.csv`. Every
/// file starts with `t_us` (as logged) and `t_s` (seconds since the first
/// step). Returns the files written.
///
/// # Errors
/// File system errors.
#[allow(clippy::too_many_lines, reason = "one writer per file, in a row")]
pub fn write_csv(d: &Decoded, dir: &Path) -> io::Result<Vec<PathBuf>> {
    std::fs::create_dir_all(dir)?;
    let t0 = d.t0();
    let mut files = Vec::new();
    if !d.imu.is_empty() {
        let mut w = open(dir, "imu.csv", &mut files)?;
        writeln!(
            w,
            "t_us,t_s,step_t_us,id,gyro_x_rps,gyro_y_rps,gyro_z_rps,accel_x_mps2,accel_y_mps2,accel_z_mps2,temp_c,gyro_clipped,accel_clipped"
        )?;
        for (st, i) in &d.imu {
            writeln!(
                w,
                "{},{:.6},{},{},{},{},{},{},{},{},{},{},{}",
                i.t.as_micros(),
                secs(i.t, t0),
                st.as_micros(),
                i.id.0,
                i.gyro_rps.x,
                i.gyro_rps.y,
                i.gyro_rps.z,
                i.accel_mps2.x,
                i.accel_mps2.y,
                i.accel_mps2.z,
                i.temp_c,
                u8::from(i.gyro_clipped),
                u8::from(i.accel_clipped)
            )?;
        }
        w.flush()?;
    }
    if !d.baro.is_empty() {
        let mut w = open(dir, "baro.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,pressure_pa,temp_c")?;
        for b in &d.baro {
            writeln!(
                w,
                "{},{:.6},{},{},{}",
                b.t.as_micros(),
                secs(b.t, t0),
                b.id.0,
                b.pressure_pa,
                b.temp_c
            )?;
        }
        w.flush()?;
    }
    if !d.battery.is_empty() {
        let mut w = open(dir, "battery.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,voltage_v,current_a")?;
        for b in &d.battery {
            writeln!(
                w,
                "{},{:.6},{},{},{}",
                b.t.as_micros(),
                secs(b.t, t0),
                b.id.0,
                b.voltage_v,
                b.current_a.map(|a| a.to_string()).unwrap_or_default()
            )?;
        }
        w.flush()?;
    }
    if !d.esc_rpm.is_empty() {
        // Electrical rpm as the ESC reported it and motor rpm with the
        // header's MOT_POLES; empty: no valid reply from that output.
        let poles = d.headers.first().map_or(14, |h| {
            u8::try_from(h.params.outputs.mot_poles).unwrap_or(14)
        });
        let mut w = open(dir, "esc_rpm.csv", &mut files)?;
        write!(w, "t_us,t_s,outputs")?;
        for k in 1..=core_types::MAX_ESC_OUTPUTS {
            write!(w, ",erpm_{k}")?;
        }
        for k in 1..=core_types::MAX_ESC_OUTPUTS {
            write!(w, ",rpm_{k}")?;
        }
        writeln!(w)?;
        for e in &d.esc_rpm {
            write!(w, "{},{:.6},{}", e.t.as_micros(), secs(e.t, t0), e.n)?;
            for k in 0..core_types::MAX_ESC_OUTPUTS {
                write!(w, ",{}", opt(e.erpm(k)))?;
            }
            for k in 0..core_types::MAX_ESC_OUTPUTS {
                write!(
                    w,
                    ",{}",
                    opt(e.erpm(k).map(|r| core_types::mechanical_rpm(r, poles)))
                )?;
            }
            writeln!(w)?;
        }
        w.flush()?;
    }
    if !d.mag.is_empty() {
        let mut w = open(dir, "mag.csv", &mut files)?;
        writeln!(w, "t_us,t_s,id,field_x_gauss,field_y_gauss,field_z_gauss")?;
        for m in &d.mag {
            writeln!(
                w,
                "{},{:.6},{},{},{},{}",
                m.t.as_micros(),
                secs(m.t, t0),
                m.id.0,
                m.field_gauss.x,
                m.field_gauss.y,
                m.field_gauss.z
            )?;
        }
        w.flush()?;
    }
    if !d.gnss.is_empty() {
        let mut w = open(dir, "gnss.csv", &mut files)?;
        writeln!(
            w,
            "t_us,t_s,id,fix,lat_1e7,lon_1e7,alt_mm,vel_n_mps,vel_e_mps,vel_d_mps,h_acc_m,v_acc_m,satellites"
        )?;
        for g in &d.gnss {
            writeln!(
                w,
                "{},{:.6},{},{:?},{},{},{},{},{},{},{},{},{}",
                g.t.as_micros(),
                secs(g.t, t0),
                g.id.0,
                g.fix_type,
                g.lat_1e7,
                g.lon_1e7,
                g.alt_mm,
                g.vel_ned_mps.x,
                g.vel_ned_mps.y,
                g.vel_ned_mps.z,
                g.h_acc_m,
                g.v_acc_m,
                g.satellites
            )?;
        }
        w.flush()?;
    }
    if !d.rc.is_empty() {
        let mut w = open(dir, "rc.csv", &mut files)?;
        let mut head = String::from("t_us,t_s,channel_count");
        for k in 1..=core_types::MAX_RC_CHANNELS {
            let _ = write!(head, ",ch{k}");
        }
        head.push_str(",rssi_dbm,lq_percent,failsafe,lost_frames");
        writeln!(w, "{head}")?;
        for r in &d.rc {
            let mut line = format!(
                "{},{:.6},{}",
                r.t.as_micros(),
                secs(r.t, t0),
                r.channel_count
            );
            for ch in r.channels {
                let _ = write!(line, ",{ch}");
            }
            let _ = write!(
                line,
                ",{},{},{},{}",
                opt(r.link.rssi_dbm),
                opt(r.link.lq_percent),
                u8::from(r.link.failsafe),
                r.link.lost_frames
            );
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    if !d.outputs.is_empty() {
        let motors = d
            .outputs
            .iter()
            .map(|o| usize::from(o.actuators.motor_count))
            .max()
            .unwrap_or(0)
            .min(core_types::MAX_MOTORS);
        let mut w = open(dir, "outputs.csv", &mut files)?;
        let mut head = String::from("t_us,t_s,mode,control_mode,armed,motor_count");
        for k in 1..=motors {
            let _ = write!(head, ",motor{k}");
        }
        head.push_str(
            ",roll_rad,pitch_rad,yaw_rad,rate_x_rps,rate_y_rps,rate_z_rps,\
             pos_n_m,pos_e_m,pos_d_m,vel_n_mps,vel_e_mps,vel_d_mps,\
             torque_x_nm,torque_y_nm,torque_z_nm,force_z_n,saturated,step_us,rate_sp_x_rps,rate_sp_y_rps,rate_sp_z_rps,height_m",
        );
        writeln!(w, "{head}")?;
        for o in &d.outputs {
            let st = &o.state;
            let mut line = format!(
                "{},{:.6},{:?},{:?},{},{}",
                st.t.as_micros(),
                secs(st.t, t0),
                o.mode,
                o.control_mode,
                u8::from(o.is_armed()),
                o.actuators.motor_count
            );
            for m in &o.actuators.motors[..motors] {
                let _ = write!(line, ",{m}");
            }
            let e = st.att.to_euler();
            let _ = write!(
                line,
                ",{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                e.x,
                e.y,
                e.z,
                st.gyro_rps.x,
                st.gyro_rps.y,
                st.gyro_rps.z,
                st.pos_ned_m.x,
                st.pos_ned_m.y,
                st.pos_ned_m.z,
                st.vel_ned_mps.x,
                st.vel_ned_mps.y,
                st.vel_ned_mps.z,
                o.demanded_wrench.torque_nm.x,
                o.demanded_wrench.torque_nm.y,
                o.demanded_wrench.torque_nm.z,
                o.demanded_wrench.force_n.z,
                u8::from(o.actuators.saturation.any()),
                opt(o.step_duration.map(|d| d.as_micros())),
                o.rate_sp_rps.x,
                o.rate_sp_rps.y,
                o.rate_sp_rps.z,
                o.height_m
            );
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    write_nn_csv(d, dir, &mut files)?;
    let mut w = open(dir, "events.csv", &mut files)?;
    writeln!(w, "t_us,t_s,kind,detail")?;
    for e in &d.events {
        writeln!(
            w,
            "{},{:.6},{},\"{}\"",
            e.t.as_micros(),
            secs(e.t, t0),
            e.kind,
            e.detail.replace('"', "'")
        )?;
    }
    w.flush()?;
    Ok(files)
}

/// The neural-network door's files (ADR-0054), only when the log has
/// them: `nn_result.csv` (each result a step took) and `nn_ports.csv`
/// (each port's status on every step where one was not off).
fn write_nn_csv(d: &Decoded, dir: &Path, files: &mut Vec<PathBuf>) -> io::Result<()> {
    use core_types::nn::{NN_OUT_MAX, NnPort, NnPortStatus};
    let t0 = d.t0();
    if !d.nn_results.is_empty() {
        let mut w = open(dir, "nn_result.csv", files)?;
        let mut head = String::from("t_us,t_s,port,len,seq,model_hash,ood");
        for k in 0..NN_OUT_MAX {
            let _ = write!(head, ",y{k}");
        }
        writeln!(w, "{head}")?;
        for (t, r) in &d.nn_results {
            let mut line = format!(
                "{},{:.6},{},{},{},{:#010x},{}",
                t.as_micros(),
                secs(*t, t0),
                r.port,
                r.len,
                r.seq,
                r.model_hash,
                r.ood
            );
            for y in r.y {
                let _ = write!(line, ",{y}");
            }
            writeln!(w, "{line}")?;
        }
        w.flush()?;
    }
    let ports: Vec<&Outputs> = d
        .outputs
        .iter()
        .filter(|o| o.nn.iter().any(|p| *p != NnPortStatus::OFF))
        .collect();
    if !ports.is_empty() {
        let mut w = open(dir, "nn_ports.csv", files)?;
        writeln!(w, "t_us,t_s,port,state,events,blend,term0,term1,term2,age")?;
        for o in ports {
            for (p, st) in NnPort::ALL.iter().zip(o.nn.iter()) {
                writeln!(
                    w,
                    "{},{:.6},{:?},{:?},{},{},{},{},{},{}",
                    o.state.t.as_micros(),
                    secs(o.state.t, t0),
                    p,
                    st.state,
                    st.events,
                    st.blend,
                    st.term[0],
                    st.term[1],
                    st.term[2],
                    st.age
                )?;
            }
        }
        w.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
