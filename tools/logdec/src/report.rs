// SPDX-License-Identifier: BSD-3-Clause
//! The text summary of a decoded log.

use core_autopilot::params::Table as _;
use std::fmt::Write as _;

use core_types::{ParamValue, Timestamp};

use crate::gaps::secs;
use crate::{Decoded, gaps, log_mode_name};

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
