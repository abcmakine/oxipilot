// SPDX-License-Identifier: BSD-3-Clause
//! Scenario events that feed the core's other inputs: a ground station's
//! parameter change (`param`), the Remote ID transmitter (`remote_id`,
//! `remote_id_off`) and a step's time stamp (`clock_jump`).

use core_types::{ParamId, ParamValue, RemoteIdReport};

use super::{EventKind, FaultEvent};
use crate::Sim;

/// Longest clock jump a scenario may inject, s.
const MAX_JUMP_S: f32 = 3600.0;

/// Checks the fields of these kinds: each goes with its kind only, and the
/// kind requires it.
pub(super) fn validate(e: &FaultEvent) -> Result<(), String> {
    let param = e.kind == EventKind::Param;
    if e.param.is_some() != param || e.value.is_some() != param {
        return Err("param and value go with kind = \"param\" (and it requires both)".into());
    }
    if let (Some(name), Some(v)) = (&e.param, e.value) {
        param_value(name, v)?;
    }
    if e.healthy.is_some() != (e.kind == EventKind::RemoteId) {
        return Err("healthy goes with kind = \"remote_id\" (and it requires it)".into());
    }
    let jump = e.kind == EventKind::ClockJump;
    if e.jump_s.is_some() != jump {
        return Err("jump_s goes with kind = \"clock_jump\" (and it requires it)".into());
    }
    if e.jump_s
        .is_some_and(|s| !(s.is_finite() && s > 0.0 && s <= MAX_JUMP_S))
    {
        return Err(format!("clock_jump: jump_s must be in (0, {MAX_JUMP_S}]"));
    }
    Ok(())
}

/// The value as the parameter's own type. The range is not checked here:
/// the core does that, and a value it refuses is what a scenario may want.
fn param_value(name: &str, v: f32) -> Result<ParamValue, String> {
    use core_autopilot::params::{Params, Table};
    let def = Params::DEFAULT
        .index_of(&ParamId::from_name(name))
        .and_then(|i| Params::DEFS.get(i))
        .map(|d| &d.param)
        .ok_or_else(|| format!("param: unknown parameter {name}"))?;
    #[allow(
        clippy::cast_possible_truncation,
        clippy::float_cmp,
        reason = "an exact integer is checked"
    )]
    match def.default {
        ParamValue::F32(_) if v.is_finite() => Ok(ParamValue::F32(v)),
        ParamValue::I32(_) if v == (v as i32) as f32 => Ok(ParamValue::I32(v as i32)),
        ParamValue::Bool(_) if v == 0.0 || v == 1.0 => Ok(ParamValue::Bool(v == 1.0)),
        _ => Err(format!("param: {name} = {v} is not its type")),
    }
}

/// Applies an event of these kinds; `false` for any other kind.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "jump_s passed validation: positive and bounded"
)]
pub(super) fn apply(e: &FaultEvent, sim: &mut Sim) -> bool {
    match e.kind {
        EventKind::Param => {
            if let (Some(name), Some(v)) = (&e.param, e.value)
                && let Ok(value) = param_value(name, v)
            {
                sim.set_param(ParamId::from_name(name), value);
            }
        }
        EventKind::RemoteId => sim.set_remote_id(Some(RemoteIdReport {
            healthy: e.healthy.unwrap_or(false),
        })),
        EventKind::RemoteIdOff => sim.set_remote_id(None),
        EventKind::ClockJump => {
            sim.jump_clock((e.jump_s.unwrap_or(0.0) * 1e6).round() as u64);
        }
        _ => return false,
    }
    true
}

#[cfg(test)]
mod tests {
    use super::super::parse;

    const HEAD: &str = "[scenario]\nname = \"x\"\nvehicle = \"quad_x_2kg\"\nduration_s = 2.0\n";

    fn with(event: &str) -> Result<super::super::Scenario, String> {
        parse(&format!("{HEAD}\n[[events]]\nt_s = 0.5\n{event}\n"))
    }

    #[test]
    fn each_field_goes_with_its_kind_and_the_kind_requires_it() {
        assert!(with("kind = \"param\"\nparam = \"RTL_RETURN_ALT\"\nvalue = 15.0").is_ok());
        assert!(with("kind = \"param\"\nparam = \"RTL_RETURN_ALT\"").is_err());
        assert!(with("kind = \"rc_off\"\nvalue = 1.0").is_err());
        assert!(with("kind = \"remote_id\"\nhealthy = true").is_ok());
        assert!(with("kind = \"remote_id\"").is_err());
        assert!(with("kind = \"remote_id_off\"").is_ok());
        assert!(with("kind = \"remote_id_off\"\nhealthy = false").is_err());
        assert!(with("kind = \"clock_jump\"\njump_s = 10.0").is_ok());
        assert!(with("kind = \"clock_jump\"").is_err());
        assert!(with("kind = \"clock_jump\"\njump_s = 0.0").is_err());
        assert!(with("kind = \"clock_jump\"\njump_s = 1e9").is_err());
    }

    #[test]
    fn an_out_of_range_value_is_left_to_the_core_but_a_wrong_type_or_name_is_not() {
        assert!(with("kind = \"param\"\nparam = \"RTL_RETURN_ALT\"\nvalue = 500.0").is_ok());
        assert!(with("kind = \"param\"\nparam = \"RC_NEED\"\nvalue = 0.5").is_err());
        assert!(with("kind = \"param\"\nparam = \"NO_SUCH_PARAM\"\nvalue = 1.0").is_err());
    }

    #[test]
    fn a_clock_jump_reaches_the_core_as_a_run_of_regressed_steps() {
        use core_types::Event;
        let sc = with("kind = \"clock_jump\"\njump_s = 10.0").unwrap();
        let cfg = sc.scenario.sim_config();
        let mut sim = crate::Sim::new(cfg);
        let mut regressed = 0;
        for _ in 0..1000 {
            if sim.step_index_us() == 500_000 {
                sc.events[0].apply(&mut sim, &cfg.origin);
            }
            let r = sim.step();
            regressed += r
                .outputs
                .events
                .iter()
                .filter(|(_, e)| matches!(e, Event::TimeRegression { .. }))
                .count();
        }
        // The re-anchor bound of the core's clock (`TIME_REANCHOR_STEPS`):
        // regressed steps are counted until the clock is taken again.
        assert!((1..=40).contains(&regressed), "{regressed}");
    }

    #[test]
    fn a_required_remote_id_is_set_from_the_header() {
        let sc = parse(&format!("{HEAD}remote_id_required = true\n")).unwrap();
        assert!(sc.scenario.sim_config().compliance.remote_id_required);
        let sc = parse(HEAD).unwrap();
        assert!(!sc.scenario.sim_config().compliance.remote_id_required);
    }
}
