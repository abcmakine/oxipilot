// SPDX-License-Identifier: BSD-3-Clause
//! Scenario parsing, validation and evaluation tests.

use std::cell::RefCell;
use std::io::Write;
use std::rc::Rc;

use core_types::{ComplianceConfig, FenceAction};
use sim_physics::V3;

use crate::{Sim, StepRecord};

use super::*;

const HEADER: &str = r#"
[scenario]
name = "trial"
vehicle = "quad_x_2kg"
duration_s = 2.0
initial_alt_m = 10.0
"#;

fn scenario_from(body: &str) -> Result<Scenario, String> {
    parse(&format!("{HEADER}{body}"))
}

fn run_body(body: &str) -> Report {
    run(&scenario_from(body).expect("valid scenario"), None).expect("run")
}

#[test]
fn unknown_field_is_rejected_as_a_typo() {
    let e = scenario_from("[[assert]]\ncheck = \"max_alt_m\"\nmaxx = 3.0\n").unwrap_err();
    assert!(e.contains("maxx"), "{e}");
}

#[test]
fn unknown_target_sensor_is_rejected() {
    let e = scenario_from(
        "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"imu1\"\nmode = \"off\"\n",
    )
    .unwrap_err();
    assert!(e.contains("imu1"), "{e}");
}

#[test]
fn inconsistent_events_are_rejected() {
    for (body, expected) in [
        ("mode = \"dropout\"", "requires prob"),
        ("mode = \"off\"\nprob = 0.5", "only used with dropout"),
        ("mode = \"dropout\"\nprob = 1.5", "[0, 1]"),
        ("", "requires mode"),
    ] {
        let e = scenario_from(&format!(
            "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"imu0\"\n{body}\n"
        ))
        .unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
    let e = scenario_from(
        "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"gnss0\"\nmode = \"corrupt\"\n",
    )
    .unwrap_err();
    assert!(e.contains("only modelled for imu0"), "{e}");
    for body in [
        "target = \"gnss0\"
mode = \"off\"
rate_mps = [0.3, 0.0]",
        "target = \"gnss0\"
mode = \"offset\"
offset_m = [0.0, 0.0]
rate_mps = [90.0, 0.0]",
    ] {
        let e = scenario_from(&format!(
            "[[events]]
t_s = 1.0
kind = \"sensor_fault\"
{body}
"
        ))
        .unwrap_err();
        assert!(e.contains("rate_mps"), "{body:?}: {e}");
    }
    let e = scenario_from("[[events]]\nt_s = 5.0\nkind = \"sensor_restore\"\ntarget = \"imu0\"\n")
        .unwrap_err();
    assert!(e.contains("t_s"), "{e}");
}

#[test]
fn unrelated_or_missing_check_fields_are_rejected() {
    for (body, expected) in [
        ("check = \"max_alt_m\"", "requires min or max"),
        (
            "check = \"max_alt_m\"\nmax = 1.0\nsensor = \"imu0\"",
            "sensor is not used",
        ),
        ("check = \"samples\"\nmin = 1", "samples requires sensor"),
        ("check = \"mode\"", "mode requires equals"),
        ("check = \"no_touchdown\"\nmax = 1.0", "min/max is not used"),
        ("check = \"events\"\nmin = 3\nmax = 1", "min > max"),
        (
            "check = \"events\"\nmax = 1\nfrom_s = 2.0\nto_s = 1.0",
            "from_s > to_s",
        ),
    ] {
        let e = scenario_from(&format!("[[assert]]\n{body}\n")).unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
}

#[test]
fn unmet_check_is_reported_as_failed() {
    let r = run_body("[[assert]]\ncheck = \"touchdown_time_s\"\nmax = 1.0\n");
    assert!(!r.passed());
    assert!(r.to_string().contains("[FAILED] touchdown_time_s"), "{r}");
}

#[test]
fn touchdown_check_fails_without_a_touchdown() {
    let r = run_body("[[assert]]\ncheck = \"touchdown_speed_mps\"\nmax = 100.0\nto_s = 1.0\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "no measurement");
}

#[test]
fn a_window_after_the_end_of_the_run_is_refused_at_load() {
    // The run is 2 s: its last step is one period before 2.0.
    for from in ["5.0", "2.0"] {
        let e = scenario_from(&format!(
            "[[assert]]\ncheck = \"events\"\nmax = 0\nfrom_s = {from}\n"
        ))
        .unwrap_err();
        assert!(e.contains("the window is empty"), "{e}");
    }
}

#[test]
fn mode_check_without_a_window_looks_at_the_last_step() {
    let r = run_body("[[assert]]\ncheck = \"mode\"\nequals = \"AltHold\"\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "Disarmed");
}

#[test]
fn events_apply_on_time_regardless_of_file_order() {
    // The restore is written first in the file; it must still apply after the fault.
    let r = run_body(
        r#"
[[events]]
t_s = 1.5
kind = "sensor_restore"
target = "baro0"

[[events]]
t_s = 0.5
kind = "sensor_fault"
target = "baro0"
mode = "off"

[[assert]]
check = "samples"
sensor = "baro0"
from_s = 0.5
to_s = 1.4995
max = 0

[[assert]]
check = "samples"
sensor = "baro0"
from_s = 1.5
min = 25
max = 25
"#,
    );
    assert!(r.passed(), "{r}");
    assert_eq!(r.events_applied, 2);
}

#[test]
fn same_scenario_gives_the_same_result() {
    let g = "[[events]]\nt_s = 0.2\nkind = \"sensor_fault\"\ntarget = \"imu0\"\nmode = \"dropout\"\nprob = 0.3\n";
    let a = run_body(g);
    let b = run_body(g);
    assert_eq!(a.summary, b.summary);
}

#[test]
fn wind_and_vehicle_pass_into_the_configuration() {
    let sc = parse(
        "[scenario]\nname = \"r\"\nvehicle = \"quad_x_2kg\"\nduration_s = 1.0\nwind_ned_mps = [3.0, -1.0, 0.5]\nrate_hz = 500.0\n",
    )
    .unwrap();
    let c = sc.scenario.sim_config();
    assert_eq!(c.env.wind_ned_mps, V3::new(3.0, -1.0, 0.5));
    assert!((c.rate_hz - 500.0).abs() < f32::EPSILON);
    assert_eq!(sc.scenario.seed, 1);
}

/// A log sink whose contents can be read after the run ends.
#[derive(Clone, Default)]
struct Shared(Rc<RefCell<Vec<u8>>>);

impl Write for Shared {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn scenario_run_writes_an_input_complete_log() {
    let w = Shared::default();
    let sc = scenario_from("").unwrap();
    run(&sc, Some(Box::new(w.clone()))).unwrap();
    let b = w.0.borrow();
    // Header + 2000 steps × (step + Outputs) frames.
    assert_eq!(&b[..2], &[0xA5, 0x4C]);
    assert!(b.len() > 2000 * 100, "log {} B", b.len());
}

#[test]
fn all_scenarios_in_the_repo_are_valid() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    let files = collect(&root).unwrap();
    assert!(files.len() >= 3, "{files:?}");
    for f in files {
        let sc = load(&f).unwrap_or_else(|e| panic!("{}: {e}", f.display()));
        assert!(!sc.asserts.is_empty(), "{}: no check", f.display());
    }
}

/// The survey behind DL257, run by hand:
/// `cargo test --release -p sim-runner evidence_survey -- --ignored --nocapture`.
/// A scenario whose checks all pass with none of its events applied did
/// not observe anything its events caused: nothing in it shows the
/// vehicle armed, flew, or met the fault. Scenarios without events are
/// left out (they have nothing to take away).
#[test]
#[ignore = "a survey that runs every scenario once more; not a gate"]
fn evidence_survey_scenarios_that_pass_with_no_event_applied() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    let mut without = Vec::new();
    for f in collect(&root).unwrap() {
        let mut sc = load(&f).unwrap();
        if sc.events.is_empty() {
            continue;
        }
        sc.events.clear();
        if run(&sc, None).unwrap().passed() {
            without.push(f.display().to_string());
        }
    }
    println!("pass with no event applied ({}):", without.len());
    for f in &without {
        println!("  {f}");
    }
}

#[test]
fn a_scenario_without_a_check_is_invalid_not_passed() {
    for body in ["", "[[events]]\nt_s = 0.5\nkind = \"rc_off\"\n"] {
        let r = run_body(body);
        assert_eq!(r.verdict(), Verdict::NoEvidence);
        assert!(!r.passed());
        assert!(
            r.to_string()
                .contains("[NO EVIDENCE] the scenario has no check")
        );
    }
}

#[test]
fn an_event_at_the_end_of_the_run_is_invalid_because_it_is_never_applied() {
    let body = |t: &str| {
        format!(
            "[[events]]\nt_s = {t}\nkind = \"rc_off\"\n\n[[assert]]\ncheck = \"events\"\nmax = 100\n"
        )
    };
    assert!(scenario_from(&body("1.99")).is_ok());
    let e = scenario_from(&body("2.0")).unwrap_err();
    assert!(e.contains("never applied"), "{e}");
}

#[test]
fn a_check_that_looked_at_nothing_makes_the_run_invalid_not_passed() {
    // Not reachable from a file (the window is refused at load); a
    // scenario built in code still cannot pass on it.
    let mut sc = scenario_from("[[assert]]\ncheck = \"events\"\nmax = 0\nfrom_s = 1.0\n").unwrap();
    sc.asserts[0].from_s = Some(5.0);
    let r = run(&sc, None).unwrap();
    assert_eq!(r.results[0].verdict, Verdict::NoEvidence);
    assert_eq!(r.verdict(), Verdict::NoEvidence);
    assert!(!r.passed());
    assert!(r.to_string().contains("[NO EVIDENCE] events"), "{r}");
}

#[test]
fn an_event_that_was_not_applied_makes_the_run_invalid() {
    let mut sc = scenario_from(
        "[[events]]\nt_s = 1.0\nkind = \"rc_off\"\n\n[[assert]]\ncheck = \"events\"\nmax = 100\n",
    )
    .unwrap();
    assert_eq!(run(&sc, None).unwrap().verdict(), Verdict::Passed);
    sc.events[0].t_s = 2.0;
    let r = run(&sc, None).unwrap();
    assert_eq!((r.events_applied, r.events_given), (0, 1));
    assert_eq!(r.verdict(), Verdict::NoEvidence);
    assert!(r.to_string().contains("never applied"), "{r}");
}

/// One step of a quiet run, to bend.
fn a_step() -> StepRecord {
    Sim::new(
        scenario_from("[[assert]]\ncheck = \"events\"\nmax = 0\n")
            .unwrap()
            .scenario
            .sim_config(),
    )
    .step()
}

#[test]
fn a_command_or_a_plant_state_that_is_not_a_number_is_named() {
    let good = a_step();
    assert_eq!(non_finite(&good), None);
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut rec = good;
        rec.outputs.actuators.motors[2] = bad;
        let what = non_finite(&rec).unwrap();
        assert!(what.contains("motor command 2"), "{what}");
        let mut rec = good;
        rec.outputs.actuators.servos[0] = bad;
        assert!(non_finite(&rec).unwrap().contains("servo command 0"));
        let mut rec = good;
        rec.truth.vel_ned_mps.z = bad;
        assert!(non_finite(&rec).unwrap().contains("velocity"));
    }
}

#[test]
fn a_run_with_a_value_that_is_not_a_number_fails_whatever_its_checks_say() {
    let sc = scenario_from("[[assert]]\ncheck = \"max_motor_cmd\"\nmax = 1.0\n").unwrap();
    let mut r = run(&sc, None).unwrap();
    assert!(r.passed(), "{r}");
    r.fault = Some("at t = 0.100 s motor command 1 is NaN".into());
    assert_eq!(r.verdict(), Verdict::Failed);
    assert!(
        r.to_string().contains("[FAILED] every number finite"),
        "{r}"
    );
}

#[test]
fn a_sample_that_is_not_a_number_fails_a_bound_instead_of_being_dropped() {
    // `f32::max` keeps the other operand: NaN among the motor commands
    // used to leave the largest finite one as the measurement.
    let sc = scenario_from("[[assert]]\ncheck = \"max_motor_cmd\"\nmax = 1.0\n").unwrap();
    let a = &sc.asserts[0];
    let origin = sc.scenario.sim_config().origin;
    let good = a_step();
    let mut nan = good;
    nan.outputs.actuators.motors[1] = f32::NAN;
    for recs in [[&good, &nan, &good], [&nan, &good, &good]] {
        let mut acc = Acc::default();
        for r in recs {
            acc.update(a, r, &origin);
        }
        let (v, measured) = acc.verdict(a);
        assert_eq!(v, Verdict::Failed, "{measured}");
    }
    let mut acc = Acc::default();
    acc.update(a, &good, &origin);
    assert_eq!(acc.verdict(a).0, Verdict::Passed);
}

#[test]
fn command_and_link_events_are_checked_for_their_fields() {
    for (body, expected) in [
        ("kind = \"command\"", "command goes with"),
        (
            "kind = \"command\"\ncommand = \"takeoff\"",
            "alt_m goes with",
        ),
        (
            "kind = \"command\"\ncommand = \"land\"\nalt_m = 1.0",
            "alt_m goes with",
        ),
        (
            "kind = \"gcs_link_down\"\ntarget = \"imu0\"",
            "target is only used",
        ),
        (
            "kind = \"gcs_link_up\"\nmode = \"off\"",
            "only used with sensor",
        ),
        ("kind = \"sensor_restore\"", "requires target"),
        (
            "kind = \"sensor_fault\"\ncommand = \"arm\"\ntarget = \"imu0\"\nmode = \"off\"",
            "command goes with",
        ),
    ] {
        let e = scenario_from(&format!("[[events]]\nt_s = 1.0\n{body}\n")).unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
    assert!(
        scenario_from(
            "[[events]]\nt_s = 1.0\nkind = \"command\"\ncommand = \"takeoff\"\nalt_m = 0.3\n"
        )
        .is_ok()
    );
}

#[test]
fn a_mission_event_needs_its_items_and_only_it_has_them() {
    for (body, expected) in [
        ("kind = \"mission\"", "items go with"),
        (
            "kind = \"mission\"
items = []",
            "at least one item",
        ),
        (
            "kind = \"mission\"
items = [{ item = \"takeoff\", alt_m = nan }]",
            "every value finite",
        ),
        (
            "kind = \"rc_off\"
items = [{ item = \"land\" }]",
            "items go with",
        ),
    ] {
        let e = scenario_from(&format!(
            "[[events]]
t_s = 1.0
{body}
"
        ))
        .unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
    let ok = scenario_from(
        r#"
[[events]]
t_s = 1.0
kind = "mission"
items = [
  { item = "takeoff", alt_m = 5.0 },
  { item = "waypoint", north_m = 10.0, east_m = -5.0, alt_m = 5.0 },
  { item = "return" },
]

[[events]]
t_s = 1.5
kind = "command"
command = "mission_start"
"#,
    )
    .expect("valid mission");
    assert_eq!(ok.events[0].items.as_ref().map(Vec::len), Some(3));
    // A misspelt field of an item is an error, not a silent default.
    assert!(
        scenario_from(
            r#"
[[events]]
t_s = 1.0
kind = "mission"
items = [{ item = "waypoint", north_m = 1.0, east_m = 1.0, alt_m = 5.0, hold = 2.0 }]
"#
        )
        .is_err()
    );
}

#[test]
fn boot_parameters_are_checked_by_name_and_type() {
    let with = |p: &str| {
        parse(&format!(
            "[scenario]\nname = \"p\"\nvehicle = \"quad_nano\"\nduration_s = 1.0\nparams = {{ {p} }}\n"
        ))
    };
    assert!(
        with("NO_SUCH = 1")
            .unwrap_err()
            .contains("unknown parameter")
    );
    assert!(with("RC_NEED = 0.5").unwrap_err().contains("not its type"));
    assert!(with("RC_NEED = 7").is_err());
    // The parameters removed with INDI (ADR-0030) are unknown now.
    assert!(with("VEH_PROP_IN = 1.77").is_err());
    let sc = with("RC_NEED = 0").unwrap();
    let c = sc.scenario.sim_config();
    let p = c.params.expect("boot table");
    assert_eq!(p.rc.need, 0);
    assert!((c.quad.mass_kg - sim_vehicles::QuadParams::quad_nano().mass_kg).abs() < 1e-6);
}

#[test]
fn thrust_hop_and_motor_fault_events_need_their_own_fields() {
    for (body, expected) in [
        (
            "kind = \"command\"\ncommand = \"thrust_hop\"\nceiling = 0.7\nramp_s = 1.0\n",
            "hold_s goes with",
        ),
        (
            "kind = \"command\"\ncommand = \"land\"\nceiling = 0.7\n",
            "ceiling goes with",
        ),
        ("kind = \"motor_fault\"\nmotor = 1\n", "motor and scale"),
        (
            "kind = \"motor_fault\"\nmotor = 9\nscale = 0.0\n",
            "motor 0..7",
        ),
        (
            "kind = \"motor_fault\"\nmotor = 1\nscale = 1.5\n",
            "scale [0, 1]",
        ),
        ("kind = \"gcs_link_up\"\nscale = 1.0\n", "motor and scale"),
    ] {
        let e = scenario_from(&format!("[[events]]\nt_s = 1.0\n{body}")).unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
    let ok = "[[events]]\nt_s = 1.0\nkind = \"command\"\ncommand = \"thrust_hop\"\n\
              ceiling = 0.7\nramp_s = 1.0\nhold_s = 0.5\n\n\
              [[events]]\nt_s = 1.5\nkind = \"motor_fault\"\nmotor = 0\nscale = 0.5\n\n\
              [[assert]]\ncheck = \"max_tilt_deg\"\nmax = 90.0\n";
    assert!(scenario_from(ok).is_ok());
}

#[test]
fn rc_and_mode_events_need_their_own_fields() {
    for (body, expected) in [
        ("kind = \"rc\"", "sticks go with"),
        (
            "kind = \"rc_off\"\nsticks = [1500, 1500, 1000, 1500]",
            "sticks go with",
        ),
        (
            "kind = \"rc\"\nsticks = [1500, 1500, 3000, 1500]",
            "800..2200",
        ),
        (
            "kind = \"command\"\ncommand = \"set_mode\"",
            "flight_mode goes with",
        ),
        (
            "kind = \"command\"\ncommand = \"return\"\nflight_mode = \"Land\"",
            "flight_mode goes with",
        ),
    ] {
        let e = scenario_from(&format!("[[events]]\nt_s = 1.0\n{body}\n")).unwrap_err();
        assert!(e.contains(expected), "{body:?}: {e}");
    }
    // A mode name the core does not have is a parse error, not a silent no-op.
    assert!(
        scenario_from(
            "[[events]]\nt_s = 1.0\nkind = \"command\"\ncommand = \"set_mode\"\nflight_mode = \"Loiter\"\n"
        )
        .is_err()
    );
}

#[test]
fn fence_gust_and_plant_values_are_range_checked_and_reach_the_run() {
    let with = |extra: &str| {
        parse(&format!(
            "[scenario]\nname = \"f\"\nvehicle = \"quad_x_2kg\"\nduration_s = 1.0\n{extra}\n"
        ))
    };
    for (extra, expected) in [
        (
            "geofence = { radius_m = 3.0, ceiling_m = 30.0, action = \"land\" }",
            "scenario.geofence",
        ),
        (
            "geofence = { radius_m = 30.0, ceiling_m = 30.0, action = \"terminate\" }",
            "terminate",
        ),
        ("gust = { sigma_mps = -1.0, tau_s = 2.0 }", "scenario.gust"),
        ("plant = { drag_ns_per_m = 5.0 }", "drag_ns_per_m 0..2"),
        ("plant = { gnss_drift_m = 50.0 }", "gnss_drift_m 0..20"),
    ] {
        let e = with(extra).unwrap_err();
        assert!(e.contains(expected), "{extra}: {e}");
    }
    let sc = with(
        "geofence = { radius_m = 40.0, ceiling_m = 25.0, action = \"land\" }\n\
         gust = { sigma_mps = 1.5, tau_s = 4.0 }\nplant = { drag_ns_per_m = 0.5 }",
    )
    .unwrap();
    let c = sc.scenario.sim_config();
    let g = c.compliance.geofence;
    assert!(g.enabled && g.action == FenceAction::Land);
    assert!((g.max_radius_m - 40.0).abs() < 1e-6 && (g.max_alt_m - 25.0).abs() < 1e-6);
    // The buffer defaults to 5 m; the rest of the profile is SITL's.
    assert!((g.margin_m - 5.0).abs() < 1e-6);
    assert!(!c.compliance.remote_id_required);
    assert!((c.gust.sigma_mps - 1.5).abs() < 1e-6 && (c.gust.tau_s - 4.0).abs() < 1e-6);
    assert!((c.quad.drag_ns_per_m - 0.5).abs() < 1e-6);
    // Without them: the SITL fence and no gusts.
    let d = with("").unwrap().scenario.sim_config();
    assert_eq!(d.compliance, ComplianceConfig::sitl());
    assert!(d.gust.sigma_mps.abs() < f32::EPSILON);
}

#[test]
fn wind_carries_a_falling_vehicle_away_from_home_and_the_home_checks_see_it() {
    // Nothing armed: the 2 kg quad falls 10 m (about 1.4 s) with a 10 m/s
    // wind and a draggy frame (2 N/(m/s)): it is blown well over a metre
    // north before it lands, and the touchdown is measured from home.
    let sc = parse(
        "[scenario]\nname = \"w\"\nvehicle = \"quad_x_2kg\"\nduration_s = 2.0\n\
         initial_alt_m = 10.0\nwind_ned_mps = [10.0, 0.0, 0.0]\n\
         plant = { drag_ns_per_m = 2.0 }\n\n\
         [[assert]]\ncheck = \"touchdown_home_dist_m\"\nmin = 1.0\n\n\
         [[assert]]\ncheck = \"max_home_dist_m\"\nmin = 1.0\n",
    )
    .unwrap();
    let r = run(&sc, None).unwrap();
    assert!(r.passed(), "{r}");
    // Calm air: it lands where it started.
    let calm = run_body(
        "[[assert]]\ncheck = \"touchdown_home_dist_m\"\nmax = 0.01\n\n\
         [[assert]]\ncheck = \"max_home_dist_m\"\nmax = 0.01\n",
    );
    assert!(calm.passed(), "{calm}");
}

#[test]
fn estimate_checks_need_the_estimate_they_measure() {
    // No GNSS: the core never calls its position valid, so the check
    // cannot pass by measuring nothing.
    let r = run_body(
        "[[events]]\nt_s = 0.0\nkind = \"sensor_fault\"\ntarget = \"gnss0\"\nmode = \"off\"\n\n\
         [[assert]]\ncheck = \"max_pos_error_m\"\nmax = 100.0\n",
    );
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "no measurement");
}

#[test]
fn rc_and_mode_commands_reach_the_core() {
    // On the ground: transmitter on, arm, AltHold, then the transmitter
    // goes silent and the core sees the loss.
    let sc = parse(
        "[scenario]\nname = \"m\"\nvehicle = \"quad_x_2kg\"\nduration_s = 7.0\n\n\
         [[events]]\nt_s = 0.0\nkind = \"rc\"\nsticks = [1500, 1500, 1000, 1500]\n\n\
         [[events]]\nt_s = 5.0\nkind = \"command\"\ncommand = \"arm\"\n\n\
         [[events]]\nt_s = 5.3\nkind = \"command\"\ncommand = \"set_mode\"\nflight_mode = \"AltHold\"\n\n\
         [[events]]\nt_s = 6.0\nkind = \"rc_off\"\n\n\
         [[assert]]\ncheck = \"mode\"\nequals = \"AltHold\"\nfrom_s = 5.31\nto_s = 5.99\n\n\
         [[assert]]\ncheck = \"events\"\nevent = \"RcLost\"\nmin = 1\nfrom_s = 6.0\n\n\
         [[assert]]\ncheck = \"events\"\nevent = \"CommandRejected\"\nmax = 0\n",
    )
    .unwrap();
    let r = run(&sc, None).unwrap();
    assert!(r.passed(), "{r}");
}

#[test]
fn a_dead_motor_in_the_air_shows_in_the_tilt_check() {
    // 2 kg quad falling from 10 m, nothing armed: the tilt stays where the
    // plant leaves it; with a motor scale change nothing moves either (the
    // motors are off). The check reads the plant, in degrees.
    let r = run_body(
        "[[events]]\nt_s = 0.5\nkind = \"motor_fault\"\nmotor = 0\nscale = 0.0\n\n\
         [[assert]]\ncheck = \"max_tilt_deg\"\nmax = 1.0\n",
    );
    assert!(r.passed(), "{r}");
}

#[test]
fn a_plane_vehicle_is_held_and_a_launch_needs_its_speed() {
    let sc = parse(
        "[scenario]\nname = \"p\"\nvehicle = \"flying_wing\"\nduration_s = 1.0\n\
         [[events]]\nt_s = 0.5\nkind = \"launch\"\nspeed_mps = 11.0\n",
    )
    .unwrap();
    let c = sc.scenario.sim_config();
    assert!(c.held && c.plane.is_some_and(|p| p.airframe.code == 1));
    assert!(!scenario_from("").unwrap().scenario.sim_config().held);
    for body in [
        "kind = \"launch\"",
        "kind = \"launch\"\nspeed_mps = 80.0",
        "kind = \"rc_off\"\nspeed_mps = 10.0",
    ] {
        let e = scenario_from(&format!("[[events]]\nt_s = 1.0\n{body}\n")).unwrap_err();
        assert!(e.contains("speed_mps"), "{body:?}: {e}");
    }
}

#[test]
fn the_plane_checks_have_no_measurement_on_a_quad() {
    let r = run_body("[[assert]]\ncheck = \"max_alpha_deg\"\nmax = 10.0\n");
    assert!(!r.passed(), "a quad has no angle of attack");
}
