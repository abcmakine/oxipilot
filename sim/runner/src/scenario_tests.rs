// SPDX-License-Identifier: GPL-3.0-or-later
//! Scenario parsing, validation and evaluation tests.

use std::cell::RefCell;
use std::rc::Rc;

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
fn empty_window_does_not_pass() {
    let r = run_body("[[assert]]\ncheck = \"events\"\nmax = 0\nfrom_s = 5.0\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "no steps in the window");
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
        load(&f).unwrap_or_else(|e| panic!("{}: {e}", f.display()));
    }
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
    let sc = with("RC_NEED = 0, VEH_PROP_IN = 1.77").unwrap();
    let c = sc.scenario.sim_config();
    let p = c.params.expect("boot table");
    assert_eq!(p.i32(core_autopilot::params::RC_NEED), 0);
    assert_eq!(c.controller_prop_in, Some(1.77));
    assert!((c.quad.mass_kg - sim_vehicles::QuadParams::quad_nano().mass_kg).abs() < 1e-6);
    // Without VEH_PROP_IN the core keeps the reference model.
    let c = with("RC_NEED = 0").unwrap().scenario.sim_config();
    assert_eq!(c.controller_prop_in, None);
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
