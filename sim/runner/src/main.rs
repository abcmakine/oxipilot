// SPDX-License-Identifier: BSD-3-Clause
//! SITL runner command-line tool.
//!
//! ```text
//! sim-runner [--duration S] [--seed N] [--alt M] [--log FILE] [--vehicle quad|plane|flying-wing]
//! sim-runner --scenario FILE|DIR [--log FILE]
//! sim-runner --external ADDR [--log FILE] [--expect-hover]
//! sim-runner --external ADDR --vehicle flying-wing [--log FILE] [--expect-plane]
//! sim-runner --mavlink GCS_ADDR [--duration S] [--seed N] [--fast] [--plans FILE]
//! ```
//!
//! `--mavlink` connects the SITL to a ground station (QGroundControl:
//! `127.0.0.1:14550`); it runs in real time (accelerated with `--fast`),
//! indefinitely if `--duration` is not given. The joystick arrives via `MANUAL_CONTROL`; arm,
//! mode and landing commands via `COMMAND_LONG`/`SET_MODE`. `--plans FILE`
//! keeps the mission, fence and rally plans in `FILE` and loads them at
//! start, as a board keeps them on its parameter store's medium (ADR-0057
//! NP1); without it they last as long as the run.
//!
//! `--external` waits for an external simulator adapter (`oxi-simlink`, e.g. JSBSim) at `ADDR`
//! (e.g. `127.0.0.1:9002`) and flies the built-in profile: arm →
//! 5 m in PositionHold → hold 15 s → descend → disarm. `--expect-hover` exits with
//! code 1 if the criteria are not met (CI gate). With `--vehicle flying-wing`
//! the core boots as the flying wing and flies the plane profile instead
//! (ADR-0052 FW7: hand launch, Stabilize, a roll and a pitch step, the RC-loss
//! circle; `sim_runner::external_plane`); `--expect-plane` checks it.
//!
//! `--vehicle plane` (the 1 kg conventional trainer) or `flying-wing`
//! (ADR-0052 FW4) flies the plane plant in the free run: thrown level at
//! 12 m/s from `--alt` (20 m if not given), the core disarmed, so the
//! surfaces rest at their trim and it glides down. The quad stays the
//! default and is unchanged.
//!
//! The flags give a single free run. `--scenario` runs a TOML scenario
//! file (or all `.toml` files in a directory) and reports the
//! checks: exit 0 all passed, 1 at least one check failed, 2 unreadable or
//! invalid scenario. `--log` writes the input-complete log (in a scenario only with a single
//! file); `replay FILE` re-runs it in the core.

use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use sim_runner::{Sim, SimConfig, external, external_plane, mavlink_link, scenario};

const USAGE: &str =
    "usage: sim-runner [--duration S] [--seed N] [--alt M] [--log FILE] [--log-out-every N] [--vehicle quad|plane|flying-wing]
       sim-runner --scenario FILE|DIR [--log FILE]
       sim-runner --external ADDR [--log FILE] [--expect-hover]
       sim-runner --external ADDR --vehicle flying-wing [--log FILE] [--expect-plane]
       sim-runner --mavlink GCS_ADDR [--duration S] [--seed N] [--fast] [--plans FILE]";

struct Args {
    cfg: SimConfig,
    log: Option<PathBuf>,
    /// Outputs in the log every N steps (ADR-0013 thinning; default 1).
    log_out_every: u64,
    scenario: Option<PathBuf>,
    external: Option<std::net::SocketAddr>,
    expect_hover: bool,
    expect_plane: bool,
    mavlink: Option<std::net::SocketAddr>,
    /// `--plans`: where the plans are kept (`--mavlink` only).
    plans: Option<PathBuf>,
    fast: bool,
    duration_given: bool,
}

fn parse() -> Result<Args, String> {
    let mut cfg = SimConfig::default();
    let mut log = None;
    let mut log_out_every = 1;
    let mut scenario = None;
    let mut external = None;
    let mut expect_hover = false;
    let mut expect_plane = false;
    let mut seed_or_alt_or_duration = false;
    let mut mavlink = None;
    let mut plans = None;
    let mut fast = false;
    let mut duration_given = false;
    let mut free_flags = false;
    let mut alt_given = false;
    let mut plane = None;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| format!("missing value for {a}"));
        free_flags |= matches!(a.as_str(), "--duration" | "--seed" | "--alt" | "--vehicle");
        alt_given |= a == "--alt";
        seed_or_alt_or_duration |= matches!(a.as_str(), "--duration" | "--seed" | "--alt");
        duration_given |= a == "--duration";
        match a.as_str() {
            "--duration" => {
                cfg.duration_s = val()?.parse().map_err(|e| format!("--duration: {e}"))?
            }
            "--seed" => cfg.seed = val()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--alt" => cfg.initial_alt_m = val()?.parse().map_err(|e| format!("--alt: {e}"))?,
            "--log" => log = Some(PathBuf::from(val()?)),
            "--log-out-every" => {
                log_out_every = val()?
                    .parse()
                    .map_err(|_| "--log-out-every: a positive integer".to_string())?;
            }
            "--scenario" => scenario = Some(PathBuf::from(val()?)),
            "--external" => {
                external = Some(val()?.parse().map_err(|e| format!("--external: {e}"))?);
            }
            "--expect-hover" => expect_hover = true,
            "--expect-plane" => expect_plane = true,
            "--mavlink" => {
                mavlink = Some(val()?.parse().map_err(|e| format!("--mavlink: {e}"))?);
            }
            "--fast" => fast = true,
            "--plans" => plans = Some(PathBuf::from(val()?)),
            "--vehicle" => {
                plane = match val()?.as_str() {
                    "quad" => None,
                    "plane" => Some(sim_vehicles::plane::PlaneParams::trainer_1kg()),
                    "flying-wing" => Some(sim_vehicles::plane::PlaneParams::flying_wing_800g()),
                    v => return Err(format!("--vehicle: quad, plane or flying-wing, not {v}")),
                };
            }
            "-h" | "--help" => return Err(USAGE.into()),
            _ => return Err(format!("unknown argument: {a}\n{USAGE}")),
        }
    }
    if scenario.is_some() && free_flags {
        return Err(
            "--scenario cannot be combined with --duration/--seed/--alt: the run is defined in the scenario"
                .into(),
        );
    }
    if external.is_some() {
        // The JSBSim wing (`oxiwing`) is a flying wing: the core must mix
        // for that layout, so no other plane flies the external profile.
        let ok = match plane {
            Some(p) => p.airframe.code == 1 && !expect_hover,
            None => !expect_plane,
        };
        // `--vehicle` is a free-run flag too: only the rest refuse the external run.
        if seed_or_alt_or_duration || scenario.is_some() || !ok {
            return Err(
                "--external takes --log and --expect-hover, or --vehicle flying-wing, --log and --expect-plane"
                    .into(),
            );
        }
    }
    if plans.is_some() && mavlink.is_none() {
        return Err("--plans goes with --mavlink".into());
    }
    if plane.is_some() && mavlink.is_some() {
        return Err("--vehicle plane and flying-wing are for the free run".into());
    }
    if plane.is_some() {
        cfg.plane = plane;
        cfg.initial_speed_mps = PLANE_THROW_MPS;
        if !alt_given {
            cfg.initial_alt_m = PLANE_ALT_M;
        }
    }
    Ok(Args {
        log_out_every,
        cfg,
        log,
        scenario,
        external,
        expect_hover,
        expect_plane,
        mavlink,
        plans,
        fast,
        duration_given,
    })
}

/// The free run's plane: thrown at this speed, m/s ...
const PLANE_THROW_MPS: f32 = 12.0;
/// ... from this height when `--alt` is not given, m.
const PLANE_ALT_M: f32 = 20.0;

fn main() -> ExitCode {
    let a = match parse() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(gcs) = a.mavlink {
        let duration = a.duration_given.then_some(a.cfg.duration_s);
        eprintln!(
            "MAVLink: telemetry to {gcs}, {} run",
            if a.fast { "accelerated" } else { "real-time" }
        );
        return match mavlink_link::run(Sim::new(a.cfg), gcs, !a.fast, duration, a.plans) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("MAVLink connection error: {e}");
                ExitCode::from(2)
            }
        };
    }
    if let Some(addr) = a.external {
        if let Some(p) = &a.cfg.plane {
            return run_external_plane(addr, p, a.log.as_deref(), a.expect_plane);
        }
        return run_external(addr, a.log.as_deref(), a.expect_hover);
    }
    match a.scenario {
        Some(p) => run_scenarios(&p, a.log.as_deref()),
        None => run_free(a.cfg, a.log.as_deref(), a.log_out_every),
    }
}

fn run_external_plane(
    addr: std::net::SocketAddr,
    p: &sim_vehicles::plane::PlaneParams,
    log: Option<&Path>,
    expect: bool,
) -> ExitCode {
    let w = match log.map(open_log).transpose() {
        Ok(w) => w,
        Err(e) => {
            eprintln!("could not open log: {e}");
            return ExitCode::from(2);
        }
    };
    eprintln!("waiting for external simulator: {addr}");
    let idle = std::time::Duration::from_secs(10);
    let s = match external_plane::run_external_plane(addr, p, w, idle) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("connection error: {e}");
            return ExitCode::from(2);
        }
    };
    let span = |s: external_plane::Span| format!("{:.1} .. {:.1}°", s.0, s.1);
    println!("frames             : {} (to {:.1} s)", s.frames, s.end_s);
    if s.rejected > 0 {
        println!("rejected packets   : {}", s.rejected);
    }
    println!("arm / Stabilize    : {} / {}", s.armed, s.stabilize);
    println!(
        "altitude           : {:.1} .. {:.1} m after the throw",
        s.min_alt_m, s.max_alt_m
    );
    println!(
        "level              : roll {}, pitch {}",
        span(s.level_roll),
        span(s.level_pitch)
    );
    println!("roll step bank     : {}", span(s.bank));
    println!("level after it     : roll {}", span(s.relevel_roll));
    println!("pitch step         : {}", span(s.pitch_up));
    println!(
        "launch detection   : motor {:.2} in the hand, {:.2} after the throw",
        s.motor_held, s.motor_thrown
    );
    let m = |s: external_plane::Span| format!("{:.1} .. {:.1} m", s.0, s.1);
    println!(
        "AltHold            : entered at {:?} m, hold {}, climb {}",
        s.althold_alt_m.map(|h| (h * 10.0).round() / 10.0),
        m(s.hold_dev),
        m(s.climb_dev)
    );
    println!(
        "RC-loss circle     : roll {} in {:?}",
        span(s.circle_roll),
        s.circle_mode
    );
    if !expect {
        return ExitCode::SUCCESS;
    }
    let f = s.failures();
    if f.is_empty() {
        println!("result             : passed");
        ExitCode::SUCCESS
    } else {
        for x in &f {
            println!("FAILED: {x}");
        }
        ExitCode::from(1)
    }
}

fn run_external(addr: std::net::SocketAddr, log: Option<&Path>, expect: bool) -> ExitCode {
    let w = match log.map(open_log).transpose() {
        Ok(w) => w,
        Err(e) => {
            eprintln!("could not open log: {e}");
            return ExitCode::from(2);
        }
    };
    let prof = external::HoverProfile::default();
    eprintln!("waiting for external simulator: {addr}");
    let s = match external::run_external(addr, prof, w, std::time::Duration::from_secs(10)) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("connection error: {e}");
            return ExitCode::from(2);
        }
    };
    println!("frames             : {}", s.frames);
    if s.rejected > 0 {
        println!(
            "rejected packets   : {} (first: {:?})",
            s.rejected, s.first_reject
        );
    }
    println!("arm / PositionHold : {} / {}", s.armed, s.poshold);
    println!("max altitude       : {:.2} m", s.max_alt_m);
    println!(
        "hold deviation     : {:.3} m (horizontal {:.3} m)",
        s.hold_dev_m, s.hold_horiz_m
    );
    println!("max tilt while holding: {:.2}°", s.hold_tilt_deg);
    match s.touchdown_mps {
        Some(v) => println!("touchdown speed    : {v:.2} m/s"),
        None => println!("touchdown speed    : none"),
    }
    println!("final mode         : {:?}", s.final_mode);
    if !expect {
        return ExitCode::SUCCESS;
    }
    let f = s.hover_failures(&prof);
    if f.is_empty() {
        println!("result             : passed");
        ExitCode::SUCCESS
    } else {
        for x in &f {
            println!("FAILED: {x}");
        }
        ExitCode::from(1)
    }
}

fn open_log(p: &Path) -> std::io::Result<Box<dyn std::io::Write>> {
    Ok(Box::new(BufWriter::new(File::create(p)?)))
}

fn run_scenarios(path: &Path, log: Option<&Path>) -> ExitCode {
    let files = match scenario::collect(path) {
        Ok(f) if f.is_empty() => {
            eprintln!("{}: no scenario file", path.display());
            return ExitCode::from(2);
        }
        Ok(f) => f,
        Err(e) => {
            eprintln!("{}: {e}", path.display());
            return ExitCode::from(2);
        }
    };
    if log.is_some() && files.len() > 1 {
        eprintln!("--log can only be used with a single scenario file");
        return ExitCode::from(2);
    }
    let (mut failed, mut invalid) = (Vec::new(), Vec::new());
    for f in &files {
        let sc = match scenario::load(f) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{}: invalid scenario: {e}", f.display());
                invalid.push(f);
                continue;
            }
        };
        let w = match log.map(open_log).transpose() {
            Ok(w) => w,
            Err(e) => {
                eprintln!("could not open log: {e}");
                return ExitCode::from(2);
            }
        };
        match scenario::run(&sc, w) {
            Ok(r) => {
                print!("{}: {r}", f.display());
                match r.verdict() {
                    scenario::Verdict::Passed => {}
                    scenario::Verdict::Failed => failed.push(f),
                    // The checks looked at nothing that could have failed
                    // them: not a pass, and not the core's failure.
                    scenario::Verdict::NoEvidence => {
                        eprintln!(
                            "{}: invalid scenario: a check without evidence",
                            f.display()
                        );
                        invalid.push(f);
                    }
                }
            }
            Err(e) => {
                eprintln!("{}: could not write log: {e}", f.display());
                invalid.push(f);
            }
        }
    }
    println!(
        "
{} scenarios: {} passed, {} failed, {} invalid",
        files.len(),
        files.len() - failed.len() - invalid.len(),
        failed.len(),
        invalid.len()
    );
    if !invalid.is_empty() {
        ExitCode::from(2)
    } else if !failed.is_empty() {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn run_free(cfg: SimConfig, log: Option<&Path>, log_out_every: u64) -> ExitCode {
    let mut sim = Sim::new(cfg);
    if let Some(p) = log {
        let opened = open_log(p).and_then(|w| sim.set_log(w));
        if let Err(e) = opened {
            eprintln!("{}: {e}", p.display());
            return ExitCode::FAILURE;
        }
        sim.set_log_outputs_every(log_out_every);
    }
    let wall = Instant::now();
    let s = sim.run();
    let wall_s = wall.elapsed().as_secs_f32();
    if let Err(e) = sim.finish_log() {
        eprintln!("could not write log: {e}");
        return ExitCode::FAILURE;
    }

    println!(
        "simulated time     : {:.3} s ({} steps)",
        s.sim_time_s, s.steps
    );
    println!("wall clock         : {wall_s:.3} s");
    if wall_s > 0.0 {
        println!(
            "speedup            : {:.0}x real time",
            s.sim_time_s / wall_s
        );
    }
    println!("max altitude       : {:.2} m", s.max_alt_m);
    match s.touchdown {
        Some((t, v)) => println!("touchdown          : t = {t:.3} s, impact speed {v:.2} m/s"),
        None => println!("touchdown          : none"),
    }
    println!("samples (imu/baro/gnss/mag): {:?}", s.samples);
    println!(
        "events (info/warning/critical): {:?}, dropped: {}",
        s.events, s.dropped_events
    );
    ExitCode::SUCCESS
}
