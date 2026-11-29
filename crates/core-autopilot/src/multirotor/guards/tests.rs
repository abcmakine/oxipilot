// SPDX-License-Identifier: BSD-3-Clause
//! The crash guards' state machines, one synthetic sample per millisecond.
//! The wiring into the step is in `tests_crash.rs`, the flight in the SITL
//! scenarios (`scenarios/crash/`).

use super::crash::{
    CrashGnd, CrashGuards, IMPACT_JERK_GPS, LAUNCH_WINDOW, NO_TAKEOFF_T, RUNAWAY_T, STEADY_S,
    Sample, Sticks, UPSIDE_T, Verdict,
};
use core_types::{Event, Timestamp, Vec3};

const G: f32 = 9.806_65;
const DEG: f32 = core::f32::consts::PI / 180.0;

fn t(ms: u64) -> Timestamp {
    Timestamp::from_micros(ms * 1000)
}

const fn sticks(roll: f32, throttle: f32) -> Option<Sticks> {
    Some(Sticks {
        roll,
        pitch: 0.0,
        yaw: 0.0,
        throttle,
    })
}

/// Level, still, landed, at idle, the sticks at rest.
fn rest(ms: u64) -> Sample {
    Sample {
        t: t(ms),
        dt_s: 0.001,
        landed: true,
        torque: Vec3::ZERO,
        thrust: 0.0,
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        tilt_rad: 0.0,
        sticks: sticks(0.0, 0.0),
    }
}

/// Armed at 0; steps `from..to` ms of `f(ms)`; the first verdict that is
/// not `Continue`, with its time.
fn run(
    g: &mut CrashGuards,
    gnd: CrashGnd,
    from: u64,
    to: u64,
    f: impl Fn(u64) -> Sample,
) -> Option<(u64, Verdict)> {
    (from..to).find_map(|ms| match g.step(&f(ms), gnd) {
        Verdict::Continue => None,
        v => Some((ms, v)),
    })
}

fn armed() -> CrashGuards {
    let mut g = CrashGuards::new();
    g.arm(t(0));
    g
}

/// On the ground, the rate loop at full roll torque and the vehicle
/// turning at `rate` about roll.
fn tipping(ms: u64, rate: f32) -> Sample {
    Sample {
        torque: Vec3::new(1.0, 0.0, 0.0),
        gyro_rps: Vec3::new(rate, 0.0, 0.0),
        ..rest(ms)
    }
}

#[test]
fn a_saturated_axis_that_turns_for_75_ms_is_a_runaway() {
    let mut g = armed();
    let v = run(&mut g, CrashGnd::Off, 0, 200, |ms| tipping(ms, 30.0 * DEG));
    let ms = u64::try_from(RUNAWAY_T.as_micros() / 1000).unwrap();
    assert_eq!(
        v,
        Some((ms, Verdict::Disarm(Event::RunawayTakeoff { axis: 0 })))
    );
}

#[test]
fn a_bench_without_propellers_never_trips_the_runaway_guard() {
    // Full torque on every axis for 10 s, the vehicle held still (it does
    // not turn faster than the gyro's noise).
    let mut g = armed();
    let v = run(&mut g, CrashGnd::Off, 0, 10_000, |ms| Sample {
        torque: Vec3::new(1.0, -1.0, 1.0),
        gyro_rps: Vec3::new(10.0 * DEG, -10.0 * DEG, 40.0 * DEG),
        ..rest(ms)
    });
    assert_eq!(v, None);
    assert!(g.runaway_active());
}

#[test]
fn a_turn_the_rate_loop_is_not_fighting_is_no_runaway() {
    // A commanded flip: fast, with half the torque.
    let mut g = armed();
    let v = run(&mut g, CrashGnd::Off, 0, 2000, |ms| Sample {
        torque: Vec3::new(0.5, 0.0, 0.0),
        gyro_rps: Vec3::new(600.0 * DEG, 0.0, 0.0),
        ..rest(ms)
    });
    assert_eq!(v, None);
}

#[test]
fn yaw_needs_50_deg_per_s_and_a_break_starts_the_time_again() {
    let mut g = armed();
    let yaw = |ms, rate: f32| Sample {
        torque: Vec3::new(0.0, 0.0, -0.7),
        gyro_rps: Vec3::new(0.0, 0.0, rate),
        ..rest(ms)
    };
    assert_eq!(
        run(&mut g, CrashGnd::Off, 0, 1000, |ms| yaw(ms, -40.0 * DEG)),
        None
    );
    // 70 ms, one still step, 70 ms: never 75 in a row.
    let v = run(&mut g, CrashGnd::Off, 1000, 1141, |ms| {
        if ms == 1070 {
            rest(ms)
        } else {
            yaw(ms, -60.0 * DEG)
        }
    });
    assert_eq!(v, None);
    let v = run(&mut g, CrashGnd::Off, 1141, 1300, |ms| yaw(ms, -60.0 * DEG));
    assert_eq!(
        v,
        Some((
            1071 + 75,
            Verdict::Disarm(Event::RunawayTakeoff { axis: 2 })
        ))
    );
}

/// Flying at `thrust` with the roll stick at `stick` and a small torque.
fn steady(ms: u64, thrust: f32, stick: f32) -> Sample {
    Sample {
        landed: false,
        thrust,
        torque: Vec3::new(0.05, -0.05, 0.05),
        sticks: sticks(stick, thrust),
        ..rest(ms)
    }
}

/// Steps of `f` until the runaway guard deactivates; the time it took, ms.
fn deactivates(f: impl Fn(u64) -> Sample) -> Option<u64> {
    let mut g = armed();
    (0..3000).find(|&ms| {
        let _ = g.step(&f(ms), CrashGnd::Off);
        !g.runaway_active()
    })
}

#[test]
fn steady_flight_switches_the_runaway_guard_off_for_the_arm() {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test"
    )]
    let half = (STEADY_S * 1000.0) as u64;
    // About `ms` (a sum of steps in f32 may take one more).
    let near = |v: Option<u64>, ms: u64| v.is_some_and(|v| v + 1 >= ms && v <= ms + 1);
    // 40 % thrust alone, or 20 % with a stick at 15 %: 500 ms.
    assert!(near(deactivates(|ms| steady(ms, 0.4, 0.0)), half));
    assert!(near(deactivates(|ms| steady(ms, 0.2, 0.15)), half));
    // From 75 % it counts double.
    assert!(near(deactivates(|ms| steady(ms, 0.8, 0.0)), half / 2));
    // 20 % without a stick, or with an axis at 10 % torque: never.
    assert_eq!(deactivates(|ms| steady(ms, 0.3, 0.1)), None);
    assert_eq!(
        deactivates(|ms| Sample {
            torque: Vec3::new(0.0, 0.1, 0.0),
            ..steady(ms, 0.5, 0.0)
        }),
        None
    );
    // Once off, a runaway pattern does nothing until the next arm.
    let mut g = armed();
    let _ = run(&mut g, CrashGnd::Off, 0, 600, |ms| steady(ms, 0.5, 0.0));
    assert!(!g.runaway_active());
    assert_eq!(
        run(&mut g, CrashGnd::Off, 600, 1000, |ms| tipping(ms, 1.0)),
        None
    );
    g.arm(t(1000));
    assert!(g.runaway_active());
    assert!(run(&mut g, CrashGnd::Off, 1000, 1200, |ms| tipping(ms, 1.0)).is_some());
}

#[test]
fn no_take_off_within_10_s_disarms_from_crash_gnd_1() {
    let limit = u64::try_from(NO_TAKEOFF_T.as_micros() / 1000).unwrap();
    let mut g = armed();
    assert_eq!(run(&mut g, CrashGnd::Off, 0, 20_000, rest), None);
    for gnd in [
        CrashGnd::NoTakeoff,
        CrashGnd::Landing,
        CrashGnd::LandingDisarm,
    ] {
        let mut g = armed();
        assert_eq!(
            run(&mut g, gnd, 0, 20_000, rest),
            Some((limit, Verdict::Disarm(Event::NoTakeoff))),
            "{gnd:?}"
        );
    }
    // Off the ground at 5 s (and back down): no disarm for it.
    let mut g = armed();
    let v = run(&mut g, CrashGnd::NoTakeoff, 0, 20_000, |ms| Sample {
        landed: !(5000..6000).contains(&ms),
        ..rest(ms)
    });
    assert_eq!(v, None);
}

/// Flown, descending with the sticks at rest; at `at` ms the specific
/// force jumps by `jump_g` along body z (the floor stops the vehicle).
fn landing(ms: u64, at: u64, jump_g: f32) -> Sample {
    let az = if ms >= at { -G * (1.0 + jump_g) } else { -G };
    Sample {
        landed: false,
        accel_mps2: Vec3::new(0.0, 0.0, az),
        ..rest(ms)
    }
}

/// Armed, off the ground at 0 ms.
fn flown() -> CrashGuards {
    let mut g = armed();
    assert_eq!(
        g.step(
            &Sample {
                landed: false,
                ..rest(0)
            },
            CrashGnd::Landing
        ),
        Verdict::Continue
    );
    g
}

fn impact(v: Option<(u64, Verdict)>) -> Option<bool> {
    match v {
        Some((_, Verdict::LatchLanded(Event::Impact { disarmed, jerk_gps })))
        | Some((_, Verdict::Disarm(Event::Impact { disarmed, jerk_gps }))) => {
            assert!(f32::from(jerk_gps) > IMPACT_JERK_GPS);
            Some(disarmed)
        }
        _ => None,
    }
}

#[test]
fn an_impact_latches_landed_at_2_and_disarms_at_3() {
    let mut g = flown();
    let v = run(&mut g, CrashGnd::Landing, 1, 2000, |ms| {
        landing(ms, 1000, 10.0)
    });
    assert!(matches!(v, Some((1000, Verdict::LatchLanded(_)))), "{v:?}");
    assert_eq!(impact(v), Some(false));
    let mut g = flown();
    let v = run(&mut g, CrashGnd::LandingDisarm, 1, 2000, |ms| {
        landing(ms, 1000, 10.0)
    });
    assert_eq!(impact(v), Some(true));
    // At 0 and 1 an impact is nothing.
    for gnd in [CrashGnd::Off, CrashGnd::NoTakeoff] {
        let mut g = flown();
        assert_eq!(
            run(&mut g, gnd, 1, 2000, |ms| landing(ms, 1000, 10.0)),
            None
        );
    }
}

#[test]
fn a_normal_landing_is_no_impact_at_3() {
    // A touchdown at walking pace: the specific force rises by 1.5 g over
    // 50 ms, then settles back to 1 g.
    let mut g = flown();
    let v = run(&mut g, CrashGnd::LandingDisarm, 1, 3000, |ms| {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let extra = match ms {
            1000..1050 => 1.5 * (ms - 1000) as f32 / 50.0,
            1050..1100 => 1.5 * (1100 - ms) as f32 / 50.0,
            _ => 0.0,
        };
        Sample {
            accel_mps2: Vec3::new(0.0, 0.0, -G * (1.0 + extra)),
            ..landing(ms, u64::MAX, 0.0)
        }
    });
    assert_eq!(v, None);
}

#[test]
fn an_impact_needs_a_take_off_the_sticks_at_rest_and_the_air() {
    // Never off the ground (a bump while armed on the floor).
    let mut g = armed();
    let v = run(&mut g, CrashGnd::LandingDisarm, 1, 2000, |ms| Sample {
        landed: true,
        ..landing(ms, 1000, 10.0)
    });
    assert_eq!(v, None);
    // A stick out, the throttle up, no RC, already landed.
    for f in [
        (|ms| Sample {
            sticks: sticks(0.1, 0.0),
            ..landing(ms, 1000, 10.0)
        }) as fn(u64) -> Sample,
        |ms| Sample {
            sticks: sticks(0.0, 0.1),
            ..landing(ms, 1000, 10.0)
        },
        |ms| Sample {
            sticks: None,
            ..landing(ms, 1000, 10.0)
        },
        |ms| Sample {
            landed: ms >= 500,
            ..landing(ms, 1000, 10.0)
        },
    ] {
        let mut g = flown();
        assert_eq!(run(&mut g, CrashGnd::LandingDisarm, 1, 2000, f), None);
    }
}

/// Lying on its back on the floor, throttle at the bottom.
fn on_its_back(ms: u64) -> Sample {
    Sample {
        landed: false,
        tilt_rad: 170.0 * DEG,
        accel_mps2: Vec3::new(0.0, 0.0, G),
        gyro_rps: Vec3::new(3.0 * DEG, 0.0, 0.0),
        ..rest(ms)
    }
}

#[test]
fn lying_upside_down_for_1_s_disarms_from_crash_gnd_2() {
    let hold = u64::try_from(UPSIDE_T.as_micros() / 1000).unwrap();
    for gnd in [CrashGnd::Landing, CrashGnd::LandingDisarm] {
        let mut g = flown();
        assert_eq!(
            run(&mut g, gnd, 1, 3000, on_its_back),
            Some((1 + hold, Verdict::Disarm(Event::UpsideDown))),
            "{gnd:?}"
        );
    }
    for gnd in [CrashGnd::Off, CrashGnd::NoTakeoff] {
        let mut g = flown();
        assert_eq!(run(&mut g, gnd, 1, 3000, on_its_back), None);
    }
    // Throttle up, turning, falling (no 1 g): not lying there.
    for f in [
        (|ms| Sample {
            sticks: sticks(0.0, 0.2),
            ..on_its_back(ms)
        }) as fn(u64) -> Sample,
        |ms| Sample {
            gyro_rps: Vec3::new(0.0, 30.0 * DEG, 0.0),
            ..on_its_back(ms)
        },
        |ms| Sample {
            accel_mps2: Vec3::new(0.0, 0.0, 0.2 * G),
            ..on_its_back(ms)
        },
        |ms| Sample {
            sticks: None,
            ..on_its_back(ms)
        },
        |ms| Sample {
            tilt_rad: f32::NAN,
            ..on_its_back(ms)
        },
    ] {
        let mut g = flown();
        assert_eq!(run(&mut g, CrashGnd::Landing, 1, 3000, f), None);
    }
}

#[test]
fn a_flip_at_zero_throttle_in_manual_is_not_upside_down() {
    // A full roll in 0.5 s at 720 deg/s, the throttle stick at the bottom
    // (airmode keeps the torque), then level flight; twice.
    let mut g = flown();
    let v = run(&mut g, CrashGnd::LandingDisarm, 1, 4000, |ms| {
        let phase = ms % 2000;
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let (tilt, rate) = if phase < 500 {
            let a = 720.0 * DEG * phase as f32 / 1000.0;
            (libm::acosf(libm::cosf(a)), 720.0 * DEG)
        } else {
            (0.0, 0.0)
        };
        Sample {
            tilt_rad: tilt,
            gyro_rps: Vec3::new(rate, 0.0, 0.0),
            torque: Vec3::new(0.3, 0.0, 0.0),
            ..landing(ms, u64::MAX, 0.0)
        }
    });
    assert_eq!(v, None);
}

#[test]
fn the_launch_window_runs_until_4_s_after_the_take_off() {
    let w = u64::try_from(LAUNCH_WINDOW.as_micros() / 1000).unwrap();
    let mut g = CrashGuards::new();
    assert!(g.in_launch_window(t(0)));
    g.arm(t(0));
    // 20 s on the ground: still in it.
    let _ = run(&mut g, CrashGnd::Off, 0, 20_000, rest);
    assert!(g.in_launch_window(t(20_000)));
    let _ = g.step(
        &Sample {
            landed: false,
            ..rest(20_000)
        },
        CrashGnd::Off,
    );
    assert!(g.in_launch_window(t(20_000 + w - 1)));
    assert!(!g.in_launch_window(t(20_000 + w)));
    // Landing again does not open it again.
    let _ = g.step(&rest(30_000), CrashGnd::Off);
    assert!(!g.in_launch_window(t(30_001)));
}
