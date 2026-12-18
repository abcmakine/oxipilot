// SPDX-License-Identifier: BSD-3-Clause
//! Judging a run: what each check accumulates over the steps and the
//! verdict it comes to.

use core_types::FlightMode;
use sim_physics::V3;
use sim_sensors::GeoOrigin;

use crate::StepRecord;

use super::*;

/// Measurements accumulated in a check's window.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Acc {
    steps: u64,
    count: u64,
    max: Option<f32>,
    min: Option<f32>,
    touchdown: Option<(f32, f32)>,
    mode_violation: Option<(f32, FlightMode)>,
    last_mode: Option<FlightMode>,
    /// Horizontal position and heading at the start of the window.
    start: Option<(f32, f32, f32)>,
    /// Distance from home at the first touchdown in the window, m.
    touchdown_home: Option<f32>,
    /// Sum of the distances `mean_home_dist_m` averages, m.
    sum: f64,
    /// `after_touchdown_s`: when the touchdown that opens the window was
    /// seen, s.
    touched_s: Option<f32>,
    /// True altitude when the vehicle was armed (the core's height is
    /// measured from there), m.
    armed_alt_m: Option<f32>,
}

/// True heading of the body x axis, degrees.
fn true_yaw_deg(b: &sim_physics::BodyState) -> f32 {
    let x = b.att.rotate(V3::new(1.0, 0.0, 0.0));
    x.y.atan2(x.x).to_degrees()
}

/// `d` wrapped into `[-180, 180]`, degrees.
fn wrap_deg(mut d: f32) -> f32 {
    if d > 180.0 {
        d -= 360.0;
    } else if d < -180.0 {
        d += 360.0;
    }
    d
}

/// Horizontal error of the core's position estimate, m: the true position
/// is moved into the estimator's frame (its local origin is its first GNSS
/// solution, not the simulation origin).
#[allow(
    clippy::cast_precision_loss,
    reason = "the origin differences are small"
)]
fn position_error_m(rec: &StepRecord, origin: &GeoOrigin) -> f32 {
    let s = &rec.outputs.state;
    let m_per_1e7 = 6_378_137.0 * core::f32::consts::PI / 180.0 * 1e-7;
    let lat0 = (origin.lat_1e7 as f32 * 1e-7).to_radians();
    let dn = (s.origin_lat_1e7 - origin.lat_1e7) as f32 * m_per_1e7;
    let de = (s.origin_lon_1e7 - origin.lon_1e7) as f32 * m_per_1e7 * lat0.cos();
    let p = rec.truth.pos_ned_m;
    let (en, ee) = (p.x - dn - s.pos_ned_m.x, p.y - de - s.pos_ned_m.y);
    (en * en + ee * ee).sqrt()
}

/// Heading of the core's attitude estimate, degrees.
fn estimated_yaw_deg(q: &core_types::Quat) -> f32 {
    (2.0 * (q.w * q.z + q.x * q.y))
        .atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        .to_degrees()
}

/// The larger of the two, and `NaN` once either is: `f32::max` drops a
/// `NaN`, which would let a sample that is not a number pass every bound.
/// A `NaN` measurement is in no range, so the check fails.
fn fmax(a: Option<f32>, b: f32) -> Option<f32> {
    Some(match a {
        Some(a) if a.is_nan() || b.is_nan() => f32::NAN,
        Some(a) => a.max(b),
        None => b,
    })
}

/// The horizontal distance of `p` (north, east) from the segment
/// `[n0, e0, n1, e1]`, m.
fn segment_dist_m(p: [f32; 2], l: [f32; 4]) -> f32 {
    let (a, d) = ([l[0], l[1]], [l[2] - l[0], l[3] - l[1]]);
    let len2 = d[0] * d[0] + d[1] * d[1];
    let k = if len2 > 0.0 {
        (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - k * d[0]).hypot(p[1] - a[1] - k * d[1])
}

/// As [`fmax`], the smaller.
fn fmin(a: Option<f32>, b: f32) -> Option<f32> {
    Some(match a {
        Some(a) if a.is_nan() || b.is_nan() => f32::NAN,
        Some(a) => a.min(b),
        None => b,
    })
}

/// The always-on check (DL255): what in this step is not a finite number
/// (`None`: nothing). A core that commands `NaN` for one step, or a plant
/// state that left the numbers, is a failed run whatever the scenario
/// asserts: the plant reads a `NaN` command as zero and no bound sees it.
pub(super) fn non_finite(rec: &StepRecord) -> Option<String> {
    let a = &rec.outputs.actuators;
    let b = &rec.truth;
    let v3 = |v: V3| v.x.is_finite() && v.y.is_finite() && v.z.is_finite();
    let what = if let Some(i) = a.motors.iter().position(|m| !m.is_finite()) {
        format!("motor command {i} is {}", a.motors[i])
    } else if let Some(i) = a.servos.iter().position(|s| !s.is_finite()) {
        format!("servo command {i} is {}", a.servos[i])
    } else if !v3(b.pos_ned_m) {
        "the true position is not finite".to_owned()
    } else if !v3(b.vel_ned_mps) {
        "the true velocity is not finite".to_owned()
    } else if !v3(b.omega_body_rps) {
        "the true body rate is not finite".to_owned()
    } else if ![b.att.w, b.att.x, b.att.y, b.att.z]
        .iter()
        .all(|q| q.is_finite())
    {
        "the true attitude is not finite".to_owned()
    } else {
        return None;
    };
    #[allow(clippy::cast_precision_loss, reason = "the time is small")]
    let t_s = rec.t_us as f32 * 1e-6;
    Some(format!("at t = {t_s:.3} s {what}"))
}

impl Acc {
    #[allow(clippy::cast_precision_loss, reason = "the time is small")]
    pub(super) fn update(&mut self, a: &Assert, rec: &StepRecord, origin: &GeoOrigin) {
        let t_s = rec.t_us as f32 * 1e-6;
        if !rec.outputs.is_armed() {
            self.armed_alt_m = None;
        } else if self.armed_alt_m.is_none() {
            self.armed_alt_m = Some(rec.truth.altitude_m());
        }
        if !a.in_window(t_s) {
            return;
        }
        if let Some(d) = a.after_touchdown_s {
            if self.touched_s.is_none() && rec.impact_speed_mps.is_some() {
                self.touched_s = Some(t_s);
            }
            if self.touched_s.is_none_or(|at| t_s < at + d) {
                return;
            }
        }
        let o = &rec.outputs;
        self.steps += 1;
        self.last_mode = Some(o.mode);
        match a.check {
            Check::Mode => {
                if self.mode_violation.is_none()
                    && a.equals.is_some_and(|m| m != ModeName::of(o.mode))
                {
                    self.mode_violation = Some((t_s, o.mode));
                }
            }
            Check::Events => {
                let n = o
                    .events
                    .iter()
                    .filter(|(_, e)| {
                        a.event.is_none_or(|x| x == EventName::of(e))
                            && a.severity
                                .is_none_or(|x| x == SeverityName::of(e.severity()))
                    })
                    .count();
                self.count += n as u64;
            }
            Check::DroppedEvents => self.count += u64::from(o.events.dropped()),
            Check::Samples => {
                if let Some(s) = a.sensor {
                    self.count += u64::from(rec.sampled[s.index()]);
                }
            }
            Check::MaxAltM => self.max = fmax(self.max, rec.truth.altitude_m()),
            Check::MinAltM => self.min = fmin(self.min, rec.truth.altitude_m()),
            Check::TouchdownTimeS | Check::TouchdownSpeedMps | Check::NoTouchdown => {
                if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
                    self.touchdown = Some((t_s, v));
                }
            }
            Check::MaxMotorCmd => {
                self.max = o.actuators.motors.iter().fold(self.max, |m, &x| fmax(m, x));
            }
            Check::MaxDriftM | Check::MaxYawChangeDeg => {
                let b = &rec.truth;
                let yaw = true_yaw_deg(b);
                let (x0, y0, yaw0) = *self
                    .start
                    .get_or_insert((b.pos_ned_m.x, b.pos_ned_m.y, yaw));
                let v = if a.check == Check::MaxDriftM {
                    let (dx, dy) = (b.pos_ned_m.x - x0, b.pos_ned_m.y - y0);
                    (dx * dx + dy * dy).sqrt()
                } else {
                    wrap_deg(yaw - yaw0).abs()
                };
                self.max = fmax(self.max, v);
            }
            Check::MaxHomeDistM | Check::MinHomeDistM | Check::MeanHomeDistM => {
                let p = rec.truth.pos_ned_m;
                let [n, e] = a.point_ne_m.unwrap_or([0.0; 2]);
                let d = (p.x - n).hypot(p.y - e);
                match a.check {
                    Check::MaxHomeDistM => self.max = fmax(self.max, d),
                    Check::MinHomeDistM => self.min = fmin(self.min, d),
                    _ => {
                        self.sum += f64::from(d);
                        self.count += 1;
                    }
                }
            }
            Check::MaxCrossTrackM => {
                if let Some(l) = a.line_ne_m {
                    let p = rec.truth.pos_ned_m;
                    self.max = fmax(self.max, segment_dist_m([p.x, p.y], l));
                }
            }
            Check::TouchdownHomeDistM => {
                if let (None, Some(_)) = (self.touchdown_home, rec.impact_speed_mps) {
                    let p = rec.truth.pos_ned_m;
                    let [n, e] = a.point_ne_m.unwrap_or([0.0; 2]);
                    self.touchdown_home = Some((p.x - n).hypot(p.y - e));
                }
            }
            Check::MaxPosErrorM => {
                if o.state.flags.horizontal_position_valid {
                    self.max = fmax(self.max, position_error_m(rec, origin));
                }
            }
            Check::MaxHeadingErrorDeg => {
                if o.state.flags.heading_valid {
                    let d = wrap_deg(estimated_yaw_deg(&o.state.att) - true_yaw_deg(&rec.truth));
                    self.max = fmax(self.max, d.abs());
                }
            }
            Check::MaxTiltErrorDeg => {
                if o.state.flags.attitude_valid {
                    let z = V3::new(0.0, 0.0, 1.0);
                    let t = rec.truth.att.rotate_inv(z);
                    let q = &o.state.att;
                    let e = sim_physics::Quat {
                        w: q.w,
                        x: q.x,
                        y: q.y,
                        z: q.z,
                    }
                    .rotate_inv(z);
                    let c = (t.x * e.x + t.y * e.y + t.z * e.z).clamp(-1.0, 1.0);
                    self.max = fmax(self.max, c.acos().to_degrees());
                }
            }
            Check::MaxHeightErrorM => {
                if let (true, Some(a0)) = (o.state.flags.vertical_valid, self.armed_alt_m) {
                    let h = rec.truth.altitude_m() - a0;
                    self.max = fmax(self.max, (o.height_m - h).abs());
                }
            }
            Check::MaxTiltDeg => {
                let z = rec
                    .truth
                    .att
                    .rotate(V3::new(0.0, 0.0, 1.0))
                    .z
                    .clamp(-1.0, 1.0);
                self.max = fmax(self.max, z.acos().to_degrees());
            }
            Check::MaxTiltSpDeg | Check::MaxLateralThrust => {
                if let Some(q) = rec.att_sp {
                    // The world z of the body z axis of a unit quaternion.
                    let z = (1.0 - 2.0 * (q.x * q.x + q.y * q.y)).clamp(-1.0, 1.0);
                    let tilt = z.acos();
                    let v = if a.check == Check::MaxTiltSpDeg {
                        tilt.to_degrees()
                    } else {
                        let n = usize::from(o.actuators.motor_count).min(o.actuators.motors.len());
                        let mean = if n > 0 {
                            o.actuators.motors[..n].iter().sum::<f32>() / n as f32
                        } else {
                            0.0
                        };
                        mean * tilt.sin()
                    };
                    self.max = fmax(self.max, v);
                }
            }
            Check::MaxTiltTorqueNm => {
                let tq = rec.wrench.torque_body_nm;
                self.max = fmax(self.max, tq.x.hypot(tq.y));
            }
            Check::MaxPitchDeg | Check::MinPitchDeg | Check::MaxRollDeg | Check::MinRollDeg => {
                let (roll, pitch) = crate::plane::roll_pitch_deg(rec.truth.att);
                let v = if matches!(a.check, Check::MaxPitchDeg | Check::MinPitchDeg) {
                    pitch
                } else {
                    roll
                };
                if matches!(a.check, Check::MaxPitchDeg | Check::MaxRollDeg) {
                    self.max = fmax(self.max, v);
                } else {
                    self.min = fmin(self.min, v);
                }
            }
            Check::MaxAlphaDeg => {
                if let Some(air) = rec.air {
                    self.max = fmax(self.max, air.alpha_rad.to_degrees());
                }
            }
            Check::MaxAirspeedMps => {
                if let Some(air) = rec.air {
                    self.max = fmax(self.max, air.airspeed_mps);
                }
            }
            Check::MinAirspeedMps => {
                if let Some(air) = rec.air {
                    self.min = fmin(self.min, air.airspeed_mps);
                }
            }
        }
    }

    /// The verdict and the text of the measured value.
    pub(super) fn verdict(&self, a: &Assert) -> (Verdict, String) {
        // No step was looked at: nothing could have failed the check. With
        // `after_touchdown_s` the missing touchdown is itself the failure.
        if self.steps == 0 && a.after_touchdown_s.is_none() {
            return (Verdict::NoEvidence, "no steps in the window".into());
        }
        let (passed, measured) = self.judged(a);
        let v = if passed {
            Verdict::Passed
        } else {
            Verdict::Failed
        };
        (v, measured)
    }

    /// `(passed, text of the measured value)`.
    #[allow(clippy::cast_precision_loss, reason = "the counters are below 2^24")]
    fn judged(&self, a: &Assert) -> (bool, String) {
        if self.steps == 0 {
            return (false, "no steps in the window".into());
        }
        let range = |v: f32| a.min.is_none_or(|m| v >= m) && a.max.is_none_or(|m| v <= m);
        let num = |v: Option<f32>| match v {
            // Small values (torques of a 30 g vehicle) in three figures.
            Some(v) if v != 0.0 && v.abs() < 0.01 => (range(v), format!("{v:.3e}")),
            Some(v) => (range(v), format!("{v:.3}")),
            None => (false, "no measurement".into()),
        };
        match a.check {
            Check::Mode => match (self.mode_violation, self.last_mode) {
                // Every step if a window is given; only the last step otherwise.
                (Some((t, m)), _) if a.from_s.is_some() || a.to_s.is_some() => {
                    (false, format!("at t = {t:.3} s: {:?}", ModeName::of(m)))
                }
                (_, Some(m)) => (
                    a.equals == Some(ModeName::of(m)),
                    format!("{:?}", ModeName::of(m)),
                ),
                (_, None) => (false, "no measurement".into()),
            },
            Check::Events | Check::DroppedEvents | Check::Samples => {
                (range(self.count as f32), self.count.to_string())
            }
            Check::MaxAltM
            | Check::MaxMotorCmd
            | Check::MaxTiltDeg
            | Check::MaxDriftM
            | Check::MaxYawChangeDeg
            | Check::MaxHomeDistM
            | Check::MaxCrossTrackM
            | Check::MaxPosErrorM
            | Check::MaxHeadingErrorDeg
            | Check::MaxTiltErrorDeg
            | Check::MaxHeightErrorM
            | Check::MaxTiltSpDeg
            | Check::MaxLateralThrust
            | Check::MaxTiltTorqueNm
            | Check::MaxPitchDeg
            | Check::MaxRollDeg
            | Check::MaxAlphaDeg
            | Check::MaxAirspeedMps => num(self.max),
            Check::TouchdownHomeDistM => num(self.touchdown_home),
            #[allow(
                clippy::cast_precision_loss,
                clippy::cast_possible_truncation,
                reason = "a mean of distances of a few hundred metres"
            )]
            Check::MeanHomeDistM => {
                num((self.count > 0).then(|| (self.sum / self.count as f64) as f32))
            }
            Check::MinAltM
            | Check::MinPitchDeg
            | Check::MinRollDeg
            | Check::MinAirspeedMps
            | Check::MinHomeDistM => num(self.min),
            Check::TouchdownTimeS => num(self.touchdown.map(|(t, _)| t)),
            Check::TouchdownSpeedMps => num(self.touchdown.map(|(_, v)| v)),
            Check::NoTouchdown => match self.touchdown {
                None => (true, "no touchdown".into()),
                Some((t, v)) => (false, format!("t = {t:.3} s, {v:.2} m/s")),
            },
        }
    }
}
