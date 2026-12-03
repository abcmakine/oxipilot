// SPDX-License-Identifier: BSD-3-Clause
//! The observation vector's one fill function (ADR-0054 sections 4 and
//! 10): the same code on the host (SITL, replay, feature extraction from
//! logs) and on the board, so a model trains on the bits it will see.

use core_types::nn::{NN_OBS_MAX, NnSnapshot, snapshot_flags};
use core_types::{Quat, Vec3};

use super::signals::{self as s, Group};

/// What the fill reads: the step's state after the step, gathered by
/// `Autopilot::nn_snapshot`. A field that is `None` (or a `false` flag)
/// leaves its group `NaN` with the group's bit clear.
#[derive(Clone, Copy, Debug)]
pub struct ObsSource {
    /// The step counter (`NnSnapshot::seq`).
    pub seq: u32,
    /// The step's time, µs.
    pub t_us: u64,
    /// Armed, landed, failsafe, overloaded: [`snapshot_flags`] bits 0..3.
    pub state_bits: u32,
    /// The flight mode's code.
    pub mode_code: u32,
    /// The estimated attitude, when valid.
    pub att: Option<Quat>,
    /// The body rates, when the IMU is not silent.
    pub rates_rps: Option<Vec3>,
    /// The rate loop's target, when one ran this step.
    pub rate_sp_rps: Option<Vec3>,
    /// The attitude loop's target, when one ran.
    pub att_sp: Option<Quat>,
    /// Specific force, body, when the IMU is not silent.
    pub accel_mps2: Option<Vec3>,
    /// Horizontal position error (target minus estimate), north and east,
    /// under position control with a position.
    pub pos_err_ne_m: Option<[f32; 2]>,
    /// Collective and torque, normalised, when armed.
    pub commands: Option<(f32, Vec3)>,
    /// The first eight motor commands.
    pub motors: [f32; 8],
    /// Battery voltage, V.
    pub bat_v: Option<f32>,
    /// Battery current, A.
    pub bat_a: Option<f32>,
    /// The hover-thrust estimate, normalised.
    pub hover: Option<f32>,
}

/// The observation vector of `src` (schema [`s::NN_SCHEMA`]).
#[must_use]
pub fn fill(src: &ObsSource) -> NnSnapshot {
    let mut x = [f32::NAN; NN_OBS_MAX];
    let mut flags = src.state_bits & 0xff;
    flags |= (src.mode_code & 0xff) << snapshot_flags::MODE_SHIFT;
    let mut put = |g: Group, first: usize, v: Option<&[f32]>| {
        if let Some(v) = v {
            flags |= g.bit();
            for (i, x_i) in v.iter().enumerate() {
                if let Some(slot) = x.get_mut(first + i) {
                    *slot = *x_i;
                }
            }
        }
    };
    let q = |q: Quat| [q.w, q.x, q.y, q.z];
    let v3 = |v: Vec3| [v.x, v.y, v.z];
    put(
        Group::Attitude,
        s::ATT_QW,
        src.att.map(q).as_ref().map(|a| &a[..]),
    );
    put(
        Group::Rates,
        s::RATE_X,
        src.rates_rps.map(v3).as_ref().map(|a| &a[..]),
    );
    let rate = src.rate_sp_rps.map(|sp| {
        let e = src
            .rates_rps
            .map_or(Vec3::new(f32::NAN, f32::NAN, f32::NAN), |w| sp - w);
        [sp.x, sp.y, sp.z, e.x, e.y, e.z]
    });
    put(
        Group::RateSetpoint,
        s::RATE_SP_X,
        rate.as_ref().map(|a| &a[..]),
    );
    put(
        Group::AttitudeSetpoint,
        s::ATT_SP_QW,
        src.att_sp.map(q).as_ref().map(|a| &a[..]),
    );
    put(
        Group::Acceleration,
        s::ACC_X,
        src.accel_mps2.map(v3).as_ref().map(|a| &a[..]),
    );
    put(
        Group::PositionError,
        s::POS_ERR_N,
        src.pos_err_ne_m.as_ref().map(|a| &a[..]),
    );
    let cmd = src.commands.map(|(c, t)| [c, t.x, t.y, t.z]);
    put(Group::Commands, s::COLLECTIVE, cmd.as_ref().map(|a| &a[..]));
    put(Group::Motors, s::MOTOR_0, Some(&src.motors[..]));
    put(
        Group::BatteryVoltage,
        s::BAT_V,
        src.bat_v.as_ref().map(core::slice::from_ref),
    );
    put(
        Group::BatteryCurrent,
        s::BAT_A,
        src.bat_a.as_ref().map(core::slice::from_ref),
    );
    put(
        Group::Hover,
        s::HOVER_THRUST,
        src.hover.as_ref().map(core::slice::from_ref),
    );
    #[allow(clippy::cast_possible_truncation, reason = "checked at compile time")]
    let len = s::NN_OBS_LEN as u8;
    NnSnapshot {
        schema: s::NN_SCHEMA,
        len,
        seq: src.seq,
        t_us: src.t_us,
        flags,
        x,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nothing() -> ObsSource {
        ObsSource {
            seq: 7,
            t_us: 1_000,
            state_bits: 0,
            mode_code: 0,
            att: None,
            rates_rps: None,
            rate_sp_rps: None,
            att_sp: None,
            accel_mps2: None,
            pos_err_ne_m: None,
            commands: None,
            motors: [0.0; 8],
            bat_v: None,
            bat_a: None,
            hover: None,
        }
    }

    #[test]
    fn an_unknown_signal_is_nan_with_its_bit_clear() {
        let o = fill(&nothing());
        assert_eq!(o.flags & Group::Attitude.bit(), 0);
        assert!(o.x[s::ATT_QW].is_nan());
        assert!(o.x[s::BAT_V].is_nan());
        // The motors are always known (disarmed: zero).
        assert_ne!(o.flags & Group::Motors.bit(), 0);
        assert_eq!(o.x[s::MOTOR_0], 0.0);
        // Past the table: NaN.
        assert!(o.x[s::NN_OBS_LEN..].iter().all(|v| v.is_nan()));
        assert_eq!((o.seq, o.t_us, o.schema), (7, 1_000, s::NN_SCHEMA));
    }

    #[test]
    fn known_signals_land_at_their_index_in_si_units() {
        let src = ObsSource {
            state_bits: snapshot_flags::ARMED,
            mode_code: 3,
            att: Some(Quat::new(1.0, 0.0, 0.0, 0.0)),
            rates_rps: Some(Vec3::new(0.1, 0.2, 0.3)),
            rate_sp_rps: Some(Vec3::new(0.5, 0.2, 0.0)),
            commands: Some((0.4, Vec3::new(0.01, 0.02, 0.03))),
            bat_v: Some(16.4),
            hover: Some(0.35),
            ..nothing()
        };
        let o = fill(&src);
        assert_eq!(o.x[s::ATT_QW], 1.0);
        assert_eq!(o.x[s::RATE_Z], 0.3);
        assert_eq!(o.x[s::RATE_SP_X], 0.5);
        assert!((o.x[s::RATE_ERR_X] - 0.4).abs() < 1e-6);
        assert_eq!(o.x[s::COLLECTIVE], 0.4);
        assert_eq!(o.x[s::TORQUE_Z], 0.03);
        assert_eq!(o.x[s::BAT_V], 16.4);
        assert!(o.x[s::BAT_A].is_nan());
        assert_eq!(o.x[s::HOVER_THRUST], 0.35);
        assert_ne!(o.flags & snapshot_flags::ARMED, 0);
        assert_eq!(o.flags >> snapshot_flags::MODE_SHIFT, 3);
        assert_eq!(o.flags & Group::BatteryCurrent.bit(), 0);
    }

    #[test]
    fn the_same_state_gives_the_same_bits() {
        let a = fill(&nothing());
        let b = fill(&nothing());
        assert_eq!(a.flags, b.flags);
        assert!(
            a.x.iter()
                .zip(b.x.iter())
                .all(|(p, q)| p.to_bits() == q.to_bits())
        );
    }
}
