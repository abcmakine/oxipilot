// SPDX-License-Identifier: GPL-3.0-or-later
//! Control allocation (mixer) and saturation handling (ADR-0019).
//!
//! The vehicle plug-in gives an effectiveness matrix B (`core_vehicle::Effectiveness`:
//! six control axes, one column per actuator, physical units). [`Mixer::new`] computes
//! its pseudo-inverse M **once at boot**; every step [`Mixer::allocate`] mixes the
//! demanded wrench through M and resolves saturation in a fixed order. The requested
//! wrench is **not silently clipped**: what had to give is reported through
//! [`SaturationFlags`] and the signed [`Allocation::unallocated`] wrench. The rate loop and the
//! vertical-speed loop use the flags to prevent windup.
//!
//! # Priority (plan: "moment always comes before thrust")
//!
//! 1. **Roll/pitch**: holding attitude keeps the vehicle in the air. If the
//!    roll/pitch spread does not fit in the actuator range, it is scaled down
//!    as a whole (direction is kept).
//! 2. **Collective thrust**: shifted to make room for roll/pitch (how far it may
//!    move is the [`Airmode`]).
//! 3. **Yaw**: the weakest axis; scaled down to the remaining room.
//!
//! The order and the airmode variants follow PX4's sequential desaturation; the code
//! is our own (clean-room log, 2026-11-17).

#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, SaturationFlags, Vec3, Wrench};
pub use core_vehicle::{Axis, CTRL_AXES, Effectiveness, MAX_ALLOC_ACTUATORS};
use core_vehicle::{MAX_FRAME_MOTORS, MultirotorParams};

#[cfg(test)]
mod oracle;
#[cfg(test)]
mod tests;

/// Axes in the order PX4 keeps them when the matrix is rank deficient: a
/// row that depends on the rows before it is dropped. Vertical thrust and
/// roll/pitch keep a multirotor in the air; yaw goes first.
const AXIS_PRIORITY: [Axis; CTRL_AXES] = [
    Axis::ForceZ,
    Axis::Roll,
    Axis::Pitch,
    Axis::ForceX,
    Axis::ForceY,
    Axis::Yaw,
];

/// A row whose squared norm is at most this has no actuator acting on it
/// (an unused axis, not a dropped one).
const UNUSED_ROW_NORM2: f32 = 1e-12;

/// Part of a unit row left after removing what the accepted rows already
/// span (squared): below this the row counts as dependent and is dropped.
/// PX4 uses the same value.
const MIN_AXIS_INDEPENDENCE: f32 = 1e-2;

/// Relative pivot size below which the Gram matrix counts as singular.
const PIVOT_EPS: f32 = 1e-7;

/// A demand above this magnitude (N or N·m) is treated as this large:
/// finite inputs then cannot overflow in the mixing products.
const DEMAND_MAX: f32 = 1e6;

/// Desaturation ignores an actuator whose share of the desaturation
/// direction is below this fraction of the largest share (a weak actuator
/// would ask for a huge gain). PX4 uses 0.2 on its normalised matrix; here
/// the direction is normalised first, so the same fraction applies in
/// physical units.
const WEAK_SHARE: f32 = 0.2;

/// How the collective thrust may move to make room for the torques (PX4
/// `MC_AIRMODE`). The parameter `ALLOC_AIRMODE` holds the code.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(u8)]
pub enum Airmode {
    /// Thrust may only be reduced to make room; at low thrust roll/pitch
    /// is scaled down instead (no authority at zero throttle).
    Off = 0,
    /// Thrust moves up or down for roll/pitch; yaw is mixed last and never
    /// raises thrust. Oxipilot's behaviour since the first mixer, and the
    /// default.
    #[default]
    RollPitch = 1,
    /// Thrust moves up or down for roll, pitch and yaw.
    RollPitchYaw = 2,
}

impl Airmode {
    /// From an `ALLOC_AIRMODE` value.
    #[must_use]
    pub const fn from_code(c: i32) -> Option<Self> {
        match c {
            0 => Some(Self::Off),
            1 => Some(Self::RollPitch),
            2 => Some(Self::RollPitchYaw),
            _ => None,
        }
    }
}

/// Why no mixer could be built: the vehicle must not arm.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MixerError {
    /// No actuator, or more than [`MAX_ALLOC_ACTUATORS`].
    ActuatorCount,
    /// An entry of the matrix is `NaN` or infinite.
    NotFinite,
    /// The actuator (column index) acts on no axis.
    DeadActuator(u8),
    /// A required axis is not produced, or depends on higher priority axes.
    MissingAxis(Axis),
    /// The inversion failed numerically.
    Singular,
}

/// Lowest and highest value of each actuator (motor thrust, N).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Limits {
    /// Lowest value per actuator.
    pub min: [f32; MAX_ALLOC_ACTUATORS],
    /// Highest value per actuator.
    pub max: [f32; MAX_ALLOC_ACTUATORS],
}

impl Limits {
    /// The same range for every actuator.
    #[must_use]
    pub const fn uniform(min: f32, max: f32) -> Self {
        Self {
            min: [min; MAX_ALLOC_ACTUATORS],
            max: [max; MAX_ALLOC_ACTUATORS],
        }
    }
}

/// Mixer: the effectiveness matrix and its pseudo-inverse, built once.
///
/// Rebuilding it is the way to change the actuator set: a motor failure
/// (not built yet) zeroes that motor's column and calls [`Mixer::new`]
/// again; nothing else holds geometry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Mixer {
    b: Effectiveness,
    /// `m[actuator][axis]`: actuator value per unit of the axis demand.
    m: [[f32; CTRL_AXES]; MAX_ALLOC_ACTUATORS],
    /// Controllable axes ([`Axis::bit`] mask).
    axes: u8,
}

/// Result of one [`Mixer::allocate`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Mixed {
    /// Actuator values within the limits (`actuators` filled).
    pub value: [f32; MAX_ALLOC_ACTUATORS],
    /// What had to give.
    pub saturation: SaturationFlags,
    /// Wrench the values produce, body frame.
    pub achieved: Wrench,
    /// Demanded minus achieved (the demand after non-finite components were
    /// taken as zero).
    pub unallocated: Wrench,
}

impl Mixer {
    /// Inverts the effectiveness matrix: `M = Bᵀ (B Bᵀ)⁻¹` over the axes it can
    /// produce, dropping dependent axes in [`AXIS_PRIORITY`] order.
    ///
    /// The columns of M are not normalised here: M maps the units of the
    /// effectiveness matrix straight to actuator values. The autopilot
    /// (ADR-0030) builds the matrix from a unit vehicle (unit lever, unit
    /// thrust) and scales the demands as PX4 does, so its demands and
    /// motor values are normalised; a caller with a metric matrix gets
    /// newtons and newton-metres.
    ///
    /// # Errors
    /// A matrix that cannot be inverted, or misses a required axis, gives a
    /// [`MixerError`] (never a panic).
    pub fn new(e: &Effectiveness) -> Result<Self, MixerError> {
        let n = e.actuators;
        if n == 0 || n > MAX_ALLOC_ACTUATORS {
            return Err(MixerError::ActuatorCount);
        }
        let mut b = *e;
        for row in &mut b.b {
            for v in &mut row[n..] {
                *v = 0.0;
            }
            if row[..n].iter().any(|v| !v.is_finite()) {
                return Err(MixerError::NotFinite);
            }
        }
        for j in 0..n {
            if b.b.iter().all(|row| row[j] == 0.0) {
                #[allow(clippy::cast_possible_truncation, reason = "j < 8")]
                return Err(MixerError::DeadActuator(j as u8));
            }
        }

        // Rows in priority order, kept when independent of the kept ones
        // (Gram-Schmidt on unit rows).
        let mut basis = [[0.0f32; MAX_ALLOC_ACTUATORS]; CTRL_AXES];
        let mut kept = [Axis::Roll; CTRL_AXES];
        let mut r = 0usize;
        for axis in AXIS_PRIORITY {
            let row = &b.b[axis.row()];
            let norm2 = dot(row, row, n);
            if norm2 <= UNUSED_ROW_NORM2 {
                continue;
            }
            let inv = 1.0 / libm::sqrtf(norm2);
            let mut res = [0.0f32; MAX_ALLOC_ACTUATORS];
            for (o, v) in res.iter_mut().zip(row).take(n) {
                *o = v * inv;
            }
            for q in &basis[..r] {
                let p = dot(&res, q, n);
                for (o, qv) in res.iter_mut().zip(q).take(n) {
                    *o -= p * qv;
                }
            }
            let left = dot(&res, &res, n);
            if left < MIN_AXIS_INDEPENDENCE {
                continue;
            }
            let s = 1.0 / libm::sqrtf(left);
            for (q, v) in basis[r].iter_mut().zip(&res).take(n) {
                *q = v * s;
            }
            kept[r] = axis;
            r += 1;
        }
        let mut axes = 0u8;
        for a in &kept[..r] {
            axes |= a.bit();
        }
        for a in Axis::ALL {
            if e.required & a.bit() != 0 && axes & a.bit() == 0 {
                return Err(MixerError::MissingAxis(a));
            }
        }
        if r == 0 {
            return Err(MixerError::Singular);
        }

        // G = A Aᵀ over the kept rows, inverted by Gauss-Jordan.
        let mut g = [[0.0f32; CTRL_AXES]; CTRL_AXES];
        for i in 0..r {
            for k in 0..r {
                g[i][k] = dot(&b.b[kept[i].row()], &b.b[kept[k].row()], n);
            }
        }
        let gi = invert(g, r).ok_or(MixerError::Singular)?;

        // M = Aᵀ G⁻¹, columns placed at their axes.
        let mut m = [[0.0f32; CTRL_AXES]; MAX_ALLOC_ACTUATORS];
        for (j, mrow) in m.iter_mut().enumerate().take(n) {
            for k in 0..r {
                let mut s = 0.0;
                for i in 0..r {
                    s += b.b[kept[i].row()][j] * gi[i][k];
                }
                if !s.is_finite() {
                    return Err(MixerError::Singular);
                }
                mrow[kept[k].row()] = s;
            }
        }
        Ok(Self { b, m, axes })
    }

    /// Number of actuators.
    #[must_use]
    pub const fn actuators(&self) -> usize {
        self.b.actuators
    }

    /// Controllable axes ([`Axis::bit`] mask).
    #[must_use]
    pub const fn controllable(&self) -> u8 {
        self.axes
    }

    /// The effectiveness matrix the mixer was built from.
    #[must_use]
    pub const fn effectiveness(&self) -> &Effectiveness {
        &self.b
    }

    /// Actuator `i`'s value per unit of `axis` demand (0 out of range).
    #[must_use]
    pub fn mix(&self, i: usize, axis: Axis) -> f32 {
        self.m.get(i).map_or(0.0, |r| r[axis.row()])
    }

    /// Allocates the `demand` wrench (body frame) within `limits`.
    ///
    /// Per-axis contributions are mixed separately and saturation is
    /// resolved in a fixed order (see the crate documentation and
    /// [`Airmode`]). A non-finite demand component counts as zero; the
    /// output is always finite and within the limits.
    #[must_use]
    pub fn allocate(&self, demand: &Wrench, limits: &Limits, airmode: Airmode) -> Mixed {
        let n = self.b.actuators.min(MAX_ALLOC_ACTUATORS);
        let fin = |v: f32| {
            if v.is_finite() {
                v.clamp(-DEMAND_MAX, DEMAND_MAX)
            } else {
                0.0
            }
        };
        let d = [
            fin(demand.torque_nm.x),
            fin(demand.torque_nm.y),
            fin(demand.torque_nm.z),
            fin(demand.force_n.x),
            fin(demand.force_n.y),
            fin(demand.force_n.z),
        ];
        let (lo, hi) = sane_limits(limits, n);
        let mut sat = SaturationFlags::default();

        // Contributions: roll/pitch (with the horizontal forces, as PX4),
        // collective (per newton upwards) and yaw.
        let mut rp = [0.0f32; MAX_ALLOC_ACTUATORS];
        let mut up = [0.0f32; MAX_ALLOC_ACTUATORS];
        let mut yw = [0.0f32; MAX_ALLOC_ACTUATORS];
        for i in 0..n {
            let m = &self.m[i];
            rp[i] = m[Axis::Roll.row()] * d[Axis::Roll.row()]
                + m[Axis::Pitch.row()] * d[Axis::Pitch.row()]
                + m[Axis::ForceX.row()] * d[Axis::ForceX.row()]
                + m[Axis::ForceY.row()] * d[Axis::ForceY.row()];
            up[i] = -m[Axis::ForceZ.row()];
            yw[i] = m[Axis::Yaw.row()] * d[Axis::Yaw.row()];
        }
        let collective = -d[Axis::ForceZ.row()];

        // 1. The roll/pitch spread must fit in the common range. This
        //    assumes every actuator takes the same share of the collective
        //    (true for every preset, enforced by a test); with unequal
        //    shares the thrust shift below still uses per-actuator gains
        //    and the final clamp catches what is left.
        let window = common_window(&lo, &hi, n);
        let (rlo, rhi) = min_max(&rp[..n]);
        let span = rhi - rlo;
        if span > window {
            let s = if span > 0.0 { window / span } else { 0.0 };
            for v in &mut rp[..n] {
                *v *= s;
            }
            sat.roll = d[Axis::Roll.row()] != 0.0;
            sat.pitch = d[Axis::Pitch.row()] != 0.0;
        }

        let mut sp = [0.0f32; MAX_ALLOC_ACTUATORS];
        match airmode {
            Airmode::RollPitch | Airmode::Off => {
                for i in 0..n {
                    sp[i] = rp[i] + up[i] * collective;
                }
                // 2. Collective: both ways, or down only.
                let shift = if airmode == Airmode::Off {
                    Shift::DownOnly
                } else {
                    Shift::Both
                };
                let g = desaturate(&mut sp, &up, &lo, &hi, n, shift, f32::NEG_INFINITY);
                mark_thrust(&mut sat, g);
                if airmode == Airmode::Off {
                    // 2b. Without airmode roll/pitch gives way instead of
                    //     raising the thrust (direction kept).
                    let s = rp_room(&sp, &rp, &lo, &hi, n);
                    if s < 1.0 {
                        for i in 0..n {
                            sp[i] -= (1.0 - s) * rp[i];
                        }
                        sat.roll |= d[Axis::Roll.row()] != 0.0;
                        sat.pitch |= d[Axis::Pitch.row()] != 0.0;
                    }
                    if (0..n).any(|i| sp[i] < lo[i]) {
                        // Below idle: the clamp raises the thrust.
                        sat.thrust_lower = true;
                    }
                }
                // 3. Yaw last, scaled into the room left; it does not move
                //    the collective (the yaw column sums to zero). PX4 also
                //    keeps a 15 % yaw margin above full thrust here; not
                //    taken over (ADR-0019).
                for i in 0..n {
                    sp[i] += yw[i];
                }
                // Gain in units of the yaw demand: only less of it, never
                // reversed.
                let k = desaturate(&mut sp, &yw, &lo, &hi, n, Shift::DownOnly, -1.0);
                if k < 0.0 {
                    sat.yaw = true;
                }
            }
            Airmode::RollPitchYaw => {
                // 2. Yaw scaled so the whole spread fits, then 3. the
                //    collective moves for all of it.
                let s = yaw_room(&rp, &yw, window, n);
                if s < 1.0 {
                    sat.yaw = true;
                }
                for i in 0..n {
                    sp[i] = rp[i] + s * yw[i] + up[i] * collective;
                }
                let g = desaturate(&mut sp, &up, &lo, &hi, n, Shift::Both, f32::NEG_INFINITY);
                mark_thrust(&mut sat, g);
            }
        }

        // Limits are never exceeded; anything non-finite is the low limit.
        let mut value = [0.0f32; MAX_ALLOC_ACTUATORS];
        for i in 0..n {
            value[i] = if sp[i].is_finite() {
                sp[i].clamp(lo[i], hi[i])
            } else {
                lo[i]
            };
        }
        let a = self.b.apply(&value[..n]);
        let achieved = Wrench {
            torque_nm: Vec3::new(a[0], a[1], a[2]),
            force_n: Vec3::new(a[3], a[4], a[5]),
        };
        let unallocated = Wrench {
            torque_nm: Vec3::new(d[0] - a[0], d[1] - a[1], d[2] - a[2]),
            force_n: Vec3::new(d[3] - a[3], d[4] - a[4], d[5] - a[5]),
        };
        Mixed {
            value,
            saturation: sat,
            achieved,
            unallocated,
        }
    }
}

/// Allocation result for a multirotor.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Allocation {
    /// Motor commands (`motor_count` filled) and saturation flags.
    pub actuators: ActuatorSet,
    /// Commanded motor thrusts, N (the frame's motors are filled).
    pub thrust_n: [f32; MAX_FRAME_MOTORS],
    /// Force/moment these thrusts actually produce (body frame).
    pub achieved: Wrench,
    /// Demanded minus achieved, body frame: what saturation left out, with
    /// its sign (a non-finite demand component counts as zero).
    pub unallocated: Wrench,
}

/// Multirotor allocation: `collective_n` upwards (N) and `torque_nm` (body)
/// through `mixer`, motor thrusts between the idle thrust and `p`'s full
/// thrust, then normalised commands (`cmd = sqrt(thrust / max)`, the
/// quadratic motor curve of [`MultirotorParams`]). The autopilot's control
/// path does not use this helper since ADR-0030 (it mixes normalised
/// commands with [`Mixer::allocate`] directly); only this crate's tests do.
///
/// `idle_cmd`: lowest normalized command the motors do not drop below while
/// armed (so the propellers do not stop in the air). `p` gives the motor
/// curve and the full thrust; it changes the limits only.
#[must_use]
pub fn allocate_multirotor(
    mixer: &Mixer,
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    idle_cmd: f32,
    airmode: Airmode,
) -> Allocation {
    allocate_multirotor_within(mixer, p, collective_n, torque_nm, idle_cmd, 1.0, airmode)
}

/// [`allocate_multirotor`] with the motor commands kept at or below
/// `max_cmd` (`[0, 1]`) by the allocation itself, so the torques are
/// desaturated within that range instead of being cut afterwards (the
/// bench profile's cap during a thrust hop). A `max_cmd` that is not a
/// number or below the idle command is the idle command.
#[must_use]
pub fn allocate_multirotor_within(
    mixer: &Mixer,
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    idle_cmd: f32,
    max_cmd: f32,
    airmode: Airmode,
) -> Allocation {
    let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
    let t_full = fin(p.max_thrust_n).max(0.0);
    let t_max = p.cmd_to_thrust(fin(max_cmd)).min(t_full);
    let t_min = p.cmd_to_thrust(fin(idle_cmd)).min(t_full);
    let t_max = t_max.max(t_min);
    let demand = Wrench {
        force_n: Vec3::new(0.0, 0.0, -collective_n),
        torque_nm,
    };
    let r = mixer.allocate(&demand, &Limits::uniform(t_min, t_max), airmode);
    let n = mixer.actuators().min(MAX_FRAME_MOTORS);
    let mut a = ActuatorSet::disarmed();
    let mut t = [0.0f32; MAX_FRAME_MOTORS];
    for (i, (ti, v)) in t.iter_mut().zip(r.value).enumerate().take(n) {
        *ti = v;
        a.set_motor(i, p.thrust_to_cmd(v));
    }
    a.saturation = r.saturation;
    a.sanitize();
    Allocation {
        actuators: a,
        thrust_n: t,
        achieved: r.achieved,
        unallocated: r.unallocated,
    }
}

/// Which way a desaturation may move along its direction.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Shift {
    Both,
    /// Only a negative gain (less of the direction) is applied.
    DownOnly,
}

/// Moves `sp` along `dir` to bring it inside the limits, in PX4's two
/// passes: the full gain, then half of what is still out (a direction whose
/// entries differ cannot always fit exactly). The total gain never goes
/// below `floor`. Returns the gain applied, in units of `dir`.
fn desaturate(
    sp: &mut [f32; MAX_ALLOC_ACTUATORS],
    dir: &[f32; MAX_ALLOC_ACTUATORS],
    lo: &[f32; MAX_ALLOC_ACTUATORS],
    hi: &[f32; MAX_ALLOC_ACTUATORS],
    n: usize,
    shift: Shift,
    floor: f32,
) -> f32 {
    let mut total = 0.0;
    for half in [false, true] {
        let mut g = desaturation_gain(sp, dir, lo, hi, n);
        if half {
            g *= 0.5;
        }
        if shift == Shift::DownOnly && g > 0.0 {
            g = 0.0;
        }
        g = g.max(floor - total);
        if g != 0.0 && g.is_finite() {
            for i in 0..n {
                sp[i] += g * dir[i];
            }
            total += g;
        }
    }
    total
}

/// The gain along `dir` that brings the actuators furthest out back to
/// their limits: the most negative and the most positive gain any limit
/// asks for, summed (they cancel when limits on both sides are hit).
/// Actuators with a weak share of `dir` are ignored.
fn desaturation_gain(
    sp: &[f32; MAX_ALLOC_ACTUATORS],
    dir: &[f32; MAX_ALLOC_ACTUATORS],
    lo: &[f32; MAX_ALLOC_ACTUATORS],
    hi: &[f32; MAX_ALLOC_ACTUATORS],
    n: usize,
) -> f32 {
    let largest = dir[..n].iter().fold(0.0f32, |m, v| m.max(v.abs()));
    if largest.is_nan() || largest <= 0.0 || largest.is_infinite() {
        return 0.0;
    }
    let (mut k_min, mut k_max) = (0.0f32, 0.0f32);
    for i in 0..n {
        if dir[i].abs() < WEAK_SHARE * largest {
            continue;
        }
        let k = if sp[i] < lo[i] {
            (lo[i] - sp[i]) / dir[i]
        } else if sp[i] > hi[i] {
            (hi[i] - sp[i]) / dir[i]
        } else {
            continue;
        };
        k_min = k_min.min(k);
        k_max = k_max.max(k);
    }
    k_min + k_max
}

/// Largest `s` in `[0, 1]` that keeps `sp - (1 - s) rp` inside the limits
/// for the actuators that `rp` pushes out (airmode off).
fn rp_room(
    sp: &[f32; MAX_ALLOC_ACTUATORS],
    rp: &[f32; MAX_ALLOC_ACTUATORS],
    lo: &[f32; MAX_ALLOC_ACTUATORS],
    hi: &[f32; MAX_ALLOC_ACTUATORS],
    n: usize,
) -> f32 {
    let mut s = 1.0f32;
    for i in 0..n {
        let base = sp[i] - rp[i];
        if rp[i] < 0.0 && sp[i] < lo[i] {
            s = s.min(((base - lo[i]) / -rp[i]).max(0.0));
        } else if rp[i] > 0.0 && sp[i] > hi[i] {
            s = s.min(((hi[i] - base) / rp[i]).max(0.0));
        }
    }
    s
}

/// Largest `s` in `[0, 1]` for which the spread of `rp + s yw` fits in
/// `window` (airmode with yaw).
fn yaw_room(
    rp: &[f32; MAX_ALLOC_ACTUATORS],
    yw: &[f32; MAX_ALLOC_ACTUATORS],
    window: f32,
    n: usize,
) -> f32 {
    let mut s = 1.0f32;
    for i in 0..n {
        for j in 0..n {
            let dy = yw[i] - yw[j];
            if dy > 0.0 {
                let left = window - (rp[i] - rp[j]);
                s = s.min((left / dy).max(0.0));
            }
        }
    }
    s
}

fn mark_thrust(sat: &mut SaturationFlags, g: f32) {
    if g > 0.0 {
        sat.thrust_lower = true;
    } else if g < 0.0 {
        sat.thrust_upper = true;
    }
}

/// Limits with non-finite values replaced and `max >= min`.
fn sane_limits(l: &Limits, n: usize) -> ([f32; MAX_ALLOC_ACTUATORS], [f32; MAX_ALLOC_ACTUATORS]) {
    let mut lo = [0.0f32; MAX_ALLOC_ACTUATORS];
    let mut hi = [0.0f32; MAX_ALLOC_ACTUATORS];
    for i in 0..n {
        lo[i] = if l.min[i].is_finite() { l.min[i] } else { 0.0 };
        hi[i] = if l.max[i].is_finite() {
            l.max[i].max(lo[i])
        } else {
            lo[i]
        };
    }
    (lo, hi)
}

/// Width of the range every actuator shares.
fn common_window(
    lo: &[f32; MAX_ALLOC_ACTUATORS],
    hi: &[f32; MAX_ALLOC_ACTUATORS],
    n: usize,
) -> f32 {
    let (_, top_lo) = min_max(&lo[..n]);
    let (bottom_hi, _) = min_max(&hi[..n]);
    (bottom_hi - top_lo).max(0.0)
}

fn dot(a: &[f32; MAX_ALLOC_ACTUATORS], b: &[f32; MAX_ALLOC_ACTUATORS], n: usize) -> f32 {
    a.iter().zip(b).take(n).map(|(x, y)| x * y).sum()
}

/// Inverse of the top-left `r x r` block of `g` by Gauss-Jordan elimination
/// with partial pivoting; `None` when a pivot is too small.
fn invert(mut g: [[f32; CTRL_AXES]; CTRL_AXES], r: usize) -> Option<[[f32; CTRL_AXES]; CTRL_AXES]> {
    let mut inv = [[0.0f32; CTRL_AXES]; CTRL_AXES];
    let mut scale = 0.0f32;
    for (i, row) in inv.iter_mut().enumerate().take(r) {
        row[i] = 1.0;
        scale = g[i][..r].iter().fold(scale, |m, v| m.max(v.abs()));
    }
    if scale.is_nan() || scale <= 0.0 || scale.is_infinite() {
        return None;
    }
    for c in 0..r {
        let mut p = c;
        for i in c + 1..r {
            if g[i][c].abs() > g[p][c].abs() {
                p = i;
            }
        }
        let pivot = g[p][c].abs();
        if pivot.is_nan() || pivot <= PIVOT_EPS * scale {
            return None;
        }
        g.swap(c, p);
        inv.swap(c, p);
        let d = 1.0 / g[c][c];
        for k in 0..r {
            g[c][k] *= d;
            inv[c][k] *= d;
        }
        for i in 0..r {
            if i == c {
                continue;
            }
            let f = g[i][c];
            if f == 0.0 {
                continue;
            }
            for k in 0..r {
                g[i][k] -= f * g[c][k];
                inv[i][k] -= f * inv[c][k];
            }
        }
    }
    Some(inv)
}

fn min_max(v: &[f32]) -> (f32, f32) {
    v.iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), &x| {
            (lo.min(x), hi.max(x))
        })
}
