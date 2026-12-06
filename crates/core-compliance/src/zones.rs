// SPDX-License-Identifier: BSD-3-Clause
//! The fence plan's zones (ADR-0057 NP6): polygons and circles, inclusion
//! and exclusion, from the fence plan uploaded over MAVLink
//! (`MAV_MISSION_TYPE_FENCE`), beside the cylinder around home.
//!
//! The plan is kept in storage its owner lends ([`FencePlan::lend`]), one
//! [`FencePoint`] per fence item: the item as uploaded (`_1e7`) and where
//! it lies in the local frame. The local positions are worked out once,
//! when the estimator's origin is known or changes ([`FencePlan::place`]);
//! each step then only measures, in `f32` metres.
//!
//! The rule is PX4's (from its documentation): the vehicle must be inside
//! at least one inclusion zone, when there is one, and outside every
//! exclusion zone. Each zone gives a signed distance to its boundary
//! (positive on the allowed side); the plan's is the best inclusion's
//! against the worst exclusion's. Zones are horizontal: their height is
//! the cylinder's ceiling (PX4's `GF_MAX_VER_DIST`).
//!
//! The cost is bounded by the plan's capacity: one pass over the stored
//! items per step, every polygon edge measured for two points (where the
//! vehicle is and where it would stop) in plain index loops, out of line
//! (ADR-0026).

use core_types::geo::LocalOrigin;
use core_types::{FenceItem, FenceShape, fence_plan_break};

/// The zone number of the plan's shape whose first item is item 0; a
/// shape's zone is this plus its first item's index (saturating), after
/// the cylinder's radius (0) and ceiling (1).
pub const ZONE_PLAN_FIRST: u8 = 2;

/// One stored fence item and where it lies in the local frame.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct FencePoint {
    /// The item as uploaded.
    pub item: FenceItem,
    /// `[north, east]` from the estimator's origin, m; meaningful while
    /// the plan is placed.
    pub ne_m: [f32; 2],
}

impl FencePoint {
    /// A placeholder for unused storage.
    pub const EMPTY: Self = Self {
        item: FenceItem::EMPTY,
        ne_m: [0.0; 2],
    };
}

/// Storage lent to a [`FencePlan`]: one point per item, its length the
/// capacity.
pub type Storage<'s> = &'s mut [FencePoint];

/// Why a fence plan was not taken.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PlanError {
    /// More items than the lent storage holds.
    TooManyItems,
    /// A polygon is not whole at this item ([`fence_plan_break`]).
    Malformed {
        /// The item's index.
        index: usize,
    },
}

/// Where the vehicle stands against the plan's zones in one step.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PlanDistance {
    /// The plan has no inclusion or exclusion zone.
    #[default]
    NoZones,
    /// It has, but they cannot be measured: no origin or no horizontal
    /// position. Not a permission, as the cylinder's `Unknown`.
    Unknown,
    /// Measured.
    Known {
        /// The zone that decides (`ZONE_PLAN_FIRST` + its first item).
        zone: u8,
        /// Signed distance to the allowed area's boundary (negative:
        /// outside it), the smaller of where the vehicle is and where it
        /// would stop, m.
        judged_m: f32,
        /// The same where the vehicle is, m (the backup fence's measure).
        now_m: f32,
    },
}

/// The fence plan in lent storage.
#[derive(PartialEq, Debug)]
pub struct FencePlan<'s> {
    points: &'s mut [FencePoint],
    count: usize,
    /// The plan has at least one inclusion or exclusion zone.
    zones: bool,
    /// The origin the local positions were worked out for.
    origin: Option<(i32, i32)>,
}

impl Default for FencePlan<'_> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'s> FencePlan<'s> {
    /// An empty plan without storage: every non-empty plan is refused
    /// until storage is lent.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            points: &mut [],
            count: 0,
            zones: false,
            origin: None,
        }
    }

    /// Takes `storage` as the plan's room; the plan is then empty.
    pub fn lend(&mut self, storage: Storage<'s>) {
        self.points = storage;
        self.count = 0;
        self.zones = false;
        self.origin = None;
    }

    /// Items the storage holds at most.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.points.len()
    }

    /// Items stored.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.count
    }

    /// Whether no item is stored.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Whether the plan has an inclusion or exclusion zone.
    #[must_use]
    pub const fn has_zones(&self) -> bool {
        self.zones
    }

    /// Replaces the plan with `items` (`&[]` clears it), whole or not at
    /// all; it is placed again at the next [`Self::place`].
    ///
    /// # Errors
    /// More items than the storage holds, or a polygon that is not whole;
    /// the plan in force is then unchanged.
    pub fn replace(&mut self, items: &[FenceItem]) -> Result<(), PlanError> {
        if items.len() > self.points.len() {
            return Err(PlanError::TooManyItems);
        }
        if let Some(index) = fence_plan_break(items.len(), |i| items.get(i).copied()) {
            return Err(PlanError::Malformed { index });
        }
        let mut n = 0;
        for (d, s) in self.points.iter_mut().zip(items) {
            *d = FencePoint {
                item: *s,
                ne_m: [0.0; 2],
            };
            n = usize::saturating_add(n, 1);
        }
        self.count = n;
        self.zones = items
            .iter()
            .any(|it| !matches!(it.shape, FenceShape::ReturnPoint { .. }));
        self.origin = None;
        Ok(())
    }

    /// Works the local positions out for the estimator's origin
    /// (`(0, 0)`: none yet), when it differs from the last one: once per
    /// origin, a pass over the items.
    #[inline(never)]
    pub fn place(&mut self, origin_lat_1e7: i32, origin_lon_1e7: i32) {
        let o = (origin_lat_1e7, origin_lon_1e7);
        if o == (0, 0) {
            self.origin = None;
            return;
        }
        if self.origin == Some(o) {
            return;
        }
        let lo = LocalOrigin::new(o.0, o.1, 0);
        let n = self.count.min(self.points.len());
        for i in 0..n {
            if let Some(p) = self.points.get_mut(i) {
                let v = lo.to_ned(p.item.lat_1e7, p.item.lon_1e7, 0);
                p.ne_m = [v.x, v.y];
            }
        }
        self.origin = Some(o);
    }

    /// Where `now_ne` (the vehicle, from the origin) and `stop_ne` (where
    /// it would stop; `now_ne` without a prediction) stand against the
    /// zones. `now_ne` is `None` without a horizontal position.
    #[must_use]
    #[inline(never)]
    pub fn distance(&self, now_ne: Option<[f32; 2]>, stop_ne: [f32; 2]) -> PlanDistance {
        if !self.zones {
            return PlanDistance::NoZones;
        }
        let Some(p) = now_ne.filter(|p| p[0].is_finite() && p[1].is_finite()) else {
            return PlanDistance::Unknown;
        };
        if self.origin.is_none() {
            return PlanDistance::Unknown;
        }
        let q = if stop_ne[0].is_finite() && stop_ne[1].is_finite() {
            stop_ne
        } else {
            p
        };
        let mut now = Verdict::new();
        let mut stop = Verdict::new();
        let pts = self.points.get(..self.count).unwrap_or(&[]);
        let mut i = 0;
        while i < pts.len() {
            let Some(first) = pts.get(i) else { break };
            let zone = ZONE_PLAN_FIRST.saturating_add(u8::try_from(i).unwrap_or(u8::MAX));
            let (n, inclusion, d) = match first.item.shape {
                FenceShape::PolygonInclusion { vertices }
                | FenceShape::PolygonExclusion { vertices } => {
                    let n = usize::from(vertices).max(1);
                    let poly = pts.get(i..i.saturating_add(n)).unwrap_or(&[]);
                    let inclusion = matches!(first.item.shape, FenceShape::PolygonInclusion { .. });
                    (n, inclusion, polygon_inside_m(poly, p, q))
                }
                FenceShape::CircleInclusion { radius_m } => {
                    (1, true, circle_inside_m(first.ne_m, radius_m, p, q))
                }
                FenceShape::CircleExclusion { radius_m } => {
                    (1, false, circle_inside_m(first.ne_m, radius_m, p, q))
                }
                FenceShape::ReturnPoint { .. } => {
                    i = i.saturating_add(1);
                    continue;
                }
            };
            now.add(zone, inclusion, d[0]);
            stop.add(zone, inclusion, d[1]);
            i = i.saturating_add(n);
        }
        let (zn, rn) = now.result();
        let (zs, rs) = stop.result();
        let (zone, judged_m) = if rs < rn { (zs, rs) } else { (zn, rn) };
        PlanDistance::Known {
            zone,
            judged_m,
            now_m: rn,
        }
    }
}

/// The best inclusion and the worst exclusion seen so far, for one point.
struct Verdict {
    /// Best signed distance inside an inclusion zone, and its zone.
    inclusion: Option<(u8, f32)>,
    /// Worst signed distance outside an exclusion zone, and its zone.
    exclusion: Option<(u8, f32)>,
}

impl Verdict {
    const fn new() -> Self {
        Self {
            inclusion: None,
            exclusion: None,
        }
    }

    /// Adds a zone; `inside_m` is the signed distance into the shape
    /// (negative: outside it).
    fn add(&mut self, zone: u8, inclusion: bool, inside_m: f32) {
        if inclusion {
            if self.inclusion.is_none_or(|(_, b)| inside_m > b) {
                self.inclusion = Some((zone, inside_m));
            }
        } else if self.exclusion.is_none_or(|(_, w)| -inside_m < w) {
            self.exclusion = Some((zone, -inside_m));
        }
    }

    /// The deciding zone and the signed distance to the allowed area's
    /// boundary.
    fn result(&self) -> (u8, f32) {
        match (self.inclusion, self.exclusion) {
            (Some(a), Some(b)) => {
                if b.1 < a.1 {
                    b
                } else {
                    a
                }
            }
            (Some(a), None) => a,
            (None, Some(b)) => b,
            (None, None) => (ZONE_PLAN_FIRST, f32::INFINITY),
        }
    }
}

/// Signed distance into a circle (negative: outside) for `p` and `q`.
fn circle_inside_m(c: [f32; 2], radius_m: f32, p: [f32; 2], q: [f32; 2]) -> [f32; 2] {
    let d = |x: [f32; 2]| {
        let (n, e) = (x[0] - c[0], x[1] - c[1]);
        radius_m - libm::sqrtf(n * n + e * e)
    };
    [d(p), d(q)]
}

/// Signed distance into a polygon (negative: outside) for `p` and `q`:
/// the nearest edge's distance, its sign from a crossing count. Every
/// edge is measured for both points in one pass.
#[inline(never)]
fn polygon_inside_m(poly: &[FencePoint], p: [f32; 2], q: [f32; 2]) -> [f32; 2] {
    let n = poly.len();
    let (mut dp, mut dq) = (f32::INFINITY, f32::INFINITY);
    let (mut inp, mut inq) = (false, false);
    let mut j = n.saturating_sub(1);
    for i in 0..n {
        let (Some(a), Some(b)) = (poly.get(i), poly.get(j)) else {
            break;
        };
        edge(a.ne_m, b.ne_m, p, &mut dp, &mut inp);
        edge(a.ne_m, b.ne_m, q, &mut dq, &mut inq);
        j = i;
    }
    let signed = |d2: f32, inside: bool| {
        let d = libm::sqrtf(d2);
        if inside { d } else { -d }
    };
    [signed(dp, inp), signed(dq, inq)]
}

/// One edge `a`-`b` against point `p`: the nearest squared distance so
/// far, and the crossing count's parity (a ray from `p` towards east).
fn edge(a: [f32; 2], b: [f32; 2], p: [f32; 2], d2: &mut f32, inside: &mut bool) {
    let (en, ee) = (b[0] - a[0], b[1] - a[1]);
    let (pn, pe) = (p[0] - a[0], p[1] - a[1]);
    let l2 = en * en + ee * ee;
    let s = if l2 > 0.0 {
        ((pn * en + pe * ee) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (dn, de) = (pn - s * en, pe - s * ee);
    let d = dn * dn + de * de;
    if d < *d2 {
        *d2 = d;
    }
    if (a[0] > p[0]) != (b[0] > p[0]) {
        let e_cross = a[1] + (p[0] - a[0]) * ee / en;
        if p[1] < e_cross {
            *inside = !*inside;
        }
    }
}

#[cfg(test)]
mod tests;
