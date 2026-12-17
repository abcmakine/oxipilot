// SPDX-License-Identifier: BSD-3-Clause
//! The plans on the parameter store's medium (ADR-0057 NP1, ADR-0050):
//! each plan (mission, fence, rally) in two slots of its own, the newest
//! complete one loaded at boot.
//!
//! A slot is a 16-byte header, then the items, each of a fixed length per
//! plan ([`Item::LEN`]):
//!
//! | bytes | field |
//! |---|---|
//! | 0..4 | magic [`MAGIC`] |
//! | 4 | format [`VERSION`] |
//! | 5 | `MAV_MISSION_TYPE` of the plan |
//! | 6..8 | item count (little-endian) |
//! | 8..12 | sequence number: higher is newer (wrapping) |
//! | 12..16 | CRC-32 over bytes 0..12 and the items |
//!
//! [`save`] writes the slot that is not current: the items first, the
//! header last, so a power cut at any byte leaves a slot whose CRC does
//! not check and the current one still loads ([`load`] falls back to the
//! older slot). A clear is a save of no items, so it too survives a
//! reboot. The slots of all three plans are placed by [`Layout`]: fence
//! and rally first, at their full capacity, the mission in the rest, up
//! to its own capacity; a medium too small for a plan's capacity gives
//! that plan fewer items ([`Layout::room`]), and the vehicle then
//! accepts no more than that, so an accepted plan is always kept.
//!
//! Everything goes through [`Medium`], so the logic is tested on the host
//! with a medium that loses power after any byte.

use core_types::{FenceItem, FenceShape, MissionItem, PlanKind, RallyPoint};
use oxi_params::crc32_update;

/// `OXPL` in ASCII.
pub const MAGIC: [u8; 4] = *b"OXPL";
/// The format written and read.
pub const VERSION: u8 = 1;
/// Bytes before a slot's items.
pub const HEADER_LEN: usize = 16;
/// Bytes encoded at a time (stack buffer).
const CHUNK: usize = 64;

/// Where plans are kept: a byte-addressed medium (an FRAM's area after the
/// parameter slots, a file in the SITL).
pub trait Medium {
    /// Bytes it holds.
    fn len(&self) -> usize;
    /// Whether it holds no byte.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Reads `buf.len()` bytes at `at`; `false` when the medium failed.
    fn read(&mut self, at: usize, buf: &mut [u8]) -> bool;
    /// Writes `data` at `at`; `false` when the medium failed.
    fn write(&mut self, at: usize, data: &[u8]) -> bool;
}

/// One plan's item in its stored form.
pub trait Item: Copy {
    /// The plan it belongs to.
    const KIND: PlanKind;
    /// Bytes per item.
    const LEN: usize;
    /// Writes its [`Self::LEN`] bytes into `out` (at least that long).
    fn encode(&self, out: &mut [u8]);
    /// From [`Self::LEN`] bytes; `None` for an unknown tag.
    fn decode(b: &[u8]) -> Option<Self>;
}

fn put(out: &mut [u8], at: usize, v: [u8; 4]) {
    if let Some(d) = out.get_mut(at..at.saturating_add(4)) {
        d.copy_from_slice(&v);
    }
}

fn word(b: &[u8], at: usize) -> [u8; 4] {
    let mut w = [0u8; 4];
    if let Some(s) = b.get(at..at.saturating_add(4)) {
        w.copy_from_slice(s);
    }
    w
}

fn tag(b: &[u8]) -> u8 {
    b.first().copied().unwrap_or(u8::MAX)
}

fn set_tag(out: &mut [u8], t: u8) {
    if let Some(d) = out.first_mut() {
        *d = t;
    }
}

impl Item for MissionItem {
    const KIND: PlanKind = PlanKind::Mission;
    const LEN: usize = 21;

    fn encode(&self, out: &mut [u8]) {
        let (t, w) = match *self {
            Self::Takeoff { alt_m } => (0, [alt_m.to_le_bytes(), [0; 4], [0; 4], [0; 4], [0; 4]]),
            Self::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                hold_s,
                accept_radius_m,
            } => (
                1,
                [
                    lat_1e7.to_le_bytes(),
                    lon_1e7.to_le_bytes(),
                    alt_m.to_le_bytes(),
                    hold_s.to_le_bytes(),
                    accept_radius_m.to_le_bytes(),
                ],
            ),
            Self::Land => (2, [[0; 4]; 5]),
            Self::ReturnToLaunch => (3, [[0; 4]; 5]),
            Self::ChangeSpeed { speed_mps } => {
                (4, [speed_mps.to_le_bytes(), [0; 4], [0; 4], [0; 4], [0; 4]])
            }
        };
        set_tag(out, t);
        for (k, v) in w.into_iter().enumerate() {
            put(out, 1usize.saturating_add(k.saturating_mul(4)), v);
        }
    }

    fn decode(b: &[u8]) -> Option<Self> {
        let f = |k: usize| f32::from_le_bytes(word(b, 1usize.saturating_add(k.saturating_mul(4))));
        let i = |k: usize| i32::from_le_bytes(word(b, 1usize.saturating_add(k.saturating_mul(4))));
        Some(match tag(b) {
            0 => Self::Takeoff { alt_m: f(0) },
            1 => Self::Waypoint {
                lat_1e7: i(0),
                lon_1e7: i(1),
                alt_m: f(2),
                hold_s: f(3),
                accept_radius_m: f(4),
            },
            2 => Self::Land,
            3 => Self::ReturnToLaunch,
            4 => Self::ChangeSpeed { speed_mps: f(0) },
            _ => return None,
        })
    }
}

impl Item for FenceItem {
    const KIND: PlanKind = PlanKind::Fence;
    const LEN: usize = 13;

    fn encode(&self, out: &mut [u8]) {
        let (t, v) = match self.shape {
            FenceShape::PolygonInclusion { vertices } => (0, u32::from(vertices).to_le_bytes()),
            FenceShape::PolygonExclusion { vertices } => (1, u32::from(vertices).to_le_bytes()),
            FenceShape::CircleInclusion { radius_m } => (2, radius_m.to_le_bytes()),
            FenceShape::CircleExclusion { radius_m } => (3, radius_m.to_le_bytes()),
            FenceShape::ReturnPoint { alt_m } => (4, alt_m.to_le_bytes()),
        };
        set_tag(out, t);
        put(out, 1, self.lat_1e7.to_le_bytes());
        put(out, 5, self.lon_1e7.to_le_bytes());
        put(out, 9, v);
    }

    fn decode(b: &[u8]) -> Option<Self> {
        let v = word(b, 9);
        let n = || u16::try_from(u32::from_le_bytes(v)).ok();
        let f = f32::from_le_bytes(v);
        let shape = match tag(b) {
            0 => FenceShape::PolygonInclusion { vertices: n()? },
            1 => FenceShape::PolygonExclusion { vertices: n()? },
            2 => FenceShape::CircleInclusion { radius_m: f },
            3 => FenceShape::CircleExclusion { radius_m: f },
            4 => FenceShape::ReturnPoint { alt_m: f },
            _ => return None,
        };
        Some(Self {
            shape,
            lat_1e7: i32::from_le_bytes(word(b, 1)),
            lon_1e7: i32::from_le_bytes(word(b, 5)),
        })
    }
}

impl Item for RallyPoint {
    const KIND: PlanKind = PlanKind::Rally;
    const LEN: usize = 12;

    fn encode(&self, out: &mut [u8]) {
        put(out, 0, self.lat_1e7.to_le_bytes());
        put(out, 4, self.lon_1e7.to_le_bytes());
        put(out, 8, self.alt_m.to_le_bytes());
    }

    fn decode(b: &[u8]) -> Option<Self> {
        if b.len() < Self::LEN {
            return None;
        }
        Some(Self {
            lat_1e7: i32::from_le_bytes(word(b, 0)),
            lon_1e7: i32::from_le_bytes(word(b, 4)),
            alt_m: f32::from_le_bytes(word(b, 8)),
        })
    }
}

const fn item_len(kind: PlanKind) -> usize {
    match kind {
        PlanKind::Mission => <MissionItem as Item>::LEN,
        PlanKind::Fence => <FenceItem as Item>::LEN,
        PlanKind::Rally => <RallyPoint as Item>::LEN,
    }
}

/// Where each plan's two slots are on a medium.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Layout {
    /// Byte offset of each plan's two slots, in `PlanKind` order.
    at: [[usize; 2]; 3],
    /// Items a slot of each plan holds.
    room: [usize; 3],
}

impl Layout {
    /// Places the slots on a medium of `len` bytes for plans of
    /// `capacity` items (`PlanKind` order): fence and rally first, the
    /// mission in what is left. A plan that does not fit whole gets the
    /// items that do (none on an empty medium).
    #[must_use]
    pub fn new(len: usize, capacity: [usize; 3]) -> Self {
        let mut l = Self::default();
        let mut next = 0usize;
        for kind in [PlanKind::Fence, PlanKind::Rally, PlanKind::Mission] {
            let k = kind.index();
            let n = item_len(kind);
            let left = len.saturating_sub(next);
            let fits = (left.checked_div(2).unwrap_or(0))
                .saturating_sub(HEADER_LEN)
                .checked_div(n)
                .unwrap_or(0);
            let room = capacity.get(k).copied().unwrap_or(0).min(fits);
            let slot = HEADER_LEN.saturating_add(room.saturating_mul(n));
            if let (Some(a), Some(r)) = (l.at.get_mut(k), l.room.get_mut(k)) {
                *a = [next, next.saturating_add(slot)];
                *r = room;
            }
            next = next.saturating_add(slot.saturating_mul(2));
        }
        l
    }

    /// Items a plan can keep on this medium.
    #[must_use]
    pub fn room(&self, kind: PlanKind) -> usize {
        self.room.get(kind.index()).copied().unwrap_or(0)
    }

    fn slot(&self, kind: PlanKind, s: usize) -> usize {
        self.at
            .get(kind.index())
            .and_then(|a| a.get(s))
            .copied()
            .unwrap_or(0)
    }
}

/// Which slot of each plan is current and its sequence number: what the
/// next [`save`] needs. `Default`: nothing stored.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Kept {
    current: [Option<(u8, u32)>; 3],
}

impl Kept {
    /// The current slot and sequence of `kind`, if one loaded.
    #[must_use]
    pub fn current(&self, kind: PlanKind) -> Option<(u8, u32)> {
        self.current.get(kind.index()).copied().flatten()
    }

    fn set(&mut self, kind: PlanKind, v: (u8, u32)) {
        if let Some(c) = self.current.get_mut(kind.index()) {
            *c = Some(v);
        }
    }
}

/// Why a plan was not kept.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SaveError {
    /// More items than the layout gives the plan.
    NoRoom,
    /// The medium failed a write; the plan saved before still loads.
    Medium,
}

/// A header read from a slot: count and sequence, if magic, format and
/// plan check.
fn header<M: Medium + ?Sized>(
    m: &mut M,
    at: usize,
    kind: PlanKind,
    room: usize,
) -> Option<(usize, u32)> {
    let mut h = [0u8; HEADER_LEN];
    if !m.read(at, &mut h) || h.get(..4) != Some(&MAGIC[..]) {
        return None;
    }
    if h.get(4) != Some(&VERSION) || h.get(5) != Some(&kind.to_mav()) {
        return None;
    }
    let count = usize::from(u16::from_le_bytes([h.get(6).copied()?, h.get(7).copied()?]));
    (count <= room).then(|| (count, u32::from_le_bytes(word(&h, 8))))
}

/// Reads slot `s` into `out`: its count if the CRC checks and every item
/// decodes.
fn read_slot<T: Item, M: Medium + ?Sized>(
    m: &mut M,
    layout: &Layout,
    s: usize,
    count: usize,
    out: &mut [T],
) -> Option<usize> {
    let at = layout.slot(T::KIND, s);
    let mut h = [0u8; HEADER_LEN];
    if !m.read(at, &mut h) {
        return None;
    }
    let mut crc = crc32_update(0xFFFF_FFFF, h.get(..12)?);
    let mut b = [0u8; CHUNK];
    let mut pos = at.saturating_add(HEADER_LEN);
    for slot in out.get_mut(..count)? {
        let item = b.get_mut(..T::LEN)?;
        if !m.read(pos, item) {
            return None;
        }
        crc = crc32_update(crc, item);
        *slot = T::decode(item)?;
        pos = pos.saturating_add(T::LEN);
    }
    (!crc == u32::from_le_bytes(word(&h, 12))).then_some(count)
}

/// Loads the newest complete copy of plan `T` into `out`; the number of
/// items, 0 when none is stored (nothing written yet, another program's
/// bytes, both copies cut). Records the current slot in `kept`.
pub fn load<T: Item, M: Medium + ?Sized>(
    m: &mut M,
    layout: &Layout,
    kept: &mut Kept,
    out: &mut [T],
) -> usize {
    let room = layout.room(T::KIND).min(out.len());
    let h = [0, 1].map(|s| header(m, layout.slot(T::KIND, s), T::KIND, room));
    // Newest first (sequence numbers wrap).
    let order = match h {
        [Some((_, a)), Some((_, b))] if b.wrapping_sub(a).cast_signed() > 0 => [1, 0],
        _ => [0, 1],
    };
    for s in order {
        let Some((count, seq)) = h.get(s).copied().flatten() else {
            continue;
        };
        if let Some(n) = read_slot(m, layout, s, count, out) {
            #[allow(clippy::cast_possible_truncation, reason = "slot 0 or 1")]
            kept.set(T::KIND, (s as u8, seq));
            return n;
        }
    }
    0
}

/// Keeps `items` as plan `T`: writes the slot that is not current, items
/// first and header last, and makes it current.
///
/// # Errors
/// [`SaveError::NoRoom`] when the layout gives the plan fewer items;
/// [`SaveError::Medium`] when a write failed. The plan saved before still
/// loads in both cases.
pub fn save<T: Item, M: Medium + ?Sized>(
    m: &mut M,
    layout: &Layout,
    kept: &mut Kept,
    items: &[T],
) -> Result<(), SaveError> {
    if items.len() > layout.room(T::KIND) {
        return Err(SaveError::NoRoom);
    }
    let count = u16::try_from(items.len()).map_err(|_| SaveError::NoRoom)?;
    let (s, seq) = match kept.current(T::KIND) {
        Some((cur, seq)) => (usize::from(cur == 0), seq.wrapping_add(1)),
        None => (0, 1),
    };
    let at = layout.slot(T::KIND, s);
    let mut h = [0u8; HEADER_LEN];
    put(&mut h, 0, MAGIC);
    put(&mut h, 4, [VERSION, T::KIND.to_mav(), 0, 0]);
    if let Some(c) = h.get_mut(6..8) {
        c.copy_from_slice(&count.to_le_bytes());
    }
    put(&mut h, 8, seq.to_le_bytes());
    let mut crc = crc32_update(0xFFFF_FFFF, h.get(..12).unwrap_or(&[]));
    // Items, a chunk at a time.
    let mut b = [0u8; CHUNK];
    let per = CHUNK.checked_div(T::LEN).unwrap_or(1);
    let mut pos = at.saturating_add(HEADER_LEN);
    for group in items.chunks(per.max(1)) {
        let n = group.len().saturating_mul(T::LEN);
        for (it, out) in group.iter().zip(b.chunks_mut(T::LEN)) {
            it.encode(out);
        }
        let bytes = b.get(..n).unwrap_or(&[]);
        crc = crc32_update(crc, bytes);
        if !m.write(pos, bytes) {
            return Err(SaveError::Medium);
        }
        pos = pos.saturating_add(n);
    }
    put(&mut h, 12, (!crc).to_le_bytes());
    if !m.write(at, &h) {
        return Err(SaveError::Medium);
    }
    #[allow(clippy::cast_possible_truncation, reason = "slot 0 or 1")]
    kept.set(T::KIND, (s as u8, seq));
    Ok(())
}

#[cfg(test)]
mod tests;
