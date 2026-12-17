// SPDX-License-Identifier: BSD-3-Clause
//! Parameters on the board: load at boot, MAVLink parameter protocol,
//! save across a reset (see `platform_embassy::param_flash`).
//!
//! The MAVLink mapping (integers C-cast in the float, booleans as INT32,
//! unknown names unanswered) is the same contract as `sim-runner`'s
//! `mavlink_link`, so the ground station sees one behaviour.

use core::sync::atomic::{AtomicU8, AtomicU16, AtomicU32, Ordering};

use crate::target::param_flash;
use core_autopilot::params::{Params, Table};
use core_types::{ParamId, ParamUpdate, ParamValue as Value, Timestamp};
use oxi_mavlink::{Name16, ParamValue, param_type};

use crate::layout;

/// Table in effect, published by the control loop.
pub static TABLE: crate::topic::ParamsTable = crate::topic::ParamsTable::new();
/// Changes from the ground, drained by the control loop.
pub static CHANGES: crate::topic::ParamChanges = crate::topic::ParamChanges::new();

/// What happened to the stored table at boot.
pub static BOOT: AtomicU8 = AtomicU8::new(0);
const DEFAULTS: u8 = 0;
const LOADED: u8 = 1;
const STORE_INVALID: u8 = 2;
/// The save failed and the table saved before it was read from flash (the
/// slot it is in is never touched by a save, ADR-0034).
const SAVE_FAILED: u8 = 3;
const SAVED: u8 = 4;
/// The save failed and no valid table is left in flash (only possible
/// when none was stored before, ADR-0034): defaults are in effect.
const SAVE_FAILED_DEFAULTS: u8 = 5;
/// Loaded from a store in the single-slot format of F15g (migration; the
/// next save writes the two-slot format and keeps this one as the fallback).
const LOADED_OLD: u8 = 6;
/// Loaded, and the other slot holds a save that did not complete (power
/// cut during a boot that followed a Save): the table in effect is the
/// one saved before it.
const LOADED_SAVE_CUT: u8 = 7;
/// Loaded from slot 0 in the old format, written after the newest slot:
/// a Save under older firmware after a downgrade (ADR-0034 E1b).
const LOADED_OLDER_FIRMWARE: u8 = 8;
/// The newest slot's core record does not decode; the one before it was
/// loaded (a complete saved table, not the newest).
const LOADED_FALLBACK: u8 = 9;
/// A slot of a newer format version (newer firmware) is in flash and was
/// not loaded: the values in effect are not the ones last saved.
const NEWER_FORMAT: u8 = 10;

/// Stored values of the core's table that were not applied at boot
/// (unknown name, other type, out of range): they kept their defaults.
static BOOT_SKIPPED: AtomicU16 = AtomicU16::new(0);

// Every slot of the MCU table holds the payload and its trailer, or the
// table has no store (two empty slots: the H7 tables, whose store is the
// board's FRAM, `store_h7`).
const _: () = assert!(
    (layout::PARAM_SLOTS[0].length >= param_flash::SLOT_LEN
        && layout::PARAM_SLOTS[1].length >= param_flash::SLOT_LEN)
        || (layout::PARAM_SLOTS[0].length == 0 && layout::PARAM_SLOTS[1].length == 0)
);

/// Writes a pending save, then loads the stored table over the defaults.
/// Call before the watchdog starts.
pub fn boot() -> Params {
    let saved = param_flash::commit_pending(&layout::PARAM_SLOTS);
    let found = param_flash::open(&layout::PARAM_SLOTS);
    let mut p = Params::DEFAULT;
    let loaded = p.load(param_flash::stored());
    let newer = found.newer_format.is_some();
    let legacy = found.format == param_flash::Format::Legacy;
    let code = match (saved, loaded) {
        // A failed save leaves the slot that was current untouched
        // (ADR-0034): what loads is that table, or defaults when there
        // was none.
        (Some(Err(_)), Ok(_)) => SAVE_FAILED,
        (Some(Err(_)), Err(_)) => SAVE_FAILED_DEFAULTS,
        (Some(Ok(_)), Ok(_)) => SAVED,
        (_, _) if newer => NEWER_FORMAT,
        (None, Ok(_)) if found.fell_back => LOADED_FALLBACK,
        (None, Ok(_)) if legacy && found.after_downgrade => LOADED_OLDER_FIRMWARE,
        (None, Ok(_)) if legacy => LOADED_OLD,
        (None, Ok(_)) if param_flash::other_cut(&found) => LOADED_SAVE_CUT,
        (None, Ok(_)) => LOADED,
        (_, Err(oxi_params::StorageError::BadChecksum)) => STORE_INVALID,
        (_, Err(_)) if found.fell_back => STORE_INVALID,
        // A save that was just written and does not load is a store
        // fault, not an empty store.
        (Some(Ok(_)), Err(_)) => STORE_INVALID,
        (_, Err(_)) => DEFAULTS,
    };
    let skipped = loaded.map_or(0, |(_, s)| s);
    BOOT_SKIPPED.store(
        u16::try_from(skipped).unwrap_or(u16::MAX),
        Ordering::Relaxed,
    );
    BOOT.store(code, Ordering::Relaxed);
    BOOT_HOVER.store(p.hover.thr_hover.to_bits(), Ordering::Relaxed);
    p
}

/// `THR_HOVER` as loaded at boot (f32 bits): what the flash holds.
static BOOT_HOVER: AtomicU32 = AtomicU32::new(0x3F80_0000);
/// When the core last wrote a learned hover thrust (`Event::HoverThrustLearned`),
/// ms since boot; 0 = nothing to save.
static HOVER_AT_MS: AtomicU32 = AtomicU32::new(0);
/// Wait after the disarm before the automatic save: the log writes at the
/// full rate for 5 s after a disarm (`oxi_log::pace`) and the ring must
/// drain to flash before the reset.
const HOVER_SAVE_DELAY_MS: u32 = 8000;
/// A learned hover thrust this close to the stored one (relative) is not worth a
/// flash erase and a restart.
const HOVER_SAVE_MIN_CHANGE: f32 = 0.02;

/// Whether `hover` differs enough from the stored hover thrust to be saved.
pub fn hover_differs(hover: f32) -> bool {
    let stored = f32::from_bits(BOOT_HOVER.load(Ordering::Relaxed));
    !(stored > 0.0 && (hover / stored - 1.0).abs() < HOVER_SAVE_MIN_CHANGE)
}

/// The user's mounting of the board in the vehicle (`BRD_ROT`,
/// `BRD_ROLL_OFF`, `BRD_PITCH_OFF`, `BRD_YAW_OFF`; ADR-0045). Read once at
/// boot: the estimator's attitude and the calibrations are in the frame
/// it gives.
pub fn board_mounting(p: &Params) -> oxi_board::mounting::BoardMounting {
    oxi_board::mounting::BoardMounting {
        rot: p.sensors.brd_rot,
        roll_deg: p.sensors.brd_roll_deg,
        pitch_deg: p.sensors.brd_pitch_deg,
        yaw_deg: p.sensors.brd_yaw_deg,
    }
}

/// Whether `THR_HOVER_SAVE` lets the board save a learned hover thrust by itself
/// (default: no, the operator's Save keeps it).
pub fn hover_autosave() -> bool {
    TABLE.latest().is_some_and(|p| p.hover.thr_hover_save == 1)
}

/// The core wrote the learned hover thrust at disarm (B5); called from the
/// control interrupt. The save follows in [`hover_save_task`].
pub fn note_hover(hover: f32) {
    if hover_autosave() && hover_differs(hover) {
        let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
        HOVER_AT_MS.store(now.max(1), Ordering::Relaxed);
    }
}

/// Saves the table after a learned hover thrust (B5): [`HOVER_SAVE_DELAY_MS`]
/// after the disarm, when still disarmed and nothing else holds the board
/// (ESC link session, log download). Arming first drops it: the next
/// disarm writes it again. The save is the ground station's Save
/// (across a reset, `param_flash`): the board restarts.
#[embassy_executor::task]
pub async fn hover_save_task() -> ! {
    loop {
        embassy_time::Timer::after_millis(250).await;
        let at = HOVER_AT_MS.load(Ordering::Relaxed);
        if at == 0 {
            continue;
        }
        if crate::commands::is_armed() {
            HOVER_AT_MS.store(0, Ordering::Relaxed);
            continue;
        }
        let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
        if now.wrapping_sub(at) < HOVER_SAVE_DELAY_MS
            || crate::escid::busy()
            || crate::escid::SAVE_PENDING.load(Ordering::Relaxed)
            || crate::log::download_active()
        {
            continue;
        }
        HOVER_AT_MS.store(0, Ordering::Relaxed);
        let hover = TABLE.latest().map_or(1.0, |p| p.hover.thr_hover);
        if hover_autosave() && hover_differs(hover) && fits() && !crate::commands::is_armed() {
            crate::escid::SAVE_PENDING.store(true, Ordering::Relaxed);
            save(false);
            // Returned: nothing was saved, no reset is coming.
            crate::escid::SAVE_PENDING.store(false, Ordering::Relaxed);
        }
    }
}

/// Whether the table in effect is not the one last saved: the stored
/// table was corrupt, or a save failed. Arming is refused
/// (`PlatformFault`); Save is still accepted while disarmed, and a save
/// that succeeds restarts into `SAVED`, which clears it.
pub fn store_fault() -> bool {
    matches!(
        BOOT.load(Ordering::Relaxed),
        STORE_INVALID | SAVE_FAILED | SAVE_FAILED_DEFAULTS | NEWER_FORMAT
    )
}

/// The arm-refusal text for a store fault (at most 37 characters).
pub fn fault_text() -> &'static str {
    match BOOT.load(Ordering::Relaxed) {
        SAVE_FAILED => "param save failed: check, Save again",
        NEWER_FORMAT => "params of newer firmware: check, Save",
        _ => "params reset to defaults: check, Save",
    }
}

/// Boot outcome for STATUSTEXT; on every other turn (`second_line`) the
/// number of stored values not applied, when there are any.
pub fn boot_status(out: &mut impl core::fmt::Write, second_line: bool) {
    let skipped = BOOT_SKIPPED.load(Ordering::Relaxed);
    let _ = if second_line && skipped > 0 {
        write!(out, "params: {skipped} stored values not applied")
    } else if second_line && param_flash::describe(out) {
        // The store itself (the H7's FRAM: which chip, or why none).
        Ok(())
    } else {
        out.write_str(boot_text())
    };
}

/// Boot outcome for STATUSTEXT.
pub fn boot_text() -> &'static str {
    match BOOT.load(Ordering::Relaxed) {
        LOADED => param_flash::LOADED_TEXT,
        LOADED_OLD => "params: loaded (old format)",
        LOADED_OLDER_FIRMWARE => "params: loaded (saved by older firmware)",
        LOADED_FALLBACK => "params: newest slot unreadable, older loaded",
        NEWER_FORMAT => "params: newer format in flash, not loaded",
        LOADED_SAVE_CUT => "params: loaded, last Save did not complete",
        SAVED => "params: saved and loaded",
        STORE_INVALID => "params: stored table corrupt, defaults",
        SAVE_FAILED => "params: SAVE FAILED, stored table kept",
        SAVE_FAILED_DEFAULTS => "params: SAVE FAILED, nothing stored, defaults",
        _ => "params: defaults (nothing stored)",
    }
}

// The table must fit the store, or saving would silently do nothing (the
// store had 1024 bytes, then 2048, 4096 since DL124, 5120 on the F4 since
// DL-new: room for 243; the H7's FRAM keeps 4096, room for 194).
// Adding parameters beyond this fails the build, not a flight.
const _: () = assert!(
    oxi_params::STORAGE_OVERHEAD + Params::COUNT * oxi_params::ENTRY_LEN <= param_flash::MAX_LEN
);

/// Whether the table in effect can be saved (see the assertion above; kept
/// as a run-time answer for the command handler).
pub fn fits() -> bool {
    // No store (no sectors on the F4, no FRAM found on the H7): a Save is
    // refused instead of acknowledged and dropped.
    param_flash::available(&layout::PARAM_SLOTS)
        && TABLE
            .latest()
            .is_some_and(|p| p.encoded_len() <= param_flash::MAX_LEN)
}

/// Encodes the table in effect, with the OSD settings (ADR-0027), and
/// saves both (across a reset on the F4; at once, then a reset, on the
/// H7's FRAM); returns only when there is no table yet, it does not fit,
/// or the H7's write failed (said as `SAVE_FAILED`). `deliberate`: the operator's Save (only that replaces
/// a slot of a newer format, ADR-0034 E1b), not the automatic one.
pub fn save(deliberate: bool) {
    let Some(p) = TABLE.latest() else { return };
    if p.encoded_len() > param_flash::MAX_LEN {
        return;
    }
    // The OSD settings share the sector: every save writes both records.
    let mut o = [0u8; param_flash::OSD_MAX_LEN];
    let m = crate::osd::encode(&mut o);
    // The table is encoded straight into the platform's save buffer (no
    // copy of the image on this stack, DL124).
    let encode = |b: &mut [u8]| {
        let n = p.encode(b);
        (n > 0).then_some(n)
    };
    if let Err(param_flash::FlashError::SaveFailed(_)) =
        param_flash::request_save(encode, &o[..m], deliberate)
    {
        // Written at once (the H7's FRAM) and failed: the slot saved
        // before is still current and the table in effect is not stored.
        // Said like a failed save at boot (arming refused until a Save
        // succeeds).
        BOOT.store(SAVE_FAILED, Ordering::Relaxed);
    }
}

/// Read-only platform parameters after the core's: `SERn_ALLOW`, the
/// functions UART n can carry (bit per `SERn_FUNC` code; 0 = no such port).
const INFO: usize = crate::ports::PORTS;

fn info_name(k: usize) -> Name16 {
    let mut b = [0u8; 16];
    b[..3].copy_from_slice(b"SER");
    b[3] = b'1' + u8::try_from(k).unwrap_or(0);
    b[4..10].copy_from_slice(b"_ALLOW");
    Name16(b)
}

fn info_index(name: Name16) -> Option<usize> {
    (0..INFO)
        .find(|&k| info_name(k).0 == name.0)
        .map(|k| Params::COUNT + k)
}

/// A ground request to change `name`; unknown names are dropped.
pub fn request_set(name: Name16, v: f32) -> Option<usize> {
    if let Some(i) = info_index(name) {
        // Read-only: answered with its value, never changed.
        return Some(i);
    }
    let p = TABLE.latest()?;
    let id = ParamId::from_bytes(name.0);
    let i = p.index_of(&id)?;
    #[allow(clippy::cast_possible_truncation, reason = "validated by the core")]
    let value = match p.def(i).map(|d| d.param.default) {
        Some(Value::I32(_)) => Value::I32(v as i32),
        Some(Value::Bool(_)) => Value::Bool(v != 0.0),
        _ => Value::F32(v),
    };
    CHANGES.publish(ParamUpdate {
        t: Timestamp::ZERO,
        id,
        value,
    });
    Some(i)
}

/// Index of `name` in the table, if known.
pub fn index_of(name: Name16) -> Option<usize> {
    info_index(name).or_else(|| TABLE.latest()?.index_of(&ParamId::from_bytes(name.0)))
}

/// `PARAM_VALUE` for index `i` of the table in effect.
pub fn value(i: usize) -> Option<ParamValue> {
    if let Some(k) = i.checked_sub(Params::COUNT).filter(|&k| k < INFO) {
        #[allow(clippy::cast_precision_loss, reason = "a small bitmask")]
        let mask = crate::ports::ALLOW[k].load(Ordering::Relaxed) as f32;
        return Some(ParamValue {
            param_value: mask,
            param_count: u16::try_from(count()).ok()?,
            param_index: u16::try_from(i).ok()?,
            param_id: info_name(k),
            param_type: param_type::INT32,
        });
    }
    let p = TABLE.latest()?;
    let d = &p.def(i)?.param;
    #[allow(clippy::cast_precision_loss, reason = "small integers")]
    let (v, ty) = match p.get(i)? {
        Value::F32(f) => (f, param_type::REAL32),
        Value::I32(n) => (n as f32, param_type::INT32),
        Value::Bool(b) => (if b { 1.0 } else { 0.0 }, param_type::INT32),
    };
    Some(ParamValue {
        param_value: v,
        param_count: u16::try_from(count()).ok()?,
        param_index: u16::try_from(i).ok()?,
        param_id: Name16::from_name(d.name),
        param_type: ty,
    })
}

/// Number of parameters.
pub const fn count() -> usize {
    Params::COUNT + INFO
}
