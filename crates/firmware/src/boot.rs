// SPDX-License-Identifier: BSD-3-Clause
//! The boot status no MCU family owns: what starts the firmware, the
//! boot codes and their texts, the loop rate the board image asks for,
//! the parameters loaded at boot, and the platform-fault answer arming
//! and the status texts share (ADR-0059 K2).

use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use oxi_board::load::DEFAULT_LOOP_HZ;

use crate::shared::{BENCH, BOOT, NO_RID};
use crate::{osd, params, syslink};

/// Whether external power holds the motor outputs: the power co-processor
/// reports the vehicle charging or on USB power (ADR-0024 section 8).
/// Not under the bench profile: a bench run is on the cable by nature
/// (propellers off, motors capped, time-limited), and it is where the
/// log and the status lines are read over USB.
pub(crate) fn power_hold() -> bool {
    syslink::power_hold() && !BENCH.load(Ordering::Relaxed)
}

/// Boot check result: 0 ok, 1 unstamped, 2 mismatch.
pub(crate) static FW_CRC: AtomicU8 = AtomicU8::new(1);
/// What starts this firmware (`layout::STARTER`, from `build.rs`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Starter {
    /// OxiBoot, from slot A after the image header.
    #[allow(dead_code, reason = "a build has one starter")]
    OxiBoot,
    /// The bootloader the board shipped with, from slot A's start
    /// (`[boot.interim]`).
    #[allow(dead_code, reason = "a build has one starter")]
    Interim,
    /// Nothing of ours: a board without a layout (`board.app_offset`).
    #[allow(dead_code, reason = "a build has one starter")]
    Direct,
}

/// Core cycles per microsecond (the cycle counter runs at the core clock):
/// 168 on the F405, the MCU table's `sys_hz` on the H7. Every step and
/// bench time is cycles divided by this.
pub(crate) const CYCLES_PER_US: u32 = platform_embassy::cycles::PER_US;

/// The control loop rate [`start_loop_timer`] runs, Hz: the board image's
/// `loop_hz` ([`fits_this_firmware`]), [`DEFAULT_LOOP_HZ`] without an image
/// or with a rate this firmware does not run (that boot is a fault). Written
/// once at boot, before the loop timer starts.
pub(crate) static LOOP_HZ: AtomicU16 = AtomicU16::new(DEFAULT_LOOP_HZ);

/// The control loop rate, Hz ([`LOOP_HZ`]).
pub(crate) fn loop_hz() -> u16 {
    LOOP_HZ.load(Ordering::Relaxed)
}

/// Loads the stored parameter and OSD tables (a pending save first) and
/// sets the profile flags they decide; returns the table, the bench
/// profile and `RID_REQUIRED`.
#[inline(always)]
pub(crate) fn load_params() -> (core_autopilot::params::Params, bool, bool) {
    let table = params::boot();
    osd::boot();
    let bench = table.system.bench_profile;
    BENCH.store(bench, Ordering::Relaxed);
    // ADR-0039: anything but a stored `false` keeps the requirement.
    let rid_required = table.system.rid_required;
    NO_RID.store(!bench && !rid_required, Ordering::Relaxed);
    (table, bench, rid_required)
}

/// Whether a boot fault must keep the vehicle from arming: the image
/// check failed, the board setup is incomplete, or the parameter store did
/// not give the last saved table. The core refuses arming with
/// `PlatformFault` for the whole run; a reflash, a fixed board image or a
/// successful Save (which restarts) clears it.
pub(crate) fn platform_fault() -> bool {
    FW_CRC.load(Ordering::Relaxed) == 2 || boot_fault() || params::store_fault()
}

/// A boot code that means the board is not set up as its image says. A
/// board without a crystal (`BOOT_NO_HSE`) is a warning, not a fault: it
/// flies on the internal oscillator. Arming, the heartbeat's
/// `system_status`, the boot STATUSTEXT's severity and the LED all follow
/// this one answer.
pub(crate) fn boot_fault() -> bool {
    !matches!(BOOT.load(Ordering::Relaxed), BOOT_OK | BOOT_NO_HSE)
}

/// The arm-refusal text for `PlatformFault` (after "arm refused: ", 37
/// characters left in the STATUSTEXT): which fault, and what to do.
pub(crate) fn platform_fault_text() -> &'static str {
    if FW_CRC.load(Ordering::Relaxed) == 2 {
        "firmware CRC mismatch: reflash"
    } else if boot_fault() {
        "board setup fault (boot message)"
    } else {
        params::fault_text()
    }
}

pub(crate) const BOOT_OK: u8 = 0;
pub(crate) const BOOT_NO_IMAGE: u8 = 1;
pub(crate) const BOOT_NO_IMU: u8 = 2;
pub(crate) const BOOT_IMU_BUS: u8 = 3;
pub(crate) const BOOT_IMU_DRIVER: u8 = 4;
pub(crate) const BOOT_IMU_INIT: u8 = 5;
pub(crate) const BOOT_NO_HSE: u8 = 6;
pub(crate) const BOOT_APP_OFFSET: u8 = 7;
pub(crate) const BOOT_LOOP_RATE: u8 = 8;
pub(crate) const BOOT_CLASS_MULTIROTOR: u8 = 9;
pub(crate) const BOOT_CLASS_PLANE: u8 = 10;
/// The control loop's watchdog did not start (the K3's RTI): the loop
/// would run with nothing to cut the outputs if it stalled.
pub(crate) const BOOT_NO_WATCHDOG: u8 = 11;

/// The boot line before its reset cause: at most 33 characters, so
/// "; reset: BROWNOUT" still fits the 50 of a STATUSTEXT; each starts with
/// one of the prefixes the ground station reads as the boot line
/// (`Oxipilot `, `no board image`, `board image `, `imu `).
pub(crate) fn boot_text(code: u8) -> &'static str {
    match code {
        BOOT_NO_IMAGE => "no board image in flash",
        BOOT_NO_IMU => "board image has no imu sensor",
        BOOT_IMU_BUS => "imu bus could not be configured",
        BOOT_IMU_DRIVER => "imu driver not in this firmware",
        BOOT_IMU_INIT => "imu did not answer (WHO_AM_I)",
        BOOT_NO_HSE => "board image has no crystal",
        BOOT_APP_OFFSET => "board image app_offset mismatch",
        BOOT_LOOP_RATE => "board image loop_hz unsupported",
        BOOT_CLASS_MULTIROTOR => "board image needs multirotor",
        BOOT_CLASS_PLANE => "board image needs plane",
        BOOT_NO_WATCHDOG => "Oxipilot watchdog did not start",
        _ => "Oxipilot ready",
    }
}
