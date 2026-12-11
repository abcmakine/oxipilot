// SPDX-License-Identifier: BSD-3-Clause
//! Telemetry messages and status texts: heartbeat, pre-arm state,
//! `SYS_STATUS`, height, the rotating status lines, attitude.

use core::fmt::Write as _;
use core::sync::atomic::Ordering;
use core_math::QuatExt as _;
use core_types::{FlightMode, Outputs};

use oxi_board::load::OVERLOAD_PERCENT;
use oxi_mavlink::{Attitude, Heartbeat, StatusText, SysStatus, Text50, mode_flag, severity, state};

use crate::boot::{
    BOOT_IMU_BUS, BOOT_IMU_DRIVER, BOOT_IMU_INIT, BOOT_NO_IMAGE, BOOT_NO_IMU, BOOT_OK, FW_CRC,
    boot_fault, boot_text,
};
use crate::commands::is_armed;
#[cfg(feature = "class-plane")]
use crate::shared::VEHICLE_MAV_TYPE;
use crate::shared::{
    BARO, BARO_BAD_INSTANCE, BARO_BAD_PIN, BARO_BUS, BARO_CHIP, BARO_ERRORS, BARO_NO_BUS,
    BARO_NO_DRIVER, BARO_NONE, BARO_NOT_IN_IMAGE, BARO_PROBING, BARO_RUNNING, BARO_STARTING,
    BARO_STATE, BATTERY_LOW, BOOT, IMU_ERRORS, IMU_INIT_DETAIL, IMU_TEMP_DC, LOAD_MAX_PERCENT,
    LOAD_PERCENT, LOOP_LAST_US, LOOP_MAX_US, OUTPUTS, OVERRUNS, PREARM, PREARM_ARMED, PREARM_MS,
    PREARM_OK, PREARM_REFUSED, RESET, WORST, YAW_OSC, YAW_OSC_MAX,
};
use crate::target::BaroDev;
use crate::{battery, bdshot, gnss, log, mag, motors, osd, rc, syslink};

/// The vehicle's heartbeat: armed flag and flight mode from the core's
/// latest outputs, so the ground station never shows an armed vehicle as
/// disarmed.
pub(crate) fn heartbeat() -> Heartbeat {
    let o = OUTPUTS.latest();
    let armed = o.as_ref().is_some_and(Outputs::is_armed);
    // A board without a crystal is a warning (it arms), not a fault.
    let healthy = !boot_fault() && FW_CRC.load(Ordering::Relaxed) != 2;
    Heartbeat {
        // The mode's code is the `custom_mode` (`FlightMode::code`, the
        // contract the SITL shares).
        custom_mode: o.map_or(FlightMode::Disarmed.code(), |o| o.mode.code()),
        mav_type: mav_type(),
        autopilot: 0,
        base_mode: mode_flag::CUSTOM_MODE_ENABLED | if armed { mode_flag::SAFETY_ARMED } else { 0 },
        system_status: if !healthy || o.is_some_and(|o| o.mode == FlightMode::SafetyOverride) {
            state::CRITICAL
        } else if armed {
            state::ACTIVE
        } else {
            state::STANDBY
        },
        mavlink_version: 3,
    }
}

/// The heartbeat's `MAV_TYPE`: 2 (quadrotor) in a multirotor-only build.
#[cfg(not(feature = "class-plane"))]
#[inline(always)]
const fn mav_type() -> u8 {
    2
}

/// The heartbeat's `MAV_TYPE`: the class built at boot (ADR-0052).
#[cfg(feature = "class-plane")]
fn mav_type() -> u8 {
    VEHICLE_MAV_TYPE.load(Ordering::Relaxed)
}

/// The latest pre-arm answer (B7a), if taken within the last second:
/// `Some(None)` armed or an arm request would be accepted, `Some(Some(code))`
/// refused with that `RejectReason` code; `None`: not known.
pub(crate) fn prearm_state() -> Option<Option<u32>> {
    let at = PREARM_MS.load(Ordering::Relaxed);
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    if at == 0 || now.saturating_sub(at) > 1000 {
        return None;
    }
    match PREARM.load(Ordering::Relaxed) {
        PREARM_ARMED | PREARM_OK => Some(None),
        v if v & PREARM_REFUSED != 0 => Some(Some(v & 0xFF)),
        _ => None,
    }
}

/// The reason code of the `prearm:` line: disarmed and refused now.
pub(crate) fn prearm_refusal() -> Option<u32> {
    if is_armed() {
        return None;
    }
    prearm_state().flatten()
}

/// `SYS_STATUS` (B7a). Each sensor bit is set present and enabled only
/// when the board image has that sensor (an unknown image: none), and
/// healthy as its task reports it; the estimate (`AHRS`) and the core's
/// arm check (`PREARM_CHECK`) are always present. `imu_seen` is the IMU
/// error count at the last report: a new error makes the gyro and the
/// accelerometer unhealthy for one report.
pub(crate) fn sys_status(imu_seen: &mut u8) -> SysStatus {
    let boot = BOOT.load(Ordering::Relaxed);
    let errors = IMU_ERRORS.load(Ordering::Relaxed);
    let imu = match boot {
        BOOT_NO_IMAGE | BOOT_NO_IMU => None,
        BOOT_IMU_BUS | BOOT_IMU_DRIVER | BOOT_IMU_INIT => Some(false),
        _ => Some(errors == *imu_seen),
    };
    *imu_seen = errors;
    let baro = match BARO_STATE.load(Ordering::Relaxed) {
        BARO_NONE | BARO_NOT_IN_IMAGE => None,
        s => Some(s == BARO_RUNNING),
    };
    let o = OUTPUTS.latest();
    let attitude = o
        .as_ref()
        .is_some_and(|o| o.state.flags.supports_attitude_control());
    let armed = o.as_ref().is_some_and(Outputs::is_armed);
    let prearm = armed || prearm_state() == Some(None);
    let load = LOAD_PERCENT.load(Ordering::Relaxed);
    // The bits themselves are built where the SITL builds them too.
    oxi_report::sys_status(&oxi_report::Health {
        imu,
        mag: mag::health(),
        baro,
        gps: gnss::health(),
        rc: rc::health(),
        logging: log::health(),
        battery_v: battery::voltage_v(),
        battery_a: None,
        battery_low: BATTERY_LOW.load(Ordering::Relaxed),
        ahrs: attitude,
        prearm,
        load_percent: (load != u32::MAX).then_some(load),
    })
}

/// `LOCAL_POSITION_NED` from the latest estimate, `None` while its height
/// is not valid (`oxi_report::local_position`).
pub(crate) fn height_message() -> Option<oxi_mavlink::LocalPositionNed> {
    let o = OUTPUTS.latest()?;
    let ms = u32::try_from(o.state.t.as_micros() / 1000).unwrap_or(u32::MAX);
    oxi_report::local_position(&o.state, o.height_m, ms)
}

pub(crate) fn status() -> StatusText {
    let code = BOOT.load(Ordering::Relaxed);
    let reset = oxi_report::reset_cause(RESET.load(Ordering::Relaxed));
    // B7a: every boot line carries the reset cause (the texts leave room
    // for "; reset: BROWNOUT"); a watchdog or brown-out reset makes it
    // critical (`oxi_report::boot_text`, shared with the SITL).
    let problem = (code != BOOT_OK).then(|| boot_text(code));
    // No crystal: a warning, as for arming (`boot_fault`).
    let problem_severity = if boot_fault() {
        severity::CRITICAL
    } else {
        severity::WARNING
    };
    oxi_report::boot_text(problem, reset, problem_severity)
}

/// Fixed-buffer text for STATUSTEXT without allocation.
pub(crate) struct TextBuf {
    pub(crate) b: [u8; 50],
    pub(crate) n: usize,
}

impl core::fmt::Write for TextBuf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if self.n < 50 {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
        Ok(())
    }
}

/// The bidirectional DShot line (`bdshot::text`), a warning while the
/// replies are missing.
/// Rotation slot `20 + k`: the `k`-th of the lines that are on (syslink,
/// bidirectional DShot, output groups, OSD).
pub(crate) fn extra_text(k: u32, sys: bool, bd: bool, og: bool) -> StatusText {
    let mut k = k;
    if sys {
        if k == 0 {
            let mut t = TextBuf { b: [0; 50], n: 0 };
            syslink::text(&mut t);
            return StatusText {
                severity: severity::INFO,
                text: Text50(t.b),
            };
        }
        k -= 1;
    }
    if bd {
        if k == 0 {
            return bdshot_text();
        }
        k -= 1;
    }
    if og {
        if k == 0 {
            // The output timer groups' protocols (ADR-0048 AO3), a warning
            // when an OUT_TIMk was refused.
            let mut t = TextBuf { b: [0; 50], n: 0 };
            let warn = motors::groups_text(&mut t);
            return StatusText {
                severity: if warn {
                    severity::WARNING
                } else {
                    severity::INFO
                },
                text: Text50(t.b),
            };
        }
        k -= 1;
    }
    let _ = k;
    let mut t = TextBuf { b: [0; 50], n: 0 };
    osd::text(&mut t);
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

pub(crate) fn bdshot_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let warn = bdshot::text(&mut t);
    StatusText {
        severity: if warn {
            severity::WARNING
        } else {
            severity::INFO
        },
        text: Text50(t.b),
    }
}

/// The slowest step taken apart: "worst 1080 @12s i40 a800 l26 m120 bra".
/// i/a/l/m: us in the IMU read, `Autopilot::step`, the log feed and the
/// motor frames. Letters: b barometer sample, r RC frame, c command,
/// p parameter change, a armed, e the step raised events, t parameter
/// table published.
pub(crate) fn worst_text() -> StatusText {
    let w = |i: usize| WORST.get(i).map_or(0, |a| a.load(Ordering::Relaxed));
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = write!(
        t,
        "worst {} @{}s i{} a{} l{} m{} ",
        w(0),
        w(1),
        w(2),
        w(3),
        w(4),
        w(5)
    );
    for (bit, letter) in "brcpaet".chars().enumerate() {
        if w(6) & (1 << bit) != 0 {
            let _ = t.write_char(letter);
        }
    }
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

/// The 1 s average step load: "load 1s avg 20% max 23%, arm limit 80%".
/// At most 46 characters (two percentages of up to six digits).
pub(crate) fn yaw_osc_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let y = YAW_OSC.load(Ordering::Relaxed);
    let m = YAW_OSC_MAX.load(Ordering::Relaxed);
    let _ = write!(
        t,
        "yaw osc {} Hz {} dps, max {} Hz {} dps",
        y >> 16,
        (y & 0xFFFF) / 10,
        m >> 16,
        (m & 0xFFFF) / 10
    );
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

pub(crate) fn load_text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = match LOAD_PERCENT.load(Ordering::Relaxed) {
        u32::MAX => write!(t, "load 1s avg -, arm limit {OVERLOAD_PERCENT}%"),
        p => write!(
            t,
            "load 1s avg {p}% max {}%, arm limit {OVERLOAD_PERCENT}%",
            LOAD_MAX_PERCENT.load(Ordering::Relaxed)
        ),
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

pub(crate) fn timing() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let _ = write!(
        t,
        "loop us last {} max {} overruns {} imu err {}",
        LOOP_LAST_US.load(Ordering::Relaxed),
        LOOP_MAX_US.load(Ordering::Relaxed),
        OVERRUNS.load(Ordering::Relaxed),
        IMU_ERRORS.load(Ordering::Relaxed),
    );
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}

pub(crate) fn attitude(o: &Outputs) -> Attitude {
    let e = o.state.att.to_euler();
    let ms = o.state.t.as_micros() / 1000;
    Attitude {
        time_boot_ms: u32::try_from(ms).unwrap_or(u32::MAX),
        roll: e.x,
        pitch: e.y,
        yaw: e.z,
        rollspeed: o.state.gyro_rps.x,
        pitchspeed: o.state.gyro_rps.y,
        yawspeed: o.state.gyro_rps.z,
    }
}

/// The barometer's status line (moved here from `setup.rs`, ADR-0059 K2).
pub(crate) fn baro_status() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let errs = BARO_ERRORS.load(Ordering::Relaxed);
    let _ = match (BARO_STATE.load(Ordering::Relaxed), BARO.latest()) {
        (BARO_RUNNING, Some(s)) => {
            // Integers only: float formatting would cost ~10 KB of flash.
            #[allow(clippy::cast_possible_truncation, reason = "plausible ranges")]
            let (pa, dc) = (s.pressure_pa as i32, (s.temp_c * 10.0) as i32);
            let it = IMU_TEMP_DC.load(Ordering::Relaxed);
            let why = IMU_INIT_DETAIL.load(Ordering::Relaxed);
            if why != 0 {
                let (a, b) = ((why >> 8) & 0xFF, why & 0xFF);
                match why >> 16 {
                    1 => write!(t, "baro {pa} Pa; imu id want {a:#04x} got {b:#04x}"),
                    2 => write!(t, "baro {pa} Pa; imu reg {a:#04x} reads {b:#04x}"),
                    _ => write!(t, "baro {pa} Pa; imu bus error at init"),
                }
            } else if it == i32::MIN {
                write!(t, "baro {pa} Pa; imu: no sample yet")
            } else {
                let chip = usize::from(BARO_CHIP.load(Ordering::Relaxed))
                    .checked_sub(1)
                    .and_then(|i| BaroDev::IDS.get(i))
                    .copied()
                    .unwrap_or("?");
                write!(
                    t,
                    "baro {chip} {pa} Pa {}{}.{} C imu {}{}.{} C err {errs}",
                    if dc < 0 { "-" } else { "" },
                    (dc / 10).abs(),
                    (dc % 10).abs(),
                    if it < 0 { "-" } else { "" },
                    (it / 10).abs(),
                    (it % 10).abs()
                )
            }
        }
        (BARO_STARTING | BARO_RUNNING, _) => write!(t, "baro: starting, err {errs}"),
        (BARO_PROBING, _) => write!(
            t,
            "baro i2c{}: no barometer answers, probe {errs}",
            BARO_BUS.load(Ordering::Relaxed)
        ),
        (code, _) => write!(
            t,
            "baro: {}",
            match code {
                BARO_NOT_IN_IMAGE => "not in board image",
                BARO_NO_BUS => "its bus is not in the image",
                BARO_BAD_INSTANCE => "bus is not i2c1..3",
                BARO_BAD_PIN => "bus pin invalid",
                BARO_NO_DRIVER => "driver not in this firmware",
                _ => "none",
            }
        ),
    };
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}
