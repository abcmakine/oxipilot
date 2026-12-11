// SPDX-License-Identifier: BSD-3-Clause
//! Installing the control state the loop runs on, no MCU family's own:
//! the board image check (classes, loop rate) and the vehicle, the core
//! with its config, the log feed and the outputs put in [`CTRL`] before
//! the loop timer starts (ADR-0059 K2).

use core::sync::atomic::Ordering;
use core_autopilot::{Autopilot, Config};
use core_types::ResetCause;

use oxi_board::image::BoardImage;
use oxi_board::load::{LoadWindow, steps_in_ms};

use crate::boot::{
    BOOT_APP_OFFSET, BOOT_CLASS_MULTIROTOR, BOOT_CLASS_PLANE, BOOT_LOOP_RATE, loop_hz,
    platform_fault,
};
#[cfg(oxi_family = "k3")]
use crate::boot::{BOOT_NO_WATCHDOG, boot_fault};
#[cfg(feature = "nn")]
use crate::nn;
#[cfg(oxi_family = "k3")]
use crate::shared::BOOT;
#[cfg(feature = "class-plane")]
use crate::shared::VEHICLE_MAV_TYPE;
use crate::shared::{COMMANDS, CTRL, Ctrl, ImuDev, MOTOR_COUNT, YawOsc};
use crate::{layout, log, motors, params, plans};

/// The vehicle classes this firmware was built with, one `class-*`
/// feature each (DL71, ADR-0052 section 2).
const CLASSES_BUILT: u8 = if cfg!(feature = "class-multirotor") {
    oxi_board::classes::MULTIROTOR
} else {
    0
} | if cfg!(feature = "class-plane") {
    oxi_board::classes::PLANE
} else {
    0
};

/// Whether the board image fits this build: the same application offset
/// as the link address (`board.app_offset`, `OXI_BOARD` at build time),
/// every vehicle class the image asks for built in (ADR-0052), and a loop
/// rate this firmware runs (`oxi_board::load::loop_rate`); gives that
/// rate.
pub(crate) fn fits_this_firmware(b: &BoardImage) -> Result<u16, u8> {
    if usize::try_from(b.app_offset).ok() != Some(layout::APP_OFFSET) {
        Err(BOOT_APP_OFFSET)
    } else if let Some(c) = oxi_board::classes::first_missing(b.classes, CLASSES_BUILT) {
        Err(if c == oxi_board::classes::PLANE {
            BOOT_CLASS_PLANE
        } else {
            BOOT_CLASS_MULTIROTOR
        })
    } else {
        oxi_board::load::loop_rate(b.loop_hz).ok_or(BOOT_LOOP_RATE)
    }
}

/// The vehicle of a multirotor-only build: the `FRAME_TYPE` frame and the
/// rotors' spin the board file states.
#[cfg(not(feature = "class-plane"))]
#[inline(always)]
fn vehicle_for(
    table: &core_autopilot::params::Params,
    image: Option<&BoardImage>,
) -> core_vehicle::Vehicle {
    core_vehicle::Vehicle::Multirotor(core_autopilot::params::vehicle(
        table,
        image.is_some_and(|b| b.spin_reversed),
    ))
}

/// The vehicle of a build with the plane (ADR-0052 section 2 item 6):
/// `FRAME_CLASS`, the board image's default class for -1, a plane always
/// without the multirotor class; a plane on its `FW_AIRFRAME`. Sets the
/// heartbeat's `MAV_TYPE`.
#[cfg(feature = "class-plane")]
fn vehicle_for(
    table: &core_autopilot::params::Params,
    image: Option<&BoardImage>,
) -> core_vehicle::Vehicle {
    let multirotor = core_vehicle::Vehicle::Multirotor(core_autopilot::params::vehicle(
        table,
        image.is_some_and(|b| b.spin_reversed),
    ));
    let plane = core_autopilot::plane::params::plane_selected(
        table.class.frame_class,
        image.is_some_and(|b| b.default_class == oxi_board::classes::PLANE),
        cfg!(feature = "class-multirotor"),
    );
    let v = if plane {
        core_vehicle::Vehicle::from_plane(core_vehicle::PlaneParams::from_code(
            table.plane.airframe,
        ))
    } else {
        None
    };
    VEHICLE_MAV_TYPE.store(if v.is_some() { 1 } else { 2 }, Ordering::Relaxed);
    v.unwrap_or(multirotor)
}

/// Builds the control state (the output stage, the core with its config,
/// the log feed) and puts it in [`CTRL`], before the loop timer starts.
/// Returns the step clock's start and the loop rate. Out of line
/// (`#[inline(never)]`) so its temporaries, about 13 KB, never sit in
/// `main`'s poll frame, which stays on the stack under every interrupt.
#[inline(never)]
#[allow(
    clippy::too_many_arguments,
    reason = "the boot state main has at this point"
)]
pub(crate) fn install_ctrl(
    image: Option<&BoardImage>,
    table: &core_autopilot::params::Params,
    reset: ResetCause,
    bench: bool,
    rid_required: bool,
    imu: Option<ImuDev>,
    rotation: u8,
) -> (u64, u16) {
    let motors = image.and_then(|b| motors::Motors::from_image(b, table));
    MOTOR_COUNT.store(
        motors
            .as_ref()
            .map_or(0, |m| u8::try_from(m.len()).unwrap_or(u8::MAX)),
        Ordering::Relaxed,
    );
    let loop_hz = loop_hz();
    // The K3's RTI can fail to start (embassy-k3 refuses its
    // configuration); that is a boot fault, known before the core's
    // config is built, so arming is refused and the boot line says why
    // (DL474). The STM32's IWDG always starts, where it did.
    #[cfg(oxi_family = "k3")]
    let wdg = {
        let w = platform_embassy::watchdog::Loop::start();
        if !w.running() && !boot_fault() {
            BOOT.store(BOOT_NO_WATCHDOG, Ordering::Relaxed);
        }
        w
    };
    let config = Config {
        loop_rate_hz: f32::from(loop_hz),
        reset_cause: reset,
        params: *table,
        // The frame the user chose (ADR-0016) and the rotors' spin the board
        // file states (ADR-0030): all the control path takes of a vehicle.
        // The core learns the hover thrust in flight
        // (`Autopilot::hover_thrust`).
        vehicle: vehicle_for(table, image),
        board_outputs: MOTOR_COUNT.load(Ordering::Relaxed),
        board_functions: image.map_or(
            core_autopilot::params::NO_BOARD_FUNCTIONS,
            motors::board_functions,
        ),
        platform_fault: platform_fault(),
        compliance: if bench {
            core_types::ComplianceConfig::bench()
        } else if !rid_required {
            core_types::ComplianceConfig::without_remote_id()
        } else {
            core_types::ComplianceConfig::regulated()
        },
        ..Config::multirotor_default()
    };
    // ADR-0028: where the log goes and in which mode, among what the board
    // offers; a refused or lowered choice is said at every connection.
    let choice = log::choose(image, table.system.log_dest, table.system.log_mode);
    // The header says the mode the log really has (replay trusts it).
    let mut header_params = config.params;
    let _ = core_autopilot::params::Table::set(
        &mut header_params,
        &core_types::ParamId::from_name("LOG_MODE"),
        core_types::ParamValue::I32(i32::from(choice.mode)),
        false,
    );
    let feed = log::Feed::new(
        &oxi_log::LogHeader {
            loop_rate_hz: config.loop_rate_hz,
            rng_seed: config.rng_seed,
            vehicle: config.vehicle,
            compliance: config.compliance,
            params: header_params,
            reset_cause: config.reset_cause,
            board_outputs: config.board_outputs,
            board_functions: config.board_functions,
            platform_fault: config.platform_fault,
        },
        log::Mode::from_param(i32::from(choice.mode)),
        loop_hz,
        // The bench timing test (ADR-0028): under the bench profile the
        // USB stream carries the armed pace while disarmed. Not to the
        // flash, whose ring the pacing protects (ADR-0013 amendment).
        bench && log::stream_selected_by(&choice),
    );
    let table_every = u16::try_from(steps_in_ms(250, loop_hz)).unwrap_or(u16::MAX);
    params::TABLE.publish(*table);
    let t0_us = embassy_time::Instant::now().as_micros();
    // Written in place (no named copy of the whole state on the stack).
    // SAFETY: the timer (the only other user) is not running yet.
    let slot = unsafe { &mut *CTRL.0.get() };
    *slot = Some(Ctrl {
        ap: Autopilot::new(config),
        log: feed,
        imu,
        mount: oxi_board::mounting::Mounting::new(rotation, &params::board_mounting(table)),
        t0_us,
        #[cfg(oxi_family = "k3")]
        wdg,
        #[cfg(not(oxi_family = "k3"))]
        wdg: platform_embassy::watchdog::Loop::start(),
        motors,
        baro_seen: 0,
        rc_seen: 0,
        battery_seen: 0,
        gnss_seen: 0,
        mag_seen: 0,
        rpm_seen: 0,
        gcs_seen: 0,
        #[cfg(feature = "nn")]
        nn: nn::Feed::new(),
        param_rx: params::CHANGES.subscribe(),
        cmd_rx: COMMANDS.subscribe(),
        since_table: table_every,
        table_every,
        since_prearm: 0,
        prearm_every: u16::try_from(steps_in_ms(100, loop_hz)).unwrap_or(u16::MAX),
        load: LoadWindow::for_rate(loop_hz),
        yaw_osc: YawOsc::new(loop_hz),
    });
    // The neural-network door's boot check (ADR-0054 NNe): what this
    // image can feed the ports with.
    #[cfg(feature = "nn")]
    if let Some(c) = slot.as_mut() {
        c.ap.set_nn_platform(nn::platform());
    }
    // The plans (ADR-0057 NP1): the core's mission storage, the plans kept
    // on the parameter store's medium loaded and the mission offered to
    // the first step.
    if let Some(c) = slot.as_mut() {
        plans::boot(&mut c.ap);
    }
    // The DShot drivers, in place in the control state.
    if let (Some(c), Some(b)) = (slot.as_ref(), image)
        && let Some(m) = c.motors.as_ref()
    {
        m.start_dshot(b, table);
    }
    (t0_us, loop_hz)
}
