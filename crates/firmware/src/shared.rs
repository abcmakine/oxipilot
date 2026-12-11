// SPDX-License-Identifier: BSD-3-Clause
//! The firmware's state that no MCU family owns: the control interrupt's
//! state (`Ctrl`, `CTRL`) and the statics the control step, the link and
//! the telemetry share (timing, load, pre-arm answer, the bus topics the
//! step publishes, the boot and command flags), named by their path
//! (`crate::shared::NAME`) wherever they are used.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};
use core_autopilot::Autopilot;

use oxi_board::load::LoadWindow;
use oxi_drivers::ImuDevice;
use platform_embassy::i2c::I2cBus;
use platform_embassy::spi::SpiDev;

use crate::boot::BOOT_OK;
#[cfg(feature = "nn")]
use crate::nn;
use crate::{log, motors};

/// No I2C drivers yet in this build step (baro follows); fills `I`.
pub(crate) enum NoI2c {}
impl oxi_hal::i2c::ErrorType for NoI2c {
    type Error = core::convert::Infallible;
}
impl oxi_hal::i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _: u8,
        _: &mut [oxi_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}

pub(crate) type ImuDev = ImuDevice<SpiDev, I2cBus>;

/// Placeholder SPI type for drivers on I2C.
pub(crate) enum NoSpi {}
impl oxi_hal::spi::ErrorType for NoSpi {
    type Error = core::convert::Infallible;
}
impl oxi_hal::spi::SpiDevice for NoSpi {
    fn transaction(
        &mut self,
        _: &mut [oxi_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}

/// State owned by the control interrupt.
pub(crate) struct Ctrl {
    pub(crate) ap: Autopilot,
    pub(crate) imu: Option<ImuDev>,
    /// Chip frame to vehicle body frame: the board file's rotation, then
    /// the user's mounting (`BRD_ROT`, `BRD_*_OFF`), as read at boot.
    pub(crate) mount: oxi_board::mounting::Mounting,
    pub(crate) t0_us: u64,
    /// Fed after every completed step: a stalled loop trips it (the STM32
    /// resets the board, the K3 cuts the outputs; ADR-0059 Decision 10).
    pub(crate) wdg: platform_embassy::watchdog::Loop,
    /// `BARO.published()` already handed to the core.
    pub(crate) baro_seen: u64,
    /// `rc::FRAME.published()` already handed to the core.
    pub(crate) rc_seen: u64,
    /// `battery::SAMPLE.published()` already handed to the core.
    pub(crate) battery_seen: u64,
    /// `gnss::FIX.published()` already handed to the core.
    pub(crate) gnss_seen: u64,
    /// `mag::SAMPLE.published()` already handed to the core.
    pub(crate) mag_seen: u64,
    /// `bdshot::SAMPLE.published()` already handed to the core.
    pub(crate) rpm_seen: u64,
    /// [`GCS_HEARTBEATS`] already handed to the core.
    pub(crate) gcs_seen: u32,
    /// The neural-network door's results in and snapshot out (ADR-0054).
    #[cfg(feature = "nn")]
    pub(crate) nn: nn::Feed,
    /// ESC outputs (DShot) from the board image; see `motors.rs` for the
    /// safety rules.
    pub(crate) motors: Option<motors::Motors>,
    /// Flight log feed (ADR-0013).
    pub(crate) log: log::Feed,
    /// Parameter changes from the ground.
    pub(crate) param_rx: crate::topic::ParamChangesRx<'static>,
    /// Arm, disarm and mode commands from the ground.
    pub(crate) cmd_rx: crate::topic::CommandsRx<'static>,
    /// Steps since the table was last published.
    pub(crate) since_table: u16,
    /// Steps between two table publications (250 ms of steps).
    pub(crate) table_every: u16,
    /// Steps since the pre-arm answer was last taken ([`PREARM`]).
    pub(crate) since_prearm: u16,
    /// Steps between two pre-arm answers at least (100 ms of steps).
    pub(crate) prearm_every: u16,
    /// 1 s average step load (`oxi_board::load`); its flag refuses arming.
    pub(crate) load: LoadWindow,
    /// Yaw-rate oscillation over the running second (bench diagnostic).
    pub(crate) yaw_osc: YawOsc,
}

/// The control state. Written once by `main` before the loop timer is
/// enabled; from then on only the TIM6 handler touches it. That handler
/// cannot re-enter itself, so no critical section is needed around
/// `step()` - which would block USB and every other interrupt for the
/// whole step (seen on the first flash: USB starved).
pub(crate) struct IsrCell(pub(crate) UnsafeCell<Option<Ctrl>>);
// SAFETY: see the type's documentation - a single owner at a time.
unsafe impl Sync for IsrCell {}
pub(crate) static CTRL: IsrCell = IsrCell(UnsafeCell::new(None));

/// The latest pre-arm answer of the core (B7a), taken in the control
/// interrupt: [`PREARM_NONE`] before the first, [`PREARM_ARMED`],
/// [`PREARM_OK`] (an arm request would be accepted) or [`PREARM_REFUSED`]
/// with the `RejectReason` code in the low byte.
pub(crate) static PREARM: AtomicU32 = AtomicU32::new(PREARM_NONE);
/// When [`PREARM`] was taken, ms since boot (0: never).
pub(crate) static PREARM_MS: AtomicU32 = AtomicU32::new(0);
pub(crate) const PREARM_NONE: u32 = 0;
pub(crate) const PREARM_ARMED: u32 = 1;
pub(crate) const PREARM_OK: u32 = 2;
pub(crate) const PREARM_REFUSED: u32 = 0x100;
/// The battery monitor's filtered voltage is under `BAT_WARN_V` per cell
/// (taken with [`PREARM`]).
pub(crate) static BATTERY_LOW: AtomicBool = AtomicBool::new(false);

/// Control loop timing (DWT cycle counter), microseconds.
pub(crate) static LOOP_LAST_US: AtomicU32 = AtomicU32::new(0);
pub(crate) static LOOP_MAX_US: AtomicU32 = AtomicU32::new(0);
/// Worst step with a barometer sample, and without, µs.
pub(crate) static BARO_STEP_MAX_US: AtomicU32 = AtomicU32::new(0);
pub(crate) static PLAIN_STEP_MAX_US: AtomicU32 = AtomicU32::new(0);
/// The slowest step so far, taken apart: total us, seconds since boot,
/// then the us spent reading the IMU, in `Autopilot::step`, feeding the
/// log and sending the motor frames, and what the step carried
/// ([`worst_text`]). One writer (the control interrupt); a reader may see
/// two steps mixed, which a diagnostic line can live with.
pub(crate) static WORST: [AtomicU32; 7] = [const { AtomicU32::new(0) }; 7];
/// Average step load of the last full 1 s window, percent of the step
/// period (`u32::MAX` before the first window closed), and the highest
/// window since boot. Written once a second by the control interrupt.
pub(crate) static LOAD_PERCENT: AtomicU32 = AtomicU32::new(u32::MAX);
pub(crate) static LOAD_MAX_PERCENT: AtomicU32 = AtomicU32::new(0);
/// Yaw-rate oscillation of the last full second: frequency in Hz in the
/// high half, peak rate in tenths of a degree per second in the low half.
pub(crate) static YAW_OSC: AtomicU32 = AtomicU32::new(0);
/// The second with the highest frequency since boot, packed the same way.
pub(crate) static YAW_OSC_MAX: AtomicU32 = AtomicU32::new(0);

/// Counts sign changes of the yaw rate over one second, with a small
/// hysteresis, and keeps the peak. A control-loop oscillation shows up as
/// a frequency here; the 8 Hz motor telemetry aliases it away.
pub(crate) struct YawOsc {
    /// Steps in one second at the loop rate.
    pub(crate) window: u16,
    pub(crate) steps: u16,
    pub(crate) crossings: u16,
    pub(crate) positive: bool,
    pub(crate) peak_rps: f32,
}

impl YawOsc {
    /// Below this the sign is not trusted (about 1 deg/s).
    const HYSTERESIS_RPS: f32 = 0.02;

    pub(crate) const fn new(loop_hz: u16) -> Self {
        Self {
            window: loop_hz,
            steps: 0,
            crossings: 0,
            positive: false,
            peak_rps: 0.0,
        }
    }

    /// One step; after a second of steps gives the packed result.
    pub(crate) fn add(&mut self, yaw_rps: f32) -> Option<u32> {
        if yaw_rps > Self::HYSTERESIS_RPS && !self.positive {
            self.positive = true;
            self.crossings = self.crossings.saturating_add(1);
        } else if yaw_rps < -Self::HYSTERESIS_RPS && self.positive {
            self.positive = false;
            self.crossings = self.crossings.saturating_add(1);
        }
        let a = if yaw_rps < 0.0 { -yaw_rps } else { yaw_rps };
        if a > self.peak_rps {
            self.peak_rps = a;
        }
        self.steps += 1;
        if self.steps < self.window {
            return None;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped, display only"
        )]
        let peak = (self.peak_rps * 572.96).clamp(0.0, 65535.0) as u32;
        let packed = u32::from(self.crossings / 2) << 16 | peak;
        self.steps = 0;
        self.crossings = 0;
        self.peak_rps = 0.0;
        Some(packed)
    }
}
/// Periods missed because a step outlasted its period.
pub(crate) static OVERRUNS: AtomicU32 = AtomicU32::new(0);
/// After an overrun the next period is left empty so I/O still runs.
pub(crate) static SKIP_NEXT: AtomicBool = AtomicBool::new(false);
pub static OUTPUTS: crate::topic::Outputs = crate::topic::Outputs::new();
/// The outputs of the steps that raised an event, for the log: the log
/// writes `OUTPUTS` 25 times a second, and an event on any other step (an
/// arm, a mode change, a battery counted) was not in the log at all (seen
/// on the bench, 2026-11-18). A saturation event alone does not count: it
/// can come on every step.
pub static EVENT_OUTPUTS: crate::topic::EventOutputs = crate::topic::EventOutputs::new();
/// Commands for the core from the ground station (arm, disarm, mode); the
/// control interrupt hands them to `step`, where they get the core's
/// checks. Disarm is among them: it must not depend on the RC link.
pub static COMMANDS: crate::topic::Commands = crate::topic::Commands::new();
/// Ground-station heartbeats received (HEARTBEAT with `MAV_TYPE_GCS`, on
/// USB or the radio); the control interrupt gives the core one
/// `Inputs::gcs_heartbeat` per change: with `RC_NEED` 0 the ground station
/// is the supervising link and the core times it out.
pub(crate) static GCS_HEARTBEATS: AtomicU32 = AtomicU32::new(0);
/// `MAV_TYPE_GCS`.
pub(crate) const MAV_TYPE_GCS: u8 = 6;
/// MAVLink bytes and whole frames taken from the radio tunnel (status
/// line `syslink ... up B/F`): what the ground station's uplink really
/// delivers.
pub(crate) static RADIO_UP_BYTES: AtomicU32 = AtomicU32::new(0);
pub(crate) static RADIO_UP_FRAMES: AtomicU32 = AtomicU32::new(0);
/// Ground-station heartbeats counted, for the same line.
pub(crate) fn gcs_heartbeats() -> u32 {
    GCS_HEARTBEATS.load(Ordering::Relaxed)
}
/// Barometer samples from the I/O task to the control loop.
pub(crate) static BARO: crate::topic::Baro = crate::topic::Baro::new();
pub(crate) static BARO_STATE: AtomicU8 = AtomicU8::new(BARO_NONE);
pub(crate) static BARO_ERRORS: AtomicU32 = AtomicU32::new(0);
/// The barometer in use: its index in `BaroDev::IDS` plus one; 0 none yet.
pub(crate) static BARO_CHIP: AtomicU8 = AtomicU8::new(0);
/// The I2C instance the F4 probes for its barometer (status line).
pub(crate) static BARO_BUS: AtomicU8 = AtomicU8::new(0);
/// Last IMU die temperature, 0.1 C: a second thermometer to cross-check
/// the barometer's temperature.
pub(crate) static IMU_TEMP_DC: core::sync::atomic::AtomicI32 =
    core::sync::atomic::AtomicI32::new(i32::MIN);
pub(crate) const BARO_NONE: u8 = 0;
pub(crate) const BARO_STARTING: u8 = 1;
pub(crate) const BARO_RUNNING: u8 = 2;
pub(crate) const BARO_NOT_IN_IMAGE: u8 = 3;
pub(crate) const BARO_NO_BUS: u8 = 4;
pub(crate) const BARO_BAD_INSTANCE: u8 = 5;
pub(crate) const BARO_BAD_PIN: u8 = 6;
pub(crate) const BARO_NO_DRIVER: u8 = 7;
/// No candidate answered a probe round yet (the F4's probe).
pub(crate) const BARO_PROBING: u8 = 8;
/// Boot status code, reported as STATUSTEXT ([`boot_text`]).
pub(crate) static BOOT: AtomicU8 = AtomicU8::new(BOOT_OK);
pub(crate) static IMU_ERRORS: AtomicU8 = AtomicU8::new(0);
/// Why the IMU's `init` failed, 0 when it did not: kind (1 chip id, 2 a
/// register that did not keep its value, 3 the bus) in bits 16.., then
/// two bytes of detail.
pub(crate) static IMU_INIT_DETAIL: AtomicU32 = AtomicU32::new(0);
/// A reboot to a bootloader was accepted: 0 none, [`TO_BOOTLOADER`],
/// [`TO_ROM_LOADER`].
pub(crate) static WANT_DFU: AtomicU8 = AtomicU8::new(0);
/// [`WANT_DFU`]: the board's bootloader (OxiBoot through the request word;
/// an interim bootloader through its stay value; the ROM loader on a
/// board without a layout).
pub(crate) const TO_BOOTLOADER: u8 = 1;
/// [`WANT_DFU`]: the chip's ROM loader, the explicit second command.
pub(crate) const TO_ROM_LOADER: u8 = 2;
/// A plain reboot was accepted (`PREFLIGHT_REBOOT_SHUTDOWN` param1 1).
pub(crate) static WANT_REBOOT: AtomicBool = AtomicBool::new(false);
/// Bench test: the control loop stops (spins) so the watchdog must reset.
pub(crate) static HANG_TEST: AtomicBool = AtomicBool::new(false);
pub(crate) static RESET: AtomicU8 = AtomicU8::new(0);
/// Outputs the output stage drives (one past the last; ADR-0048 AO2).
pub(crate) static MOTOR_COUNT: AtomicU8 = AtomicU8::new(0);
/// The heartbeat's `MAV_TYPE`, set at boot from the vehicle class built
/// (ADR-0052): 2 quadrotor, 1 fixed wing. Only in a build with a plane.
#[cfg(feature = "class-plane")]
pub(crate) static VEHICLE_MAV_TYPE: AtomicU8 = AtomicU8::new(2);
/// `MAV_CMD_USER_1`: bench beep on every ESC, param1 = tone 1..=5; refused
/// while armed (Oxipilot use, not a standard MAVLink meaning).
pub(crate) const CMD_ESC_BEEP: u16 = 31_010;
/// `MAV_CMD_DO_MOTOR_TEST` (ADR-0015): param1 output (1-based, board
/// order), param2 throttle type (0 = percent only), param3 percent, param4
/// timeout s (at most 3); a throttle of 0 stops the test.
pub(crate) const CMD_MOTOR_TEST: u16 = 209;
/// Bench profile chosen at this boot (parameter `BENCH_PROFILE`).
pub(crate) static BENCH: AtomicBool = AtomicBool::new(false);
/// Arming without Remote ID chosen at this boot (parameter
/// `RID_REQUIRED` false, and not the bench profile; ADR-0039).
pub(crate) static NO_RID: AtomicBool = AtomicBool::new(false);
