// SPDX-License-Identifier: BSD-3-Clause
//! The board's own compass on SPI (H7 and K3 families; ADR-0033 BC7i): a compass
//! inside an IMU chip, reached through that chip's I2C master
//! (`oxi_drivers::mag::icm20948_ak09916`: the AK09916 in an ICM-20948).
//!
//! [`setup`] takes the image's `mag` sensor on an SPI bus at boot, before
//! the control loop starts. The compass task ([`crate::mag::task`]; on
//! the control image of a board whose I2C compass runs on another image,
//! `mag::frame_task`, ADR-0031 P8c) calls [`Internal::tick`] every 20 ms: the driver's start steps with their
//! waits counted in ticks (no step blocks the I/O executor), then one read
//! per tick. The compass task publishes these samples only while no
//! external compass answers: an external compass comes first, as PX4 gives
//! an external one the higher priority (75 against 50). The rotation is
//! the image's, then the board's mounting in the vehicle (`BRD_ROT`,
//! `BRD_*_OFF`): a compass on the board follows the board, and `MAG_ROT`
//! (an external module's mounting) does not apply to it, as PX4's
//! internal compasses follow the board rotation.
//!
//! The bus is usually the control loop's IMU bus: every transaction runs
//! with interrupts held off ([`Held`], as the barometer on that bus), so
//! the control step never cuts into one; the longest is 12 bytes. When the
//! chip holding the compass is itself the IMU the control loop reads, the
//! compass starts at boot, before the loop, beside the IMU driver
//! (`Driver::beside_imu`: no reset, the IMU's configuration kept), and
//! is never started again: its start writes bank 3, which would cut into
//! the step's reads of the same chip; its reads stay in bank 0.
//!
//! A failed start is retried once a second; half a second of read errors
//! (the AK09916 no longer acknowledging on the chip's bus) starts again.

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use core_math::Vec3Ext as _;
use core_types::{MagSample, SensorId, Timestamp};
use oxi_board::image::{BoardImage, BusKind, Sensor};
use oxi_board::mounting::Mounting;
use oxi_drivers::mag::icm20948_ak09916::Driver;
use oxi_drivers::{DriverError, Mag as _};
use oxi_hal::spi::{ErrorType, Operation, SpiDevice};
use platform_embassy::gpio::Pin;
use platform_embassy::spi::{SpiBus, SpiDev, SpiTimeout};

/// What the compass on SPI is doing (`NONE`: no such sensor in the image).
pub static STATE: AtomicU8 = AtomicU8::new(NONE);
/// The last failed start, [`fault`]'s form.
pub static FAULT: AtomicU32 = AtomicU32::new(0);
/// Starts that failed or were restarted after read errors.
pub static STARTS: AtomicU32 = AtomicU32::new(0);
/// Read errors.
pub static ERRORS: AtomicU32 = AtomicU32::new(0);
/// Samples the compass dropped for a magnetic overflow (`HOFL`).
pub static OVERFLOWS: AtomicU32 = AtomicU32::new(0);
/// Field strength of its last sample, mG (published or not).
pub static FIELD_MG: AtomicU32 = AtomicU32::new(0);
/// At the last failed start: `USER_CTRL` (bits 16..), `PWR_MGMT_1`
/// (8..), `I2C_MST_STATUS` (0..), as the driver read them.
pub static REGS: AtomicU32 = AtomicU32::new(0);
/// At the last failed start: `REG_BANK_SEL` (bits 8..) and `USER_CTRL`
/// (0..) read right after `USER_CTRL` was written.
pub static WROTE: AtomicU32 = AtomicU32::new(0);

/// `setup` has not run (no board image at boot).
const NONE: u8 = 0;
const BAD_BUS: u8 = 2;
const STARTING: u8 = 3;
const FAILED: u8 = 4;
/// Running: the compass gives samples.
pub const RUNNING: u8 = 5;
/// The image has no `mag` sensor on an SPI bus.
const NOT_IN_IMAGE: u8 = 6;

/// The compass task's period, ms.
const TICK_MS: u32 = 20;
/// Ticks between two starts after a failure.
const RETRY_TICKS: u32 = 1000 / TICK_MS;
/// Read errors in a row that start the compass again.
const LOST_AFTER: u8 = 25;

/// The compass's SPI device: each transaction with interrupts off.
pub struct Held(SpiDev);

impl ErrorType for Held {
    type Error = SpiTimeout;
}

impl SpiDevice for Held {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), SpiTimeout> {
        critical_section::with(|_| self.0.transaction(ops))
    }
}

/// The compass on SPI and where its start is.
pub struct Internal {
    dev: Driver<Held>,
    rotation: u8,
    wait: u32,
    fails: u8,
    /// The chip is the control loop's IMU: started once, at boot.
    beside_imu: bool,
}

/// The image's compass on an SPI bus (none, or not usable: `None`, the
/// reason in [`STATE`]).
fn sensor(b: &BoardImage) -> Option<Sensor> {
    b.sensors()
        .find(|s| s.family.as_str() == "mag" && b.bus_of(s).is_some_and(|x| x.kind == BusKind::Spi))
        .copied()
}

/// The IMU chip that holds `s` (same bus, same chip select).
fn host(b: &BoardImage, s: &Sensor) -> Option<Sensor> {
    b.sensors()
        .find(|h| h.family.as_str() == "imu" && h.bus == s.bus && h.cs == s.cs)
        .copied()
}

/// Builds the compass on SPI at boot (before the control loop starts).
pub fn setup(b: &BoardImage) -> Option<Internal> {
    let Some(s) = sensor(b) else {
        STATE.store(NOT_IN_IMAGE, Ordering::Relaxed);
        return None;
    };
    let beside_imu = crate::sensors::chosen_imu(b).is_some_and(|m| m.bus == s.bus && m.cs == s.cs);
    let found = b
        .bus_of(&s)
        .and_then(|bus| SpiBus::init(bus).ok())
        .zip(Pin::from_code(s.cs));
    let Some((spi, cs)) = found else {
        STATE.store(BAD_BUS, Ordering::Relaxed);
        return None;
    };
    if beside_imu {
        // Now, before the loop reads the chip (see the module text).
        let mut dev = Driver::beside_imu(Held(spi.device(cs)), SensorId(1));
        if let Err(e) = dev.init() {
            note_failure(&dev, e);
            return None;
        }
        STATE.store(RUNNING, Ordering::Relaxed);
        return Some(Internal {
            dev,
            rotation: s.rotation,
            wait: 0,
            fails: 0,
            beside_imu,
        });
    }
    STATE.store(STARTING, Ordering::Relaxed);
    Some(Internal {
        dev: Driver::new(Held(spi.device(cs)), SensorId(1)),
        rotation: s.rotation,
        wait: 0,
        fails: 0,
        beside_imu,
    })
}

/// Keeps a failed start's fault and registers for the status line.
fn note_failure(dev: &Driver<Held>, e: DriverError) {
    FAULT.store(fault(e), Ordering::Relaxed);
    let [u, p, st] = dev.regs();
    let [bank, user] = dev.after_write();
    WROTE.store(u32::from(bank) << 8 | u32::from(user), Ordering::Relaxed);
    REGS.store(
        u32::from(u) << 16 | u32::from(p) << 8 | u32::from(st),
        Ordering::Relaxed,
    );
    let _ = STARTS.fetch_add(1, Ordering::Relaxed);
    STATE.store(FAILED, Ordering::Relaxed);
}

/// A start failure in 32 bits: kind (bits 16..), then two bytes.
fn fault(e: DriverError) -> u32 {
    match e {
        DriverError::WhoAmI { expected, got } => {
            1 << 16 | u32::from(expected) << 8 | u32::from(got)
        }
        DriverError::ConfigNotKept { reg, got } => 2 << 16 | u32::from(reg) << 8 | u32::from(got),
        DriverError::I2c(oxi_hal::i2c::ErrorKind::NoAcknowledge(_)) => 3 << 16,
        DriverError::I2c(_) => 4 << 16,
        _ => 5 << 16,
    }
}

impl Internal {
    /// One tick of the compass task: a start step when its wait is over,
    /// else a read. A sample comes back in the body frame.
    pub fn tick(&mut self, t: Timestamp, board: &Mounting) -> Option<MagSample> {
        if self.wait > 0 {
            self.wait -= 1;
            return None;
        }
        if !self.dev.is_ready() {
            match self.dev.init_step() {
                Ok(Some(ms)) => self.wait = ms.div_ceil(TICK_MS),
                Ok(None) => {
                    self.fails = 0;
                    STATE.store(RUNNING, Ordering::Relaxed);
                }
                Err(e) => {
                    note_failure(&self.dev, e);
                    self.wait = RETRY_TICKS;
                }
            }
            return None;
        }
        match self.dev.read_sample(t) {
            Ok(mut s) => {
                self.fails = 0;
                s.field_gauss = platform_embassy::board::rotate(self.rotation, s.field_gauss);
                s.field_gauss = platform_embassy::board::mount(board, s.field_gauss);
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "plausible range"
                )]
                let mg = (s.field_gauss.norm() * 1000.0).clamp(0.0, 1.0e6) as u32;
                FIELD_MG.store(mg, Ordering::Relaxed);
                Some(s)
            }
            Err(DriverError::DataNotReady) => {
                OVERFLOWS.store(self.dev.overflows(), Ordering::Relaxed);
                None
            }
            Err(_) => {
                let _ = ERRORS.fetch_add(1, Ordering::Relaxed);
                self.fails = self.fails.saturating_add(1);
                // Beside the IMU the errors are only counted.
                if self.fails >= LOST_AFTER && !self.beside_imu {
                    self.fails = 0;
                    self.dev.restart();
                    let _ = STARTS.fetch_add(1, Ordering::Relaxed);
                    STATE.store(STARTING, Ordering::Relaxed);
                }
                None
            }
        }
    }
}

/// Whether the compass on SPI gives samples; `None` without one.
pub fn health() -> Option<bool> {
    match STATE.load(Ordering::Relaxed) {
        NONE => None,
        s => Some(s == RUNNING),
    }
}

/// The status line of the compass on SPI, `false` when the image has none:
/// `mag icm20948/ak09916 spi4 rot 7 482 mG err 0`, or why it gives
/// nothing (`probe N err ...`).
pub fn text(t: &mut impl core::fmt::Write) -> bool {
    let state = STATE.load(Ordering::Relaxed);
    if state == NONE || state == NOT_IN_IMAGE {
        return false;
    }
    line(t);
    true
}

/// The board compass's own status line, whatever its state (one of the
/// H7 sensor lines, `sensors::text`): [`text`]'s line, or `mag spi:
/// not in board image (N sensors, M mag)` (the image flashed has no
/// `mag` sensor on SPI: an image built before `[sensor.mag1]`), or `mag
/// spi: not started (no board image)`.
pub fn line(t: &mut impl core::fmt::Write) {
    let state = STATE.load(Ordering::Relaxed);
    let image = platform_embassy::board::load().ok();
    if state == NONE || state == NOT_IN_IMAGE {
        let _ = match &image {
            Some(b) => write!(
                t,
                "mag spi: not in board image ({} sensors, {} mag)",
                b.sensors().count(),
                b.sensors().filter(|s| s.family.as_str() == "mag").count()
            ),
            None => write!(t, "mag spi: not started (no board image)"),
        };
        return;
    }
    let found = image
        .as_ref()
        .and_then(|b| Some((b, sensor(b)?)))
        .map(|(b, s)| {
            let inst = b.bus_of(&s).map_or(0, |x| x.instance);
            (host(b, &s).map(|h| h.driver), s, inst)
        });
    let Some((holder, s, inst)) = found else {
        let _ = write!(t, "mag spi: not in board image");
        return;
    };
    let holder = holder.as_ref().map_or("?", |h| h.as_str());
    let starts = STARTS.load(Ordering::Relaxed);
    if state == FAILED {
        // Short, to keep the registers in 50 bytes:
        // `mag ak09916 spi4 p19 idle u30 p01 s00 b00 w30`.
        let f = FAULT.load(Ordering::Relaxed);
        let (a, b) = ((f >> 8) & 0xFF, f & 0xFF);
        let _ = write!(t, "mag {} spi{inst} p{starts} ", s.driver.as_str());
        let _ = match f >> 16 {
            1 => write!(t, "id {b:02x}"),
            2 => write!(t, "r{a:02x}={b:02x}"),
            3 => write!(t, "no ack"),
            4 => write!(t, "idle"),
            _ => write!(t, "spi"),
        };
        let r = REGS.load(Ordering::Relaxed);
        let _ = write!(
            t,
            " u{:02x} p{:02x} s{:02x}",
            r >> 16 & 0xFF,
            r >> 8 & 0xFF,
            r & 0xFF
        );
        let w = WROTE.load(Ordering::Relaxed);
        let _ = write!(t, " b{:02x} w{:02x}", w >> 8 & 0xFF, w & 0xFF);
        return;
    }
    let _ = write!(t, "mag {holder}/{} spi{inst}", s.driver.as_str());
    let errs = ERRORS.load(Ordering::Relaxed);
    let _ = match state {
        // `err` read errors / overflows, within the 50 bytes:
        // `mag icm20948/ak09916 spi4 rot 7 1147 mG err 0/0`.
        RUNNING => write!(
            t,
            " rot {} {} mG err {errs}/{}",
            s.rotation,
            FIELD_MG.load(Ordering::Relaxed),
            OVERFLOWS.load(Ordering::Relaxed)
        ),
        STARTING => write!(t, " probe {starts} starting"),
        _ => write!(t, ": bus or cs invalid"),
    };
}
