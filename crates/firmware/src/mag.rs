// SPDX-License-Identifier: BSD-3-Clause
//! Compass on the I2C bus the board image names for `mag0`.
//!
//! The compass usually sits in the GNSS module, which may be absent,
//! powered later (battery only) or carry another chip than the board file
//! expects. [`task`] therefore probes (`oxi_drivers::mag::probe`: the
//! image's driver first, then every compass driver of this firmware) once
//! a second until a chip answers, reads it at 50 Hz, turns the reading into
//! the body frame and publishes it on [`SAMPLE`] for the control loop
//! (`Inputs::mag`). With `MAG_ROT` -1 the compass counts as fixed to the
//! board: the image's rotation, then the board's mounting in the vehicle
//! (`BRD_ROT`, `BRD_*_OFF`, as read at boot), like the IMU. A `MAG_ROT`
//! code is the module's own mounting in the vehicle and is applied alone. Half a second of bus errors counts as unplugged and
//! the probing starts again. Nothing here refuses an arm: without a
//! compass the core has no heading, which only the position modes need.
//!
//! The bus may be the barometer's: both tasks run on the I/O executor and
//! an I2C transaction never awaits, so they cannot interleave on the wire.

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use core_math::Vec3Ext as _;
use core_types::{SensorId, Timestamp};
use oxi_board::image::{BoardImage, Name, Sensor};
use oxi_drivers::{DriverError, Mag as _, MagDevice};
use platform_embassy::i2c::{I2cBus, I2cSetupError};

/// Every compass sample in the body frame, for the control loop.
pub static SAMPLE: crate::topic::Mag = crate::topic::Mag::new();
static STATE: AtomicU8 = AtomicU8::new(NONE);
static ERRORS: AtomicU32 = AtomicU32::new(0);
static PROBES: AtomicU32 = AtomicU32::new(0);
/// Found chip: 1 QMC5883L, 2 IST8310, 3 LIS3MDL, 4 HMC5883L, 5 AK09916,
/// 6 RM3100 (the last four in tier-1 builds; 0: none yet).
static CHIP: AtomicU8 = AtomicU8::new(0);
static ADDR: AtomicU8 = AtomicU8::new(0);
static BUS: AtomicU8 = AtomicU8::new(0);
/// Rotation code in use.
static ROT: AtomicU8 = AtomicU8::new(0);
/// Field strength of the last sample, mG.
static FIELD_MG: AtomicU32 = AtomicU32::new(0);

const NONE: u8 = 0;
const NOT_IN_IMAGE: u8 = 1;
const NO_BUS: u8 = 2;
const BAD_INSTANCE: u8 = 3;
const BAD_PIN: u8 = 4;
const PROBING: u8 = 5;
const RUNNING: u8 = 6;

/// Bus errors in a row (50 Hz) that count as an unplugged compass.
const LOST_AFTER: u8 = 25;

/// The compass bus and the image's choice, built at boot.
pub struct MagSetup {
    bus: I2cBus,
    sensor: Sensor,
}

/// The `mag` sensor of the image and its bus; a reason code when there
/// is none (reported in the status line, never a boot fault).
pub fn setup(b: &BoardImage) -> Option<MagSetup> {
    let found = (|| {
        let s = *b
            .sensors()
            .find(|s| s.family.as_str() == "mag")
            .ok_or(NOT_IN_IMAGE)?;
        let bus = b.bus_of(&s).ok_or(NO_BUS)?;
        BUS.store(bus.instance, Ordering::Relaxed);
        let i2c = I2cBus::init(bus).map_err(|e| match e {
            I2cSetupError::BadInstance => BAD_INSTANCE,
            I2cSetupError::MissingPin => BAD_PIN,
        })?;
        Ok(MagSetup {
            bus: i2c,
            sensor: s,
        })
    })();
    match found {
        Ok(m) => {
            STATE.store(PROBING, Ordering::Relaxed);
            Some(m)
        }
        Err(code) => {
            STATE.store(code, Ordering::Relaxed);
            None
        }
    }
}

/// `MAG_ROT` when it is a code (the module's mounting in the vehicle);
/// `None` when it is -1 (or not a code): the image's rotation, on the
/// board.
fn module_rotation() -> Option<u8> {
    crate::params::TABLE
        .latest()
        .and_then(|t| u8::try_from(t.sensors.mag_rot).ok())
        .filter(|&c| c <= 7)
}

fn chip_name(code: u8) -> &'static str {
    match code {
        1 => "qmc5883l",
        2 => "ist8310",
        #[cfg(feature = "tier1")]
        3 => "lis3mdl",
        #[cfg(feature = "tier1")]
        4 => "hmc5883l",
        #[cfg(feature = "tier1")]
        5 => "ak09916",
        #[cfg(feature = "tier1")]
        6 => "rm3100",
        _ => "?",
    }
}

/// Probe, then read at 50 Hz; never returns.
#[embassy_executor::task]
pub async fn task(m: MagSetup, t0_us: u64) -> ! {
    let MagSetup { mut bus, sensor } = m;
    let preferred: Name = sensor.driver;
    // The board's mounting in the vehicle, as the control loop took it at
    // boot (the table is published before the tasks start).
    let board = oxi_board::mounting::Mounting::board_only(
        &crate::params::TABLE
            .latest()
            .map_or(oxi_board::mounting::BoardMounting::FLAT, |t| {
                crate::params::board_mounting(&t)
            }),
    );
    loop {
        STATE.store(PROBING, Ordering::Relaxed);
        let found = oxi_drivers::mag::probe::<crate::NoSpi, _>(
            &mut bus,
            preferred.as_str(),
            sensor.addr,
            SensorId(0),
        );
        let Ok((mut dev, addr)) = found else {
            let _ = PROBES.fetch_add(1, Ordering::Relaxed);
            embassy_time::Timer::after_millis(1000).await;
            continue;
        };
        CHIP.store(
            match &dev {
                MagDevice::Qmc5883l(_) => 1,
                MagDevice::Ist8310(_) => 2,
                #[cfg(feature = "tier1")]
                MagDevice::Lis3mdl(_) => 3,
                #[cfg(feature = "tier1")]
                MagDevice::Hmc5883l(_) => 4,
                #[cfg(feature = "tier1")]
                MagDevice::Ak09916(_) => 5,
                #[cfg(feature = "tier1")]
                MagDevice::Rm3100(_) => 6,
                MagDevice::__Never(n, _) => match *n {},
            },
            Ordering::Relaxed,
        );
        ADDR.store(addr, Ordering::Relaxed);
        STATE.store(RUNNING, Ordering::Relaxed);
        let mut fails = 0u8;
        while fails < LOST_AFTER {
            embassy_time::Timer::after_millis(20).await;
            let now = embassy_time::Instant::now().as_micros();
            let t = Timestamp::from_micros(now.saturating_sub(t0_us));
            match dev.read(t) {
                Ok(mut s) => {
                    fails = 0;
                    let module = module_rotation();
                    let code = module.unwrap_or(sensor.rotation);
                    ROT.store(code, Ordering::Relaxed);
                    s.field_gauss = platform_embassy::board::rotate(code, s.field_gauss);
                    if module.is_none() {
                        s.field_gauss = platform_embassy::board::mount(&board, s.field_gauss);
                    }
                    #[allow(
                        clippy::cast_possible_truncation,
                        clippy::cast_sign_loss,
                        reason = "plausible range"
                    )]
                    let mg = (s.field_gauss.norm() * 1000.0).clamp(0.0, 1.0e6) as u32;
                    FIELD_MG.store(mg, Ordering::Relaxed);
                    SAMPLE.publish(s);
                }
                Err(DriverError::DataNotReady) => {}
                Err(_) => {
                    let _ = ERRORS.fetch_add(1, Ordering::Relaxed);
                    fails += 1;
                }
            }
        }
        CHIP.store(0, Ordering::Relaxed);
    }
}

/// The compass for `SYS_STATUS` (B7a): `None` when the board image has
/// none; healthy while it runs (a lost or never found chip is not).
pub fn health() -> Option<bool> {
    match STATE.load(Ordering::Relaxed) {
        NONE | NOT_IN_IMAGE => None,
        s => Some(s == RUNNING),
    }
}

/// `mag qmc5883l i2c1 0x0d rot 0 484 mG err 0`, or why there is none.
pub fn text(t: &mut impl core::fmt::Write) {
    let bus = BUS.load(Ordering::Relaxed);
    let errs = ERRORS.load(Ordering::Relaxed);
    let _ = match STATE.load(Ordering::Relaxed) {
        RUNNING => write!(
            t,
            "mag {} i2c{bus} {:#04x} rot {} {} mG err {errs}",
            chip_name(CHIP.load(Ordering::Relaxed)),
            ADDR.load(Ordering::Relaxed),
            ROT.load(Ordering::Relaxed),
            FIELD_MG.load(Ordering::Relaxed)
        ),
        PROBING => write!(
            t,
            "mag i2c{bus}: no compass answers, probe {} err {errs}",
            PROBES.load(Ordering::Relaxed)
        ),
        code => write!(
            t,
            "mag: {}",
            match code {
                NOT_IN_IMAGE => "not in board image",
                NO_BUS => "its bus is not in the image",
                BAD_INSTANCE => "bus is not i2c1..3",
                BAD_PIN => "bus pin invalid",
                _ => "none",
            }
        ),
    };
}
