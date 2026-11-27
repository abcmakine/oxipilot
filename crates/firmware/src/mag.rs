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
//!
//! H7 family: a compass on the board's SPI bus (the AK09916 inside an
//! ICM-20948, `mag_spi`) is read by the same task, every tick, and its
//! samples are published while no external compass runs: the external
//! one comes first (ADR-0033 BC7i). The status line is the external
//! compass's while it runs, else the board compass's.

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use core_math::Vec3Ext as _;
use core_types::{SensorId, Timestamp};
use oxi_board::image::{BoardImage, BusKind, Name, Sensor};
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
    ext: Option<(I2cBus, Sensor)>,
    #[cfg(oxi_family = "stm32h7")]
    int: Option<crate::mag_spi::Internal>,
}

/// The `mag` sensor of the image on an I2C bus and that bus (on the H7
/// also the one on SPI, `mag_spi`); a reason code when there is none
/// (reported in the status line, never a boot fault).
pub fn setup(b: &BoardImage) -> Option<MagSetup> {
    let found = (|| {
        let s = *b
            .sensors()
            .find(|s| {
                s.family.as_str() == "mag" && b.bus_of(s).is_none_or(|x| x.kind != BusKind::Spi)
            })
            .ok_or(NOT_IN_IMAGE)?;
        let bus = b.bus_of(&s).ok_or(NO_BUS)?;
        BUS.store(bus.instance, Ordering::Relaxed);
        let i2c = I2cBus::init(bus).map_err(|e| match e {
            I2cSetupError::BadInstance => BAD_INSTANCE,
            I2cSetupError::MissingPin => BAD_PIN,
        })?;
        Ok((i2c, s))
    })();
    let ext = match found {
        Ok(m) => {
            STATE.store(PROBING, Ordering::Relaxed);
            Some(m)
        }
        Err(code) => {
            STATE.store(code, Ordering::Relaxed);
            None
        }
    };
    #[cfg(oxi_family = "stm32h7")]
    let int = crate::mag_spi::setup(b);
    #[cfg(oxi_family = "stm32h7")]
    let none = ext.is_none() && int.is_none();
    #[cfg(not(oxi_family = "stm32h7"))]
    let none = ext.is_none();
    (!none).then_some(MagSetup {
        ext,
        #[cfg(oxi_family = "stm32h7")]
        int,
    })
}

/// Publishes a body-frame sample and its field strength.
fn publish(s: core_types::MagSample) {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "plausible range"
    )]
    let mg = (s.field_gauss.norm() * 1000.0).clamp(0.0, 1.0e6) as u32;
    FIELD_MG.store(mg, Ordering::Relaxed);
    SAMPLE.publish(s);
}

fn stamp(t0_us: u64) -> Timestamp {
    let now = embassy_time::Instant::now().as_micros();
    Timestamp::from_micros(now.saturating_sub(t0_us))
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
        #[cfg(feature = "tier1")]
        7 => "ak09940a",
        #[cfg(feature = "tier1")]
        8 => "ak8963",
        #[cfg(feature = "tier1")]
        9 => "ist8308",
        #[cfg(feature = "tier1")]
        10 => "qmc5883p",
        #[cfg(feature = "tier1")]
        11 => "iis2mdc",
        #[cfg(feature = "tier1")]
        12 => "lsm303agr",
        #[cfg(feature = "tier1")]
        13 => "mmc5983ma",
        #[cfg(feature = "tier1")]
        14 => "bmm150",
        _ => "?",
    }
}

/// Probe, then read at 50 Hz; never returns.
#[embassy_executor::task]
pub async fn task(m: MagSetup, t0_us: u64) -> ! {
    #[cfg(oxi_family = "stm32h7")]
    let MagSetup { mut ext, mut int } = m;
    #[cfg(not(oxi_family = "stm32h7"))]
    let MagSetup { mut ext } = m;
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
        let found = ext.as_mut().map(|(bus, sensor)| {
            STATE.store(PROBING, Ordering::Relaxed);
            let preferred: Name = sensor.driver;
            let r = oxi_drivers::mag::probe::<crate::NoSpi, _>(
                bus,
                preferred.as_str(),
                sensor.addr,
                SensorId(0),
            );
            (r, sensor.rotation)
        });
        let probed = found.is_some();
        let Some((Ok((mut dev, addr)), image_rotation)) = found else {
            if probed {
                let _ = PROBES.fetch_add(1, Ordering::Relaxed);
            }
            // A second, then probe again; on the H7 the board's compass
            // on SPI is read and published meanwhile.
            #[cfg(oxi_family = "stm32h7")]
            for _ in 0..50 {
                embassy_time::Timer::after_millis(20).await;
                if let Some(s) = int.as_mut().and_then(|i| i.tick(stamp(t0_us), &board)) {
                    publish(s);
                }
            }
            #[cfg(not(oxi_family = "stm32h7"))]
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
                MagDevice::Ak09916(_) | MagDevice::Ak09916Spi(_) => 5,
                #[cfg(feature = "tier1")]
                MagDevice::Rm3100(_) => 6,
                #[cfg(feature = "tier1")]
                MagDevice::Ak09940a(_) => 7,
                #[cfg(feature = "tier1")]
                MagDevice::Ak8963(_) => 8,
                #[cfg(feature = "tier1")]
                MagDevice::Ist8308(_) => 9,
                #[cfg(feature = "tier1")]
                MagDevice::Qmc5883p(_) => 10,
                #[cfg(feature = "tier1")]
                MagDevice::Iis2mdc(_) => 11,
                #[cfg(feature = "tier1")]
                MagDevice::Lsm303agr(_) => 12,
                #[cfg(feature = "tier1")]
                MagDevice::Mmc5983ma(_) => 13,
                #[cfg(feature = "tier1")]
                MagDevice::Bmm150(_) => 14,
                MagDevice::__Never(n, _) => match *n {},
            },
            Ordering::Relaxed,
        );
        ADDR.store(addr, Ordering::Relaxed);
        STATE.store(RUNNING, Ordering::Relaxed);
        let mut fails = 0u8;
        while fails < LOST_AFTER {
            embassy_time::Timer::after_millis(20).await;
            let t = stamp(t0_us);
            // The board's compass keeps running (ready to take over), its
            // samples unused while the external one answers.
            #[cfg(oxi_family = "stm32h7")]
            let _ = int.as_mut().and_then(|i| i.tick(t, &board));
            match dev.read(t) {
                Ok(mut s) => {
                    fails = 0;
                    let module = module_rotation();
                    let code = module.unwrap_or(image_rotation);
                    ROT.store(code, Ordering::Relaxed);
                    s.field_gauss = platform_embassy::board::rotate(code, s.field_gauss);
                    if module.is_none() {
                        s.field_gauss = platform_embassy::board::mount(&board, s.field_gauss);
                    }
                    publish(s);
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
    let ext = match STATE.load(Ordering::Relaxed) {
        NONE | NOT_IN_IMAGE => None,
        s => Some(s == RUNNING),
    };
    #[cfg(oxi_family = "stm32h7")]
    let ext = match (ext, crate::mag_spi::health()) {
        (Some(true), _) | (_, Some(true)) => Some(true),
        (None, None) => None,
        _ => Some(false),
    };
    ext
}

/// `mag qmc5883l i2c1 0x0d rot 0 484 mG err 0`, or why there is none.
pub fn text(t: &mut impl core::fmt::Write) {
    let bus = BUS.load(Ordering::Relaxed);
    let errs = ERRORS.load(Ordering::Relaxed);
    let state = STATE.load(Ordering::Relaxed);
    #[cfg(oxi_family = "stm32h7")]
    if state != RUNNING && crate::mag_spi::text(t) {
        return;
    }
    let _ = match state {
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
