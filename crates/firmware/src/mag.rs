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
//! H7 and K3 families: a compass on the board's SPI bus (the AK09916 inside an
//! ICM-20948, `mag_spi`) is read by the same task, every tick, and its
//! samples are published while no external compass runs: the external
//! one comes first (ADR-0033 BC7i). The status line is the external
//! compass's while it runs, else the board compass's.
//!
//! Two images (ADR-0031 P8c, the Cube Orange+'s M4): when the board's
//! placement puts the `mag` task on the second core, the topics `mag_raw`
//! and `mag_health` cross images (`cfg(oxi_shm_topic = "mag_raw")`). The
//! second image (`cfg(oxi_core_time_shared)`, `main_m4.rs`) runs [`task`]
//! on the I2C compass alone and publishes its readings in the chip's frame
//! ([`Raw`], with the image's rotation code) and its state ([`Health`]),
//! stamped with the control core's time. The parameters stay on the
//! control core's image: there [`frame_task`] (the manifest's
//! `mag_frame`) applies `MAG_ROT` or the image's rotation and the board's
//! mounting, publishes [`SAMPLE`], and reads the board's compass on SPI
//! when it has one. On one image [`task`] does all of it, as before.

#[cfg(not(oxi_core_time_shared))]
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

#[cfg(not(oxi_core_time_shared))]
use core_math::Vec3Ext as _;
use core_types::{MagSample, SensorId, Timestamp};
use oxi_board::image::{BoardImage, BusKind, Name, Sensor};
use oxi_drivers::{DriverError, Mag as _, MagDevice};
use platform_embassy::i2c::{I2cBus, I2cSetupError};

/// Every compass sample in the body frame, for the control loop.
#[cfg(not(oxi_core_time_shared))]
pub static SAMPLE: crate::topic::Mag = crate::topic::Mag::new();
/// The I2C compass's readings in its chip's frame (topic `mag_raw`): what
/// crosses images when the compass runs on the second core.
#[cfg_attr(
    not(oxi_shm_topic = "mag_raw"),
    allow(dead_code, reason = "on one image the task applies the frame itself")
)]
static RAW: crate::topic::MagRaw = crate::topic::MagRaw::new();
/// The I2C compass's state, probes and errors (topic `mag_health`).
static HEALTH: crate::topic::MagHealth = crate::topic::MagHealth::new();
/// Rotation code in use (written where the frame is applied).
#[cfg(not(oxi_core_time_shared))]
static ROT: AtomicU8 = AtomicU8::new(0);
/// Field strength of the last sample, mG.
#[cfg(not(oxi_core_time_shared))]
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

/// One reading of the I2C compass, before any rotation (topic `mag_raw`).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "shm", derive(oxi_plain::Plain))]
pub struct Raw {
    /// The sample, `field_gauss` in the chip's frame.
    pub sample: MagSample,
    /// The board image's rotation code of the compass.
    pub rotation: u8,
}

/// What the readers need of the I2C compass beyond its samples (topic
/// `mag_health`), published by its task (and by [`setup`] at boot).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "shm", derive(oxi_plain::Plain))]
pub struct Health {
    /// Bus errors counted while reading.
    pub errors: u32,
    /// Probes that found no chip.
    pub probes: u32,
    /// `NONE`, a reason code, `PROBING` or `RUNNING`.
    pub state: u8,
    /// Found chip: its index in `MagDevice::IDS` plus one; 0: none yet.
    pub chip: u8,
    /// The chip's I2C address.
    pub addr: u8,
    /// The bus instance (`i2c4`: 4).
    pub bus: u8,
}

/// The compass bus and the image's choice, built at boot.
pub struct MagSetup {
    ext: Option<(I2cBus, Sensor)>,
    health: Health,
    #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_core_time_shared)))]
    int: Option<crate::mag_spi::Internal>,
}

/// The I2C compass of the image and its bus, or a reason code (reported
/// in the status line, never a boot fault).
#[cfg_attr(
    all(oxi_shm_topic = "mag_raw", not(oxi_core_time_shared)),
    allow(dead_code, reason = "the other image runs the I2C compass")
)]
fn external(b: &BoardImage, h: &mut Health) -> Option<(I2cBus, Sensor)> {
    let found = (|| {
        let s = *b
            .sensors()
            .find(|s| {
                s.family.as_str() == "mag" && b.bus_of(s).is_none_or(|x| x.kind != BusKind::Spi)
            })
            .ok_or(NOT_IN_IMAGE)?;
        let bus = b.bus_of(&s).ok_or(NO_BUS)?;
        h.bus = bus.instance;
        let i2c = I2cBus::init(bus).map_err(|e| match e {
            I2cSetupError::BadInstance => BAD_INSTANCE,
            I2cSetupError::MissingPin => BAD_PIN,
        })?;
        Ok((i2c, s))
    })();
    match found {
        Ok(m) => {
            h.state = PROBING;
            Some(m)
        }
        Err(code) => {
            h.state = code;
            None
        }
    }
}

/// The `mag` sensor of the image on an I2C bus and that bus (on the H7
/// also the one on SPI, `mag_spi`); a reason code when there is none
/// (reported in the status line, never a boot fault). On the control
/// core's image of a board whose I2C compass runs on the other image, the
/// SPI compass only: the I2C bus is not touched here.
pub fn setup(b: &BoardImage) -> Option<MagSetup> {
    #[cfg(not(all(oxi_shm_topic = "mag_raw", not(oxi_core_time_shared))))]
    let (ext, health) = {
        let mut h = Health::default();
        let ext = external(b, &mut h);
        HEALTH.publish(h);
        (ext, h)
    };
    #[cfg(all(oxi_shm_topic = "mag_raw", not(oxi_core_time_shared)))]
    let (ext, health) = (None, Health::default());
    #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_core_time_shared)))]
    let int = crate::mag_spi::setup(b);
    #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_core_time_shared)))]
    let none = ext.is_none() && int.is_none();
    #[cfg(not(all(not(oxi_family = "stm32f4"), not(oxi_core_time_shared))))]
    let none = ext.is_none();
    (!none).then_some(MagSetup {
        ext,
        health,
        #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_core_time_shared)))]
        int,
    })
}

/// Attaches this image's ends of the compass topics that cross images to
/// the checked shared region (ADR-0031 P8c), before any task runs.
///
/// # Errors
/// A topic's words lie outside the region's layout.
#[cfg(oxi_shm)]
pub fn attach(region: &oxi_bus::shm::Region<'static>) -> Result<(), oxi_bus::shm::ShmError> {
    let _ = region;
    #[cfg(oxi_shm_topic = "mag_raw")]
    RAW.attach(region, crate::topic::shm::MAG_RAW)?;
    #[cfg(oxi_shm_topic = "mag_health")]
    HEALTH.attach(region, crate::topic::shm::MAG_HEALTH)?;
    Ok(())
}

/// The compass's frame on the control core's image: the board's mounting
/// as read at boot, `MAG_ROT` as it is now.
#[cfg(not(oxi_core_time_shared))]
struct Frame {
    board: oxi_board::mounting::Mounting,
}

#[cfg(not(oxi_core_time_shared))]
impl Frame {
    /// The board's mounting in the vehicle, as the control loop took it at
    /// boot (the table is published before the tasks start).
    fn at_boot() -> Self {
        Self {
            board: oxi_board::mounting::Mounting::board_only(
                &crate::params::TABLE
                    .latest()
                    .map_or(oxi_board::mounting::BoardMounting::FLAT, |t| {
                        crate::params::board_mounting(&t)
                    }),
            ),
        }
    }

    /// A chip-frame reading in the body frame: `MAG_ROT` alone when it is
    /// a code, else the image's rotation and the board's mounting.
    fn apply(&self, r: Raw) -> MagSample {
        let mut s = r.sample;
        let module = module_rotation();
        let code = module.unwrap_or(r.rotation);
        ROT.store(code, Ordering::Relaxed);
        s.field_gauss = platform_embassy::board::rotate(code, s.field_gauss);
        if module.is_none() {
            s.field_gauss = platform_embassy::board::mount(&self.board, s.field_gauss);
        }
        s
    }
}

/// Publishes a body-frame sample and its field strength.
#[cfg(not(oxi_core_time_shared))]
fn publish(s: MagSample) {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "plausible range"
    )]
    let mg = (s.field_gauss.norm() * 1000.0).clamp(0.0, 1.0e6) as u32;
    FIELD_MG.store(mg, Ordering::Relaxed);
    SAMPLE.publish(s);
}

/// A reading of the I2C compass: into the body frame and on [`SAMPLE`]
/// here, or on [`RAW`] for the control core's image.
#[cfg(not(oxi_shm_topic = "mag_raw"))]
fn deliver(r: Raw, frame: &Frame) {
    publish(frame.apply(r));
}

#[cfg(oxi_shm_topic = "mag_raw")]
fn deliver(r: Raw, _frame: &()) {
    RAW.publish(r);
}

#[cfg(not(oxi_core_time_shared))]
fn stamp(t0_us: u64) -> Timestamp {
    let now = embassy_time::Instant::now().as_micros();
    Timestamp::from_micros(now.saturating_sub(t0_us))
}

/// On an image without the control loop: the core time the control core
/// publishes in the shared region (`hal_words`).
#[cfg(oxi_core_time_shared)]
fn stamp(_t0_us: u64) -> Timestamp {
    Timestamp::from_micros(crate::hal_words::core_time_us())
}

/// `MAG_ROT` when it is a code (the module's mounting in the vehicle);
/// `None` when it is -1 (or not a code): the image's rotation, on the
/// board.
#[cfg(not(oxi_core_time_shared))]
fn module_rotation() -> Option<u8> {
    crate::params::TABLE
        .latest()
        .and_then(|t| u8::try_from(t.sensors.mag_rot).ok())
        .filter(|&c| c <= 7)
}

#[cfg(not(oxi_core_time_shared))]
fn chip_name(code: u8) -> &'static str {
    usize::from(code)
        .checked_sub(1)
        .and_then(|i| Dev::IDS.get(i))
        .copied()
        .unwrap_or("?")
}

type Dev = MagDevice<crate::NoSpi, I2cBus>;

/// Probe, then read at 50 Hz; never returns.
#[cfg_attr(
    all(oxi_shm_topic = "mag_raw", not(oxi_core_time_shared)),
    allow(dead_code, reason = "the other image runs the I2C compass")
)]
#[embassy_executor::task]
pub async fn task(m: MagSetup, t0_us: u64) -> ! {
    #[allow(
        unused_mut,
        reason = "the board compass is taken out on one image only"
    )]
    let mut m = m;
    // The board's compass on SPI, read here on one image (`frame_task`
    // reads it when the I2C compass runs on the other image).
    #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_shm_topic = "mag_raw")))]
    let mut int = m.int.take();
    let MagSetup {
        mut ext,
        mut health,
        ..
    } = m;
    #[cfg(not(oxi_shm_topic = "mag_raw"))]
    let frame = Frame::at_boot();
    #[cfg(oxi_shm_topic = "mag_raw")]
    let frame = ();
    loop {
        let found = ext.as_mut().map(|(bus, sensor)| {
            health.state = PROBING;
            HEALTH.publish(health);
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
                health.probes = health.probes.wrapping_add(1);
                HEALTH.publish(health);
            }
            // A second, then probe again; on the H7 the board's compass
            // on SPI is read and published meanwhile.
            #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_shm_topic = "mag_raw")))]
            for _ in 0..50 {
                embassy_time::Timer::after_millis(20).await;
                if let Some(s) = int
                    .as_mut()
                    .and_then(|i| i.tick(stamp(t0_us), &frame.board))
                {
                    publish(s);
                }
            }
            #[cfg(not(all(not(oxi_family = "stm32f4"), not(oxi_shm_topic = "mag_raw"))))]
            embassy_time::Timer::after_millis(1000).await;
            continue;
        };
        let code = Dev::IDS
            .iter()
            .position(|&i| i == dev.id())
            .map_or(0, |i| i + 1);
        health.chip = u8::try_from(code).unwrap_or(0);
        health.addr = addr;
        health.state = RUNNING;
        HEALTH.publish(health);
        let mut fails = 0u8;
        while fails < LOST_AFTER {
            embassy_time::Timer::after_millis(20).await;
            let t = stamp(t0_us);
            // The board's compass keeps running (ready to take over), its
            // samples unused while the external one answers.
            #[cfg(all(not(oxi_family = "stm32f4"), not(oxi_shm_topic = "mag_raw")))]
            let _ = int.as_mut().and_then(|i| i.tick(t, &frame.board));
            match dev.read(t) {
                Ok(s) => {
                    fails = 0;
                    deliver(
                        Raw {
                            sample: s,
                            rotation: image_rotation,
                        },
                        &frame,
                    );
                }
                Err(DriverError::DataNotReady) => {}
                Err(_) => {
                    health.errors = health.errors.wrapping_add(1);
                    HEALTH.publish(health);
                    fails += 1;
                }
            }
        }
        health.chip = 0;
        HEALTH.publish(health);
    }
}

/// The compass's side on the control core's image when the I2C compass
/// runs on the other image (the manifest's `mag_frame`): every reading on
/// [`RAW`] into the body frame and on [`SAMPLE`], within 5 ms; the board's
/// compass on SPI, when the image has one, read every 20 ms and published
/// while the I2C compass does not run. Never returns.
#[cfg(all(oxi_shm_topic = "mag_raw", not(oxi_core_time_shared)))]
#[embassy_executor::task]
pub async fn frame_task(m: Option<MagSetup>, t0_us: u64) -> ! {
    let frame = Frame::at_boot();
    #[cfg(not(oxi_family = "stm32f4"))]
    let mut int = m.and_then(|m| m.int);
    #[cfg(oxi_family = "stm32f4")]
    let _ = (m, t0_us);
    let mut seen = RAW.published();
    let mut tick = 0u8;
    loop {
        embassy_time::Timer::after_millis(5).await;
        let n = RAW.published();
        if n != seen {
            seen = n;
            if let Some(r) = RAW.latest() {
                publish(frame.apply(r));
            }
        }
        tick += 1;
        if tick >= 4 {
            tick = 0;
            #[cfg(not(oxi_family = "stm32f4"))]
            if let Some(s) = int
                .as_mut()
                .and_then(|i| i.tick(stamp(t0_us), &frame.board))
            {
                let ext_runs = HEALTH.latest().is_some_and(|h| h.state == RUNNING);
                if !ext_runs {
                    publish(s);
                }
            }
        }
    }
}

/// The I2C compass's state, `NONE` before any report.
#[cfg(not(oxi_core_time_shared))]
fn state() -> u8 {
    HEALTH.latest().map_or(NONE, |h| h.state)
}

/// The compass for `SYS_STATUS` (B7a): `None` when the board image has
/// none; healthy while it runs (a lost or never found chip is not).
#[cfg(not(oxi_core_time_shared))]
pub fn health() -> Option<bool> {
    let ext = match state() {
        NONE | NOT_IN_IMAGE => None,
        s => Some(s == RUNNING),
    };
    #[cfg(not(oxi_family = "stm32f4"))]
    let ext = match (ext, crate::mag_spi::health()) {
        (Some(true), _) | (_, Some(true)) => Some(true),
        (None, None) => None,
        _ => Some(false),
    };
    ext
}

/// `mag qmc5883l i2c1 0x0d rot 0 484 mG err 0`, or why there is none.
#[cfg(not(oxi_core_time_shared))]
pub fn text(t: &mut impl core::fmt::Write) {
    let h = HEALTH.latest();
    let Health {
        errors: errs,
        probes,
        state,
        chip,
        addr,
        bus,
    } = h.unwrap_or_default();
    #[cfg(not(oxi_family = "stm32f4"))]
    if state != RUNNING && crate::mag_spi::text(t) {
        return;
    }
    // The I2C compass on the other image has not reported (yet).
    #[cfg(all(oxi_shm_topic = "mag_health", not(oxi_core_time_shared)))]
    if h.is_none() {
        let _ = write!(t, "mag: no report from the other core");
        return;
    }
    let _ = match state {
        RUNNING => write!(
            t,
            "mag {} i2c{bus} {addr:#04x} rot {} {} mG err {errs}",
            chip_name(chip),
            ROT.load(Ordering::Relaxed),
            FIELD_MG.load(Ordering::Relaxed)
        ),
        PROBING => write!(
            t,
            "mag i2c{bus}: no compass answers, probe {probes} err {errs}"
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
