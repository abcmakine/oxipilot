// SPDX-License-Identifier: BSD-3-Clause
//! Sensor bring-up on the H7 and K3 families (ADR-0033 BC7f, ADR-0059
//! stage K3), from the board image alone.
//!
//! 1. [`power_up`]: the image's sensor rails in file order, every chip
//!    select high, the settle times (`oxi_board::bringup::plan`), before
//!    any bus is touched.
//! 2. [`setup_imu`]: the image's IMUs in key order (`imu0`, `imu1`, ...),
//!    each with its board file's `type`, then its `alternatives` in order
//!    (ADR-0047 DM2); the first driver that passes `init` (its WHO_AM_I and
//!    register read-back) is read in the control loop with its sensor's
//!    rotation. Every
//!    SPI flag wait is bounded (`platform_embassy::spi`), so a chip that
//!    does not answer costs its driver's reset delays, not the start.
//! 3. [`setup_baro`]: the barometers off the IMU's bus first
//!    (`oxi_board::bringup::baro_order`); the first whose bus comes up is
//!    probed by the I/O task with its `type`, then its `alternatives`
//!    (`oxi_drivers::baro::probe`, as on the F4). One on the IMU's SPI bus is read
//!    with interrupts held off around each transaction ([`BaroSpi`]), so
//!    the control step never cuts into it.
//!
//! The F4 family keeps its own `setup_imu` and `setup_baro` in `targets/stm32/setup.rs`,
//! unchanged (its boards have no S1 data and one IMU each; the F405 binary
//! stays as it was). [`text`] adds three status lines: the IMU chosen, its
//! sample count and each probe's result; the barometer chosen; the
//! board compass on SPI in every state (`mag_spi::line`).

use core::fmt::Write as _;

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use core_types::SensorId;

use oxi_board::bringup::{self, Step};
use oxi_board::image::{BoardImage, BoardSetup, BusKind, MAX_ALTERNATIVES, NONE, Name, Sensor};
use oxi_drivers::{BusHandle, DriverError, Imu as _};
use oxi_hal::spi::{ErrorType, Operation, SpiDevice};
use oxi_mavlink::{StatusText, Text50, severity};
use platform_embassy::gpio::Pin;

use platform_embassy::i2c::{I2cBus, I2cSetupError};
use platform_embassy::spi::{SpiBus, SpiDev, SpiTimeout};

use crate::target::imu_i2c;
use crate::{
    boot::BOOT_IMU_BUS, boot::BOOT_IMU_DRIVER, boot::BOOT_IMU_INIT, boot::BOOT_NO_IMU,
    boot::BOOT_OK, shared::BARO_BAD_INSTANCE, shared::BARO_BAD_PIN, shared::BARO_CHIP,
    shared::BARO_ERRORS, shared::BARO_NO_BUS, shared::BARO_NO_DRIVER, shared::BARO_NOT_IN_IMAGE,
    shared::BOOT, shared::IMU_INIT_DETAIL, shared::ImuDev, target::BaroDev, telemetry::TextBuf,
};

/// IMU samples read by the control loop.
pub static IMU_SAMPLES: AtomicU32 = AtomicU32::new(0);
/// The IMU probe, written once at boot: attempts (bits 30..32), then per
/// attempt 10 bits from bit `10 k`: the outcome (bits 8..10: 1 passed,
/// 2 wrong WHO_AM_I, 3 anything else) and the byte read (wrong id only).
pub static IMU_PROBE: AtomicU32 = AtomicU32::new(0);
/// The IMU chosen (`NONE`: none): its index into the image's sensors
/// (bits 0..4) and which of its candidates answered (bits 4..8: 0 the
/// board file's `type`, then each of its `alternatives`).
pub static IMU_CHOSEN: AtomicU8 = AtomicU8::new(NONE);
/// Index into the image's sensors of the barometer chosen (`NONE`: none).
pub static BARO_SENSOR: AtomicU8 = AtomicU8::new(NONE);

/// Status lines [`text`] has.
pub const LINES: u32 = 3;

const PASSED: u32 = 1;
const WRONG_ID: u32 = 2;
const OTHER: u32 = 3;

/// Rails on, chip selects high, settle times (see the module text).
pub fn power_up(b: &BoardImage) {
    let setup = platform_embassy::board::setup();
    for step in bringup::plan(b, &setup).steps() {
        match step {
            Step::RailOn { pin, high } => {
                if let Some(p) = Pin::from_code(pin) {
                    p.output(high);
                }
            }
            Step::Deselect { pin } => {
                if let Some(p) = Pin::from_code(pin) {
                    p.output(true);
                }
            }
            Step::Settle { ms } => {
                embassy_time::block_for(embassy_time::Duration::from_millis(u64::from(ms)));
            }
        }
    }
}

/// Counts one IMU sample (the control loop; not the F4).
#[inline(always)]
pub fn count_sample() {
    let _ = IMU_SAMPLES.fetch_add(1, Ordering::Relaxed);
}

/// What the driver saw, in `IMU_INIT_DETAIL`'s form (as `targets/stm32/setup.rs`).
fn detail(e: DriverError) -> u32 {
    match e {
        DriverError::WhoAmI { expected, got } => {
            1 << 16 | u32::from(expected) << 8 | u32::from(got)
        }
        DriverError::ConfigNotKept { reg, got } => 2 << 16 | u32::from(reg) << 8 | u32::from(got),
        _ => 3 << 16,
    }
}

/// The drivers that may sit at a sensor's place: the board file's `type`,
/// then its `alternatives`; empty names after the last.
type Candidates = [Name; 1 + MAX_ALTERNATIVES];

fn candidates(setup: &BoardSetup, index: u8, s: &Sensor) -> Candidates {
    let mut c = [Name::default(); 1 + MAX_ALTERNATIVES];
    c[0] = s.driver;
    if let Some(a) = setup.alternatives_of(index) {
        for (c, d) in c[1..].iter_mut().zip(a.drivers) {
            *c = d;
        }
    }
    c
}

fn try_imu(b: &BoardImage, s: &Sensor, driver: &str) -> Result<ImuDev, (u8, Option<DriverError>)> {
    let bus = b.bus_of(s).ok_or((BOOT_IMU_BUS, None))?;
    let handle = match bus.kind {
        BusKind::I2c => {
            let i2c = imu_i2c::bus(bus).ok_or((BOOT_IMU_BUS, None))?;
            BusHandle::I2c(i2c, s.addr)
        }
        _ => {
            let spi = SpiBus::init(bus).map_err(|_| (BOOT_IMU_BUS, None))?;
            let cs = Pin::from_code(s.cs).ok_or((BOOT_IMU_BUS, None))?;
            BusHandle::Spi(spi.device(cs))
        }
    };
    let mut imu =
        ImuDev::create(driver, handle, SensorId(0)).map_err(|_| (BOOT_IMU_DRIVER, None))?;
    imu.init().map_err(|e| (BOOT_IMU_INIT, Some(e)))?;
    Ok(imu)
}

/// The first IMU driver of the image that answers (each IMU's `type`, then
/// its `alternatives`), and its sensor's rotation; the boot code of the
/// last failure when none does. [`IMU_PROBE`] keeps the first three tries.
pub fn setup_imu(b: &BoardImage) -> Result<(ImuDev, u8), u8> {
    let setup = platform_embassy::board::setup();
    let mut probe = 0u32;
    let mut n = 0u32;
    let mut last = (BOOT_NO_IMU, None);
    for i in bringup::order(b, "imu").iter() {
        let Some(s) = b.sensors[usize::from(i)] else {
            continue;
        };
        for (k, name) in candidates(&setup, i, &s).iter().enumerate() {
            if name.as_str().is_empty() {
                continue;
            }
            let r = try_imu(b, &s, name.as_str());
            let a = match &r {
                Ok(_) => PASSED << 8,
                Err((_, Some(DriverError::WhoAmI { got, .. }))) => WRONG_ID << 8 | u32::from(*got),
                Err(_) => OTHER << 8,
            };
            if n < 3 {
                probe |= a << (10 * n);
                n += 1;
            }
            match r {
                Ok(imu) => {
                    IMU_PROBE.store(probe | n << 30, Ordering::Relaxed);
                    #[allow(clippy::cast_possible_truncation, reason = "k < 1 + MAX_ALTERNATIVES")]
                    IMU_CHOSEN.store(i & 0x0F | (k as u8) << 4, Ordering::Relaxed);
                    return Ok((imu, s.rotation));
                }
                Err(e) => last = e,
            }
        }
    }
    IMU_PROBE.store(probe | n << 30, Ordering::Relaxed);
    if let (_, Some(e)) = last {
        IMU_INIT_DETAIL.store(detail(e), Ordering::Relaxed);
    }
    Err(last.0)
}

/// The IMU `setup_imu` chose, from the image and [`IMU_CHOSEN`], with
/// `driver` the candidate that answered.
pub(crate) fn chosen_imu(b: &BoardImage) -> Option<Sensor> {
    let c = IMU_CHOSEN.load(Ordering::Relaxed);
    if BOOT.load(Ordering::Relaxed) != BOOT_OK || c == NONE {
        return None;
    }
    let i = c & 0x0F;
    let mut s = (*b.sensors.get(usize::from(i))?)?;
    s.driver = *candidates(&platform_embassy::board::setup(), i, &s).get(usize::from(c >> 4))?;
    Some(s)
}

/// A barometer on SPI: with `held`, each transaction runs with interrupts
/// off (the bus is the IMU's, which the control loop reads).
pub struct BaroSpi {
    dev: SpiDev,
    held: bool,
}

impl ErrorType for BaroSpi {
    type Error = SpiTimeout;
}

impl SpiDevice for BaroSpi {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), SpiTimeout> {
        if self.held {
            critical_section::with(|_| self.dev.transaction(ops))
        } else {
            self.dev.transaction(ops)
        }
    }
}

/// The barometer's bus and the chips that may sit there (its `type`, then
/// its `alternatives`), probed by the I/O task: the chip may still be
/// booting ([`start_baro`]).
pub struct BaroProbe {
    pub(crate) bus: BusHandle<BaroSpi, I2cBus>,
    pub(crate) candidates: Candidates,
}

/// Probes the candidates every 100 ms until one answers by its chip id
/// (the F4's probe, `targets/stm32/setup.rs`; the bus may be SPI here).
pub(crate) async fn start_baro(p: BaroProbe) -> BaroDev {
    let names: [&str; 1 + oxi_board::image::MAX_ALTERNATIVES] =
        core::array::from_fn(|i| p.candidates[i].as_str());
    let mut bus = p.bus;
    loop {
        match oxi_drivers::baro::probe(bus, &names, core_types::SensorId(0)) {
            Ok(d) => return d,
            Err(b) => bus = b,
        }
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
}

fn try_baro(
    b: &BoardImage,
    setup: &BoardSetup,
    index: u8,
    s: &Sensor,
    held: bool,
) -> Result<BaroProbe, u8> {
    let candidates = candidates(setup, index, s);
    if !candidates
        .iter()
        .any(|c| BaroDev::IDS.contains(&c.as_str()))
    {
        return Err(BARO_NO_DRIVER);
    }
    let bus = b.bus_of(s).ok_or(BARO_NO_BUS)?;
    let handle = match bus.kind {
        BusKind::I2c => {
            let i2c = I2cBus::init(bus).map_err(|e| match e {
                I2cSetupError::BadInstance => BARO_BAD_INSTANCE,
                I2cSetupError::MissingPin => BARO_BAD_PIN,
            })?;
            BusHandle::I2c(i2c, s.addr)
        }
        _ => {
            let spi = SpiBus::init(bus).map_err(|_| BARO_BAD_INSTANCE)?;
            let cs = Pin::from_code(s.cs).ok_or(BARO_BAD_PIN)?;
            BusHandle::Spi(BaroSpi {
                dev: spi.device(cs),
                held,
            })
        }
    };
    Ok(BaroProbe {
        bus: handle,
        candidates,
    })
}

/// The first barometer of `baro_order` that this firmware has a driver for
/// and whose bus comes up (not probed yet: the I/O task does that).
pub fn setup_baro(b: &BoardImage) -> Result<BaroProbe, u8> {
    let setup = platform_embassy::board::setup();
    let imu_bus = chosen_imu(b).map_or(NONE, |s| s.bus);
    let mut last = BARO_NOT_IN_IMAGE;
    for i in bringup::baro_order(b, imu_bus).iter() {
        let Some(s) = b.sensors[usize::from(i)] else {
            continue;
        };
        let held = s.bus == imu_bus && b.bus_of(&s).is_some_and(|x| x.kind == BusKind::Spi);
        match try_baro(b, &setup, i, &s, held) {
            Ok(d) => {
                BARO_SENSOR.store(i, Ordering::Relaxed);
                return Ok(d);
            }
            Err(code) => last = code,
        }
    }
    Err(last)
}

fn bus_name(b: &BoardImage, s: &Sensor) -> (&'static str, u8) {
    match b.bus_of(s) {
        Some(x) if x.kind == BusKind::I2c => ("i2c", x.instance),
        Some(x) => ("spi", x.instance),
        None => ("?", 0),
    }
}

/// Status line `k` (< [`LINES`]).
pub fn text(k: u32) -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let image = platform_embassy::board::load().ok();
    if k == 0 {
        let p = IMU_PROBE.load(Ordering::Relaxed);
        match image.as_ref().and_then(chosen_imu) {
            Some(s) => {
                let (kind, inst) = image.as_ref().map_or(("?", 0), |b| bus_name(b, &s));
                let _ = write!(
                    t,
                    "imu {} {kind}{inst} rot {} n {} probe",
                    s.driver.as_str(),
                    s.rotation,
                    IMU_SAMPLES.load(Ordering::Relaxed)
                );
            }
            None => {
                let _ = write!(t, "imu: none answered, probe");
            }
        }
        for a in 0..(p >> 30).min(3) {
            let x = p >> (10 * a) & 0x3FF;
            let _ = match x >> 8 {
                PASSED => write!(t, " ok"),
                WRONG_ID => write!(t, " {:02x}", x & 0xFF),
                _ => write!(t, " ?"),
            };
        }
    } else if k == 2 {
        // The board's compass on SPI (ADR-0033 BC7i), in every state.
        crate::mag_spi::line(&mut t);
    } else {
        let i = BARO_SENSOR.load(Ordering::Relaxed);
        let found = image
            .as_ref()
            .and_then(|b| Some((b, b.sensors.get(usize::from(i))?.as_ref()?)));
        let _ = match found {
            Some((b, s)) => {
                let (kind, inst) = bus_name(b, s);
                let shared = chosen_imu(b).is_some_and(|m| m.bus == s.bus);
                // The chip found, or while probing every candidate.
                let found = usize::from(BARO_CHIP.load(Ordering::Relaxed))
                    .checked_sub(1)
                    .and_then(|c| BaroDev::IDS.get(c));
                let _ = write!(t, "baro ");
                match found {
                    Some(id) => {
                        let _ = write!(t, "{id}");
                    }
                    None => {
                        let c = candidates(&platform_embassy::board::setup(), i, s);
                        for (k, n) in c.iter().filter(|n| !n.as_str().is_empty()).enumerate() {
                            let _ = write!(t, "{}{}", if k > 0 { "/" } else { "" }, n.as_str());
                        }
                    }
                }
                write!(
                    t,
                    " {kind}{inst}{} err {}",
                    if shared { " (imu bus, held)" } else { "" },
                    BARO_ERRORS.load(Ordering::Relaxed)
                )
            }
            None => write!(t, "baro: none chosen"),
        };
    }
    StatusText {
        severity: severity::INFO,
        text: Text50(t.b),
    }
}
