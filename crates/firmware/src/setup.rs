// SPDX-License-Identifier: BSD-3-Clause
//! Boot set-up of the STM32 families: the clock tree, the IMU and baro
//! set-up, the baro task, and the loop timer. The
//! board image check and the control state's installation are
//! `install.rs`'s.

use super::*;

/// 168 MHz from the crystal named by the board image (1 MHz PLL input);
/// internal 16 MHz oscillator if there is none.
#[cfg(oxi_family = "stm32f4")]
pub(crate) fn clocks(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    let mut c = embassy_stm32::Config::default();
    let (src, prediv) = match hse_mhz {
        Some(m @ 4..=26) => {
            c.rcc.hse = Some(Hse {
                freq: Hertz(u32::from(m) * 1_000_000),
                mode: HseMode::Oscillator,
            });
            (PllSource::HSE, m)
        }
        _ => (PllSource::HSI, 16),
    };
    c.rcc.pll_src = src;
    c.rcc.pll = Some(Pll {
        prediv: PllPreDiv::from_bits(prediv),
        mul: PllMul::MUL336,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV7),
        divr: None,
    });
    c.rcc.ahb_pre = AHBPrescaler::DIV1;
    c.rcc.apb1_pre = APBPrescaler::DIV4;
    c.rcc.apb2_pre = APBPrescaler::DIV2;
    c.rcc.sys = Sysclk::PLL1_P;
    c
}

/// The H7 clock tree from the MCU table's `[clock]` (ADR-0033 BC7d) and
/// the board image's crystal.
#[cfg(oxi_family = "stm32h7")]
pub(crate) fn clocks(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    platform_embassy::clock::config(hse_mhz)
}

/// Creates and initialises the IMU named by the image, on the bus kind the
/// image gives it: SPI with its chip select, or I2C at its address. An I2C
/// IMU is read from the control loop (ADR-0024 D8), so its bus is marked as
/// shared with the loop interrupt: the barometer or compass on the same bus
/// then hold the loop off during their transactions instead of cutting into
/// a sample read.
#[cfg(oxi_family = "stm32f4")]
pub(crate) fn setup_imu(b: &BoardImage) -> Result<(ImuDev, u8), u8> {
    let s = b
        .sensors()
        .find(|s| s.family.as_str() == "imu")
        .ok_or(BOOT_NO_IMU)?;
    let bus = b.bus_of(s).ok_or(BOOT_IMU_BUS)?;
    let handle = match bus.kind {
        BusKind::I2c => {
            let i2c = I2cBus::init(bus).map_err(|_| BOOT_IMU_BUS)?;
            platform_embassy::i2c::share_with_interrupt(
                bus.instance,
                cortex_m::interrupt::InterruptNumber::number(pac::Interrupt::TIM6_DAC),
            );
            BusHandle::I2c(i2c, s.addr)
        }
        _ => {
            let spi = SpiBus::init(bus).map_err(|_| BOOT_IMU_BUS)?;
            let cs = Pin::from_code(s.cs).ok_or(BOOT_IMU_BUS)?;
            BusHandle::Spi(spi.device(cs))
        }
    };
    let mut imu =
        ImuDev::create(s.driver.as_str(), handle, SensorId(0)).map_err(|_| BOOT_IMU_DRIVER)?;
    imu.init().map_err(|e| {
        // What the driver saw, for the status line (kind, register or
        // expected value, value read).
        let d = match e {
            oxi_drivers::DriverError::WhoAmI { expected, got } => {
                1 << 16 | u32::from(expected) << 8 | u32::from(got)
            }
            oxi_drivers::DriverError::ConfigNotKept { reg, got } => {
                2 << 16 | u32::from(reg) << 8 | u32::from(got)
            }
            _ => 3 << 16,
        };
        IMU_INIT_DETAIL.store(d, Ordering::Relaxed);
        BOOT_IMU_INIT
    })?;
    Ok((imu, s.rotation))
}

/// The image's barometer bus and the chips that may sit there: the board
/// file's `type`, then its `alternatives` (a maker that ships different
/// chips by batch, ADR-0047 DM2).
#[cfg(oxi_family = "stm32f4")]
pub(crate) struct BaroProbe {
    bus: I2cBus,
    addr: u8,
    candidates: [oxi_board::image::Name; 1 + oxi_board::image::MAX_ALTERNATIVES],
}

/// The image's barometer bus and candidates (probed by the I/O task: the
/// chip may still be booting).
#[cfg(oxi_family = "stm32f4")]
pub(crate) fn setup_baro(b: &BoardImage) -> Result<BaroProbe, u8> {
    let index = b
        .sensors
        .iter()
        .position(|s| s.is_some_and(|s| s.family.as_str() == "baro"))
        .ok_or(BARO_NOT_IN_IMAGE)?;
    let s = b.sensors[index].ok_or(BARO_NOT_IN_IMAGE)?;
    let bus = b.bus_of(&s).ok_or(BARO_NO_BUS)?;
    BARO_BUS.store(bus.instance, Ordering::Relaxed);
    let i2c = I2cBus::init(bus).map_err(|e| match e {
        platform_embassy::i2c::I2cSetupError::BadInstance => BARO_BAD_INSTANCE,
        platform_embassy::i2c::I2cSetupError::MissingPin => BARO_BAD_PIN,
    })?;
    let mut candidates =
        [oxi_board::image::Name::default(); 1 + oxi_board::image::MAX_ALTERNATIVES];
    candidates[0] = s.driver;
    let setup = platform_embassy::board::setup();
    if let Some(a) = u8::try_from(index)
        .ok()
        .and_then(|i| setup.alternatives_of(i))
    {
        for (c, d) in candidates[1..].iter_mut().zip(a.drivers) {
            *c = d;
        }
    }
    if !candidates
        .iter()
        .any(|c| BaroDev::IDS.contains(&c.as_str()))
    {
        return Err(BARO_NO_DRIVER);
    }
    Ok(BaroProbe {
        bus: i2c,
        addr: s.addr,
        candidates,
    })
}

/// Probes the candidates every 100 ms until one answers by its chip id.
#[cfg(oxi_family = "stm32f4")]
pub(crate) async fn start_baro(p: BaroProbe) -> BaroDev {
    let names: [&str; 1 + oxi_board::image::MAX_ALTERNATIVES] =
        core::array::from_fn(|i| p.candidates[i].as_str());
    let mut bus = BusHandle::I2c(p.bus, p.addr);
    loop {
        match oxi_drivers::baro::probe(bus, &names, SensorId(0)) {
            Ok(d) => return d,
            Err(b) => bus = b,
        }
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        BARO_STATE.store(BARO_PROBING, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
}

/// Probes the candidates every 100 ms until one answers by its chip id
/// (the F4's probe; the bus may be SPI here).
#[cfg(oxi_family = "stm32h7")]
pub(crate) async fn start_baro(p: crate::sensors_h7::BaroProbe) -> BaroDev {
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

/// Barometer I/O (ADR-0002: I/O is async, the control loop is not): find
/// the chip, then a sample every 31 ms (32 Hz chip rate) to the control
/// loop. A bus error is counted and the read retried.
#[embassy_executor::task]
pub(crate) async fn baro_task(start: BaroStart, t0_us: u64) -> ! {
    let mut dev = start_baro(start).await;
    let chip = BaroDev::IDS
        .iter()
        .position(|&i| i == dev.id())
        .map_or(0, |i| i + 1);
    BARO_CHIP.store(u8::try_from(chip).unwrap_or(0), Ordering::Relaxed);
    BARO_STATE.store(BARO_RUNNING, Ordering::Relaxed);
    loop {
        embassy_time::Timer::after_millis(31).await;
        let now = embassy_time::Instant::now().as_micros();
        let t = Timestamp::from_micros(now.saturating_sub(t0_us));
        match dev.read(t) {
            Ok(s) => BARO.publish(s),
            Err(oxi_drivers::DriverError::DataNotReady) => {}
            Err(_) => {
                let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// TIM6 update interrupt at `loop_hz` ([`LOOP_HZ`]; APB1 timer clock
/// 84 MHz, prescaled to 1 MHz: the reload is the period in microseconds).
pub(crate) fn start_loop_timer(loop_hz: u16) {
    #[cfg(oxi_family = "stm32f4")]
    pac::RCC.apb1enr().modify(|w| w.set_tim6en(true));
    // The H7: TIM6's clock bit and kernel clock from the MCU table.
    #[cfg(oxi_family = "stm32h7")]
    let psc = platform_embassy::clock::timer_1mhz(6).unwrap_or(0);
    let t = pac::TIM6;
    #[cfg(oxi_family = "stm32f4")]
    t.psc().write_value(83); // 1 MHz
    #[cfg(oxi_family = "stm32h7")]
    t.psc().write_value(psc); // 1 MHz
    let period_us = 1_000_000 / u32::from(loop_hz.max(1));
    #[allow(
        clippy::cast_possible_truncation,
        reason = "a supported rate: at most 65536 us"
    )]
    let arr = period_us.saturating_sub(1).min(0xFFFF) as u16;
    t.arr().write(|w| w.set_arr(arr)); // 999 at 1 kHz, 1999 at 500 Hz
    t.dier().modify(|w| w.set_uie(true));
    t.cr1().modify(|w| w.set_cen(true));
    // SAFETY: core peripherals are configured once here, before the
    // handler can run. The control loop gets the highest priority
    // (ADR-0002); USB is lowered below it so it can never delay a step.
    unsafe {
        let mut cp = cortex_m::Peripherals::steal();
        // The M7: I-cache on, the DWT unlocked before its counter starts.
        #[cfg(oxi_family = "stm32h7")]
        platform_embassy::memory::init(&mut cp.SCB);
        cp.DCB.enable_trace();
        cp.DWT.enable_cycle_counter();
        cp.NVIC.set_priority(pac::Interrupt::TIM6_DAC, 0x10);
        cp.NVIC.set_priority(pac::Interrupt::OTG_FS, 0x60);
        cortex_m::peripheral::NVIC::unmask(pac::Interrupt::TIM6_DAC);
    }
}
