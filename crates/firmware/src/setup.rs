// SPDX-License-Identifier: BSD-3-Clause
//! Boot set-up: the board image check, the clock tree, the IMU and
//! baro set-up, the baro task and its status text, the loop timer, and
//! installing the control state the loop interrupt runs on.

use super::*;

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
#[cfg(all(oxi_family = "stm32h7", not(oxi_dual_core)))]
pub(crate) fn clocks(hse_mhz: Option<u8>) -> embassy_stm32::Config {
    platform_embassy::clock::config(hse_mhz)
}

/// The same, with the core supply the board image names (`board.supply`,
/// the index in `oxi_board::board::SUPPLIES`), on a chip whose power
/// block has the SMPS. `PWR_CR3` takes one write per power-up and the
/// board's bootloader makes it first, so this must say what the board is
/// wired for; a board that does not say gets the chip's reset default.
#[cfg(oxi_dual_core)]
pub(crate) fn clocks(hse_mhz: Option<u8>, supply: u8) -> embassy_stm32::Config {
    use embassy_stm32::rcc::{SMPSSupplyVoltage, SupplyConfig};
    let mut c = platform_embassy::clock::config(hse_mhz);
    c.rcc.supply_config = match supply {
        0 => SupplyConfig::LDO,
        1 => SupplyConfig::DirectSMPS,
        2 => SupplyConfig::SMPSLDO(SMPSSupplyVoltage::V1_8),
        3 => SupplyConfig::SMPSLDO(SMPSSupplyVoltage::V2_5),
        4 => SupplyConfig::SMPSExternalLDO(SMPSSupplyVoltage::V1_8),
        5 => SupplyConfig::SMPSExternalLDO(SMPSSupplyVoltage::V2_5),
        6 => SupplyConfig::SMPSDisabledLDOBypass,
        _ => SupplyConfig::Default,
    };
    // USB from PLL3 Q at 48 MHz (the source the board's own bootloader and
    // PX4 use) instead of HSI48: PLL1's source and reference (2 MHz),
    // VCO 384 MHz, Q /8.
    if let Some(p1) = c.rcc.pll1 {
        use embassy_stm32::rcc::{Pll, PllDiv, PllMul};
        c.rcc.pll3 = Some(Pll {
            source: p1.source,
            prediv: p1.prediv,
            mul: PllMul::from_bits(191),
            divp: None,
            divq: Some(PllDiv::from_bits(7)),
            divr: None,
        });
        c.rcc.mux.usbsel = embassy_stm32::rcc::mux::Usbsel::PLL3_Q;
    }
    c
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
        wdg: Iwdg::start(),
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
