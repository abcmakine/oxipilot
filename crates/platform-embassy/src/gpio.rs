// SPDX-License-Identifier: BSD-3-Clause
//! GPIO at register level, addressed by the board image's pin byte
//! (`(port - 'A') << 4 | number`).

use embassy_stm32::pac;
use embassy_stm32::pac::gpio::vals::{Moder, Ospeedr, Ot, Pupdr};

/// Base address of GPIOA and the distance between ports (MCU table).
use crate::family::{GPIO_BASE, GPIO_STRIDE};

/// One GPIO pin.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pin {
    port: u8,
    num: u8,
}

impl Pin {
    /// From a board-image pin byte; `None` for "no pin" or a port past K.
    #[must_use]
    pub const fn from_code(code: u8) -> Option<Self> {
        let port = code >> 4;
        if code == oxi_board::image::NONE || port > 10 {
            None
        } else {
            Some(Self {
                port,
                num: code & 0x0F,
            })
        }
    }

    /// Port index: A = 0, B = 1, ...
    #[must_use]
    pub const fn port(self) -> u8 {
        self.port
    }

    /// Pin number within the port, 0..=15.
    #[must_use]
    pub const fn num(self) -> u8 {
        self.num
    }

    fn regs(self) -> pac::gpio::Gpio {
        // SAFETY: the address is a GPIO port block of this MCU (A..K are
        // GPIO_STRIDE apart); register access is volatile through the PAC.
        unsafe {
            pac::gpio::Gpio::from_ptr((GPIO_BASE + GPIO_STRIDE * usize::from(self.port)) as _)
        }
    }

    #[cfg(feature = "stm32f4")]
    fn enable_clock(self) {
        pac::RCC.ahb1enr().modify(|w| match self.port {
            0 => w.set_gpioaen(true),
            1 => w.set_gpioben(true),
            2 => w.set_gpiocen(true),
            3 => w.set_gpioden(true),
            4 => w.set_gpioeen(true),
            5 => w.set_gpiofen(true),
            6 => w.set_gpiogen(true),
            7 => w.set_gpiohen(true),
            8 => w.set_gpioien(true),
            9 => w.set_gpiojen(true),
            _ => w.set_gpioken(true),
        });
    }

    /// The port's clock: bit `bit + port` of the enable register
    /// (`[periph.gpio] enable` of the MCU table).
    #[cfg(feature = "stm32h7")]
    fn enable_clock(self) {
        let (reg, bit) = crate::family::GPIO_ENABLE;
        // SAFETY: the RCC enable register of the GPIO ports (MCU table);
        // read-modify-write of this port's bit only, at boot, before the
        // port is used.
        unsafe { crate::periph::set_bit(reg, u32::from(bit) + u32::from(self.port)) };
    }

    /// Alternate function `af`, push-pull, very high speed.
    pub fn alternate(self, af: u8) {
        self.enable_clock();
        let r = self.regs();
        let n = usize::from(self.num);
        r.afr(n / 8).modify(|w| w.set_afr(n % 8, af));
        r.otyper().modify(|w| w.set_ot(n, Ot::PUSH_PULL));
        r.ospeedr()
            .modify(|w| w.set_ospeedr(n, Ospeedr::VERY_HIGH_SPEED));
        r.pupdr().modify(|w| w.set_pupdr(n, Pupdr::FLOATING));
        r.moder().modify(|w| w.set_moder(n, Moder::ALTERNATE));
    }

    /// Alternate function, push-pull with the internal pull-down
    /// (SmartAudio's one-wire line).
    pub fn alternate_pull_down(self, af: u8) {
        self.alternate(af);
        let n = usize::from(self.num);
        self.regs()
            .pupdr()
            .modify(|w| w.set_pupdr(n, Pupdr::PULL_DOWN));
    }

    /// Alternate function, open-drain with the internal pull-up (I2C).
    pub fn alternate_open_drain(self, af: u8) {
        self.enable_clock();
        let r = self.regs();
        let n = usize::from(self.num);
        r.afr(n / 8).modify(|w| w.set_afr(n % 8, af));
        r.otyper().modify(|w| w.set_ot(n, Ot::OPEN_DRAIN));
        r.ospeedr()
            .modify(|w| w.set_ospeedr(n, Ospeedr::HIGH_SPEED));
        r.pupdr().modify(|w| w.set_pupdr(n, Pupdr::PULL_UP));
        r.moder().modify(|w| w.set_moder(n, Moder::ALTERNATE));
    }

    /// Analog mode, no pull (an ADC input).
    pub fn analog(self) {
        self.enable_clock();
        let r = self.regs();
        let n = usize::from(self.num);
        r.pupdr().modify(|w| w.set_pupdr(n, Pupdr::FLOATING));
        r.moder().modify(|w| w.set_moder(n, Moder::ANALOG));
    }

    /// Push-pull output, starting at `high`.
    pub fn output(self, high: bool) {
        self.enable_clock();
        self.set(high);
        let r = self.regs();
        let n = usize::from(self.num);
        r.otyper().modify(|w| w.set_ot(n, Ot::PUSH_PULL));
        r.ospeedr()
            .modify(|w| w.set_ospeedr(n, Ospeedr::VERY_HIGH_SPEED));
        r.moder().modify(|w| w.set_moder(n, Moder::OUTPUT));
    }

    /// Input with the internal pull-up (a released motor line: idle high,
    /// so an ESC sees "no signal, line high" and enters its bootloader).
    pub fn input_pull_up(self) {
        self.enable_clock();
        let r = self.regs();
        let n = usize::from(self.num);
        r.pupdr().modify(|w| w.set_pupdr(n, Pupdr::PULL_UP));
        r.moder().modify(|w| w.set_moder(n, Moder::INPUT));
    }

    /// Input, with the internal pull-up when `pull_up`, else floating (a
    /// flow-control line driven by another chip).
    pub fn input(self, pull_up: bool) {
        self.enable_clock();
        let r = self.regs();
        let n = usize::from(self.num);
        r.pupdr().modify(|w| {
            w.set_pupdr(
                n,
                if pull_up {
                    Pupdr::PULL_UP
                } else {
                    Pupdr::FLOATING
                },
            );
        });
        r.moder().modify(|w| w.set_moder(n, Moder::INPUT));
    }

    /// The level on the pin (input data register).
    #[must_use]
    pub fn is_high(self) -> bool {
        self.regs().idr().read().idr(usize::from(self.num)) == pac::gpio::vals::Idr::HIGH
    }

    /// Address of the pin's port register at `offset` (MODER 0x00, IDR
    /// 0x10, BSRR 0x18), for code that must not go through the PAC's
    /// read-modify-write helpers (the one-wire tick).
    #[must_use]
    pub const fn port_register(self, offset: usize) -> usize {
        GPIO_BASE + GPIO_STRIDE * self.port as usize + offset
    }

    /// Drives the pin (output mode).
    pub fn set(self, high: bool) {
        let n = usize::from(self.num);
        self.regs().bsrr().write(|w| {
            if high {
                w.set_bs(n, true);
            } else {
                w.set_br(n, true);
            }
        });
    }
}
