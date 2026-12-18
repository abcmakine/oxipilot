// SPDX-License-Identifier: BSD-3-Clause
//! The base image: its decoded types and its decoder.

use super::wire::{ImageError, Rd, crc32};
use super::{
    MAGIC, MAX_BUSES, MAX_CAPTURE_PORTS, MAX_LOG_DESTS, MAX_OUTPUTS, MAX_SENSORS, MAX_UARTS, NONE,
    TAG_APP_OFFSET, TAG_BDSHOT_CAPTURE, TAG_CLASSES, TAG_LOG_DEST, TAG_LOOP_HZ, TAG_MOTOR_LAYOUT,
    TAG_OSD, TAG_OUTPUT_HZ, TAG_UART_EXTRA, VERSION,
};

/// A fixed, NUL-padded ASCII name (driver id, UART function, board uid).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Name(pub [u8; 16]);

impl Name {
    /// The name without padding (empty if not ASCII).
    #[must_use]
    pub fn as_str(&self) -> &str {
        let end = self.0.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.0[..end]).unwrap_or("")
    }
}

/// A pin with its alternate function (`af == NONE`: plain GPIO).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PinAf {
    /// Encoded pin (see module docs).
    pub pin: u8,
    /// Alternate function number.
    pub af: u8,
}

impl PinAf {
    /// No pin.
    pub const NONE: Self = Self {
        pin: NONE,
        af: NONE,
    };

    /// Port letter index (`0` = A) and pin number; `None` for no pin.
    #[must_use]
    pub const fn port_num(self) -> Option<(u8, u8)> {
        if self.pin == NONE {
            None
        } else {
            Some((self.pin >> 4, self.pin & 0x0F))
        }
    }
}

/// A DMA slot (`controller == NONE`: none).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Dma {
    /// DMA controller (1 or 2).
    pub controller: u8,
    /// Stream.
    pub stream: u8,
    /// Channel (request line).
    pub channel: u8,
}

impl Dma {
    /// No DMA.
    pub const NONE: Self = Self {
        controller: NONE,
        stream: NONE,
        channel: NONE,
    };
}

/// The capture of one GPIO port's motor pins (bidirectional DShot,
/// [`TAG_BDSHOT_CAPTURE`]): a timer DMA request paces a stream that copies
/// the port's input register.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Capture {
    /// GPIO port index (`0` = A).
    pub port: u8,
    /// Timer instance whose request paces the samples.
    pub timer: u8,
    /// `0`: the timer's update request; `1..=4`: its compare channel.
    pub request: u8,
    /// The DMA slot of that request.
    pub dma: Dma,
}

/// The analog OSD chip ([`TAG_OSD`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Osd {
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// Chip-select pin code.
    pub cs: u8,
    /// Chip ([`OSD_MAX7456`]).
    pub chip: u8,
    /// Highest SPI clock the chip takes, kHz.
    pub spi_khz: u16,
}

/// One log destination ([`TAG_LOG_DEST`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct LogDest {
    /// What it is ([`crate::logdest::FLASH`], ...).
    pub kind: u8,
    /// The highest `LOG_MODE` it carries.
    pub max_mode: u8,
    /// `LOG_DEST` 0 means this one.
    pub default: bool,
    /// Region start (memory-region kinds only; else 0).
    pub address: u32,
    /// Region size, bytes (memory-region kinds only; else 0).
    pub size: u32,
}

/// Bus kind.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusKind {
    /// SPI: pins sck, miso, mosi.
    Spi,
    /// I2C: pins scl, sda.
    I2c,
}

/// One SPI or I2C bus.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Bus {
    /// Kind.
    pub kind: BusKind,
    /// Peripheral instance (`spi3` -> 3).
    pub instance: u8,
    /// SPI: sck, miso, mosi; I2C: scl, sda, none.
    pub pins: [PinAf; 3],
    /// SPI receive / transmit DMA (none for I2C).
    pub dma: [Dma; 2],
}

/// One UART.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Uart {
    /// Peripheral instance (`usart2` -> 2).
    pub instance: u8,
    /// Transmit pin.
    pub tx: PinAf,
    /// Receive pin.
    pub rx: PinAf,
    /// Function at boot (`mavlink2`, `crsf`, `ubx`, ...); empty = none.
    /// The user's choice (`SERn_FUNC`) overrides it (ADR-0014).
    pub function: Name,
    /// The RX pad goes through a hardware inverter on the board.
    pub rx_inverted: bool,
    /// The MCU's UART can invert by itself.
    pub mcu_invert: bool,
    /// Flow-control input pin code, CTS style (high = stop sending);
    /// `NONE`: none.
    pub flow: u8,
    /// The flow-control input gets the internal pull-up.
    pub flow_pull_up: bool,
    /// Fixed baud rate of the wired device (0: the function's own rate).
    pub baud: u32,
}

impl Uart {
    /// What the port physically offers (ADR-0014).
    #[must_use]
    pub const fn caps(&self) -> crate::ports::PortCaps {
        crate::ports::PortCaps {
            tx: self.tx.pin != NONE,
            rx: self.rx.pin != NONE,
            rx_inverted: self.rx_inverted,
            mcu_invert: self.mcu_invert,
            flow: self.flow != NONE,
        }
    }
}

/// One sensor.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sensor {
    /// Driver family (`imu`, `baro`, ...).
    pub family: Name,
    /// Driver id from the manifest.
    pub driver: Name,
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// SPI chip select (GPIO).
    pub cs: u8,
    /// Data-ready interrupt pin (GPIO).
    pub int: u8,
    /// I2C address (`NONE` on SPI).
    pub addr: u8,
    /// Mounting rotation, [`rotation_code`] order.
    pub rotation: u8,
}

/// One output pin.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Output {
    /// `0` = motor, `1` = servo.
    pub group: u8,
    /// Protocol, [`protocol_code`] order.
    pub protocol: u8,
    /// Pin and its timer alternate function.
    pub pin: PinAf,
    /// Timer instance (`tim1` -> 1).
    pub timer: u8,
    /// Timer channel 1..=4.
    pub channel: u8,
    /// DMA for DShot (none for PWM).
    pub dma: Dma,
    /// Timer PWM frequency, Hz (`brushed`, `pwm`); 0 when not given.
    pub pwm_hz: u32,
    /// Motor outputs: the frame position the output drives by the board
    /// file (1..8; 0: not given, `OUTn_FUNC`'s frame default).
    pub position: u8,
}

/// A decoded board image (fixed capacity, `Copy`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BoardImage {
    /// Board uid.
    pub uid: Name,
    /// MCU name (`stm32f405`).
    pub mcu: Name,
    /// External crystal, MHz (`NONE`: none).
    pub hse_mhz: u8,
    /// Status LED pin code (`NONE`: none).
    pub led: u8,
    /// The LED lights when its pin is low.
    pub led_active_low: bool,
    /// Buses.
    pub buses: [Option<Bus>; MAX_BUSES],
    /// UARTs.
    pub uarts: [Option<Uart>; MAX_UARTS],
    /// Sensors.
    pub sensors: [Option<Sensor>; MAX_SENSORS],
    /// Outputs, motors first, in order.
    pub outputs: [Option<Output>; MAX_OUTPUTS],
    /// Battery voltage divider input (version 4).
    pub battery_adc: AdcPin,
    /// Battery current sensor input (version 4).
    pub current_adc: AdcPin,
    /// Firmware start after a bootloader the board keeps, bytes from the
    /// flash base (0: none).
    pub app_offset: u32,
    /// Control loop rate the board asks for, Hz (0: the firmware's own).
    pub loop_hz: u16,
    /// Bidirectional DShot capture per GPIO port of the motor pins (none:
    /// the board cannot read ESC replies).
    pub capture: [Option<Capture>; MAX_CAPTURE_PORTS],
    /// The analog OSD chip (none: the board has none).
    pub osd: Option<Osd>,
    /// The declared log destinations (none declared: see
    /// [`BoardImage::log_destinations`]).
    pub log_dests: [Option<LogDest>; MAX_LOG_DESTS],
    /// The rotors turn the other way from the frame table (the board
    /// file's `spin = "reversed"`).
    pub spin_reversed: bool,
    /// The vehicle classes the board asks for, a bit mask of
    /// [`crate::classes`] ([`crate::classes::DEFAULT`] without the record).
    pub classes: u8,
    /// The board's default class, one bit of [`Self::classes`].
    pub default_class: u8,
}

/// An analog input: pin and ADC channel (`NONE` both: not on the board).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct AdcPin {
    /// Encoded pin (see module docs).
    pub pin: u8,
    /// ADC input channel.
    pub channel: u8,
}

impl AdcPin {
    /// Not on the board.
    pub const NONE: Self = Self {
        pin: NONE,
        channel: NONE,
    };

    /// Whether the board has this input.
    #[must_use]
    pub const fn is_some(self) -> bool {
        self.pin != NONE && self.channel != NONE
    }
}

impl BoardImage {
    /// Decodes and checks an image.
    ///
    /// # Errors
    /// See [`ImageError`].
    pub fn decode(img: &[u8]) -> Result<Self, ImageError> {
        if img.len() < 12 || img[..4] != MAGIC || u16::from_le_bytes([img[4], img[5]]) != VERSION {
            return Err(ImageError::BadHeader);
        }
        let len = usize::from(u16::from_le_bytes([img[6], img[7]]));
        let end = 8 + len;
        let all = img.get(..end + 4).ok_or(ImageError::BadData)?;
        let crc = u32::from_le_bytes([all[end], all[end + 1], all[end + 2], all[end + 3]]);
        if crc32(&all[..end]) != crc {
            return Err(ImageError::BadChecksum);
        }
        let mut r = Rd {
            b: &all[8..end],
            i: 0,
        };
        let mut out = Self {
            uid: r.name()?,
            mcu: r.name()?,
            hse_mhz: r.u8()?,
            led: r.u8()?,
            led_active_low: r.u8()? != 0,
            buses: [None; MAX_BUSES],
            uarts: [None; MAX_UARTS],
            sensors: [None; MAX_SENSORS],
            outputs: [None; MAX_OUTPUTS],
            battery_adc: AdcPin::NONE,
            current_adc: AdcPin::NONE,
            app_offset: 0,
            loop_hz: 0,
            capture: [None; MAX_CAPTURE_PORTS],
            osd: None,
            log_dests: [None; MAX_LOG_DESTS],
            spin_reversed: false,
            classes: crate::classes::DEFAULT,
            default_class: crate::classes::DEFAULT,
        };
        for slot in out.buses.iter_mut().take(r.count(MAX_BUSES)?) {
            let kind = match r.u8()? {
                0 => BusKind::Spi,
                1 => BusKind::I2c,
                _ => return Err(ImageError::BadData),
            };
            *slot = Some(Bus {
                kind,
                instance: r.u8()?,
                pins: [r.pin_af()?, r.pin_af()?, r.pin_af()?],
                dma: [r.dma()?, r.dma()?],
            });
        }
        for slot in out.uarts.iter_mut().take(r.count(MAX_UARTS)?) {
            let instance = r.u8()?;
            let tx = r.pin_af()?;
            let rx = r.pin_af()?;
            let function = r.name()?;
            let flags = r.u8()?;
            *slot = Some(Uart {
                instance,
                tx,
                rx,
                function,
                rx_inverted: flags & 1 != 0,
                mcu_invert: flags & 2 != 0,
                flow: NONE,
                flow_pull_up: false,
                baud: 0,
            });
        }
        for slot in out.sensors.iter_mut().take(r.count(MAX_SENSORS)?) {
            *slot = Some(Sensor {
                family: r.name()?,
                driver: r.name()?,
                bus: r.u8()?,
                cs: r.u8()?,
                int: r.u8()?,
                addr: r.u8()?,
                rotation: r.u8()?,
            });
        }
        for slot in out.outputs.iter_mut().take(r.count(MAX_OUTPUTS)?) {
            *slot = Some(Output {
                group: r.u8()?,
                protocol: r.u8()?,
                pin: r.pin_af()?,
                timer: r.u8()?,
                channel: r.u8()?,
                dma: r.dma()?,
                pwm_hz: 0,
                position: 0,
            });
        }
        out.battery_adc = AdcPin {
            pin: r.u8()?,
            channel: r.u8()?,
        };
        out.current_adc = AdcPin {
            pin: r.u8()?,
            channel: r.u8()?,
        };
        while r.i < r.b.len() {
            out.record(&mut r)?;
        }
        Ok(out)
    }

    /// One optional record (see the module docs); its length must match
    /// what its tag carries.
    fn record(&mut self, r: &mut Rd<'_>) -> Result<(), ImageError> {
        let tag = r.u8()?;
        let len = usize::from(r.u8()?);
        let end = r.i + len;
        match tag {
            TAG_APP_OFFSET if len == 4 => self.app_offset = r.u32()?,
            TAG_LOOP_HZ if len == 2 => self.loop_hz = r.u16()?,
            TAG_OUTPUT_HZ if len == 4 * self.outputs.iter().flatten().count() => {
                for o in self.outputs.iter_mut().flatten() {
                    o.pwm_hz = r.u32()?;
                }
            }
            TAG_BDSHOT_CAPTURE if len % 6 == 0 && len / 6 <= MAX_CAPTURE_PORTS && len > 0 => {
                for slot in self.capture.iter_mut().take(len / 6) {
                    *slot = Some(Capture {
                        port: r.u8()?,
                        timer: r.u8()?,
                        request: r.u8()?,
                        dma: r.dma()?,
                    });
                }
            }
            TAG_OSD if len == 5 => {
                let osd = Osd {
                    bus: r.u8()?,
                    cs: r.u8()?,
                    chip: r.u8()?,
                    spi_khz: r.u16()?,
                };
                let spi = self
                    .buses
                    .get(usize::from(osd.bus))
                    .and_then(Option::as_ref)
                    .is_some_and(|b| b.kind == BusKind::Spi);
                if !spi || osd.cs == NONE {
                    return Err(ImageError::BadData);
                }
                self.osd = Some(osd);
            }
            TAG_LOG_DEST if len == 11 => {
                let (kind, max_mode, flags) = (r.u8()?, r.u8()?, r.u8()?);
                let dest = LogDest {
                    kind,
                    max_mode,
                    default: flags & 1 != 0,
                    address: r.u32()?,
                    size: r.u32()?,
                };
                if self.log_dests.iter().flatten().any(|d| d.kind == kind) {
                    return Err(ImageError::BadData);
                }
                *self
                    .log_dests
                    .iter_mut()
                    .find(|d| d.is_none())
                    .ok_or(ImageError::TooMany)? = Some(dest);
            }
            TAG_MOTOR_LAYOUT
                if len >= 1
                    && len - 1
                        == self
                            .outputs
                            .iter()
                            .flatten()
                            .filter(|o| o.group == 0)
                            .count() =>
            {
                self.spin_reversed = r.u8()? & 1 != 0;
                for o in self.outputs.iter_mut().flatten().filter(|o| o.group == 0) {
                    let p = r.u8()?;
                    if p > 8 {
                        return Err(ImageError::BadData);
                    }
                    o.position = p;
                }
            }
            TAG_CLASSES if len == 2 => {
                let (mask, default) = (r.u8()?, r.u8()?);
                let known = crate::classes::NAMES.iter().fold(0, |m, &(_, b)| m | b);
                if mask == 0
                    || mask & !known != 0
                    || default.count_ones() != 1
                    || mask & default == 0
                {
                    return Err(ImageError::BadData);
                }
                self.classes = mask;
                self.default_class = default;
            }
            TAG_UART_EXTRA if len == 7 => {
                let i = usize::from(r.u8()?);
                let (flow, flags, baud) = (r.u8()?, r.u8()?, r.u32()?);
                let u = self
                    .uarts
                    .get_mut(i)
                    .and_then(Option::as_mut)
                    .ok_or(ImageError::BadData)?;
                u.flow = flow;
                u.flow_pull_up = flags & 1 != 0;
                u.baud = baud;
            }
            _ => return Err(ImageError::BadData),
        }
        if r.i == end {
            Ok(())
        } else {
            Err(ImageError::BadData)
        }
    }

    /// Sensors present.
    pub fn sensors(&self) -> impl Iterator<Item = &Sensor> {
        self.sensors.iter().flatten()
    }

    /// Bus of a sensor.
    #[must_use]
    pub fn bus_of(&self, s: &Sensor) -> Option<&Bus> {
        self.buses.get(usize::from(s.bus))?.as_ref()
    }

    /// The OSD chip and its bus, when the board has one.
    #[must_use]
    pub fn osd(&self) -> Option<(&Osd, &Bus)> {
        let o = self.osd.as_ref()?;
        Some((o, self.buses.get(usize::from(o.bus))?.as_ref()?))
    }
}
