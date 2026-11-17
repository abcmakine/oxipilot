// SPDX-License-Identifier: Apache-2.0
//! Board image: the binary form of a board TOML that the firmware reads at
//! boot (ADR-0008: one binary, board behaviour from a runtime definition).
//!
//! The host builds it from a **linted** board ([`build`], `std`): every pin
//! already carries its alternate-function number and every motor output its
//! timer, channel and DMA slot as chosen by boardlint's solver. The
//! firmware therefore needs no MCU table and no solver; it only decodes
//! ([`BoardImage::decode`], `no_std`, no allocation) and configures what the
//! image says.
//!
//! Layout (little endian): magic `OXB1`, `u16` format version, `u16` payload
//! length, payload, CRC-32 of everything before it. Strings are a length byte
//! plus ASCII (at most 16). A pin byte is `(port - 'A') << 4 | number`;
//! `0xFF` means none.

/// Magic bytes.
pub const MAGIC: [u8; 4] = *b"OXB1";
/// Format version.
pub const VERSION: u16 = 4;
/// "No pin" / "no value" marker.
pub const NONE: u8 = 0xFF;
/// Capacity limits (Tier 0).
pub const MAX_BUSES: usize = 6;
/// See [`MAX_BUSES`].
pub const MAX_UARTS: usize = 8;
/// See [`MAX_BUSES`].
pub const MAX_SENSORS: usize = 8;
/// See [`MAX_BUSES`].
pub const MAX_OUTPUTS: usize = 16;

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

/// Decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ImageError {
    /// Not a board image, or a newer format.
    BadHeader,
    /// Checksum mismatch.
    BadChecksum,
    /// Truncated or inconsistent data.
    BadData,
    /// More entries than this firmware can hold.
    TooMany,
}

/// Mounting rotations in image order (Betaflight's `sensor_align_e` minus one).
#[must_use]
pub fn rotation_code(r: crate::Rotation) -> u8 {
    use crate::Rotation as R;
    match r {
        R::Cw0 => 0,
        R::Cw90 => 1,
        R::Cw180 => 2,
        R::Cw270 => 3,
        R::Cw0Flip => 4,
        R::Cw90Flip => 5,
        R::Cw180Flip => 6,
        R::Cw270Flip => 7,
    }
}

/// Applies a mounting rotation code to a chip vector `[x, y, z]`, in the
/// chip's own z-up frame. Each code means exactly what the Betaflight
/// alignment of the same name means:
///
/// | code | name | result |
/// |---|---|---|
/// | 0 | `cw0` | `( x,  y,  z)` |
/// | 1 | `cw90` | `( y, -x,  z)` |
/// | 2 | `cw180` | `(-x, -y,  z)` |
/// | 3 | `cw270` | `(-y,  x,  z)` |
/// | 4 | `cw0_flip` | `(-x,  y, -z)` |
/// | 5 | `cw90_flip` | `( y,  x, -z)` |
/// | 6 | `cw180_flip` | `( x, -y, -z)` |
/// | 7 | `cw270_flip` | `(-y, -x, -z)` |
///
/// The `_flip` codes are the plain ones after a 180 degree turn about y
/// (the chip upside down). An unknown code leaves the vector unchanged.
#[must_use]
pub fn mount_rotation(code: u8, v: [f32; 3]) -> [f32; 3] {
    let [x, y, z] = v;
    match code {
        1 => [y, -x, z],
        2 => [-x, -y, z],
        3 => [-y, x, z],
        4 => [-x, y, -z],
        5 => [y, x, -z],
        6 => [x, -y, -z],
        7 => [-y, -x, -z],
        _ => v,
    }
}

#[cfg(test)]
mod rotation_tests {
    use super::mount_rotation;

    /// Betaflight's `alignSensorViaRotation`, written out as a signed axis
    /// permutation per code: `(source axis, sign)` for x, y, z of the result.
    const BETAFLIGHT: [[(usize, f32); 3]; 8] = [
        [(0, 1.0), (1, 1.0), (2, 1.0)],    // CW0_DEG
        [(1, 1.0), (0, -1.0), (2, 1.0)],   // CW90_DEG
        [(0, -1.0), (1, -1.0), (2, 1.0)],  // CW180_DEG
        [(1, -1.0), (0, 1.0), (2, 1.0)],   // CW270_DEG
        [(0, -1.0), (1, 1.0), (2, -1.0)],  // CW0_DEG_FLIP
        [(1, 1.0), (0, 1.0), (2, -1.0)],   // CW90_DEG_FLIP
        [(0, 1.0), (1, -1.0), (2, -1.0)],  // CW180_DEG_FLIP
        [(1, -1.0), (0, -1.0), (2, -1.0)], // CW270_DEG_FLIP
    ];

    fn expect(code: usize, v: [f32; 3]) -> [f32; 3] {
        let row = BETAFLIGHT[code];
        [
            row[0].1 * v[row[0].0],
            row[1].1 * v[row[1].0],
            row[2].1 * v[row[2].0],
        ]
    }

    fn check(code: u8) {
        for v in [[1.0, 2.0, 3.0], [-0.5, 9.81, -4.0]] {
            assert_eq!(
                mount_rotation(code, v),
                expect(usize::from(code), v),
                "code {code}"
            );
        }
    }

    #[test]
    fn cw0_leaves_the_vector_alone() {
        check(0);
    }
    #[test]
    fn cw90_matches_betaflight() {
        check(1);
    }
    #[test]
    fn cw180_matches_betaflight_and_keeps_the_geprc_mapping() {
        check(2);
        assert_eq!(mount_rotation(2, [1.0, 2.0, 3.0]), [-1.0, -2.0, 3.0]);
    }
    #[test]
    fn cw270_matches_betaflight() {
        check(3);
    }
    #[test]
    fn cw0_flip_matches_betaflight() {
        check(4);
    }
    #[test]
    fn cw90_flip_matches_betaflight() {
        check(5);
    }
    #[test]
    fn cw180_flip_matches_betaflight() {
        check(6);
    }
    #[test]
    fn cw270_flip_matches_betaflight() {
        check(7);
    }
    #[test]
    fn unknown_code_leaves_the_vector_alone() {
        assert_eq!(mount_rotation(8, [1.0, 2.0, 3.0]), [1.0, 2.0, 3.0]);
    }

    #[cfg(feature = "std")]
    #[test]
    fn board_file_names_map_to_the_betaflight_codes() {
        #[derive(serde::Deserialize)]
        struct S {
            rotation: crate::Rotation,
        }
        let names = [
            "cw0",
            "cw90",
            "cw180",
            "cw270",
            "cw0_flip",
            "cw90_flip",
            "cw180_flip",
            "cw270_flip",
        ];
        for (code, name) in names.iter().enumerate() {
            let s: S = toml::from_str(&std::format!("rotation = \"{name}\"")).unwrap();
            assert_eq!(
                usize::from(super::rotation_code(s.rotation)),
                code,
                "{name}"
            );
        }
        for old in ["yaw90", "roll180", "none"] {
            assert!(
                toml::from_str::<S>(&std::format!("rotation = \"{old}\"")).is_err(),
                "{old}"
            );
        }
    }
}

/// Output protocols in image order.
#[must_use]
pub fn protocol_code(p: crate::MotorProtocol) -> u8 {
    use crate::MotorProtocol as P;
    match p {
        P::Pwm => 0,
        P::Oneshot125 => 1,
        P::Dshot150 => 2,
        P::Dshot300 => 3,
        P::Dshot600 => 4,
    }
}

/// Encodes a pin (`PA8` -> 0x08); `NONE` for no pin.
#[must_use]
pub fn pin_code(p: Option<crate::Pin>) -> u8 {
    p.map_or(NONE, |p| ((p.port() - b'A') << 4) | p.num())
}

/// CRC-32 (IEEE, reflected).
#[must_use]
pub fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

struct Rd<'a> {
    b: &'a [u8],
    i: usize,
}

impl Rd<'_> {
    fn u8(&mut self) -> Result<u8, ImageError> {
        let v = *self.b.get(self.i).ok_or(ImageError::BadData)?;
        self.i += 1;
        Ok(v)
    }
    fn name(&mut self) -> Result<Name, ImageError> {
        let n = usize::from(self.u8()?);
        if n > 16 {
            return Err(ImageError::BadData);
        }
        let s = self.b.get(self.i..self.i + n).ok_or(ImageError::BadData)?;
        self.i += n;
        let mut out = [0u8; 16];
        out[..n].copy_from_slice(s);
        Ok(Name(out))
    }
    fn pin_af(&mut self) -> Result<PinAf, ImageError> {
        Ok(PinAf {
            pin: self.u8()?,
            af: self.u8()?,
        })
    }
    fn dma(&mut self) -> Result<Dma, ImageError> {
        Ok(Dma {
            controller: self.u8()?,
            stream: self.u8()?,
            channel: self.u8()?,
        })
    }
    fn count(&mut self, max: usize) -> Result<usize, ImageError> {
        let n = usize::from(self.u8()?);
        if n > max {
            return Err(ImageError::TooMany);
        }
        Ok(n)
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
        if r.i != r.b.len() {
            return Err(ImageError::BadData);
        }
        Ok(out)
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
}

#[cfg(feature = "std")]
pub use build::build;

#[cfg(feature = "std")]
mod build {
    use std::format;
    use std::string::{String, ToString};
    use std::vec::Vec;

    use super::{MAGIC, NONE, VERSION, crc32, pin_code, protocol_code, rotation_code};
    use crate::Pin;
    use crate::board::BoardDef;
    use crate::lint::Report;
    use crate::mcu::McuDef;

    fn name(out: &mut Vec<u8>, s: &str) -> Result<(), String> {
        if s.len() > 16 || !s.is_ascii() {
            return Err(format!("`{s}`: names are at most 16 ASCII characters"));
        }
        out.push(u8::try_from(s.len()).unwrap_or(0));
        out.extend_from_slice(s.as_bytes());
        Ok(())
    }

    fn pin(s: &str) -> Result<Pin, String> {
        Pin::parse(s).ok_or(format!("bad pin `{s}`"))
    }

    /// Pin byte plus the AF number of `signal` on it (from the MCU table).
    fn pin_af(
        out: &mut Vec<u8>,
        mcu: &McuDef,
        p: Option<&str>,
        signal: &str,
    ) -> Result<(), String> {
        let Some(p) = p else {
            out.extend_from_slice(&[NONE, NONE]);
            return Ok(());
        };
        let af = mcu
            .pin
            .get(p)
            .and_then(|c| c.af.get(signal))
            .copied()
            .ok_or(format!("{p}: no `{signal}` in the MCU table"))?;
        out.extend_from_slice(&[pin_code(Some(pin(p)?)), af]);
        Ok(())
    }

    fn instance(key: &str) -> Result<u8, String> {
        // Trailing digits: `i2c2` -> 2, `usart6` -> 6.
        let start = key
            .rfind(|c: char| !c.is_ascii_digit())
            .map_or(0, |i| i + 1);
        key[start..]
            .parse()
            .map_err(|_| format!("`{key}`: no instance number"))
    }

    /// `dmaD.sS.cC` from a solver label.
    fn dma_of(label: &str) -> Option<[u8; 3]> {
        let d = label.split_whitespace().find(|t| t.starts_with("dma"))?;
        let mut it = d.split('.');
        let c = it.next()?.strip_prefix("dma")?.parse().ok()?;
        let s = it.next()?.strip_prefix('s')?.parse().ok()?;
        let ch = it.next()?.strip_prefix('c')?.parse().ok()?;
        Some([c, s, ch])
    }

    fn solved<'a>(report: &'a Report, request: &str) -> Option<&'a str> {
        report
            .assignment
            .iter()
            .find(|(q, _)| q == request)
            .map(|(_, c)| c.as_str())
    }

    /// Builds the image of a board that passed lint (`report` from
    /// [`crate::lint::lint`] without errors).
    ///
    /// # Errors
    /// The board was rejected by lint, or a value does not fit the format.
    pub fn build(board: &BoardDef, mcu: &McuDef, report: &Report) -> Result<Vec<u8>, String> {
        if report.has_errors() {
            return Err("the board did not pass boardlint".into());
        }
        let mut p = Vec::new();
        name(&mut p, &board.board.uid)?;
        name(&mut p, &mcu.mcu.name)?;
        p.push(board.board.hse_mhz.unwrap_or(NONE));
        p.push(pin_code(board.board.led.as_deref().map(pin).transpose()?));
        p.push(u8::from(board.board.led_active_low));

        let buses: Vec<(&String, _)> = board.bus.iter().collect();
        p.push(u8::try_from(buses.len()).map_err(|e| e.to_string())?);
        for (key, b) in &buses {
            let n = instance(key)?;
            if key.starts_with("spi") {
                p.extend_from_slice(&[0, n]);
                pin_af(&mut p, mcu, b.sck.as_deref(), &format!("{key}_sck"))?;
                pin_af(&mut p, mcu, b.miso.as_deref(), &format!("{key}_miso"))?;
                pin_af(&mut p, mcu, b.mosi.as_deref(), &format!("{key}_mosi"))?;
                for dir in ["rx", "tx"] {
                    let d = solved(report, &format!("{key}_{dir}")).and_then(dma_of);
                    p.extend_from_slice(&d.unwrap_or([NONE; 3]));
                }
            } else {
                p.extend_from_slice(&[1, n]);
                pin_af(&mut p, mcu, b.scl.as_deref(), &format!("{key}_scl"))?;
                pin_af(&mut p, mcu, b.sda.as_deref(), &format!("{key}_sda"))?;
                p.extend_from_slice(&[NONE; 2 + 6]);
            }
        }

        p.push(u8::try_from(board.uart.len()).map_err(|e| e.to_string())?);
        for (key, u) in &board.uart {
            p.push(instance(key)?);
            pin_af(&mut p, mcu, u.tx.as_deref(), &format!("{key}_tx"))?;
            pin_af(&mut p, mcu, u.rx.as_deref(), &format!("{key}_rx"))?;
            name(&mut p, u.default.as_deref().unwrap_or(""))?;
            p.push(u8::from(u.rx_inverted) | (u8::from(mcu.mcu.uart_invert) << 1));
        }

        p.push(u8::try_from(board.sensor.len()).map_err(|e| e.to_string())?);
        for (key, s) in &board.sensor {
            name(&mut p, crate::drivers::family_of(key))?;
            name(&mut p, &s.kind)?;
            let bus = buses
                .iter()
                .position(|(k, _)| **k == s.bus)
                .ok_or(format!("sensor.{key}: unknown bus"))?;
            p.push(u8::try_from(bus).map_err(|e| e.to_string())?);
            p.push(pin_code(s.cs.as_deref().map(pin).transpose()?));
            p.push(pin_code(s.int.as_deref().map(pin).transpose()?));
            p.push(s.addr.and_then(|a| u8::try_from(a).ok()).unwrap_or(NONE));
            p.push(rotation_code(s.rotation));
        }

        // Motors first, then servos; order inside a group = pin order.
        let mut outs = Vec::new();
        for (group, key) in [(0u8, "motor"), (1, "servo")] {
            if let Some(o) = board.out.get(key) {
                for (i, pn) in o.pins.iter().enumerate() {
                    let label = solved(report, &format!("out.{key}[{i}] {pn}"))
                        .ok_or(format!("out.{key}[{i}]: no solver assignment"))?;
                    let tim = label.split_whitespace().next().unwrap_or("");
                    let (t, ch) = tim
                        .strip_prefix("tim")
                        .and_then(|r| r.split_once("_ch"))
                        .and_then(|(t, c)| Some((t.parse::<u8>().ok()?, c.parse::<u8>().ok()?)))
                        .ok_or(format!("out.{key}[{i}]: bad timer `{tim}`"))?;
                    let mut e = Vec::new();
                    e.extend_from_slice(&[group, protocol_code(o.protocol)]);
                    pin_af(&mut e, mcu, Some(pn), tim)?;
                    e.extend_from_slice(&[t, ch]);
                    e.extend_from_slice(&dma_of(label).unwrap_or([NONE; 3]));
                    outs.push(e);
                }
            }
        }
        p.push(u8::try_from(outs.len()).map_err(|e| e.to_string())?);
        for e in outs {
            p.extend(e);
        }

        let adc = board.adc.as_ref();
        for text in [
            adc.and_then(|a| a.battery.as_deref()),
            adc.and_then(|a| a.current.as_deref()),
        ] {
            match text {
                Some(t) => {
                    let ch = mcu
                        .pin
                        .get(t)
                        .and_then(|c| c.adc)
                        .ok_or(format!("adc {t}: no ADC channel"))?;
                    p.extend_from_slice(&[pin_code(Some(pin(t)?)), ch]);
                }
                None => p.extend_from_slice(&[NONE, NONE]),
            }
        }

        let len = u16::try_from(p.len()).map_err(|_| "image too large".to_string())?;
        let mut img = Vec::with_capacity(p.len() + 12);
        img.extend_from_slice(&MAGIC);
        img.extend_from_slice(&VERSION.to_le_bytes());
        img.extend_from_slice(&len.to_le_bytes());
        img.extend(p);
        let crc = crc32(&img);
        img.extend_from_slice(&crc.to_le_bytes());
        Ok(img)
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;

    const MANIFEST: &str = include_str!("../../drivers/manifest.toml");

    fn image_of(board_path: &str) -> std::vec::Vec<u8> {
        let mcu = crate::mcu::parse(include_str!("../../../mcu/stm32f405.toml")).unwrap();
        let text = std::fs::read_to_string(board_path).unwrap();
        let b = crate::board::parse(&text).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        build(&b, &mcu, &r).unwrap()
    }

    #[test]
    fn geprc_board_round_trips_with_solved_resources() {
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        assert_eq!(b.uid.as_str(), "geprc-f405-hd");
        assert_eq!(b.mcu.as_str(), "stm32f405");
        assert_eq!(b.hse_mhz, 8);
        assert_eq!(b.led, pin_code(crate::Pin::parse("PC14")));
        assert!(b.led_active_low);
        assert_eq!(
            b.battery_adc,
            AdcPin {
                pin: pin_code(crate::Pin::parse("PC1")),
                channel: 11
            }
        );
        assert_eq!(
            b.current_adc,
            AdcPin {
                pin: pin_code(crate::Pin::parse("PC0")),
                channel: 10
            }
        );
        let imu = b.sensors().find(|s| s.family.as_str() == "imu").unwrap();
        assert_eq!(imu.driver.as_str(), "icm42688p");
        assert_eq!(imu.cs, pin_code(crate::Pin::parse("PA15")));
        assert_eq!(imu.rotation, 2);
        let bus = b.bus_of(imu).unwrap();
        assert_eq!((bus.kind, bus.instance), (BusKind::Spi, 3));
        assert_eq!(bus.pins[0], PinAf { pin: 0x13, af: 6 }); // PB3 spi3_sck AF6
        assert_ne!(bus.dma[0], Dma::NONE);
        let baro = b.sensors().find(|s| s.family.as_str() == "baro").unwrap();
        assert_eq!(baro.addr, 0x76);
        let m: std::vec::Vec<Output> = b.outputs.iter().flatten().copied().collect();
        assert_eq!(m.len(), 4);
        assert_eq!(
            (m[0].pin.pin, m[0].pin.af, m[0].timer, m[0].channel),
            (0x08, 1, 1, 1)
        );
        assert_eq!(m[0].protocol, 4);
        assert_ne!(m[0].dma, Dma::NONE);
        let crsf = b.uarts.iter().flatten().find(|u| u.instance == 2).unwrap();
        assert_eq!(crsf.function.as_str(), "crsf");
    }

    #[test]
    fn corrupted_or_foreign_images_are_rejected() {
        let mut img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/ornek-f405.toml"
        ));
        assert!(BoardImage::decode(&img).is_ok());
        let last = img.len() - 6;
        img[last] ^= 1;
        assert_eq!(BoardImage::decode(&img), Err(ImageError::BadChecksum));
        assert_eq!(BoardImage::decode(b"NOPE"), Err(ImageError::BadHeader));
        assert_eq!(BoardImage::decode(&img[..20]), Err(ImageError::BadData));
    }
}
