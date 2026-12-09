// SPDX-License-Identifier: BSD-3-Clause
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
//!
//! **Optional records** (format version 4, added for ADR-0024): after the
//! ADC block the payload may carry records `tag u8, length u8, data`, each
//! only when the board uses it ([`TAG_APP_OFFSET`], [`TAG_LOOP_HZ`],
//! [`TAG_OUTPUT_HZ`], [`TAG_UART_EXTRA`]). A board that uses none of them
//! gives the same bytes as before the records existed, so the version did
//! not change; a decoder from before them rejects an image that has them
//! (trailing data), which is the safe answer. An unknown tag is rejected
//! the same way.
//!
//! [`TAG_BDSHOT_CAPTURE`] (ADR-0025) is such a record too: a DShot board
//! whose ESC-reply capture boardlint can place gets it, so its image grew
//! by the record (8 + 6 per motor port bytes) and a firmware from before
//! it rejects that image; firmware and image are flashed together.
//!
//! [`TAG_OSD`] (ADR-0027) likewise: only a board with an `[osd]` section
//! carries it (5 bytes of data), so a board without the chip keeps its
//! image byte for byte.
//!
//! [`TAG_LOG_DEST`] (ADR-0028): one record per `[log.dest.<name>]` of the
//! board file. A board without a `[log]` section keeps its image, and its
//! `flash` sensor stays its only log destination.
//!
//! **Schema S1** (ADR-0033 BC7b): supply, power switches, idle chip
//! selects, sensor alternatives, storage, heater and multiplexer UART
//! streams travel in a separate block after the base image's CRC
//! ([`S1_MAGIC`], [`BoardSetup::decode`]); a board without them has no
//! block, and [`BoardImage::decode`] never sees it.
//!
//! **Boot block** (ADR-0042 OB1, [`boot`]): the board file's `[boot]`
//! table, in a block of the same form after the S1 block (or after the
//! base image when there is none). A board without `[boot]` has none, so
//! its image keeps every byte; the decoders above stop before it.

pub mod boot;

/// Magic bytes.
pub const MAGIC: [u8; 4] = *b"OXB1";
/// Format version.
pub const VERSION: u16 = 4;
/// "No pin" / "no value" marker.
pub const NONE: u8 = 0xFF;
/// Record: firmware start in flash after a kept bootloader (`u32`).
pub const TAG_APP_OFFSET: u8 = 1;
/// Record: control loop rate the board asks for (`u16`, Hz).
pub const TAG_LOOP_HZ: u8 = 2;
/// Record: timer PWM frequency of every output in image order (`u32` each,
/// Hz, 0 = not a timer PWM output).
pub const TAG_OUTPUT_HZ: u8 = 3;
/// Record (one per UART that needs it): UART index in image order (`u8`),
/// flow-control pin (`u8`), flags (`u8`, bit 0 pull-up), fixed baud rate
/// (`u32`, 0 = the function's own).
pub const TAG_UART_EXTRA: u8 = 4;
/// Record: bidirectional DShot capture (ADR-0025), six bytes per GPIO port
/// of the motor pins: port index (`0` = A), timer instance, request (`0`
/// update, `1..=4` compare channel), DMA controller, stream, channel. Only
/// for a DShot board whose capture boardlint could place.
pub const TAG_BDSHOT_CAPTURE: u8 = 5;
/// Record: analog OSD chip (ADR-0027): bus index in image order (`u8`),
/// chip-select pin (`u8`), chip (`u8`, [`OSD_MAX7456`]), highest SPI clock
/// (`u16`, kHz).
pub const TAG_OSD: u8 = 6;
/// [`TAG_OSD`] chip code of the MAX7456 (and AT7456E).
pub const OSD_MAX7456: u8 = 0;
/// Record (one per log destination the board offers, ADR-0028): kind
/// (`u8`, [`crate::logdest`] numbers), highest `LOG_MODE` (`u8`), flags
/// (`u8`, bit 0: the board's default), address (`u32`), size (`u32`); the
/// last two are 0 unless the kind is a memory region.
pub const TAG_LOG_DEST: u8 = 7;
/// Record: the motor layout of a vehicle built as a product (ADR-0024,
/// ADR-0030): flags (`u8`, bit 0: the rotors turn the other way from the
/// frame table), then the frame position (`u8`, 1..8, 0: not given) of each
/// motor output in image order. Only for a board file with
/// `[out.motor] positions` or `spin`.
pub const TAG_MOTOR_LAYOUT: u8 = 8;
/// Record: the vehicle classes the board is for (DL71, ADR-0052): the
/// class bit mask (`u8`, [`crate::classes`]) and the default class's bit
/// (`u8`, one bit of the mask). Only for a board file whose `classes` is
/// not multirotor alone, so the images of multirotor boards keep their
/// bytes.
pub const TAG_CLASSES: u8 = 9;
/// Most log destinations a board declares.
pub const MAX_LOG_DESTS: usize = 4;
/// Most GPIO ports a bidirectional DShot capture covers.
pub const MAX_CAPTURE_PORTS: usize = 4;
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
        P::Brushed => 5,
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
    fn u16(&mut self) -> Result<u16, ImageError> {
        Ok(u16::from_le_bytes([self.u8()?, self.u8()?]))
    }
    fn u32(&mut self) -> Result<u32, ImageError> {
        Ok(u32::from_le_bytes([
            self.u8()?,
            self.u8()?,
            self.u8()?,
            self.u8()?,
        ]))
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

/// Magic of the schema-S1 block (ADR-0033 BC7b) that may follow the base
/// image (after its CRC): `OXS1`, `u16` version, `u16` length, records
/// `tag u8, length u8, data`, CRC-32 of the block before it.
///
/// A separate block, not more records in the base payload: a board without
/// S1 data keeps its image byte for byte, and [`BoardImage::decode`] (and
/// with it the F405 firmware) stays as it is, since it reads only the
/// length its header gives. [`BoardSetup::decode`] reads the block.
pub const S1_MAGIC: [u8; 4] = *b"OXS1";
/// Version of the S1 block.
pub const S1_VERSION: u16 = 1;
/// S1 record: the supply configuration (`u8`, index of
/// [`crate::board::SUPPLIES`] on the host).
pub const S1_SUPPLY: u8 = 1;
/// S1 record (one per power switch, in switching order): pin (`u8`),
/// flags (`u8`, bit 0: on when low), settle time (`u16`, ms).
pub const S1_POWER: u8 = 2;
/// S1 record (one per SPI bus that has them): bus index (`u8`), then one
/// pin byte per idle chip select.
pub const S1_IDLE_CS: u8 = 3;
/// S1 record (one per sensor that has them): sensor index (`u8`), then the
/// alternative driver ids as names (length byte plus ASCII).
pub const S1_ALTERNATIVES: u8 = 4;
/// S1 record (one per storage chip): kind (`u8`), bus index (`u8`), chip
/// select (`u8`), size (`u32`, 0: read from the chip).
pub const S1_STORAGE: u8 = 5;
/// S1 record: the IMU heater: pin (`u8`, `NONE` when the co-processor
/// drives it), flags (`u8`, bit 0 on when low, bit 1 co-processor), target
/// temperature (`u8`, C, 0: not given).
pub const S1_HEATER: u8 = 6;
/// S1 record (one per UART on an MCU with a DMA request multiplexer): UART
/// index (`u8`), then the receive stream: controller, stream, request
/// number.
pub const S1_UART_RX_DMA: u8 = 7;
/// Most power switches a board lists.
pub const MAX_POWER: usize = 4;
/// Most idle chip selects per bus.
pub const MAX_IDLE_CS: usize = 8;
/// Most alternative chips per sensor.
pub const MAX_ALTERNATIVES: usize = 2;
/// Most storage chips.
pub const MAX_STORAGE: usize = 2;

/// One power switch ([`S1_POWER`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PowerSwitch {
    /// Pin code.
    pub pin: u8,
    /// The rail is on when the pin is low.
    pub active_low: bool,
    /// Wait after switching on, ms.
    pub settle_ms: u16,
}

/// The idle chip selects of one bus ([`S1_IDLE_CS`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct IdleSelects {
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// Pin codes, `NONE` after the last.
    pub pins: [u8; MAX_IDLE_CS],
}

/// The alternative chips of one sensor ([`S1_ALTERNATIVES`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Alternatives {
    /// Index into [`BoardImage::sensors`].
    pub sensor: u8,
    /// Driver ids in the order to try; empty names after the last.
    pub drivers: [Name; MAX_ALTERNATIVES],
}

/// One storage chip ([`S1_STORAGE`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Storage {
    /// Kind (index of [`crate::board::STORAGE_KINDS`] on the host; 0 = FRAM).
    pub kind: u8,
    /// Index into [`BoardImage::buses`].
    pub bus: u8,
    /// Chip-select pin code.
    pub cs: u8,
    /// Bytes; 0: read from the chip.
    pub size: u32,
}

/// The IMU heater ([`S1_HEATER`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Heater {
    /// Pin code (`NONE`: driven by the co-processor).
    pub pin: u8,
    /// On when the pin is low.
    pub active_low: bool,
    /// Driven by the board's IO co-processor.
    pub coprocessor: bool,
    /// The maker's default temperature, C (0: not given).
    pub target_c: u8,
}

/// The receive DMA of one UART ([`S1_UART_RX_DMA`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct UartRxDma {
    /// Index into [`BoardImage::uarts`].
    pub uart: u8,
    /// Controller, stream and request number.
    pub dma: Dma,
}

/// The schema-S1 part of a board image (ADR-0033): what a board needs
/// before its sensors answer, decoded from the block after the base image
/// (fixed capacity, `Copy`). All empty for a board without the block.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BoardSetup {
    /// Supply configuration code (`NONE`: the board does not say).
    pub supply: u8,
    /// Power switches in switching order.
    pub power: [Option<PowerSwitch>; MAX_POWER],
    /// Idle chip selects per bus.
    pub idle_cs: [Option<IdleSelects>; MAX_BUSES],
    /// Alternative chips per sensor.
    pub alternatives: [Option<Alternatives>; MAX_SENSORS],
    /// Storage chips.
    pub storage: [Option<Storage>; MAX_STORAGE],
    /// The IMU heater.
    pub heater: Option<Heater>,
    /// UART receive streams (multiplexer MCUs).
    pub uart_rx_dma: [Option<UartRxDma>; MAX_UARTS],
}

impl BoardSetup {
    /// Nothing.
    pub const EMPTY: Self = Self {
        supply: NONE,
        power: [None; MAX_POWER],
        idle_cs: [None; MAX_BUSES],
        alternatives: [None; MAX_SENSORS],
        storage: [None; MAX_STORAGE],
        heater: None,
        uart_rx_dma: [None; MAX_UARTS],
    };

    /// Decodes the S1 block after the base image `img` starts with. No
    /// block (the bytes after the base image are not [`S1_MAGIC`], e.g.
    /// erased flash): [`BoardSetup::EMPTY`].
    ///
    /// # Errors
    /// Not a board image, a bad S1 header or checksum, a malformed or
    /// unknown record, more entries than the capacity.
    pub fn decode(img: &[u8]) -> Result<Self, ImageError> {
        if img.len() < 8 || img[..4] != MAGIC {
            return Err(ImageError::BadHeader);
        }
        let start = 8 + usize::from(u16::from_le_bytes([img[6], img[7]])) + 4;
        let Some(head) = img.get(start..start + 8) else {
            return Ok(Self::EMPTY);
        };
        if head[..4] != S1_MAGIC {
            return Ok(Self::EMPTY);
        }
        if u16::from_le_bytes([head[4], head[5]]) != S1_VERSION {
            return Err(ImageError::BadHeader);
        }
        let end = start + 8 + usize::from(u16::from_le_bytes([head[6], head[7]]));
        let crc = img.get(end..end + 4).ok_or(ImageError::BadData)?;
        if crc32(&img[start..end]) != u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]) {
            return Err(ImageError::BadChecksum);
        }
        let mut r = Rd {
            b: &img[start + 8..end],
            i: 0,
        };
        let mut out = Self::EMPTY;
        while r.i < r.b.len() {
            out.record(&mut r)?;
        }
        Ok(out)
    }

    fn record(&mut self, r: &mut Rd<'_>) -> Result<(), ImageError> {
        fn free<T>(slots: &mut [Option<T>]) -> Result<&mut Option<T>, ImageError> {
            slots
                .iter_mut()
                .find(|s| s.is_none())
                .ok_or(ImageError::TooMany)
        }
        let tag = r.u8()?;
        let len = usize::from(r.u8()?);
        let end = r.i + len;
        match tag {
            S1_SUPPLY if len == 1 && self.supply == NONE => self.supply = r.u8()?,
            S1_POWER if len == 4 => {
                let (pin, flags, settle_ms) = (r.u8()?, r.u8()?, r.u16()?);
                *free(&mut self.power)? = Some(PowerSwitch {
                    pin,
                    active_low: flags & 1 != 0,
                    settle_ms,
                });
            }
            S1_IDLE_CS if (2..=1 + MAX_IDLE_CS).contains(&len) => {
                let bus = r.u8()?;
                if usize::from(bus) >= MAX_BUSES
                    || self.idle_cs.iter().flatten().any(|x| x.bus == bus)
                {
                    return Err(ImageError::BadData);
                }
                let mut pins = [NONE; MAX_IDLE_CS];
                for p in pins.iter_mut().take(len - 1) {
                    *p = r.u8()?;
                }
                *free(&mut self.idle_cs)? = Some(IdleSelects { bus, pins });
            }
            S1_ALTERNATIVES if len >= 2 => {
                let sensor = r.u8()?;
                if usize::from(sensor) >= MAX_SENSORS
                    || self
                        .alternatives
                        .iter()
                        .flatten()
                        .any(|x| x.sensor == sensor)
                {
                    return Err(ImageError::BadData);
                }
                let mut drivers = [Name::default(); MAX_ALTERNATIVES];
                let mut n = 0;
                while r.i < end {
                    *drivers.get_mut(n).ok_or(ImageError::TooMany)? = r.name()?;
                    n += 1;
                }
                *free(&mut self.alternatives)? = Some(Alternatives { sensor, drivers });
            }
            S1_STORAGE if len == 7 => {
                let s = Storage {
                    kind: r.u8()?,
                    bus: r.u8()?,
                    cs: r.u8()?,
                    size: r.u32()?,
                };
                if usize::from(s.bus) >= MAX_BUSES || s.cs == NONE {
                    return Err(ImageError::BadData);
                }
                *free(&mut self.storage)? = Some(s);
            }
            S1_HEATER if len == 3 && self.heater.is_none() => {
                let (pin, flags, target_c) = (r.u8()?, r.u8()?, r.u8()?);
                let coprocessor = flags & 2 != 0;
                if coprocessor == (pin != NONE) {
                    return Err(ImageError::BadData);
                }
                self.heater = Some(Heater {
                    pin,
                    active_low: flags & 1 != 0,
                    coprocessor,
                    target_c,
                });
            }
            S1_UART_RX_DMA if len == 4 => {
                let uart = r.u8()?;
                if usize::from(uart) >= MAX_UARTS
                    || self.uart_rx_dma.iter().flatten().any(|x| x.uart == uart)
                {
                    return Err(ImageError::BadData);
                }
                let dma = r.dma()?;
                *free(&mut self.uart_rx_dma)? = Some(UartRxDma { uart, dma });
            }
            _ => return Err(ImageError::BadData),
        }
        if r.i == end {
            Ok(())
        } else {
            Err(ImageError::BadData)
        }
    }

    /// The alternatives of sensor `index` (image order), if any.
    #[must_use]
    pub fn alternatives_of(&self, index: u8) -> Option<&Alternatives> {
        self.alternatives
            .iter()
            .flatten()
            .find(|a| a.sensor == index)
    }
}

#[cfg(feature = "std")]
pub use build::build;

#[cfg(feature = "std")]
mod build {
    use std::format;
    use std::string::{String, ToString};
    use std::vec::Vec;

    use super::{
        MAGIC, NONE, OSD_MAX7456, S1_ALTERNATIVES, S1_HEATER, S1_IDLE_CS, S1_MAGIC, S1_POWER,
        S1_STORAGE, S1_SUPPLY, S1_UART_RX_DMA, S1_VERSION, TAG_APP_OFFSET, TAG_BDSHOT_CAPTURE,
        TAG_CLASSES, TAG_LOG_DEST, TAG_LOOP_HZ, TAG_MOTOR_LAYOUT, TAG_OSD, TAG_OUTPUT_HZ,
        TAG_UART_EXTRA, VERSION, crc32, protocol_code, rotation_code,
    };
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

    /// A pin's image code: the port form's, or a named pad's index in the
    /// MCU table ([`McuDef::pin_code`]).
    fn pin_of(mcu: &McuDef, s: &str) -> Result<u8, String> {
        mcu.pin_code(s).ok_or(format!("bad pin `{s}`"))
    }

    fn opt_pin(mcu: &McuDef, p: Option<&str>) -> Result<u8, String> {
        p.map_or(Ok(NONE), |s| pin_of(mcu, s))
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
        out.extend_from_slice(&[pin_of(mcu, p)?, af]);
        Ok(())
    }

    /// `tim3_ch2` -> (3, 2); an EPWM output (ADR-0059, the K3 family)
    /// `epwm1_a` -> (1, 1), `epwm1_b` -> (1, 2).
    fn timer_channel(af: &str) -> Option<(u8, u8)> {
        if let Some((t, c)) = af.strip_prefix("tim").and_then(|r| r.split_once("_ch")) {
            return Some((t.parse().ok()?, c.parse().ok()?));
        }
        let (t, c) = af.strip_prefix("epwm")?.split_once('_')?;
        let ch = match c {
            "a" => 1,
            "b" => 2,
            _ => return None,
        };
        Some((t.parse().ok()?, ch))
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

    /// `dmaD.sS.cC` (fixed slot: channel) or `dmaD.sS.rR` (multiplexer:
    /// request number) from a solver label; the image's DMA byte triple
    /// carries the channel or the request number in its third byte.
    fn dma_of(label: &str) -> Option<[u8; 3]> {
        let d = label.split_whitespace().find(|t| t.starts_with("dma"))?;
        let mut it = d.split('.');
        let c = it.next()?.strip_prefix("dma")?.parse().ok()?;
        let s = it.next()?.strip_prefix('s')?.parse().ok()?;
        let line = it.next()?;
        let ch = line
            .strip_prefix('c')
            .or_else(|| line.strip_prefix('r'))?
            .parse()
            .ok()?;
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
        p.push(opt_pin(mcu, board.board.led.as_deref())?);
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
            p.push(opt_pin(mcu, s.cs.as_deref())?);
            p.push(opt_pin(mcu, s.int.as_deref())?);
            p.push(s.addr.and_then(|a| u8::try_from(a).ok()).unwrap_or(NONE));
            p.push(rotation_code(s.rotation));
        }

        // Motors first, then servos; order inside a group = pin order.
        let mut outs = Vec::new();
        let mut out_hz: Vec<u32> = Vec::new();
        for (group, key) in [(0u8, "motor"), (1, "servo")] {
            if let Some(o) = board.out.get(key) {
                for (i, pn) in o.pins.iter().enumerate() {
                    let label = solved(report, &format!("out.{key}[{i}] {pn}"))
                        .ok_or(format!("out.{key}[{i}]: no solver assignment"))?;
                    let tim = label.split_whitespace().next().unwrap_or("");
                    let (t, ch) =
                        timer_channel(tim).ok_or(format!("out.{key}[{i}]: bad timer `{tim}`"))?;
                    let mut e = Vec::new();
                    e.extend_from_slice(&[group, protocol_code(o.protocol)]);
                    pin_af(&mut e, mcu, Some(pn), tim)?;
                    e.extend_from_slice(&[t, ch]);
                    e.extend_from_slice(&dma_of(label).unwrap_or([NONE; 3]));
                    outs.push(e);
                    out_hz.push(o.pwm_hz.unwrap_or(0));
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
                    p.extend_from_slice(&[pin_of(mcu, t)?, ch]);
                }
                None => p.extend_from_slice(&[NONE, NONE]),
            }
        }

        // Optional records, each only when the board uses it: a board
        // without them keeps the bytes it had before they existed.
        let mut record = |tag: u8, data: &[u8]| -> Result<(), String> {
            p.push(tag);
            p.push(u8::try_from(data.len()).map_err(|_| "record too long".to_string())?);
            p.extend_from_slice(data);
            Ok(())
        };
        if let Some(off) = board.board.app_offset.filter(|&o| o != 0) {
            record(TAG_APP_OFFSET, &off.to_le_bytes())?;
        }
        if let Some(hz) = board.board.loop_hz {
            record(TAG_LOOP_HZ, &hz.to_le_bytes())?;
        }
        // The classes (ADR-0052), only when not multirotor alone.
        let (classes, default) = (board.board.class_mask(), board.board.default_class());
        if (classes, default) != (crate::classes::DEFAULT, crate::classes::DEFAULT) {
            if classes == 0 || default == 0 {
                return Err("board.classes: no known class".to_string());
            }
            record(TAG_CLASSES, &[classes, default])?;
        }
        if out_hz.iter().any(|&hz| hz != 0) {
            let data: Vec<u8> = out_hz.iter().flat_map(|hz| hz.to_le_bytes()).collect();
            record(TAG_OUTPUT_HZ, &data)?;
        }
        for (i, u) in board.uart.values().enumerate() {
            if u.flow.is_none() && u.baud.is_none() {
                continue;
            }
            let mut data = std::vec![
                u8::try_from(i).map_err(|e| e.to_string())?,
                opt_pin(mcu, u.flow.as_deref())?,
                u8::from(u.flow_pull_up),
            ];
            data.extend_from_slice(&u.baud.unwrap_or(0).to_le_bytes());
            record(TAG_UART_EXTRA, &data)?;
        }
        // Bidirectional DShot capture, one entry per motor port, only when
        // boardlint placed it (ADR-0025).
        let mut cap = Vec::new();
        for (q, label) in &report.assignment {
            let Some(port) = q
                .strip_prefix("capture.port")
                .and_then(|p| p.bytes().next())
            else {
                continue;
            };
            let req = label.split_whitespace().next().unwrap_or("");
            let (tim, kind) = req
                .strip_prefix("tim")
                .and_then(|t| t.split_once('_'))
                .ok_or(format!("{q}: bad request `{req}`"))?;
            let timer: u8 = tim.parse().map_err(|_| format!("{q}: bad timer `{req}`"))?;
            let request: u8 = match kind {
                "up" => 0,
                k => k
                    .strip_prefix("ch")
                    .and_then(|c| c.parse().ok())
                    .ok_or(format!("{q}: bad request `{req}`"))?,
            };
            let d = dma_of(label).ok_or(format!("{q}: no DMA slot in `{label}`"))?;
            cap.extend_from_slice(&[port - b'A', timer, request]);
            cap.extend_from_slice(&d);
        }
        if !cap.is_empty() {
            record(TAG_BDSHOT_CAPTURE, &cap)?;
        }
        // The OSD chip (ADR-0027), only on a board that has one.
        if let Some(o) = &board.osd {
            let bus = buses
                .iter()
                .position(|(k, _)| **k == o.bus)
                .ok_or(format!("osd.bus `{}`: unknown bus", o.bus))?;
            let chip = match o.kind.as_str() {
                "max7456" => OSD_MAX7456,
                k => return Err(format!("osd.type `{k}`: unknown chip")),
            };
            let khz = o.spi_hz.unwrap_or(crate::board::OSD_SPI_HZ_MAX) / 1000;
            let mut data = std::vec![
                u8::try_from(bus).map_err(|e| e.to_string())?,
                pin_of(mcu, &o.cs)?,
                chip,
            ];
            data.extend_from_slice(&u16::try_from(khz).map_err(|e| e.to_string())?.to_le_bytes());
            record(TAG_OSD, &data)?;
        }
        // The motor layout (ADR-0030), only when the board file gives it.
        if let Some(m) = board.out.get("motor")
            && (m.positions.is_some() || m.spin.is_some())
        {
            let mut data = std::vec![u8::from(m.spin == Some(crate::board::Spin::Reversed))];
            for i in 0..m.pins.len() {
                data.push(
                    m.positions
                        .as_ref()
                        .and_then(|p| p.get(i))
                        .copied()
                        .unwrap_or(0),
                );
            }
            record(TAG_MOTOR_LAYOUT, &data)?;
        }
        // The log destinations (ADR-0028), in destination-number order.
        if let Some(log) = &board.log {
            let only = (log.dest.len() == 1)
                .then(|| log.dest.keys().next().cloned())
                .flatten();
            let default = log.default.clone().or(only);
            let mut dests: Vec<(u8, &String, _)> = Vec::new();
            for (n, d) in &log.dest {
                let kind = crate::logdest::kind_of(n)
                    .ok_or(format!("log.dest.{n}: unknown destination"))?;
                dests.push((kind, n, d));
            }
            dests.sort_by_key(|(k, _, _)| *k);
            for (kind, n, d) in dests {
                let mut data = std::vec![
                    kind,
                    d.max_mode.unwrap_or(crate::logdest::MODE_MAX),
                    u8::from(default.as_deref() == Some(n.as_str())),
                ];
                data.extend_from_slice(&d.address.unwrap_or(0).to_le_bytes());
                data.extend_from_slice(&d.size.unwrap_or(0).to_le_bytes());
                record(TAG_LOG_DEST, &data)?;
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
        let s1 = s1_records(board, mcu, &buses, report)?;
        if !s1.is_empty() {
            let len = u16::try_from(s1.len()).map_err(|_| "S1 block too large".to_string())?;
            let start = img.len();
            img.extend_from_slice(&S1_MAGIC);
            img.extend_from_slice(&S1_VERSION.to_le_bytes());
            img.extend_from_slice(&len.to_le_bytes());
            img.extend(s1);
            let crc = crc32(&img[start..]);
            img.extend_from_slice(&crc.to_le_bytes());
        }
        img.extend(crate::image::boot::block(board)?);
        Ok(img)
    }

    /// The schema-S1 records of a board (ADR-0033); empty when it has none.
    fn s1_records(
        board: &BoardDef,
        mcu: &McuDef,
        buses: &[(&String, &crate::board::BusDef)],
        report: &Report,
    ) -> Result<Vec<u8>, String> {
        let mut p = Vec::new();
        let mut record = |tag: u8, data: &[u8]| -> Result<(), String> {
            p.push(tag);
            p.push(u8::try_from(data.len()).map_err(|_| "record too long".to_string())?);
            p.extend_from_slice(data);
            Ok(())
        };
        let index = |what: &str, i: Option<usize>| -> Result<u8, String> {
            i.and_then(|i| u8::try_from(i).ok())
                .ok_or(format!("{what}: not in the image"))
        };
        let bus_index = |key: &str| index(key, buses.iter().position(|(k, _)| *k == key));
        if let Some(s) = &board.board.supply {
            let code = crate::board::SUPPLIES
                .iter()
                .position(|x| x == s)
                .ok_or(format!("board.supply `{s}`: unknown"))?;
            record(S1_SUPPLY, &[index("board.supply", Some(code))?])?;
        }
        for sw in &board.power {
            let mut data = std::vec![pin_of(mcu, &sw.pin)?, u8::from(sw.active_low)];
            data.extend_from_slice(&sw.settle_ms.to_le_bytes());
            record(S1_POWER, &data)?;
        }
        for (key, b) in buses.iter().filter(|(_, b)| !b.idle_cs.is_empty()) {
            let mut data = std::vec![bus_index(key)?];
            for c in &b.idle_cs {
                data.push(pin_of(mcu, c)?);
            }
            record(S1_IDLE_CS, &data)?;
        }
        for (i, (key, s)) in board.sensor.iter().enumerate() {
            if s.alternatives.is_empty() {
                continue;
            }
            let mut data = std::vec![index(key, Some(i))?];
            for a in &s.alternatives {
                name(&mut data, a)?;
            }
            record(S1_ALTERNATIVES, &data)?;
        }
        for (key, s) in &board.storage {
            let kind = crate::board::STORAGE_KINDS
                .iter()
                .position(|k| *k == s.kind)
                .ok_or(format!("storage.{key}.kind `{}`: unknown", s.kind))?;
            let mut data = std::vec![
                index("storage kind", Some(kind))?,
                bus_index(&s.bus)?,
                pin_of(mcu, &s.cs)?,
            ];
            data.extend_from_slice(&s.size.unwrap_or(0).to_le_bytes());
            record(S1_STORAGE, &data)?;
        }
        if let Some(h) = &board.heater {
            let flags = u8::from(h.active_low == Some(true)) | (u8::from(h.coprocessor) << 1);
            let code = opt_pin(mcu, h.pin.as_deref())?;
            record(S1_HEATER, &[code, flags, h.target_c.unwrap_or(0)])?;
        }
        for (i, key) in board.uart.keys().enumerate() {
            if let Some(d) = solved(report, &format!("{key}_rx")).and_then(dma_of) {
                let mut data = std::vec![index(key, Some(i))?];
                data.extend_from_slice(&d);
                record(S1_UART_RX_DMA, &data)?;
            }
        }
        Ok(p)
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

    /// The F405 boards' images, byte for byte as they were before schema S1
    /// (`tests/golden/*.oxb`, written by boardlint at 94cb832): S1 adds
    /// fields that these boards do not use, so their images must not move
    /// (ADR-0033 Decision 2). A deliberate format change rewrites the files
    /// and says why in its PR. The GEPRC's barometer alternatives (ADR-0047
    /// DM2) are an S1 record after those bytes, as `[boot]` is.
    #[test]
    fn the_f405_images_are_byte_identical_to_before_schema_s1() {
        for (board, golden) in [
            (
                "example-f405",
                &include_bytes!("../tests/golden/example-f405.oxb")[..],
            ),
            (
                "geprc-f405-hd",
                &include_bytes!("../tests/golden/geprc-f405-hd.oxb")[..],
            ),
            (
                "crazyflie-2-1",
                &include_bytes!("../tests/golden/crazyflie-2-1.oxb")[..],
            ),
        ] {
            let path = std::format!("{}/../../boards/{board}.toml", env!("CARGO_MANIFEST_DIR"));
            let full = image_of(&path);
            // Without `[boot]` (ADR-0042 OB1) and sensor alternatives
            // (DM2): today's bytes, every one.
            let img = image_without_boot(&path);
            assert!(img == golden, "{board}: the image changed");
            assert_eq!(BoardSetup::decode(&img), Ok(BoardSetup::EMPTY), "{board}");
            let alternatives = BoardSetup::decode(&full)
                .unwrap()
                .alternatives
                .iter()
                .flatten()
                .count();
            assert_eq!(
                alternatives,
                usize::from(board == "geprc-f405-hd"),
                "{board}"
            );
            assert_eq!(boot::BootSetup::decode(&img), Ok(None), "{board}");
            // With it: the same bytes, then the boot block, which the
            // firmware's decoders do not see.
            assert!(
                full.starts_with(golden),
                "{board}: the boot block moved the image"
            );
            assert_eq!(
                BoardImage::decode(&full).map(|i| i.uid),
                BoardImage::decode(&img).map(|i| i.uid)
            );
        }
    }

    /// [`image_of`] with the board file's `[boot]` table and its sensors'
    /// `alternatives` left out.
    fn image_without_boot(board_path: &str) -> std::vec::Vec<u8> {
        let mcu = crate::mcu::load(std::path::Path::new(&std::format!(
            "{}/../../mcu/stm32f405.toml",
            env!("CARGO_MANIFEST_DIR")
        )))
        .unwrap();
        let text = std::fs::read_to_string(board_path).unwrap();
        let mut b = crate::board::parse(&text).unwrap();
        b.boot = None;
        for s in b.sensor.values_mut() {
            s.alternatives.clear();
        }
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        build(&b, &mcu, &r).unwrap()
    }

    #[test]
    fn the_boot_tables_reach_the_image_and_read_back() {
        let g = boot::BootSetup::decode(&image_of_board("geprc-f405-hd"))
            .unwrap()
            .unwrap();
        assert_eq!(g.rom_entry, 0, "button");
        assert_eq!(g.led, code("PC14"));
        assert!(g.led_active_low);
        assert_eq!((g.button, g.vbus), (NONE, NONE));
        assert_eq!(g.wait_ms, boot::WAIT_DEFAULT);
        assert_eq!(g.interim, None);
        // The Cube: after its S1 block, with the interim of stage 1.
        let img = image_of_board("cube-orange");
        assert!(BoardSetup::decode(&img).is_ok());
        let c = boot::BootSetup::decode(&img).unwrap().unwrap();
        assert_eq!(c.rom_entry, 3, "none");
        assert_eq!(
            c.interim,
            Some(boot::Interim {
                loader: 0,
                stay_register: 0,
                params: 0,
                board_id: 140,
                stay_value: 0xB007_0001,
            })
        );
    }

    #[test]
    fn the_cubes_uart7_carries_the_traffic_receiver_by_default() {
        // DL320: the board file's default reaches the image, and the image's
        // name resolves to the traffic role the firmware starts.
        for uid in ["cube-orange", "cube-orange-plus"] {
            let img = image_of_board(uid);
            let b = BoardImage::decode(&img).unwrap();
            let u7 = b.uarts.iter().flatten().find(|u| u.instance == 7).unwrap();
            assert_eq!(u7.function.as_str(), "traffic", "{uid}");
            let f = crate::ports::UartFunction::from_name(u7.function.as_str()).unwrap();
            assert_eq!(f.role(), crate::ports::Role::Traffic, "{uid}");
            assert_eq!(crate::ports::check(f, u7.caps()), Ok(()), "{uid}");
        }
    }

    #[test]
    fn a_damaged_boot_block_is_refused() {
        let img = image_of_board("cube-orange");
        let n = img.len();
        let mut bad = img.clone();
        bad[n - 6] ^= 1;
        assert_eq!(boot::BootSetup::decode(&bad), Err(ImageError::BadChecksum));
        assert_eq!(
            boot::BootSetup::decode(&img[..n - 2]),
            Err(ImageError::BadData)
        );
        for k in 0..n {
            let _ = boot::BootSetup::decode(&img[..k]);
        }
    }

    /// The image of a board file in `boards/` on its own MCU table (with
    /// the family file it extends).
    fn image_of_board(uid: &str) -> std::vec::Vec<u8> {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let text = std::fs::read_to_string(root.join(std::format!("boards/{uid}.toml"))).unwrap();
        let b = crate::board::parse(&text).unwrap();
        let mcu = crate::mcu::load(&root.join(std::format!("mcu/{}.toml", b.board.mcu))).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        build(&b, &mcu, &r).unwrap()
    }

    fn code(p: &str) -> u8 {
        pin_code(crate::Pin::parse(p))
    }

    #[test]
    fn the_cube_orange_image_carries_its_board_compass_on_spi() {
        // The compass inside the ICM-20948 (ADR-0033 BC7i): a `mag`
        // sensor on an SPI bus, at the IMU's bus and chip select.
        let img = image_of_board("cube-orange");
        let b = BoardImage::decode(&img).unwrap();
        let mag = b
            .sensors()
            .find(|s| {
                s.family.as_str() == "mag" && b.bus_of(s).is_some_and(|x| x.kind == BusKind::Spi)
            })
            .copied()
            .unwrap();
        assert_eq!(mag.driver.as_str(), "ak09916");
        assert_eq!(b.bus_of(&mag).map(|x| x.instance), Some(4));
        let imu = b
            .sensors()
            .find(|s| s.driver.as_str() == "icm20948")
            .unwrap();
        assert_eq!((imu.bus, imu.cs), (mag.bus, mag.cs));
        assert_eq!(mag.rotation, imu.rotation);
    }

    #[test]
    fn the_cube_orange_round_trips_with_its_s1_block() {
        let img = image_of_board("cube-orange");
        // The base image reads as before: the S1 block is past its CRC.
        let b = BoardImage::decode(&img).unwrap();
        assert_eq!(
            (b.uid.as_str(), b.mcu.as_str()),
            ("cube-orange", "stm32h743")
        );
        assert_eq!((b.hse_mhz, b.app_offset), (24, 0));
        // Buses in key order: i2c1, i2c2, spi1, spi2, spi4. SPI DMA from
        // the pool, the third byte the DMAMUX request number.
        let spi4 = b.buses[4].unwrap();
        assert_eq!((spi4.kind, spi4.instance), (BusKind::Spi, 4));
        assert_eq!(spi4.dma[0].channel, 83);
        assert_eq!(spi4.dma[1].channel, 84);
        let imus: std::vec::Vec<&str> = b
            .sensors()
            .filter(|s| s.family.as_str() == "imu")
            .map(|s| s.driver.as_str())
            .collect();
        assert_eq!(imus, ["icm20602", "icm20948", "icm20649"]);
        assert_eq!(b.outputs.iter().flatten().count(), 6);

        let s = BoardSetup::decode(&img).unwrap();
        assert_eq!(s.supply, 0, "ldo");
        let p: std::vec::Vec<PowerSwitch> = s.power.iter().flatten().copied().collect();
        assert_eq!(
            p,
            [
                PowerSwitch {
                    pin: code("PA8"),
                    active_low: true,
                    settle_ms: 0
                },
                PowerSwitch {
                    pin: code("PE3"),
                    active_low: false,
                    settle_ms: 20
                },
            ]
        );
        let idle: std::vec::Vec<(u8, u8)> = s
            .idle_cs
            .iter()
            .flatten()
            .map(|i| (i.bus, i.pins[0]))
            .collect();
        assert_eq!(idle, [(2, code("PC1")), (4, code("PC15"))]);
        assert_eq!(
            s.storage[0],
            Some(Storage {
                kind: 0,
                bus: 3,
                cs: code("PD10"),
                size: 0
            })
        );
        assert_eq!(
            s.heater,
            Some(Heater {
                pin: NONE,
                active_low: false,
                coprocessor: true,
                target_c: 45
            })
        );
        // Every UART's receive stream, none shared with another or a bus.
        let rx: std::vec::Vec<UartRxDma> = s.uart_rx_dma.iter().flatten().copied().collect();
        assert_eq!(rx.len(), 5);
        let mut streams: std::vec::Vec<(u8, u8)> = rx
            .iter()
            .map(|u| (u.dma.controller, u.dma.stream))
            .chain(
                b.buses
                    .iter()
                    .flatten()
                    .flat_map(|x| x.dma)
                    .map(|d| (d.controller, d.stream)),
            )
            .filter(|&(c, _)| c != NONE)
            .collect();
        let n = streams.len();
        streams.sort_unstable();
        streams.dedup();
        assert_eq!((n, streams.len()), (11, 11));
        let gps = b
            .uarts
            .iter()
            .position(|u| u.is_some_and(|u| u.instance == 4))
            .unwrap();
        assert_eq!(
            rx.iter()
                .find(|u| usize::from(u.uart) == gps)
                .map(|u| u.dma.channel),
            Some(63)
        );
        assert!(s.alternatives.iter().all(Option::is_none));
    }

    #[test]
    fn the_cube_orange_plus_carries_its_imu_alternatives_and_smps() {
        let img = image_of_board("cube-orange-plus");
        let b = BoardImage::decode(&img).unwrap();
        let s = BoardSetup::decode(&img).unwrap();
        assert_eq!(s.supply, 1, "direct_smps");
        let imus = b.sensors().filter(|x| x.family.as_str() == "imu").count();
        assert_eq!(imus, 2, "both IMU selects carry the alternative");
        for (i, sensor) in b.sensors().enumerate() {
            let alt = s.alternatives_of(u8::try_from(i).unwrap());
            if sensor.family.as_str() == "imu" {
                let a = alt.unwrap();
                assert_eq!(sensor.driver.as_str(), "icm42688p");
                assert_eq!(
                    (a.drivers[0].as_str(), a.drivers[1].as_str()),
                    ("icm45686", "")
                );
            } else {
                assert!(alt.is_none());
            }
        }
    }

    #[test]
    fn a_bad_s1_block_is_rejected_and_a_missing_one_is_empty() {
        let base = image_without_boot(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/example-f405.toml"
        ));
        let with = |recs: &[u8], version: u16| {
            let mut img = base.clone();
            let start = img.len();
            img.extend_from_slice(&S1_MAGIC);
            img.extend_from_slice(&version.to_le_bytes());
            img.extend_from_slice(&u16::try_from(recs.len()).unwrap().to_le_bytes());
            img.extend_from_slice(recs);
            let crc = crc32(&img[start..]);
            img.extend_from_slice(&crc.to_le_bytes());
            img
        };
        let ok = with(&[S1_SUPPLY, 1, 3, S1_POWER, 4, 0x08, 1, 5, 0], S1_VERSION);
        let s = BoardSetup::decode(&ok).unwrap();
        assert_eq!(s.supply, 3);
        assert_eq!(
            s.power[0],
            Some(PowerSwitch {
                pin: 0x08,
                active_low: true,
                settle_ms: 5
            })
        );
        // The base decoder does not see the block.
        assert_eq!(BoardImage::decode(&ok), BoardImage::decode(&base));
        // Erased flash after the image, or nothing: no block.
        let mut erased = base.clone();
        erased.extend_from_slice(&[0xFF; 64]);
        assert_eq!(BoardSetup::decode(&erased), Ok(BoardSetup::EMPTY));
        assert_eq!(BoardSetup::decode(&base), Ok(BoardSetup::EMPTY));
        // A flipped bit, another version, an unknown tag, wrong lengths,
        // a second supply, too many entries, out-of-range indices.
        let mut bad = ok.clone();
        let at = bad.len() - 6;
        bad[at] ^= 1;
        assert_eq!(BoardSetup::decode(&bad), Err(ImageError::BadChecksum));
        assert_eq!(
            BoardSetup::decode(&with(&[], 2)),
            Err(ImageError::BadHeader)
        );
        for recs in [
            &[0x7F, 0][..],
            &[S1_SUPPLY, 2, 0, 0],
            &[S1_SUPPLY, 1, 0, S1_SUPPLY, 1, 1],
            &[S1_POWER, 3, 0x08, 1, 5],
            &[S1_IDLE_CS, 1, 2],
            &[S1_IDLE_CS, 2, 9, 0x08],
            &[S1_IDLE_CS, 2, 1, 0x08, S1_IDLE_CS, 2, 1, 0x09],
            &[S1_ALTERNATIVES, 4, 0, 2, b'a', b'b', b'c'],
            &[S1_ALTERNATIVES, 4, 9, 2, b'a', b'b'],
            &[S1_STORAGE, 7, 0, 1, NONE, 0, 0, 0, 0],
            &[S1_HEATER, 3, NONE, 0, 45],
            &[S1_HEATER, 3, 0x08, 2, 45],
            &[S1_UART_RX_DMA, 4, 8, 1, 0, 43],
            &[S1_UART_RX_DMA, 3, 0, 1, 0],
        ] {
            assert_eq!(
                BoardSetup::decode(&with(recs, S1_VERSION)),
                Err(ImageError::BadData),
                "{recs:?}"
            );
        }
        let many: std::vec::Vec<u8> = (0..5).flat_map(|i| [S1_POWER, 4, i, 0, 0, 0]).collect();
        assert_eq!(
            BoardSetup::decode(&with(&many, S1_VERSION)),
            Err(ImageError::TooMany)
        );
        let alts = [S1_ALTERNATIVES, 7, 0, 1, b'a', 1, b'b', 1, b'c'];
        assert_eq!(
            BoardSetup::decode(&with(&alts, S1_VERSION)),
            Err(ImageError::TooMany)
        );
        // A truncated block.
        let mut short = ok.clone();
        short.truncate(short.len() - 2);
        assert_eq!(BoardSetup::decode(&short), Err(ImageError::BadData));
        assert_eq!(BoardSetup::decode(b"NOPE"), Err(ImageError::BadHeader));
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
    fn a_dshot_board_carries_one_capture_per_motor_port_on_dma2() {
        // GEPRC: motors on PA8, PA9, PA10 and PC8, so ports A and C.
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        let c: std::vec::Vec<Capture> = b.capture.iter().flatten().copied().collect();
        assert_eq!(
            c.iter().map(|c| c.port).collect::<std::vec::Vec<_>>(),
            [0, 2]
        );
        for x in &c {
            // Only DMA2 reaches the GPIO ports on the F405; a timer that
            // has a request there (TIM1 or TIM8).
            assert_eq!(x.dma.controller, 2, "{x:?}");
            assert!(matches!(x.timer, 1 | 8), "{x:?}");
            assert!(x.request <= 4);
        }
        // Two different streams.
        assert_ne!(c[0].dma.stream, c[1].dma.stream);
        // A brushed board has none.
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/crazyflie-2-1.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        assert!(b.capture.iter().all(Option::is_none));
    }

    #[test]
    fn the_geprc_osd_is_on_its_own_spi1_with_cs_pa4() {
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        let (o, bus) = b.osd().unwrap();
        assert_eq!((bus.kind, bus.instance), (BusKind::Spi, 1));
        assert_eq!(o.cs, pin_code(crate::Pin::parse("PA4")));
        assert_eq!((o.chip, o.spi_khz), (OSD_MAX7456, 10_000));
        // Nothing else on that bus.
        assert!(
            b.sensors()
                .all(|s| usize::from(s.bus) != usize::from(o.bus))
        );
        // A board without the chip has no record.
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/crazyflie-2-1.toml"
        ));
        assert_eq!(BoardImage::decode(&img).unwrap().osd, None);
    }

    #[test]
    fn a_board_without_the_optional_fields_carries_no_records() {
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        assert_eq!((b.app_offset, b.loop_hz), (0, 0));
        assert!(b.outputs.iter().flatten().all(|o| o.pwm_hz == 0));
        assert!(
            b.uarts
                .iter()
                .flatten()
                .all(|u| u.flow == NONE && u.baud == 0 && !u.caps().flow)
        );
    }

    #[test]
    fn crazyflie_board_round_trips_with_its_records() {
        let img = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/crazyflie-2-1.toml"
        ));
        let b = BoardImage::decode(&img).unwrap();
        assert_eq!(b.uid.as_str(), "crazyflie-2-1");
        assert_eq!((b.app_offset, b.loop_hz), (0x4000, 500));
        let m: std::vec::Vec<Output> = b.outputs.iter().flatten().copied().collect();
        assert_eq!(m.len(), 4);
        assert!(m.iter().all(|o| o.protocol == 5 && o.pwm_hz == 328_125));
        assert!(m.iter().all(|o| o.dma == Dma::NONE));
        // M1 PA1 on TIM2 CH2 (AF1), M4 PB9 on TIM4 CH4 (AF2).
        assert_eq!(
            (m[0].pin.pin, m[0].pin.af, m[0].timer, m[0].channel),
            (0x01, 1, 2, 2)
        );
        assert_eq!(
            (m[3].pin.pin, m[3].pin.af, m[3].timer, m[3].channel),
            (0x19, 2, 4, 4)
        );
        let link = b.uarts.iter().flatten().find(|u| u.instance == 6).unwrap();
        assert_eq!(link.function.as_str(), "syslink");
        assert_eq!(link.flow, pin_code(crate::Pin::parse("PA4")));
        assert!(link.flow_pull_up);
        assert_eq!(link.baud, 1_000_000);
        assert!(link.caps().flow);
        let other = b.uarts.iter().flatten().find(|u| u.instance == 2).unwrap();
        assert_eq!((other.flow, other.baud), (NONE, 0));
        let imu = b.sensors().find(|s| s.family.as_str() == "imu").unwrap();
        assert_eq!((imu.driver.as_str(), imu.addr), ("bmi088", 0x18));
        assert_eq!(
            b.bus_of(imu).map(|x| (x.kind, x.instance)),
            Some((BusKind::I2c, 3))
        );
        assert!(b.sensors().all(|s| s.family.as_str() != "flash"));
        // The motor layout of the product (ADR-0030): its order and spin.
        assert_eq!(
            m.iter().map(|o| o.position).collect::<std::vec::Vec<_>>(),
            [1, 4, 2, 3]
        );
        assert!(!b.spin_reversed);
    }

    #[test]
    fn classes_reach_the_image_only_when_not_multirotor_alone() {
        use crate::classes::{MULTIROTOR, PLANE};
        let mcu = crate::mcu::parse(include_str!("../../../mcu/stm32f405.toml")).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        ))
        .unwrap();
        let image = |t: &str| {
            let b = crate::board::parse(t).unwrap();
            let r = crate::lint::lint(&b, &mcu, &d);
            assert!(!r.has_errors(), "{t}");
            build(&b, &mcu, &r).unwrap()
        };
        let plain = image(&text);
        let img = BoardImage::decode(&plain).unwrap();
        assert_eq!((img.classes, img.default_class), (MULTIROTOR, MULTIROTOR));
        let with =
            |list: &str| text.replace("[board]\n", &std::format!("[board]\nclasses = {list}\n"));
        // Multirotor written out: the same bytes as without the field.
        assert_eq!(image(&with("[\"multirotor\"]")), plain);
        let both = image(&with("[\"plane\", \"multirotor\"]"));
        assert_ne!(both, plain);
        let img = BoardImage::decode(&both).unwrap();
        assert_eq!(
            (img.classes, img.default_class),
            (MULTIROTOR | PLANE, PLANE)
        );
    }

    #[test]
    fn a_reversed_spin_and_bad_positions_are_read_and_refused() {
        let mcu = crate::mcu::parse(include_str!("../../../mcu/stm32f405.toml")).unwrap();
        let d = crate::drivers::DriverCatalog::parse(MANIFEST).unwrap();
        let text = std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/crazyflie-2-1.toml"
        ))
        .unwrap()
        .replace("spin = \"frame\"", "spin = \"reversed\"");
        let b = crate::board::parse(&text).unwrap();
        let r = crate::lint::lint(&b, &mcu, &d);
        let img = BoardImage::decode(&build(&b, &mcu, &r).unwrap()).unwrap();
        assert!(img.spin_reversed);
        // A position twice, or one that is not 1..8, or too few: refused.
        for bad in ["[1, 4, 2, 2]", "[1, 4, 2, 9]", "[1, 4, 2]"] {
            let t = text.replace("[1, 4, 2, 3]", bad);
            let b = crate::board::parse(&t).unwrap();
            let r = crate::lint::lint(&b, &mcu, &d);
            assert!(
                r.diagnostics
                    .iter()
                    .any(|x| x.severity == crate::lint::Severity::Error
                        && x.message.contains("positions")),
                "{bad} accepted"
            );
        }
    }

    #[test]
    fn a_record_with_an_unknown_tag_or_a_wrong_length_is_rejected() {
        let good = image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/example-f405.toml"
        ));
        let with = |rec: &[u8]| {
            let len = usize::from(u16::from_le_bytes([good[6], good[7]]));
            let mut p = good[8..8 + len].to_vec();
            p.extend_from_slice(rec);
            let mut img = good[..4].to_vec();
            img.extend_from_slice(&VERSION.to_le_bytes());
            img.extend_from_slice(&u16::try_from(p.len()).unwrap().to_le_bytes());
            img.extend(p);
            let crc = crc32(&img);
            img.extend_from_slice(&crc.to_le_bytes());
            BoardImage::decode(&img)
        };
        assert_eq!(with(&[TAG_LOOP_HZ, 2, 0xF4, 0x01]).unwrap().loop_hz, 500);
        assert_eq!(
            with(&[TAG_LOOP_HZ, 3, 0xF4, 0x01, 0]),
            Err(ImageError::BadData)
        );
        assert_eq!(with(&[0x7F, 0]), Err(ImageError::BadData));
        assert_eq!(with(&[TAG_APP_OFFSET, 4, 0]), Err(ImageError::BadData));
        // An OSD record on a bus the image does not have, or without cs.
        assert_eq!(
            with(&[TAG_OSD, 5, 9, 0x04, 0, 0x10, 0x27]),
            Err(ImageError::BadData)
        );
        assert_eq!(
            with(&[TAG_OSD, 5, 0, NONE, 0, 0x10, 0x27]),
            Err(ImageError::BadData)
        );
        // A UART record for a UART the image does not have.
        assert_eq!(
            with(&[TAG_UART_EXTRA, 7, 9, 0x04, 1, 0, 0, 0, 0]),
            Err(ImageError::BadData)
        );
        // `example-f405` declares the USB stream: a second one is refused, a
        // further kind is taken, a short record is refused.
        let usb = [TAG_LOG_DEST, 11, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(with(&usb), Err(ImageError::BadData));
        let region = [TAG_LOG_DEST, 11, 3, 1, 0, 0, 0, 0x0E, 0x08, 0, 0, 2, 0];
        let b = with(&region).unwrap();
        assert_eq!(
            b.log_dests[1],
            Some(LogDest {
                kind: 3,
                max_mode: 1,
                default: false,
                address: 0x080E_0000,
                size: 0x2_0000,
            })
        );
        assert_eq!(with(&region[..12]), Err(ImageError::BadData));
    }

    #[test]
    fn log_destinations_come_from_the_board_file_or_its_flash() {
        use crate::logdest::{FLASH, MODE_MAX, USB};
        let geprc = BoardImage::decode(&image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/geprc-f405-hd.toml"
        )))
        .unwrap();
        let kinds: std::vec::Vec<(u8, u8, bool)> = geprc
            .log_destinations()
            .iter()
            .flatten()
            .map(|d| (d.kind, d.max_mode, d.default))
            .collect();
        assert_eq!(kinds, [(FLASH, MODE_MAX, true), (USB, MODE_MAX, false)]);
        // Without the records (a board file from before them): its flash.
        let mut old = geprc;
        old.log_dests = [None; MAX_LOG_DESTS];
        let implicit: std::vec::Vec<u8> = old
            .log_destinations()
            .iter()
            .flatten()
            .map(|d| d.kind)
            .collect();
        assert_eq!(implicit, [FLASH]);
        let cf = BoardImage::decode(&image_of(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/crazyflie-2-1.toml"
        )))
        .unwrap();
        let only: std::vec::Vec<(u8, bool)> = cf
            .log_destinations()
            .iter()
            .flatten()
            .map(|d| (d.kind, d.default))
            .collect();
        assert_eq!(only, [(USB, true)]);
        // A board with neither has none.
        let mut bare = cf;
        bare.log_dests = [None; MAX_LOG_DESTS];
        assert!(bare.log_destinations().iter().all(Option::is_none));
    }

    #[test]
    fn corrupted_or_foreign_images_are_rejected() {
        let mut img = image_without_boot(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../boards/example-f405.toml"
        ));
        assert!(BoardImage::decode(&img).is_ok());
        let last = img.len() - 6;
        img[last] ^= 1;
        assert_eq!(BoardImage::decode(&img), Err(ImageError::BadChecksum));
        assert_eq!(BoardImage::decode(b"NOPE"), Err(ImageError::BadHeader));
        assert_eq!(BoardImage::decode(&img[..20]), Err(ImageError::BadData));
    }
}
