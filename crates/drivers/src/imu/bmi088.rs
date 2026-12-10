// SPDX-License-Identifier: BSD-3-Clause
//! Bosch BMI088 6-axis IMU over I2C (Crazyflie 2.1, ADR-0024) or SPI.
//!
//! Written from the public datasheet (BST-BMI088-DS000-19, rev 1.9); no
//! vendor or third-party driver code was used (clean room).
//!
//! The BMI088 is two devices in one package: an accelerometer and a
//! gyroscope with separate register maps, I2C addresses (accelerometer
//! 0x18/0x19 by SDO1, gyroscope 0x68/0x69 by SDO2) or SPI chip selects.
//! The board image gives one I2C address, the accelerometer's; the driver
//! finds the gyroscope by reading its chip id at 0x68, then 0x69.
//!
//! Datasheet quirks handled here:
//!
//! - The accelerometer starts in suspend mode after power-on: it must be
//!   taken out of suspend and switched on (`ACC_PWR_CONF` = 0, then
//!   `ACC_PWR_CTRL` = 4), with a 450 µs pause after each write. It drops
//!   writes while it changes power state: the setup is read back and
//!   repeated until it holds.
//! - On SPI the accelerometer starts in I2C mode until it sees a rising
//!   chip select (one dummy read switches it), and every SPI read from it
//!   returns one dummy byte before the data. The gyroscope has neither.
//! - The I2C bus trait has no delay. On I2C the pauses are made of
//!   gyroscope chip-id reads (the accelerometer must be left alone while
//!   it changes power state): each one is at least 38 bit times, at
//!   most 400 kHz on the F405, so at least 95 µs; five give the 450 µs.
//! - The accelerometer has no new data for a short time after it is
//!   switched on (zeros). Until its data-ready bit has been seen once, a
//!   read checks it first; after that the status read is skipped to keep
//!   the I2C time per sample down.
//!
//! No soft reset: the gyroscope needs 30 ms after one, which a bus
//! transaction cannot express on I2C; every register used is written
//! explicitly instead, so a warm restart gives the same configuration.
//!
//! Configuration for the 1 kHz loop: gyroscope ±2000 °/s, 2 kHz output
//! data rate with its 230 Hz filter; accelerometer ±24 g, 1600 Hz output
//! data rate with the normal filter (280 Hz on x/y, 245 Hz on z).
//! Temperature (updated by the chip every 1.28 s) is read on the first
//! sample and then every 256th.
//!
//! Axes are the sensor's own; the board's `rotation` and the change to the
//! body frame are applied by the platform, as for every IMU.

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::i2c::I2c;
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;

/// `ACC_CHIP_ID`.
pub const ACC_CHIP_ID: u8 = 0x00;
/// Expected `ACC_CHIP_ID`.
pub const ACC_CHIP_ID_VALUE: u8 = 0x1E;
/// `ACC_STATUS`; bit 7 = data ready.
pub const ACC_STATUS: u8 = 0x03;
/// `ACC_X_LSB`, first of 6 data bytes (x, y, z; LSB first).
pub const ACC_DATA: u8 = 0x12;
/// `TEMP_MSB`, then `TEMP_LSB`.
pub const TEMP_MSB: u8 = 0x22;
/// `ACC_CONF`: bandwidth [7:4], output data rate [3:0].
pub const ACC_CONF: u8 = 0x40;
/// `ACC_RANGE`.
pub const ACC_RANGE: u8 = 0x41;
/// `ACC_PWR_CONF`: 0x03 suspend, 0x00 active.
pub const ACC_PWR_CONF: u8 = 0x7C;
/// `ACC_PWR_CTRL`: 0x04 on, 0x00 off.
pub const ACC_PWR_CTRL: u8 = 0x7D;

/// `GYRO_CHIP_ID`.
pub const GYRO_CHIP_ID: u8 = 0x00;
/// Expected `GYRO_CHIP_ID`.
pub const GYRO_CHIP_ID_VALUE: u8 = 0x0F;
/// `RATE_X_LSB`, first of 6 data bytes.
pub const GYRO_DATA: u8 = 0x02;
/// `GYRO_RANGE`.
pub const GYRO_RANGE: u8 = 0x0F;
/// `GYRO_BANDWIDTH`.
pub const GYRO_BANDWIDTH: u8 = 0x10;
/// `GYRO_LPM1`: 0x00 normal.
pub const GYRO_LPM1: u8 = 0x11;

/// Gyroscope I2C addresses (SDO2 low, high).
pub const GYRO_ADDRESSES: [u8; 2] = [0x68, 0x69];

/// Accelerometer on.
const ACC_ENABLE: u8 = 0x04;
/// Accelerometer active (not suspended).
const ACC_ACTIVE: u8 = 0x00;
/// Normal filter (0xA) | 1600 Hz (0xC).
const ACC_CONF_1600HZ_NORMAL: u8 = 0xAC;
/// ±24 g.
const ACC_RANGE_24G: u8 = 0x03;
/// ±2000 °/s.
const GYRO_RANGE_2000DPS: u8 = 0x00;
/// 2000 Hz output data rate, 230 Hz filter.
const GYRO_BW_2000HZ_230HZ: u8 = 0x01;
/// Normal power mode.
const GYRO_NORMAL: u8 = 0x00;
/// `ACC_STATUS.acc_drdy`.
const ACC_DRDY: u8 = 0x80;

/// Datasheet: wait 450 µs after the power-mode writes.
pub const ACC_POWER_DELAY_NS: u32 = 450_000;
/// How often the accelerometer setup is written before giving up: each
/// round takes 0.4 ms or more, the chip needs up to 50 ms after
/// switch-on.
pub const ACC_CONFIG_TRIES: u8 = 200;
/// Shortest time one accelerometer chip-id read takes on I2C at 400 kHz
/// (address, register, address, data: 4 x 9 bits plus start, restart,
/// stop), used to build pauses on I2C.
pub const I2C_READ_MIN_NS: u32 = 95_000;
/// Temperature is read on every this-many-th sample.
pub const TEMP_EVERY: u16 = 256;

/// ±24 g: 24 g over 32768 counts (datasheet: `raw / 32768 * 1000 * 2^(3+1) * 1.5` mg).
const ACCEL_MPS2_PER_LSB: f32 = 24.0 * 9.806_65 / 32768.0;
/// ±2000 °/s: 16.384 LSB per °/s.
const GYRO_RPS_PER_LSB: f32 = core::f32::consts::PI / 180.0 / 16.384;
/// Temperature before the first valid reading (the formula's zero point).
const TEMP_DEFAULT_C: f32 = 23.0;
/// 11-bit value the chip reports as "invalid" (`TEMP_MSB` = 0x80).
const TEMP_INVALID: i16 = -1024;

/// How the two parts are reached.
pub trait Port {
    /// Puts the accelerometer on this bus (SPI: one dummy read; I2C:
    /// nothing).
    ///
    /// # Errors
    /// Bus error.
    fn wake(&mut self) -> Result<(), DriverError>;
    /// Finds and identifies the gyroscope (I2C: at 0x68, then 0x69).
    ///
    /// # Errors
    /// Bus error, or no gyroscope with the right chip id.
    fn find_gyro(&mut self) -> Result<(), DriverError>;
    /// Reads accelerometer registers from `reg` into `buf` (at most 7 bytes).
    ///
    /// # Errors
    /// Bus error.
    fn acc_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError>;
    /// Writes one accelerometer register.
    ///
    /// # Errors
    /// Bus error.
    fn acc_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError>;
    /// Reads gyroscope registers from `reg` into `buf`.
    ///
    /// # Errors
    /// Bus error.
    fn gyr_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError>;
    /// Writes one gyroscope register.
    ///
    /// # Errors
    /// Bus error.
    fn gyr_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError>;
    /// Waits at least `ns`.
    ///
    /// # Errors
    /// Bus error.
    fn wait(&mut self, ns: u32) -> Result<(), DriverError>;
}

/// Both parts on one I2C bus.
pub struct I2cPort<B> {
    bus: B,
    acc: u8,
    gyr: u8,
}

impl<B: I2c> Port for I2cPort<B> {
    fn wake(&mut self) -> Result<(), DriverError> {
        Ok(())
    }

    fn find_gyro(&mut self) -> Result<(), DriverError> {
        let mut got = 0xFF;
        for addr in GYRO_ADDRESSES {
            let mut id = [0u8];
            // A missing device does not acknowledge: try the other address.
            if self.bus.write_read(addr, &[GYRO_CHIP_ID], &mut id).is_ok() {
                if id[0] == GYRO_CHIP_ID_VALUE {
                    self.gyr = addr;
                    return Ok(());
                }
                got = id[0];
            }
        }
        Err(DriverError::WhoAmI {
            expected: GYRO_CHIP_ID_VALUE,
            got,
        })
    }

    fn acc_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .write_read(self.acc, &[reg], buf)
            .map_err(DriverError::i2c)
    }

    fn acc_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.acc, &[reg, value])
            .map_err(DriverError::i2c)
    }

    // Inlined: the control step reads the gyroscope through this, and
    // the pause at start-up uses it too; out of line it would cost the
    // step a call (the `hotpath` gate, ADR-0026).
    #[inline(always)]
    fn gyr_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .write_read(self.gyr, &[reg], buf)
            .map_err(DriverError::i2c)
    }

    fn gyr_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.gyr, &[reg, value])
            .map_err(DriverError::i2c)
    }

    fn wait(&mut self, ns: u32) -> Result<(), DriverError> {
        // The pause is bus traffic to the gyroscope, never to the
        // accelerometer: a transfer addressed to the accelerometer while
        // it changes power state made it stay suspended (Crazyflie,
        // 2026-11-19: `ACC_PWR_CONF` read back 0x03 after every write).
        let mut id = [0u8];
        for _ in 0..ns.div_ceil(I2C_READ_MIN_NS) {
            self.gyr_read(GYRO_CHIP_ID, &mut id)?;
        }
        Ok(())
    }
}

/// The two parts on their own SPI chip selects.
pub struct SpiPort<A, G> {
    acc: A,
    gyr: G,
}

impl<A: SpiDevice, G: SpiDevice> Port for SpiPort<A, G> {
    fn wake(&mut self) -> Result<(), DriverError> {
        // The rising chip select of any transaction switches the
        // accelerometer to SPI; the value read is not valid.
        let mut dummy = [0u8; 1];
        self.acc_read(ACC_CHIP_ID, &mut dummy)
    }

    fn find_gyro(&mut self) -> Result<(), DriverError> {
        let mut id = [0u8];
        self.gyr_read(GYRO_CHIP_ID, &mut id)?;
        if id[0] == GYRO_CHIP_ID_VALUE {
            Ok(())
        } else {
            Err(DriverError::WhoAmI {
                expected: GYRO_CHIP_ID_VALUE,
                got: id[0],
            })
        }
    }

    fn acc_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        // One dummy byte comes before the data.
        let mut raw = [0u8; 8];
        let n = buf.len() + 1;
        let raw = raw.get_mut(..n).ok_or(DriverError::BusMismatch)?;
        self.acc
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(raw)])
            .map_err(DriverError::spi)?;
        buf.copy_from_slice(&raw[1..]);
        Ok(())
    }

    fn acc_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.acc
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }

    fn gyr_read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.gyr
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    fn gyr_write(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.gyr
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }

    fn wait(&mut self, ns: u32) -> Result<(), DriverError> {
        self.acc
            .transaction(&mut [Operation::DelayNs(ns)])
            .map_err(DriverError::spi)
    }
}

/// BMI088 driver over either port.
pub struct Bmi088<P> {
    port: P,
    sensor: SensorId,
    ready: bool,
    acc_live: bool,
    temp_c: f32,
    temp_countdown: u16,
}

/// The manifest's I2C driver (`Driver::new(bus, addr, sensor)`).
pub type Driver<B> = Bmi088<I2cPort<B>>;

impl<B: I2c> Bmi088<I2cPort<B>> {
    /// The driver on an I2C bus; `addr` is the accelerometer's address
    /// (0x18 or 0x19). Does not touch the bus.
    pub fn new(bus: B, addr: u8, sensor: SensorId) -> Self {
        Self::with_port(
            I2cPort {
                bus,
                acc: addr,
                gyr: GYRO_ADDRESSES[0],
            },
            sensor,
        )
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.port.bus
    }
}

impl<A: SpiDevice, G: SpiDevice> Bmi088<SpiPort<A, G>> {
    /// The driver on two SPI devices (accelerometer and gyroscope chip
    /// selects). Does not touch the bus.
    pub fn new_spi(acc: A, gyr: G, sensor: SensorId) -> Self {
        Self::with_port(SpiPort { acc, gyr }, sensor)
    }

    /// Returns the two devices.
    pub fn release(self) -> (A, G) {
        (self.port.acc, self.port.gyr)
    }
}

impl<P: Port> Bmi088<P> {
    fn with_port(port: P, sensor: SensorId) -> Self {
        Self {
            port,
            sensor,
            ready: false,
            acc_live: false,
            temp_c: TEMP_DEFAULT_C,
            temp_countdown: 0,
        }
    }

    /// Wakes the accelerometer and sets it up: out of suspend
    /// (`ACC_PWR_CONF`) first, then on (`ACC_PWR_CTRL`), then rate and
    /// range. The chip drops writes while it changes power state, so
    /// each register is read, written only if it differs, and the pass
    /// repeated until one finds all four as wanted (first Crazyflie boot, 2026-11-19: with the switch-on
    /// written first and nothing checked, the accelerometer stayed
    /// suspended and never had data).
    fn configure_accelerometer(&mut self) -> Result<(), DriverError> {
        const WANT: [(u8, u8); 4] = [
            (ACC_PWR_CONF, ACC_ACTIVE),
            (ACC_PWR_CTRL, ACC_ENABLE),
            (ACC_CONF, ACC_CONF_1600HZ_NORMAL),
            (ACC_RANGE, ACC_RANGE_24G),
        ];
        let mut bad = (0u8, 0u8);
        for _ in 0..ACC_CONFIG_TRIES {
            let mut wrote = false;
            for (reg, value) in WANT {
                let mut v = [0u8];
                self.port.acc_read(reg, &mut v)?;
                if v[0] != value {
                    // Only what differs is written: writing the
                    // switch-on again restarts the chip's power-up, and
                    // it then drops the next write (seen on the board:
                    // `ACC_CONF` stayed at its reset value 0xA8).
                    self.port.acc_write(reg, value)?;
                    self.port.wait(ACC_POWER_DELAY_NS)?;
                    if !wrote {
                        // The first register of the pass that differs.
                        bad = (reg, v[0]);
                    }
                    wrote = true;
                }
            }
            if !wrote {
                return Ok(());
            }
        }
        Err(DriverError::ConfigNotKept {
            reg: bad.0,
            got: bad.1,
        })
    }

    fn read_temp(&mut self) -> Result<(), DriverError> {
        let mut t = [0u8; 2];
        self.port.acc_read(TEMP_MSB, &mut t)?;
        if let Some(c) = temperature_c(t[0], t[1]) {
            self.temp_c = c;
        }
        Ok(())
    }
}

/// Temperature from `TEMP_MSB`, `TEMP_LSB` (datasheet 5.3.7): an 11-bit
/// two's complement value, 0.125 °C per count, 0 = 23 °C. `None` for the
/// value the chip reports as invalid.
#[must_use]
pub fn temperature_c(msb: u8, lsb: u8) -> Option<f32> {
    let raw = (u16::from(msb) << 3) | (u16::from(lsb) >> 5);
    #[allow(clippy::cast_possible_wrap, reason = "11-bit value, fits")]
    let v = if raw > 1023 {
        raw as i16 - 2048
    } else {
        raw as i16
    };
    (v != TEMP_INVALID).then(|| f32::from(v) * 0.125 + 23.0)
}

impl<P: Port> Imu for Bmi088<P> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.acc_live = false;
        self.temp_countdown = 0;
        self.port.wake()?;
        let mut id = [0u8];
        self.port.acc_read(ACC_CHIP_ID, &mut id)?;
        if id[0] != ACC_CHIP_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: ACC_CHIP_ID_VALUE,
                got: id[0],
            });
        }
        self.port.find_gyro()?;
        self.configure_accelerometer()?;
        self.port.gyr_write(GYRO_RANGE, GYRO_RANGE_2000DPS)?;
        self.port.gyr_write(GYRO_BANDWIDTH, GYRO_BW_2000HZ_230HZ)?;
        self.port.gyr_write(GYRO_LPM1, GYRO_NORMAL)?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        if !self.acc_live {
            let mut status = [0u8];
            self.port.acc_read(ACC_STATUS, &mut status)?;
            if status[0] & ACC_DRDY == 0 {
                return Err(DriverError::DataNotReady);
            }
            self.acc_live = true;
        }
        let mut a = [0u8; 6];
        self.port.acc_read(ACC_DATA, &mut a)?;
        let mut g = [0u8; 6];
        self.port.gyr_read(GYRO_DATA, &mut g)?;
        // The status is read once only, so the data alone decide.
        if super::stuck_high(&a) && super::stuck_high(&g) {
            return Err(DriverError::BusStuckHigh);
        }
        if self.temp_countdown == 0 {
            self.read_temp()?;
            self.temp_countdown = TEMP_EVERY;
        }
        self.temp_countdown -= 1;
        let raw = |b: &[u8; 6], i: usize| i16::from_le_bytes([b[2 * i], b[2 * i + 1]]);
        let word = |b: &[u8; 6], i: usize| f32::from(raw(b, i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(word(&a, 0), word(&a, 1), word(&a, 2)) * ACCEL_MPS2_PER_LSB,
            gyro_rps: Vec3::new(word(&g, 0), word(&g, 1), word(&g, 2)) * GYRO_RPS_PER_LSB,
            temp_c: self.temp_c,
            gyro_clipped: super::clipped([raw(&g, 0), raw(&g, 1), raw(&g, 2)]),
            accel_clipped: super::clipped([raw(&a, 0), raw(&a, 1), raw(&a, 2)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            // The loop reads at 1 kHz; both parts produce faster.
            sample_rate_hz: 1000.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 24.0 * 9.806_65,
            // The gyroscope's filter (the one that matters for control).
            internal_lpf_hz: 230.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::{TraceI2c, TraceSpi};

    /// Accelerometer at 0x18; nothing at 0x68, the gyroscope at 0x69
    /// (Crazyflie 2.1 strapping).
    fn i2c_boot() -> String {
        let pause = "> @0x69 R 0x00 -> 0x0F\n".repeat(5);
        format!(
            "> R 0x00 -> 0x1E\n\
             > @0x68 N\n\
             > @0x69 R 0x00 -> 0x0F\n\
             > R 0x7C -> 0x03\n> W 0x7C 0x00\n{pause}\
             > R 0x7D -> 0x00\n> W 0x7D 0x04\n{pause}\
             > R 0x40 -> 0xA8\n> W 0x40 0xAC\n{pause}\
             > R 0x41 -> 0x01\n> W 0x41 0x03\n{pause}\
             > R 0x7C -> 0x00\n> R 0x7D -> 0x04\n> R 0x40 -> 0xAC\n> R 0x41 -> 0x03\n\
             > @0x69 W 0x0F 0x00\n\
             > @0x69 W 0x10 0x01\n\
             > @0x69 W 0x11 0x00\n"
        )
    }

    /// Accelerometer z = 1365 counts (1 g at ±24 g), gyroscope x = 16384
    /// (+1000 °/s), y = -16384; temperature 0x3E00 (85 °C, datasheet).
    const ACC: &str = "> R 0x12 -> 0x00 0x00 0x00 0x00 0x55 0x05\n";
    const GYR: &str = "> @0x69 R 0x02 -> 0x00 0x40 0x00 0xC0 0x00 0x00\n";
    const TEMP: &str = "> R 0x22 -> 0x3E 0x00\n";

    #[test]
    fn i2c_boot_switches_the_accelerometer_on_and_finds_the_gyroscope() {
        let t = i2c_boot();
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_write_the_accelerometer_dropped_is_written_again_alone() {
        // The rate write is dropped once: only that register is written
        // again, the switch-on is left alone.
        let pause = "> @0x69 R 0x00 -> 0x0F\n".repeat(5);
        let t = format!(
            "> R 0x00 -> 0x1E\n> @0x68 N\n> @0x69 R 0x00 -> 0x0F\n\
             > R 0x7C -> 0x03\n> W 0x7C 0x00\n{pause}\
             > R 0x7D -> 0x00\n> W 0x7D 0x04\n{pause}\
             > R 0x40 -> 0xA8\n> W 0x40 0xAC\n{pause}\
             > R 0x41 -> 0x01\n> W 0x41 0x03\n{pause}\
             > R 0x7C -> 0x00\n> R 0x7D -> 0x04\n\
             > R 0x40 -> 0xA8\n> W 0x40 0xAC\n{pause}\
             > R 0x41 -> 0x03\n\
             > R 0x7C -> 0x00\n> R 0x7D -> 0x04\n> R 0x40 -> 0xAC\n> R 0x41 -> 0x03\n\
             > @0x69 W 0x0F 0x00\n> @0x69 W 0x10 0x01\n> @0x69 W 0x11 0x00\n"
        );
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn sample_is_scaled_to_si_units() {
        let t = format!("{}> R 0x03 -> 0x80\n{ACC}{GYR}{TEMP}", i2c_boot());
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(2));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(9)).unwrap();
        let k = 1000.0_f32.to_radians();
        assert!((s.gyro_rps - Vec3::new(k, -k, 0.0)).max_abs() < 1e-3);
        assert!((s.accel_mps2 - Vec3::new(0.0, 0.0, 9.806_65)).max_abs() < 0.01);
        assert!((s.temp_c - 85.0).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(2), Timestamp::from_micros(9)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn later_samples_skip_the_status_and_temperature_reads() {
        let t = format!("{}> R 0x03 -> 0x80\n{ACC}{GYR}{TEMP}{ACC}{GYR}", i2c_boot());
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        d.init().unwrap();
        d.read(Timestamp::ZERO).unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.temp_c - 85.0).abs() < 1e-4, "temperature kept");
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_before_the_accelerometer_has_data() {
        let t = format!("{}> R 0x03 -> 0x00\n", i2c_boot());
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn read_before_init_is_refused() {
        let mut d = Driver::new(TraceI2c::new("", 0x18), 0x18, SensorId(0));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn wrong_accelerometer_is_not_configured() {
        let t = "> R 0x00 -> 0x58\n";
        let mut d = Driver::new(TraceI2c::new(t, 0x18), 0x18, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: ACC_CHIP_ID_VALUE,
                got: 0x58
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn missing_gyroscope_is_an_identity_error() {
        let t = "> R 0x00 -> 0x1E\n> @0x68 N\n> @0x69 N\n";
        let mut d = Driver::new(TraceI2c::new(t, 0x18), 0x18, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: GYRO_CHIP_ID_VALUE,
                got: 0xFF
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn gyroscope_at_the_low_address_is_found_first() {
        let t = i2c_boot()
            .replace("> @0x68 N\n", "")
            .replace("@0x69", "@0x68");
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn spi_strips_the_accelerometer_dummy_byte_and_waits_by_delay() {
        let acc = "> R 0x00 -> 0x00 0x00\n\
                   > R 0x00 -> 0xAA 0x1E\n\
                   > R 0x7C -> 0xAA 0x03\n> W 0x7C 0x00\n> D 450000\n\
                   > R 0x7D -> 0xAA 0x00\n> W 0x7D 0x04\n> D 450000\n\
                   > R 0x40 -> 0xAA 0xA8\n> W 0x40 0xAC\n> D 450000\n\
                   > R 0x41 -> 0xAA 0x01\n> W 0x41 0x03\n> D 450000\n\
                   > R 0x7C -> 0xAA 0x00\n> R 0x7D -> 0xAA 0x04\n\
                   > R 0x40 -> 0xAA 0xAC\n> R 0x41 -> 0xAA 0x03\n\
                   > R 0x03 -> 0xAA 0x80\n\
                   > R 0x12 -> 0xAA 0x00 0x00 0x00 0x00 0x55 0x05\n\
                   > R 0x22 -> 0xAA 0x3E 0x00\n";
        let gyr = "> R 0x00 -> 0x0F\n\
                   > W 0x0F 0x00\n> W 0x10 0x01\n> W 0x11 0x00\n\
                   > R 0x02 -> 0x00 0x40 0x00 0xC0 0x00 0x00\n";
        let mut d = Bmi088::new_spi(
            TraceSpi::new(acc, READ),
            TraceSpi::new(gyr, READ),
            SensorId(0),
        );
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.accel_mps2.z - 9.806_65).abs() < 0.01);
        assert!((s.temp_c - 85.0).abs() < 1e-4);
        let (a, g) = d.release();
        assert_eq!((a.finish(), g.finish()), (Ok(()), Ok(())));
    }

    #[test]
    fn temperature_follows_the_datasheet_formula() {
        assert_eq!(temperature_c(0x3E, 0x00), Some(85.0));
        assert_eq!(temperature_c(0x00, 0x00), Some(23.0));
        assert_eq!(temperature_c(0x00, 0x20), Some(23.125));
        assert_eq!(temperature_c(0xC1, 0x00), Some(-40.0));
        assert_eq!(temperature_c(0x80, 0x00), None);
    }

    #[test]
    fn i2c_pause_is_long_enough_at_the_fastest_bus() {
        // Five chip-id reads of at least 95 us each cover the 450 us.
        assert!(
            ACC_POWER_DELAY_NS.div_ceil(I2C_READ_MIN_NS) * I2C_READ_MIN_NS >= ACC_POWER_DELAY_NS
        );
        assert_eq!(ACC_POWER_DELAY_NS.div_ceil(I2C_READ_MIN_NS), 5);
    }

    #[test]
    fn data_stuck_at_all_ones_is_a_bus_fault_not_a_sample() {
        let t = format!(
            "{}> R 0x03 -> 0x80\n> R 0x12 -> 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF\n> @0x69 R 0x02 -> 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF\n",
            i2c_boot()
        );
        let mut d = Driver::new(TraceI2c::new(&t, 0x18), 0x18, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::BusStuckHigh));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
