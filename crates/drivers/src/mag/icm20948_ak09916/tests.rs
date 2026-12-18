// SPDX-License-Identifier: BSD-3-Clause

use oxi_hal::spi::ErrorKind;

use super::*;
use crate::trace::TraceSpi;

/// The start up to the identity check's reads.
const TO_ID: &str = "\
> W 0x7F 0x00            # bank 0
> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000
> R 0x00 -> 0xEA         # WHO_AM_I
> W 0x06 0x01            # PWR_MGMT_1: awake, auto clock
> W 0x07 0x00            # PWR_MGMT_2: gyro and accel on
> D 20000000
> W 0x03 0x32            # USER_CTRL: master on, SPI only, master reset
> R 0x7F -> 0x00         # REG_BANK_SEL: bank 0
> R 0x03 -> 0x30         # USER_CTRL kept (the reset bit clears itself)
> D 100000000
> W 0x7F 0x30            # bank 3
> W 0x01 0x17            # I2C_MST_CTRL: stop between reads, 345.6 kHz
> W 0x02 0x01            # I2C_MST_DELAY_CTRL: slave 0 delayed
> W 0x15 0x0A            # I2C_SLV4_CTRL: I2C_SLV4_DLY 10
> W 0x03 0x8C            # SLV0 reads 0x0C
> W 0x04 0x01            #   WIA2
> W 0x05 0x81            #   1 byte, enabled
> W 0x7F 0x00
> D 40000000
> R 0x17 -> 0x00         # I2C_MST_STATUS
> R 0x03 -> 0x30         # USER_CTRL
> R 0x06 -> 0x01         # PWR_MGMT_1
";

/// The rest of the start after the identity's copied byte.
const AFTER_ID: &str = "\
> W 0x7F 0x30
> W 0x03 0x0C            # SLV0 writes 0x0C
> W 0x04 0x31            #   CNTL2
> W 0x06 0x00            #   power-down
> W 0x05 0x81
> W 0x7F 0x00
> D 40000000
> W 0x7F 0x30
> W 0x06 0x08            # SLV0_DO: continuous mode 4
> W 0x7F 0x00
> D 40000000
> W 0x7F 0x30
> W 0x03 0x8C            # SLV0 reads CNTL2
> W 0x04 0x31
> W 0x05 0x81
> W 0x7F 0x00
> D 40000000
> R 0x17 -> 0x00
> R 0x03 -> 0x30
> R 0x06 -> 0x01
> R 0x3B -> 0x08         # the mode kept
> W 0x7F 0x30
> W 0x03 0x8C            # SLV0 reads 0x0C
> W 0x04 0x10            #   from ST1
> W 0x05 0x89            #   9 bytes, enabled
> W 0x7F 0x00
";

fn boot() -> std::string::String {
    format!("{TO_ID}> R 0x3B -> 0x09\n{AFTER_ID}")
}

fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
    Driver::new(TraceSpi::new(trace, READ), SensorId(1))
}

#[test]
fn the_start_wakes_the_master_identifies_the_compass_and_streams_st1_to_st2() {
    let t = boot();
    let mut d = driver(&t);
    assert_eq!(d.init(), Ok(()));
    assert!(d.is_ready());
    assert_eq!(d.regs(), [0x30, 0x01, 0x00]);
    assert_eq!(d.after_write(), [0x00, 0x30]);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn beside_an_imu_driver_the_start_does_not_reset_the_chip() {
    let t = boot().replace(
        "> W 0x06 0x80            # PWR_MGMT_1: device reset
> D 100000000
",
        "",
    );
    let mut d = Driver::beside_imu(TraceSpi::new(&t, READ), SensorId(1));
    assert_eq!(d.init(), Ok(()));
    assert!(d.is_ready());
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_user_ctrl_write_that_did_not_hold_is_written_again() {
    let t = boot().replace(
        "> R 0x03 -> 0x30         # USER_CTRL kept (the reset bit clears itself)
",
        "> R 0x03 -> 0x00
> W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x30
",
    );
    let mut d = driver(&t);
    assert_eq!(d.init(), Ok(()));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_user_ctrl_that_never_holds_is_a_register_not_kept() {
    let end = TO_ID.find("> W 0x03 0x32").unwrap();
    let t = format!(
        "{}> W 0x03 0x32
> R 0x7F -> 0x00
> R 0x03 -> 0x00
             > W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x00
             > W 0x03 0x30
> R 0x7F -> 0x00
> R 0x03 -> 0x00
",
        &TO_ID[..end]
    );
    let mut d = driver(&t);
    assert_eq!(
        d.init(),
        Err(DriverError::ConfigNotKept {
            reg: 0x03,
            got: 0x00
        })
    );
    assert_eq!(d.after_write(), [0x00, 0x00]);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn the_start_in_steps_asks_for_the_waits_the_firmware_awaits() {
    let steps: std::string::String = boot()
        .lines()
        .filter(|l| !l.starts_with("> D"))
        .map(|l| format!("{l}\n"))
        .collect();
    let mut d = driver(&steps);
    let mut waits = std::vec::Vec::new();
    while let Some(ms) = d.init_step().unwrap() {
        waits.push(ms);
    }
    assert_eq!(waits, [100, 20, 100, 40, 40, 40, 40]);
    assert!(d.is_ready());
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_sample_is_scaled_and_turned_into_the_accelerometer_axes() {
    // AK x 200 counts = 0.3 G, y -100 = -0.15 G, z 300 = 0.45 G; in the
    // accelerometer's axes: (0.3, 0.15, -0.45). 0.58 G in all: a field
    // of the size the bench should see (0.2 .. 0.6 G).
    let t = format!(
        "{}> R 0x17 -> 0x00\n> R 0x3B -> 0x01 0xC8 0x00 0x9C 0xFF 0x2C 0x01 0x00 0x00\n",
        boot()
    );
    let mut d = driver(&t);
    d.init().unwrap();
    let s = d.read(Timestamp::from_micros(7)).unwrap();
    assert!((s.field_gauss - Vec3::new(0.3, 0.15, -0.45)).max_abs() < 1e-6);
    assert_eq!(s.id, SensorId(1));
    assert_eq!(s.t, Timestamp::from_micros(7));
    assert_eq!(d.release().finish(), Ok(()));
}

/// The copy of a field `v` (gauss, in the AK09916's own axes) as the
/// chip gives it: `ST1` with `DRDY`, x, y and z in little-endian
/// counts, `TMPS`, `ST2`.
fn raw_words(v: Vec3) -> std::string::String {
    #[allow(clippy::cast_possible_truncation, reason = "test counts")]
    let c = |g: f32| (libm_round(g / GAUSS_PER_LSB) as i16).to_le_bytes();
    let (x, y, z) = (c(v.x), c(v.y), c(v.z));
    format!(
        "> R 0x17 -> 0x00
> R 0x3B -> 0x01 {:#04X} {:#04X} {:#04X} {:#04X} {:#04X} {:#04X} 0x00 0x00
",
        x[0], x[1], y[0], y[1], z[0], z[1]
    )
}

fn libm_round(x: f32) -> f32 {
    if x >= 0.0 {
        (x + 0.5).trunc()
    } else {
        (x - 0.5).trunc()
    }
}

/// A vector turned by yaw `y` then pitch `p` (rad): the Earth's field
/// as a board laid in another attitude sees it.
fn turned(v: Vec3, y: f32, p: f32) -> Vec3 {
    let (sy, cy) = (y.sin(), y.cos());
    let (sp, cp) = (p.sin(), p.cos());
    let a = Vec3::new(cy * v.x - sy * v.y, sy * v.x + cy * v.y, v.z);
    Vec3::new(cp * a.x + sp * a.z, a.y, -sp * a.x + cp * a.z)
}

/// Strengths, G, the driver reports for a field seen in 48 attitudes,
/// with a field `offset` fixed to the chip added.
fn strengths(offset: Vec3) -> std::vec::Vec<f32> {
    let earth = Vec3::new(0.20, 0.03, 0.43); // 0.476 G, inclined 65 deg
    let mut words = boot();
    let mut fields = std::vec::Vec::new();
    for i in 0..8u8 {
        for j in 0..6u8 {
            let v = turned(earth, f32::from(i) * 0.785, f32::from(j) * 1.05 - 2.6) + offset;
            words.push_str(&raw_words(v));
            fields.push(v);
        }
    }
    let mut d = driver(&words);
    d.init().unwrap();
    let out = fields
        .iter()
        .map(|_| {
            let f = d.read(Timestamp::ZERO).unwrap().field_gauss;
            (f.x * f.x + f.y * f.y + f.z * f.z).sqrt()
        })
        .collect();
    assert_eq!(d.release().finish(), Ok(()));
    out
}

#[test]
fn raw_words_of_one_field_in_every_attitude_give_one_strength() {
    // Negative counts (sign extension), the byte order and the scale:
    // the strength stays within the counts' rounding whatever the
    // attitude, so the driver cannot make it change.
    let s = strengths(Vec3::ZERO);
    let (lo, hi) = s
        .iter()
        .fold((f32::MAX, 0.0f32), |(l, h), &x| (l.min(x), h.max(x)));
    assert!(hi - lo < 0.003, "{lo}..{hi} G");
    assert!((lo - 0.476).abs() < 0.003, "{lo} G");
}

#[test]
fn a_field_fixed_to_the_chip_makes_the_strength_follow_the_attitude() {
    // The bench (CO16): 353 to 1147 mG as the board lay, steady at each
    // attitude. A 0.67 G field fixed to the chip plus the Earth's 0.48
    // spans that range; nothing in the driver does.
    let s = strengths(Vec3::new(0.45, -0.40, 0.28));
    let (lo, hi) = s
        .iter()
        .fold((f32::MAX, 0.0f32), |(l, h), &x| (l.min(x), h.max(x)));
    assert!(lo < 0.40 && hi > 1.05, "{lo}..{hi} G");
}

#[test]
fn an_overflow_is_dropped_and_counted() {
    let t = format!(
        "{}> R 0x17 -> 0x00
> R 0x3B -> 0x01 0 0 0 0 0 0 0 0x08
             > R 0x17 -> 0x00
> R 0x3B -> 0x00 0 0 0 0 0 0 0 0
",
        boot()
    );
    let mut d = driver(&t);
    d.init().unwrap();
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    assert_eq!(d.overflows(), 1);
    // No new data is not an overflow.
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    assert_eq!(d.overflows(), 1);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_copy_without_new_data_or_with_an_overflow_is_not_a_sample() {
    let t = format!(
        "{}> R 0x17 -> 0x00\n> R 0x3B -> 0x00 0x10 0 0 0 0 0 0 0\n\
             > R 0x17 -> 0x00\n> R 0x3B -> 0x01 0 0 0 0 0 0 0 0x08\n",
        boot()
    );
    let mut d = driver(&t);
    d.init().unwrap();
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_compass_that_stopped_answering_is_an_error_not_a_frozen_copy() {
    let t = format!("{}> R 0x17 -> 0x01\n", boot());
    let mut d = driver(&t);
    d.init().unwrap();
    assert_eq!(
        d.read(Timestamp::ZERO),
        Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
            NoAcknowledgeSource::Address
        )))
    );
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn no_sample_before_the_start_has_finished() {
    let mut d = driver("");
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn an_icm20649_is_not_taken_for_an_icm20948() {
    let mut d = driver("> W 0x7F 0x00\n> W 0x06 0x80\n> D 100000000\n> R 0x00 -> 0xE1\n");
    assert_eq!(
        d.init(),
        Err(DriverError::WhoAmI {
            expected: 0xEA,
            got: 0xE1
        })
    );
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_master_that_never_copied_anything_is_idle_and_keeps_its_registers() {
    // USER_CTRL read back 0x10: the master is off.
    let t = format!(
        "{}> R 0x3B -> 0x00\n",
        TO_ID.replace(
            "> R 0x03 -> 0x30         # USER_CTRL\n",
            "> R 0x03 -> 0x10\n"
        )
    );
    let mut d = driver(&t);
    assert_eq!(d.init(), Err(DriverError::I2c(I2cErrorKind::Other)));
    assert_eq!(d.regs(), [0x10, 0x01, 0x00]);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn an_absent_compass_on_the_internal_bus_is_a_missing_acknowledge() {
    let t = TO_ID.replace("> R 0x17 -> 0x00", "> R 0x17 -> 0x01");
    let mut d = driver(&t);
    assert_eq!(
        d.init(),
        Err(DriverError::I2c(I2cErrorKind::NoAcknowledge(
            NoAcknowledgeSource::Address
        )))
    );
    assert_eq!(d.regs(), [0x30, 0x01, 0x01]);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_wrong_compass_id_is_refused() {
    let t = format!("{TO_ID}> R 0x3B -> 0x48\n");
    let mut d = driver(&t);
    assert_eq!(
        d.init(),
        Err(DriverError::WhoAmI {
            expected: 0x09,
            got: 0x48
        })
    );
    assert!(!d.is_ready());
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_mode_not_kept_is_refused_and_the_chip_left_in_bank_0() {
    let t = boot();
    let end = t.find("> R 0x3B -> 0x08").unwrap();
    let t = format!("{}> R 0x3B -> 0x01\n", &t[..end]);
    let mut d = driver(&t);
    assert_eq!(
        d.init(),
        Err(DriverError::ConfigNotKept {
            reg: 0x31,
            got: 0x01
        })
    );
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn after_an_error_the_next_step_starts_from_the_reset() {
    let t = "> W 0x7F 0x00\n> W 0x06 0x80\n> R 0x00 -> 0x00\n> W 0x7F 0x00\n> W 0x06 0x80\n";
    let mut d = driver(t);
    assert_eq!(d.init_step(), Ok(Some(100)));
    assert!(d.init_step().is_err());
    assert_eq!(d.init_step(), Ok(Some(100)));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn a_bus_error_is_reported_not_hidden() {
    let mut d = driver("> W 0x7F 0x00\n");
    assert_eq!(d.init(), Err(DriverError::Spi(ErrorKind::Other)));
}
