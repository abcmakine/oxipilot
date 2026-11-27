// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the manifest -> enum -> driver -> trace chain.

use core_types::{SensorId, Timestamp, Vec3};

use std::collections::BTreeSet;

use crate::generator::generate;
use crate::imu::mock;
use crate::trace::{Deviation, NoI2c, NoSpi, TraceI2c, TraceSpi};
use crate::{
    Baro, BaroDevice, BusHandle, DriverError, Gnss, GnssDevice, Imu, ImuDevice, Rc, RcDevice,
};

const INIT: &str = include_str!("../tests/traces/mock_imu_init.trace");
const READ: &str = include_str!("../tests/traces/mock_imu_read.trace");

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).max_abs() < 1e-5
}

#[test]
fn mock_imu_follows_its_boot_trace() {
    let mut d = mock::Driver::new(TraceSpi::new(INIT, mock::READ), SensorId(0));
    assert_eq!(d.init(), Ok(()));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn sample_is_converted_to_si_units() {
    let mut d = mock::Driver::new(TraceSpi::new(READ, mock::READ), SensorId(2));
    d.init().unwrap();
    let s = d.read(Timestamp::from_micros(1234)).unwrap();
    assert_eq!(s.t, Timestamp::from_micros(1234));
    assert_eq!(s.id, SensorId(2));
    assert!(near(s.gyro_rps, Vec3::new(0.1, -0.1, 0.0)));
    assert!(near(s.accel_mps2, Vec3::new(0.0, 0.0, -9.81)));
    assert!((s.temp_c - 25.0).abs() < 1e-4);
    assert!(s.is_plausible());
    assert!(!s.gyro_clipped);
    assert!(!s.accel_clipped);
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn an_axis_at_full_scale_is_clipped_either_way_and_below_it_is_not() {
    use crate::imu::clipped;
    assert!(clipped([0, i16::MAX, 0]));
    assert!(clipped([i16::MIN, 0, 0]));
    assert!(clipped([0, 0, -32_734]));
    // 99.8 % of full scale is a measurement (1996 deg/s on a 2000 deg/s part).
    assert!(!clipped([32_700, -32_700, 32_733]));
    assert!(!clipped([0, 0, 0]));
}

#[test]
fn an_accelerometer_word_at_full_scale_flags_the_sample_and_the_gyro_stays_unflagged() {
    // A hard touchdown: az at -32768, the gyro (0.1, -0.1, 0) as in the
    // read trace.
    let trace = "> R 0x0F -> 0x4F\n> W 0x10 0x01\n\
                 > R 0x1F -> 0x01 0x09 0xC4 0x00 0x64 0xFF 0x9C 0x00 0x00 0x00 0x00 0x00 0x00 0x80 0x00\n";
    let mut d = mock::Driver::new(TraceSpi::new(trace, mock::READ), SensorId(0));
    d.init().unwrap();
    let s = d.read(Timestamp::from_micros(1)).unwrap();
    assert!(s.accel_clipped);
    assert!(!s.gyro_clipped);
    assert!(s.is_plausible(), "a clipped sample is still a healthy one");
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn deviating_from_the_trace_fails_the_test() {
    // The trace expects 0x03 in CTRL, the driver writes 0x01.
    let trace = "> R 0x0F -> 0x4F\n> W 0x10 0x03\n";
    let mut d = mock::Driver::new(TraceSpi::new(trace, mock::READ), SensorId(0));
    assert!(matches!(d.init(), Err(DriverError::Spi(_))));
    assert_eq!(
        d.release().finish(),
        Err(Deviation::Unexpected {
            line: 2,
            got: Some(mock::CTRL)
        })
    );
}

#[test]
fn missing_and_extra_transactions_are_caught() {
    let mut d = mock::Driver::new(TraceSpi::new(READ, mock::READ), SensorId(0));
    d.init().unwrap();
    assert_eq!(d.release().finish(), Err(Deviation::Missing { line: 6 }));

    let mut d = mock::Driver::new(TraceSpi::new("> R 0x0F -> 0x4F\n", mock::READ), SensorId(0));
    assert!(d.init().is_err());
    assert_eq!(
        d.release().finish(),
        Err(Deviation::Extra {
            got: Some(mock::CTRL)
        })
    );
}

#[test]
fn malformed_trace_line_is_reported() {
    let mut d = mock::Driver::new(TraceSpi::new("> R 0x0F 0x4F\n", mock::READ), SensorId(0));
    assert!(d.init().is_err());
    assert_eq!(d.release().finish(), Err(Deviation::BadTrace { line: 1 }));
}

#[test]
fn wrong_identity_is_rejected() {
    let mut d = mock::Driver::new(TraceSpi::new("> R 0x0F -> 0x47\n", mock::READ), SensorId(0));
    assert_eq!(
        d.init(),
        Err(DriverError::WhoAmI {
            expected: mock::WHO_AM_I_VALUE,
            got: 0x47
        })
    );
    // No configuration is written after a wrong id: the trace is consumed.
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn read_without_init_does_not_touch_the_bus() {
    let mut d = mock::Driver::new(TraceSpi::new("", mock::READ), SensorId(0));
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn no_sample_when_data_is_not_ready() {
    let trace = "> R 0x0F -> 0x4F\n> W 0x10 0x01\n> R 0x1F -> 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n";
    let mut d = mock::Driver::new(TraceSpi::new(trace, mock::READ), SensorId(0));
    d.init().unwrap();
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
}

#[test]
fn i2c_trace_checks_the_device_address() {
    use oxi_hal::i2c::I2c as _;
    let mut bus = TraceI2c::new("> W 0x10 0x01\n", 0x76);
    assert!(bus.write(0x77, &[0x10, 0x01]).is_err());
    assert_eq!(
        bus.finish(),
        Err(Deviation::Unexpected {
            line: 1,
            got: Some(0x10)
        })
    );
}

type Imus<'a> = ImuDevice<TraceSpi<'a>, NoI2c>;
type Baros<'a> = BaroDevice<NoSpi, TraceI2c<'a>>;

#[test]
fn factory_builds_the_enum_from_a_manifest_id() {
    assert!(Imus::IDS.contains(&"mock-imu"));
    let Ok(mut dev) = Imus::create(
        "mock-imu",
        BusHandle::Spi(TraceSpi::new(READ, mock::READ)),
        SensorId(1),
    ) else {
        panic!("mock-imu must be created");
    };
    dev.init().unwrap();
    let s = dev.read(Timestamp::ZERO).unwrap();
    assert_eq!(s.id, SensorId(1));
    assert!(dev.caps().gyro_range_rps > 30.0);
}

#[test]
fn unknown_id_hands_the_bus_back() {
    let Err((e, BusHandle::Spi(spi))) = Imus::create(
        "no-such-imu",
        BusHandle::Spi(TraceSpi::new("", 0x80)),
        SensorId(0),
    ) else {
        panic!("an unknown id must not be created");
    };
    assert_eq!(e, DriverError::UnknownDriver);
    assert_eq!(spi.finish(), Ok(()));
}

#[test]
fn crazyflie_sensors_are_created_from_the_board_ids() {
    // ADR-0024: the BMI088 is an I2C IMU named by its accelerometer
    // address, the BMP388 an I2C barometer.
    let Ok(mut imu) = ImuDevice::<NoSpi, TraceI2c<'_>>::create(
        "bmi088",
        BusHandle::I2c(TraceI2c::new("> R 0x00 -> 0x00\n", 0x18), 0x18),
        SensorId(0),
    ) else {
        panic!("bmi088 must be created on I2C");
    };
    assert!(matches!(
        imu.init(),
        Err(DriverError::WhoAmI {
            expected: 0x1E,
            got: 0x00
        })
    ));
    let Ok(mut baro) = Baros::create(
        "bmp388",
        BusHandle::I2c(TraceI2c::new("> R 0x00 -> 0x58\n", 0x77), 0x77),
        SensorId(0),
    ) else {
        panic!("bmp388 must be created");
    };
    assert!(matches!(
        baro.init(),
        Err(DriverError::WhoAmI { got: 0x58, .. })
    ));
}

#[test]
fn i2c_driver_on_an_spi_handle_is_a_bus_mismatch() {
    let Err((e, _)) = BaroDevice::<TraceSpi<'_>, NoI2c>::create(
        "dps310",
        BusHandle::Spi(TraceSpi::new("", 0x80)),
        SensorId(0),
    ) else {
        panic!("dps310 is an I2C driver");
    };
    assert_eq!(e, DriverError::BusMismatch);
}

#[test]
fn every_family_dispatches_through_its_enum() {
    let Ok(mut baro) = Baros::create(
        "bmp280",
        BusHandle::I2c(TraceI2c::new("> R 0xD0 -> 0x60\n", 0x76), 0x76),
        SensorId(0),
    ) else {
        panic!("bmp280 must be created");
    };
    assert!(matches!(
        baro.init(),
        Err(DriverError::WhoAmI { got: 0x60, .. })
    ));

    let mut gnss = GnssDevice::create("ubx", SensorId(0)).unwrap();
    let mut buf = [0u8; 128];
    assert!(gnss.configure(&mut buf) > 0);
    assert_eq!(gnss.push(0xB5, Timestamp::ZERO), None);

    let mut rc = RcDevice::create("crsf", SensorId(0)).unwrap();
    rc.idle();
    assert_eq!(rc.push(0xC8, Timestamp::ZERO), None);
    assert!(matches!(
        RcDevice::create("ppm", SensorId(0)),
        Err(DriverError::UnknownDriver)
    ));
}

const SAMPLE: &str = r#"
[[imu]]
id = "spi-imu"
module = "imu::a"
bus = "spi"

[[imu]]
id = "wide-imu"
module = "imu::b"
bus = "i2c"

[[rc]]
id = "proto"
module = "rc::p"
bus = "uart"
"#;

fn ids(list: &[&str]) -> BTreeSet<String> {
    list.iter().map(|s| (*s).to_string()).collect()
}

#[test]
fn the_board_selection_picks_the_sensor_variants() {
    let one = generate(SAMPLE, Some(&ids(&["spi-imu", "w25q"]))).unwrap();
    assert!(one.code.contains("SpiImu(crate::imu::a::Driver<S>)"));
    assert!(!one.code.contains("WideImu("));
    // A filtered driver is still a known manifest id (NotCompiled).
    assert!(one.code.contains("\"wide-imu\", ];"));
    // Protocols are always compiled: a port's role changes by parameter.
    assert!(one.code.contains("Proto(crate::rc::p::Driver),"));
    assert!(
        one.code
            .contains("\"proto\" => Ok(Self::Proto(crate::rc::p::Driver::new(sensor)))")
    );
    assert_eq!(one.compiled, ["spi-imu", "proto"]);
    assert_eq!(one.all, ["spi-imu", "wide-imu", "proto"]);

    // A host build (no board) compiles every driver.
    let all = generate(SAMPLE, None).unwrap();
    assert!(all.code.contains("WideImu(crate::imu::b::Driver<I>)"));
    assert!(all.code.contains("Driver::new(b, addr, sensor)"));
    assert!(all.code.contains("Self::WideImu(_) => \"wide-imu\","));

    // A board with no IMU of these: the enum keeps only its never variant.
    let none = generate(SAMPLE, Some(&BTreeSet::new())).unwrap();
    assert!(!none.code.contains("SpiImu("));
}

#[test]
fn an_i2c_chip_with_an_spi_module_gets_its_spi_variant_with_the_chip() {
    let m = r#"
[[baro]]
id = "two-bus"
module = "baro::a"
bus = "i2c"
spi_module = "baro::a_spi"
"#;
    let off = generate(m, Some(&BTreeSet::new())).unwrap().code;
    assert!(!off.contains("TwoBus"), "{off}");
    let on = generate(m, Some(&ids(&["two-bus"]))).unwrap().code;
    assert!(on.contains("TwoBus(crate::baro::a::Driver<I>)"));
    assert!(on.contains("TwoBusSpi(crate::baro::a_spi::Driver<S>)"));
    assert!(on.contains(
        "(\"two-bus\", BusHandle::Spi(b)) => Ok(Self::TwoBusSpi(crate::baro::a_spi::Driver::new(b, sensor)))"
    ));
    assert!(on.contains("Self::TwoBusSpi(d) => d.init(),"));
    // A barometer hands its bus back (the probe), on the bus it came on.
    assert!(on.contains("Self::TwoBus(d) => BusHandle::I2c(d.release(), addr),"));
    assert!(on.contains("Self::TwoBusSpi(d) => BusHandle::Spi(d.release()),"));
    // One id, compiled or not.
    assert_eq!(on.matches("\"two-bus\", ];").count(), 1);
}

#[test]
fn schema_errors_are_rejected() {
    let entry = |table: &str, id: &str, bus: &str, extra: &str| {
        format!("[[{table}]]\nid = \"{id}\"\nmodule = \"x::y\"\nbus = \"{bus}\"\n{extra}\n")
    };
    for (text, expected) in [
        (entry("imu", "Upper", "spi", ""), "id"),
        (entry("imu", "double--dash", "spi", ""), "id"),
        (entry("imu", "x", "uart", ""), "bus"),
        (entry("rc", "x", "spi", ""), "bus"),
        // The tiers are gone (ADR-0047 DM2): the board file selects.
        (entry("imu", "x", "spi", "tier = 0"), "tier"),
        (
            entry("imu", "x", "i2c", "spi_module = \"a::b\"\ntest_only = true"),
            "spi_module",
        ),
        (entry("imu", "x", "spi", "color = 1"), "color"),
        (
            format!(
                "{}{}",
                entry("imu", "x", "spi", ""),
                entry("baro", "x", "i2c", "")
            ),
            "defined twice",
        ),
        ("[[imuu]]\nid = \"x\"\n".to_string(), "imuu"),
    ] {
        let e = generate(&text, None).err().expect(&text);
        assert!(e.contains(expected), "{text} -> {e}");
    }
}

#[test]
fn a_chip_entry_generates_what_its_family_entry_generated() {
    let old = r#"
[[imu]]
id = "a"
module = "imu::a"
bus = "spi"
[[baro]]
id = "b"
module = "baro::b"
bus = "i2c"
spi_module = "baro::b_spi"
[[mag]]
id = "c"
module = "mag::c"
bus = "i2c"
"#;
    let new = r#"
[[chip]]
id = "a"
module = "imu::a"
buses = ["spi"]
measures = ["accel", "gyro"]
[[chip]]
id = "b"
module = "baro::b"
buses = ["i2c", "spi"]
measures = ["baro", "temp"]
spi_module = "baro::b_spi"
[[chip]]
id = "c"
module = "mag::c"
buses = ["i2c"]
measures = ["mag"]
[set.s]
chips = ["c", "b"]
"#;
    for sel in [None, Some(BTreeSet::new()), Some(ids(&["a", "c"]))] {
        assert_eq!(
            generate(old, sel.as_ref()).unwrap().code,
            generate(new, sel.as_ref()).unwrap().code
        );
    }
}

#[test]
fn chip_and_set_errors_are_rejected() {
    let chip = |extra: &str| format!("[[chip]]\nid = \"x\"\nmodule = \"x::y\"\n{extra}\n");
    let mag =
        "[[chip]]\nid = \"m\"\nmodule = \"mag::m\"\nbuses = [\"i2c\"]\nmeasures = [\"mag\"]\n";
    for (text, expected) in [
        (
            chip("buses = [\"spi\"]\nmeasures = [\"gyro\"]"),
            "no single driver family",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"accel\", \"mag\"]"),
            "no single driver family",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"baro\", \"mag\"]"),
            "no single driver family",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"wind\"]"),
            "unknown measurement",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"mag\", \"mag\"]"),
            "twice",
        ),
        (
            chip("buses = [\"uart\"]\nmeasures = [\"mag\"]"),
            "bus must be",
        ),
        (
            chip("buses = [\"i2c\", \"spi\"]\nmeasures = [\"mag\"]"),
            "spi_module",
        ),
        (
            chip("buses = [\"i2c\"]\nmeasures = [\"mag\"]\nspi_module = \"a::b\""),
            "spi_module",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]\ndies = { a = [\"accel\"] }"),
            "one die",
        ),
        (
            chip(
                "buses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]\ndies = { a = [\"accel\"], g = [\"gyro\", \"mag\"] }",
            ),
            "lack",
        ),
        (
            chip("buses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]\nhosts = [\"nope\"]"),
            "hosts",
        ),
        (format!("{mag}spi_via = \"m\"\n"), "spi_via"),
        (format!("{mag}[set.Bad]\nchips = [\"m\"]\n"), "set name"),
        (format!("{mag}[set.s]\nchips = []\n"), "no chips"),
        (format!("{mag}[set.s]\nchips = [\"m\", \"m\"]\n"), "twice"),
        (
            format!("{mag}[set.s]\nchips = [\"q\"]\n"),
            "not a compass or barometer",
        ),
        (
            format!(
                "{mag}{}[set.s]\nchips = [\"x\"]\n",
                chip("buses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]")
            ),
            "not a compass or barometer",
        ),
    ] {
        let e = generate(&text, None).err().expect(&text);
        assert!(e.contains(expected), "{text} -> {e}");
    }
    // A two-die chip with every measurement on one die is accepted.
    let ok = chip(
        "buses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]\ndies = { accel = [\"accel\"], gyro = [\"gyro\"] }",
    );
    assert!(generate(&ok, None).is_ok());
}

#[test]
fn repository_manifest_is_valid() {
    let m = include_str!("../manifest.toml");
    assert!(generate(m, None).is_ok());
}
