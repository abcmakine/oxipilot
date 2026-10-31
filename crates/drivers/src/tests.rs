// SPDX-License-Identifier: GPL-3.0-or-later
//! Manifest → enum → sürücü → iz zincirinin testleri.

use core_types::{SensorId, Timestamp, Vec3};

use crate::generator::{generate, selected_tier};
use crate::imu::mock;
use crate::trace::{Deviation, NoI2c, TraceSpi};
use crate::{BusHandle, DriverError, Imu, ImuDevice};

const INIT: &str = include_str!("../tests/traces/mock_imu_init.trace");
const READ: &str = include_str!("../tests/traces/mock_imu_read.trace");

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).max_abs() < 1e-5
}

#[test]
fn mock_imu_acilis_izine_uyar() {
    let mut d = mock::Driver::new(TraceSpi::new(INIT, mock::READ), SensorId(0));
    assert_eq!(d.init(), Ok(()));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn ornek_birimlere_cevrilir() {
    let mut d = mock::Driver::new(TraceSpi::new(READ, mock::READ), SensorId(2));
    d.init().unwrap();
    let s = d.read(Timestamp::from_micros(1234)).unwrap();
    assert_eq!(s.t, Timestamp::from_micros(1234));
    assert_eq!(s.id, SensorId(2));
    assert!(near(s.gyro_rps, Vec3::new(0.1, -0.1, 0.0)));
    assert!(near(s.accel_mps2, Vec3::new(0.0, 0.0, -9.81)));
    assert!((s.temp_c - 25.0).abs() < 1e-4);
    assert!(s.is_plausible());
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn izden_sapma_testi_kirar() {
    // İz CTRL'e 0x03 bekliyor, sürücü 0x01 yazıyor.
    let iz = "> R 0x0F -> 0x4F\n> W 0x10 0x03\n";
    let mut d = mock::Driver::new(TraceSpi::new(iz, mock::READ), SensorId(0));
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
fn eksik_ve_fazla_islem_yakalanir() {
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
fn hatali_iz_satiri_bildirilir() {
    let mut d = mock::Driver::new(TraceSpi::new("> R 0x0F 0x4F\n", mock::READ), SensorId(0));
    assert!(d.init().is_err());
    assert_eq!(d.release().finish(), Err(Deviation::BadTrace { line: 1 }));
}

#[test]
fn yanlis_kimlik_reddedilir() {
    let mut d = mock::Driver::new(TraceSpi::new("> R 0x0F -> 0x47\n", mock::READ), SensorId(0));
    assert_eq!(
        d.init(),
        Err(DriverError::WhoAmI {
            expected: mock::WHO_AM_I_VALUE,
            got: 0x47
        })
    );
    // Kimlik tutmayınca yapılandırma yazılmaz: iz tam tüketildi.
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn init_olmadan_okuma_bus_a_dokunmaz() {
    let mut d = mock::Driver::new(TraceSpi::new("", mock::READ), SensorId(0));
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    assert_eq!(d.release().finish(), Ok(()));
}

#[test]
fn veri_hazir_degilse_ornek_uretilmez() {
    let iz = "> R 0x0F -> 0x4F\n> W 0x10 0x01\n> R 0x1F -> 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n";
    let mut d = mock::Driver::new(TraceSpi::new(iz, mock::READ), SensorId(0));
    d.init().unwrap();
    assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
}

type Dev<'a> = ImuDevice<TraceSpi<'a>, NoI2c>;

#[test]
fn fabrika_manifest_kimligiyle_enum_kurar() {
    assert!(Dev::IDS.contains(&"mock-imu"));
    let Ok(mut dev) = Dev::create(
        "mock-imu",
        BusHandle::Spi(TraceSpi::new(READ, mock::READ)),
        SensorId(1),
    ) else {
        panic!("mock-imu kurulmalı");
    };
    dev.init().unwrap();
    let s = dev.read(Timestamp::ZERO).unwrap();
    assert_eq!(s.id, SensorId(1));
    assert!(dev.caps().gyro_range_rps > 30.0);
}

#[test]
fn bilinmeyen_kimlik_bus_i_geri_verir() {
    let Err((e, BusHandle::Spi(spi))) = Dev::create(
        "yok-boyle",
        BusHandle::Spi(TraceSpi::new("", 0x80)),
        SensorId(0),
    ) else {
        panic!("bilinmeyen kimlik kurulmamalı");
    };
    assert_eq!(e, DriverError::UnknownDriver);
    assert_eq!(spi.finish(), Ok(()));
}

const ORNEK: &str = r#"
[[imu]]
id = "spi-imu"
module = "imu::a"
bus = "spi"
tier = 0

[[imu]]
id = "genis-imu"
module = "imu::b"
bus = "i2c"
tier = 1
"#;

#[test]
fn tier_filtresi_varyantlari_secer() {
    let t0 = generate(ORNEK, Some(0)).unwrap();
    assert!(t0.contains("SpiImu(crate::imu::a::Driver<S>)"));
    assert!(!t0.contains("GenisImu("));
    // Filtrelenen sürücü yine manifest kimliği olarak bilinir (NotCompiled).
    assert!(t0.contains("\"genis-imu\", ];"));

    let t1 = generate(ORNEK, Some(1)).unwrap();
    assert!(t1.contains("GenisImu(crate::imu::b::Driver<I>)"));
    assert!(t1.contains("Driver::new(b, addr, sensor)"));

    let yok = generate(ORNEK, None).unwrap();
    assert!(!yok.contains("SpiImu("));
}

#[test]
fn tier_ozellikleri_toplanabilir() {
    assert_eq!(selected_tier(false, false), None);
    assert_eq!(selected_tier(true, false), Some(0));
    assert_eq!(selected_tier(true, true), Some(1));
}

#[test]
fn sema_hatalari_reddedilir() {
    let giris = |id: &str, bus: &str, ek: &str| {
        format!("[[imu]]\nid = \"{id}\"\nmodule = \"imu::x\"\nbus = \"{bus}\"\n{ek}\n")
    };
    for (metin, beklenen) in [
        (giris("Buyuk", "spi", "tier = 0"), "id"),
        (giris("cift--tire", "spi", "tier = 0"), "id"),
        (giris("x", "uart", "tier = 0"), "bus"),
        (giris("x", "spi", ""), "tier eksik"),
        (giris("x", "spi", "tier = 2"), "tier 2"),
        (giris("x", "spi", "tier = 0\ntest_only = true"), "test_only"),
        (giris("x", "spi", "tier = 0\nrenk = 1"), "renk"),
        (
            format!(
                "{}{}",
                giris("x", "spi", "tier = 0"),
                giris("x", "i2c", "tier = 1")
            ),
            "iki kez",
        ),
        ("[[imuu]]\nid = \"x\"\n".to_string(), "imuu"),
    ] {
        let e = generate(&metin, Some(1)).expect_err(&metin);
        assert!(e.contains(beklenen), "{metin} -> {e}");
    }
}

#[test]
fn depodaki_manifest_gecerli() {
    let m = include_str!("../manifest.toml");
    assert!(generate(m, Some(1)).is_ok());
}
