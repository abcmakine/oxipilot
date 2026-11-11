// SPDX-License-Identifier: Apache-2.0
//! Kasıtlı hatalı kart dosyaları: her biri doğru seviyede, okunur mesajla ve
//! anlamlı çıkış koduyla reddedilmeli.

use std::path::{Path, PathBuf};
use std::process::Command;

fn kok() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// `boardlint --mcu-dir <dizin> <dosya>`: (çıkış kodu, stdout+stderr).
fn kos(mcu_dir: &Path, dosyalar: &[PathBuf]) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_boardlint"))
        .arg("--mcu-dir")
        .arg(mcu_dir)
        .arg("--drivers")
        .arg(kok().join("crates/drivers/manifest.toml"))
        .args(dosyalar)
        .output()
        .expect("boardlint çalıştırılamadı");
    let metin =
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    (out.status.code().unwrap_or(-1), metin)
}

fn hatali(ad: &str, mcu_dir: PathBuf, beklenen: &[&str]) {
    let dosya = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/kartlar/{ad}.toml"));
    let (kod, metin) = kos(&mcu_dir, &[dosya]);
    assert_eq!(kod, 1, "{ad}: kart reddedilmeli\n{metin}");
    for b in beklenen {
        assert!(metin.contains(b), "{ad}: mesajda '{b}' yok\n{metin}");
    }
}

fn gercek_mcu() -> PathBuf {
    kok().join("mcu")
}

#[test]
fn depodaki_tum_kartlar_gecer() {
    let mut kartlar: Vec<PathBuf> = std::fs::read_dir(kok().join("boards"))
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "toml"))
        .collect();
    kartlar.sort();
    assert!(!kartlar.is_empty(), "boards/ boş");
    let (kod, metin) = kos(&gercek_mcu(), &kartlar);
    assert_eq!(kod, 0, "{metin}");
}

#[test]
fn ayni_pin_iki_yerde_kullanilamaz() {
    hatali(
        "pin_iki_yerde",
        gercek_mcu(),
        &[
            "hata[kaynak]",
            "PA9 iki yerde",
            "uart.usart1.tx",
            "sensor.baro0.int",
        ],
    );
}

#[test]
fn pinde_olmayan_alternate_function_reddedilir() {
    hatali(
        "af_yok",
        gercek_mcu(),
        &["bus.spi1.sck = PB8", "spi1_sck", "i2c1_scl"],
    );
}

#[test]
fn timer_kanalina_dusmeyen_motor_pini_reddedilir() {
    hatali(
        "motor_timer_yok",
        gercek_mcu(),
        &["out.motor[1] = PA4", "timer kanalına düşmüyor"],
    );
}

#[test]
fn tanimsiz_bus_a_bagli_sensor_reddedilir() {
    hatali(
        "bus_yok",
        gercek_mcu(),
        &["hata[şema]", "sensor.imu0.bus", "[bus.spi2]"],
    );
}

#[test]
fn gecersiz_pin_adi_reddedilir() {
    hatali(
        "gecersiz_pin",
        gercek_mcu(),
        &["\"PA16\"", "geçersiz pin adı"],
    );
}

#[test]
fn mcu_tablosunda_olmayan_pin_reddedilir() {
    hatali("tabloda_yok", gercek_mcu(), &["\"PB0\"", "tablosunda yok"]);
}

#[test]
fn bilinmeyen_alan_sessizce_yutulmaz() {
    hatali("bilinmeyen_alan", gercek_mcu(), &["hata[şema]", "protokol"]);
}

#[test]
fn ayni_i2c_adresinde_iki_sensor_reddedilir() {
    hatali(
        "i2c_adres",
        gercek_mcu(),
        &["0x76", "sensor.baro0", "sensor.baro1"],
    );
}

#[test]
fn spi_sensoru_cs_ister_ve_bilinmeyen_tip_reddedilir() {
    hatali(
        "spi_cs_eksik",
        gercek_mcu(),
        &["cs pini ister", "\"mpu9999\"", "unknown imu driver"],
    );
}

#[test]
fn ayni_dma_akisina_muhtac_iki_cikis_reddedilir() {
    let mcu = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mcu");
    hatali(
        "dma_cakisma",
        mcu,
        &[
            "out.motor[1] PA1",
            "çakışmasız",
            "dma1.s0",
            "tutan: out.motor[0] PA0",
        ],
    );
}

#[test]
fn olmayan_mcu_tablosu_kullanim_hatasidir() {
    let dosya = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/kartlar/mcu_yok.toml");
    let (kod, metin) = kos(&gercek_mcu(), &[dosya]);
    assert_eq!(kod, 2, "{metin}");
    assert!(metin.contains("stm32f999"), "{metin}");
}

#[test]
fn dosya_verilmezse_kullanim_hatasidir() {
    let (kod, _) = kos(&gercek_mcu(), &[]);
    assert_eq!(kod, 2);
}

#[test]
fn driver_must_match_family_bus_and_be_board_usable() {
    hatali(
        "wrong_driver",
        gercek_mcu(),
        &[
            "sensor.baro0.type = \"icm42688p\": unknown baro driver",
            "sensor.imu1.type = \"mock-imu\": test-only driver",
            "sensor.baro1.type = \"dps310\": driver expects a i2c bus, sensor is on spi",
            "no driver family `lidar`",
            "uart.usart2.default = \"ppm\": unknown UART function",
        ],
    );
}
