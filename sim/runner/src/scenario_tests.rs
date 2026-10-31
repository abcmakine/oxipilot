// SPDX-License-Identifier: GPL-3.0-or-later
//! Senaryo ayrıştırma, denetim ve değerlendirme testleri.

use std::cell::RefCell;
use std::rc::Rc;

use super::*;

const BASLIK: &str = r#"
[scenario]
name = "deneme"
vehicle = "quad_x_2kg"
duration_s = 2.0
initial_alt_m = 10.0
"#;

fn senaryo(govde: &str) -> Result<Scenario, String> {
    parse(&format!("{BASLIK}{govde}"))
}

fn kos(govde: &str) -> Report {
    run(&senaryo(govde).expect("geçerli senaryo"), None).expect("koşu")
}

#[test]
fn bilinmeyen_alan_yazim_hatasi_olarak_reddedilir() {
    let e = senaryo("[[assert]]\ncheck = \"max_alt_m\"\nmaxx = 3.0\n").unwrap_err();
    assert!(e.contains("maxx"), "{e}");
}

#[test]
fn bilinmeyen_hedef_sensor_reddedilir() {
    let e = senaryo(
        "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"imu1\"\nmode = \"off\"\n",
    )
    .unwrap_err();
    assert!(e.contains("imu1"), "{e}");
}

#[test]
fn tutarsiz_olaylar_reddedilir() {
    for (govde, beklenen) in [
        ("mode = \"dropout\"", "prob zorunlu"),
        ("mode = \"off\"\nprob = 0.5", "yalnızca dropout"),
        ("mode = \"dropout\"\nprob = 1.5", "[0, 1]"),
        ("", "mode zorunlu"),
    ] {
        let e = senaryo(&format!(
            "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"imu0\"\n{govde}\n"
        ))
        .unwrap_err();
        assert!(e.contains(beklenen), "{govde:?}: {e}");
    }
    let e = senaryo(
        "[[events]]\nt_s = 1.0\nkind = \"sensor_fault\"\ntarget = \"gnss0\"\nmode = \"corrupt\"\n",
    )
    .unwrap_err();
    assert!(e.contains("yalnızca imu0"), "{e}");
    let e = senaryo("[[events]]\nt_s = 5.0\nkind = \"sensor_restore\"\ntarget = \"imu0\"\n")
        .unwrap_err();
    assert!(e.contains("t_s"), "{e}");
}

#[test]
fn ilgisiz_veya_eksik_dogrulama_alanlari_reddedilir() {
    for (govde, beklenen) in [
        ("check = \"max_alt_m\"", "min veya max zorunlu"),
        (
            "check = \"max_alt_m\"\nmax = 1.0\nsensor = \"imu0\"",
            "sensor kullanılmaz",
        ),
        ("check = \"samples\"\nmin = 1", "sensor zorunlu"),
        ("check = \"mode\"", "equals zorunlu"),
        ("check = \"no_touchdown\"\nmax = 1.0", "min/max kullanılmaz"),
        ("check = \"events\"\nmin = 3\nmax = 1", "min > max"),
        (
            "check = \"events\"\nmax = 1\nfrom_s = 2.0\nto_s = 1.0",
            "from_s > to_s",
        ),
    ] {
        let e = senaryo(&format!("[[assert]]\n{govde}\n")).unwrap_err();
        assert!(e.contains(beklenen), "{govde:?}: {e}");
    }
}

#[test]
fn saglanmayan_dogrulama_kaldi_olarak_raporlanir() {
    let r = kos("[[assert]]\ncheck = \"touchdown_time_s\"\nmax = 1.0\n");
    assert!(!r.passed());
    assert!(r.to_string().contains("[KALDI] touchdown_time_s"), "{r}");
}

#[test]
fn yere_inis_olmazsa_inis_dogrulamasi_gecmez() {
    let r = kos("[[assert]]\ncheck = \"touchdown_speed_mps\"\nmax = 100.0\nto_s = 1.0\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "ölçüm yok");
}

#[test]
fn bos_pencere_gecmez() {
    let r = kos("[[assert]]\ncheck = \"events\"\nmax = 0\nfrom_s = 5.0\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "pencerede hiç adım yok");
}

#[test]
fn pencere_disindaki_mod_dogrulamasi_son_adima_bakar() {
    let r = kos("[[assert]]\ncheck = \"mode\"\nequals = \"AltHold\"\n");
    assert!(!r.passed());
    assert_eq!(r.results[0].measured, "Disarmed");
}

#[test]
fn olaylar_dosya_sirasindan_bagimsiz_zamaninda_uygulanir() {
    // Geri açma dosyada önce yazılmış; yine de kapatmadan sonra uygulanmalı.
    let r = kos(r#"
[[events]]
t_s = 1.5
kind = "sensor_restore"
target = "baro0"

[[events]]
t_s = 0.5
kind = "sensor_fault"
target = "baro0"
mode = "off"

[[assert]]
check = "samples"
sensor = "baro0"
from_s = 0.5
to_s = 1.4995
max = 0

[[assert]]
check = "samples"
sensor = "baro0"
from_s = 1.5
min = 25
max = 25
"#);
    assert!(r.passed(), "{r}");
    assert_eq!(r.events_applied, 2);
}

#[test]
fn ayni_senaryo_ayni_sonucu_verir() {
    let g = "[[events]]\nt_s = 0.2\nkind = \"sensor_fault\"\ntarget = \"imu0\"\nmode = \"dropout\"\nprob = 0.3\n";
    let a = kos(g);
    let b = kos(g);
    assert_eq!(a.summary, b.summary);
}

#[test]
fn ruzgar_ve_arac_yapilandirmaya_gecer() {
    let sc = parse(
        "[scenario]\nname = \"r\"\nvehicle = \"quad_x_2kg\"\nduration_s = 1.0\nwind_ned_mps = [3.0, -1.0, 0.5]\nrate_hz = 500.0\n",
    )
    .unwrap();
    let c = sc.scenario.sim_config();
    assert_eq!(c.env.wind_ned_mps, V3::new(3.0, -1.0, 0.5));
    assert!((c.rate_hz - 500.0).abs() < f32::EPSILON);
    assert_eq!(sc.scenario.seed, 1);
}

/// Koşu bittikten sonra içeriği okunabilen log hedefi.
#[derive(Clone, Default)]
struct Paylasimli(Rc<RefCell<Vec<u8>>>);

impl Write for Paylasimli {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[test]
fn senaryo_kosusu_girdi_tam_log_yazar() {
    let w = Paylasimli::default();
    let sc = senaryo("").unwrap();
    run(&sc, Some(Box::new(w.clone()))).unwrap();
    let b = w.0.borrow();
    // Başlık + 2000 adım × (adım + Outputs) çerçevesi.
    assert_eq!(&b[..2], &[0xA5, 0x4C]);
    assert!(b.len() > 2000 * 100, "log {} B", b.len());
}

#[test]
fn depodaki_tum_senaryolar_gecerli() {
    let kok = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    let dosyalar = collect(&kok).unwrap();
    assert!(dosyalar.len() >= 3, "{dosyalar:?}");
    for f in dosyalar {
        load(&f).unwrap_or_else(|e| panic!("{}: {e}", f.display()));
    }
}
