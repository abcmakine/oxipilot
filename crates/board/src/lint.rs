// SPDX-License-Identifier: Apache-2.0
//! Kart tanımı lint'i: ADR-0008'in ilk iki seviyesi.
//!
//! 1. **Şema:** alanlar, pin adları, MCU tablosunda pinin varlığı, referans
//!    verilen bus, bus türüne uyan alanlar, sensör tipi.
//! 2. **Kaynak çakışması:** aynı pin iki yerde, seçilen alternate function o
//!    pinde var mı, motor çıkışları timer kanalına düşüyor mu, DMA akışlarına
//!    çakışmasız bir atama var mı.
//!
//! Timer kanalı ve DMA akışı seçimi küçük bir kısıt aramasıdır: her istek
//! (SPI rx/tx, DShot çıkışı) seçeneklerinden birini alır, seçilen kaynaklar
//! ayrık olmalıdır. Arama sırası deterministiktir (dosya ve tablo sırası); aynı
//! kart ve tablo her zaman aynı atamayı üretir, böylece firmware açılışta aynı
//! algoritmayla aynı sonuca varabilir.

use std::collections::BTreeMap;
use std::fmt;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::Pin;
use crate::board::BoardDef;
use crate::drivers::{DriverCatalog, family_of};
use crate::mcu::McuDef;

/// Bulgunun ağırlığı.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// Kart reddedilir.
    Error,
    /// Kart geçer, ama bir insan bakmalı.
    Warning,
}

/// ADR-0008 doğrulama seviyesi.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Seviye 1: şema.
    Schema,
    /// Seviye 2: kaynak çakışması.
    Resource,
}

/// Tek bulgu.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    /// Ağırlık.
    pub severity: Severity,
    /// Seviye.
    pub level: Level,
    /// Okunur açıklama: yer + sorun + (varsa) seçenekler.
    pub message: String,
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self.severity {
            Severity::Error => "hata",
            Severity::Warning => "uyarı",
        };
        let l = match self.level {
            Level::Schema => "şema",
            Level::Resource => "kaynak",
        };
        write!(f, "{s}[{l}]: {}", self.message)
    }
}

/// Lint sonucu.
#[derive(Debug, Default)]
pub struct Report {
    /// Bulgular, bulunma sırasıyla.
    pub diagnostics: Vec<Diagnostic>,
    /// Başarılı kaynak ataması: `(istek, seçilen kaynak)`. Hata varsa boş
    /// olabilir.
    pub assignment: Vec<(String, String)>,
}

impl Report {
    /// Kart reddedildi mi.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    fn push(&mut self, severity: Severity, level: Level, message: String) {
        self.diagnostics.push(Diagnostic {
            severity,
            level,
            message,
        });
    }
    fn schema(&mut self, m: String) {
        self.push(Severity::Error, Level::Schema, m);
    }
    fn resource(&mut self, m: String) {
        self.push(Severity::Error, Level::Resource, m);
    }
}

/// Bir pinin kartta kullanıldığı yer.
struct Usage {
    pin: Pin,
    place: String,
    /// İstenen alternate function; `None` = GPIO (cs, int) veya timer
    /// (çıkışlar; kanal aramada seçilir).
    af: Option<String>,
}

/// Aramada seçenek başına tutulan kaynak.
#[derive(Clone, PartialEq, Eq)]
enum Res {
    /// Tek sahibi olabilir (timer kanalı, DMA akışı).
    Exclusive(String),
    /// Paylaşılabilir ama yalnızca aynı değerle (timer → protokol: bir
    /// timer'ın tüm kanalları aynı frekansta koşar).
    Shared(String, String),
}

struct Choice {
    label: String,
    res: Vec<Res>,
}

/// Level 1: every driver id on the board exists in the driver manifest.
fn check_drivers(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
    for (name, s) in &board.sensor {
        check_driver(r, drivers, name, &s.kind, bus_kind(&s.bus));
    }
    for (name, u) in &board.uart {
        if let Some(f) = &u.default {
            let known = drivers.uart_functions();
            if !known.contains(&f.as_str()) {
                r.schema(format!(
                    "uart.{name}.default = \"{f}\": unknown UART function (known: {})",
                    known.join(", ")
                ));
            }
        }
    }
}

/// The log flash must not share the IMU's SPI bus: the IMU is read in the
/// control interrupt, which would preempt a flash transfer in thread mode
/// on the same bus mid-frame. The firmware also refuses it at boot.
fn check_log_flash_bus(board: &BoardDef, r: &mut Report) {
    use crate::drivers::family_of;
    for (fname, f) in board.sensor.iter().filter(|(k, _)| family_of(k) == "flash") {
        for (iname, i) in board.sensor.iter().filter(|(k, _)| family_of(k) == "imu") {
            if f.bus == i.bus {
                r.schema(format!(
                    "sensor.{fname} and sensor.{iname} share bus `{}`: the log flash needs its own SPI bus",
                    f.bus
                ));
            }
        }
    }
}

/// ADR-0014: the board's default function must fit the port it names.
fn check_port_functions(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    use crate::ports::{PortCaps, UartFunction, check};
    for (name, u) in &board.uart {
        let Some(f) = &u.default else { continue };
        let Some(func) = UartFunction::from_name(f) else {
            r.schema(format!(
                "uart.{name}.default = \"{f}\": no port rule for this function (crates/board/src/ports.rs)"
            ));
            continue;
        };
        let caps = PortCaps {
            tx: u.tx.is_some(),
            rx: u.rx.is_some(),
            rx_inverted: u.rx_inverted,
            mcu_invert: mcu.mcu.uart_invert,
        };
        if let Err(why) = check(func, caps) {
            r.schema(format!("uart.{name}.default = \"{f}\": {}", why.text()));
        }
    }
}

/// Sensor `type` must be a board-usable driver of the family named by the
/// sensor key, on the bus kind the driver expects.
fn check_driver(r: &mut Report, drivers: &DriverCatalog, key: &str, id: &str, bus: Option<&str>) {
    let family = family_of(key);
    if !drivers.has_family(family) {
        r.schema(format!(
            "sensor.{key}: no driver family `{family}` in the driver manifest"
        ));
        return;
    }
    match drivers.get(family, id) {
        Some(d) if d.test_only => r.schema(format!(
            "sensor.{key}.type = \"{id}\": test-only driver, not usable on a board"
        )),
        Some(d) => {
            if let Some(b) = bus
                && b != d.bus
            {
                r.schema(format!(
                    "sensor.{key}.type = \"{id}\": driver expects a {} bus, sensor is on {b}",
                    d.bus
                ));
            }
        }
        None => r.schema(format!(
            "sensor.{key}.type = \"{id}\": unknown {family} driver (known: {})",
            drivers.ids(family).join(", ")
        )),
    }
}

struct Request {
    name: String,
    options: Vec<Choice>,
}

/// Checks a board against its MCU table and the driver manifest.
pub fn lint(board: &BoardDef, mcu: &McuDef, drivers: &DriverCatalog) -> Report {
    let mut r = Report::default();

    if board.board.mcu != mcu.mcu.name {
        r.schema(format!(
            "board.mcu = \"{}\", ama tablo \"{}\" için",
            board.board.mcu, mcu.mcu.name
        ));
    }
    let uid = &board.board.uid;
    if uid.is_empty()
        || !uid
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
    {
        r.schema(format!(
            "board.uid = \"{uid}\": yalnızca küçük harf, rakam ve '-' kullanılabilir"
        ));
    }

    let usages = collect_usages(board, mcu, &mut r);
    check_conflicts(&usages, mcu, &mut r);
    check_i2c_addresses(board, &mut r);
    check_drivers(board, drivers, &mut r);
    check_log_flash_bus(board, &mut r);
    check_port_functions(board, mcu, &mut r);
    let requests = build_requests(board, mcu, &mut r);
    if !r.has_errors() {
        solve_and_report(&requests, &mut r);
    }
    warn_unverified(&usages, &requests, board, mcu, &mut r);
    r
}

fn bus_kind(name: &str) -> Option<&'static str> {
    if name.starts_with("spi") {
        Some("spi")
    } else if name.starts_with("i2c") {
        Some("i2c")
    } else {
        None
    }
}

fn collect_usages(board: &BoardDef, mcu: &McuDef, r: &mut Report) -> Vec<Usage> {
    let mut out = Vec::new();
    let mut add = |r: &mut Report, text: &str, place: String, af: Option<String>| {
        let Some(pin) = Pin::parse(text) else {
            r.schema(format!(
                "{place} = \"{text}\": geçersiz pin adı (beklenen: PA0..PK15)"
            ));
            return;
        };
        if !mcu.pin.contains_key(text) {
            r.schema(format!(
                "{place} = \"{text}\": pin {} tablosunda yok (pin yoksa veya tablo eksikse mcu/{}.toml düzeltilmeli)",
                mcu.mcu.name, mcu.mcu.name
            ));
            return;
        }
        out.push(Usage { pin, place, af });
    };

    for (name, bus) in &board.bus {
        let (required, allowed): (&[&str], &[&str]) = match bus_kind(name) {
            Some("spi") => (&["sck", "miso", "mosi"], &["sck", "miso", "mosi"]),
            Some(_) => (&["scl", "sda"], &["scl", "sda"]),
            None => {
                r.schema(format!(
                    "bus.{name}: bilinmeyen bus türü (anahtar spiN veya i2cN olmalı)"
                ));
                continue;
            }
        };
        let present: Vec<&str> = bus.signals().map(|(s, _)| s).collect();
        for s in required {
            if !present.contains(s) {
                r.schema(format!("bus.{name}.{s}: eksik"));
            }
        }
        for (s, pin) in bus.signals() {
            if !allowed.contains(&s) {
                r.schema(format!(
                    "bus.{name}.{s}: bu bus türünde böyle bir sinyal yok"
                ));
                continue;
            }
            add(
                r,
                pin,
                format!("bus.{name}.{s}"),
                Some(format!("{name}_{s}")),
            );
        }
    }

    for (name, u) in &board.uart {
        if !(name.starts_with("usart") || name.starts_with("uart")) {
            r.schema(format!(
                "uart.{name}: anahtar periferik adı olmalı (usartN veya uartN)"
            ));
            continue;
        }
        if u.tx.is_none() && u.rx.is_none() {
            r.schema(format!("uart.{name}: tx veya rx'ten en az biri gerekli"));
        }
        for (s, pin) in [("tx", &u.tx), ("rx", &u.rx)] {
            if let Some(pin) = pin {
                add(
                    r,
                    pin,
                    format!("uart.{name}.{s}"),
                    Some(format!("{name}_{s}")),
                );
            }
        }
    }

    for (name, s) in &board.sensor {
        match board.bus.get(&s.bus).map(|_| bus_kind(&s.bus)) {
            None => r.schema(format!(
                "sensor.{name}.bus = \"{}\": böyle bir [bus.{}] tanımlı değil",
                s.bus, s.bus
            )),
            Some(Some("spi")) => {
                if s.cs.is_none() {
                    r.schema(format!("sensor.{name}: SPI sensörü cs pini ister"));
                }
                if s.addr.is_some() {
                    r.schema(format!("sensor.{name}.addr: SPI sensöründe adres olmaz"));
                }
            }
            Some(Some(_)) => {
                match s.addr {
                    None => r.schema(format!("sensor.{name}: I2C sensörü addr ister")),
                    Some(a) if !(0x08..=0x77).contains(&a) => r.schema(format!(
                        "sensor.{name}.addr = {a:#04x}: 7 bit I2C adresi 0x08..0x77 aralığında olmalı"
                    )),
                    Some(_) => {}
                }
                if s.cs.is_some() {
                    r.schema(format!("sensor.{name}.cs: I2C sensöründe cs olmaz"));
                }
            }
            // Bus'ın kendisi zaten şema hatası verdi.
            Some(None) => {}
        }
        if let Some(cs) = &s.cs {
            add(r, cs, format!("sensor.{name}.cs"), None);
        }
        if let Some(int) = &s.int {
            add(r, int, format!("sensor.{name}.int"), None);
        }
    }

    if let Some(led) = &board.board.led {
        add(r, led, "board.led".to_string(), None);
    }

    for (name, o) in &board.out {
        if o.pins.is_empty() {
            r.schema(format!("out.{name}.pins: boş"));
        }
        for (i, pin) in o.pins.iter().enumerate() {
            add(r, pin, format!("out.{name}[{i}]"), None);
        }
    }
    out
}

fn check_conflicts(usages: &[Usage], mcu: &McuDef, r: &mut Report) {
    let mut seen: BTreeMap<Pin, &str> = BTreeMap::new();
    for u in usages {
        if let Some(first) = seen.get(&u.pin) {
            r.resource(format!(
                "{} iki yerde kullanılıyor: {first} ve {}",
                u.pin, u.place
            ));
        } else {
            seen.insert(u.pin, &u.place);
        }
        let Some(af) = &u.af else { continue };
        let pin_name = u.pin.to_string();
        let caps = &mcu.pin[&pin_name];
        if !caps.af.contains_key(af) {
            let avail: Vec<&str> = caps.af.keys().map(String::as_str).collect();
            r.resource(format!(
                "{} = {pin_name}: bu pinde {af} alternate function'ı yok (pindeki: {})",
                u.place,
                if avail.is_empty() {
                    "yalnızca GPIO".to_string()
                } else {
                    avail.join(", ")
                }
            ));
        }
    }
}

fn check_i2c_addresses(board: &BoardDef, r: &mut Report) {
    let mut seen: BTreeMap<(&str, u16), &str> = BTreeMap::new();
    for (name, s) in &board.sensor {
        let Some(a) = s.addr else { continue };
        if let Some(first) = seen.insert((&s.bus, a), name) {
            r.resource(format!(
                "{} üzerinde {a:#04x} adresi iki sensörde: sensor.{first} ve sensor.{name}",
                s.bus
            ));
        }
    }
}

/// `tim8_ch1` biçimindeki AF adı timer kanalı mı (tümleyen `_ch1n` değil).
fn timer_of(af: &str) -> Option<&str> {
    let (tim, ch) = af.split_once('_')?;
    let ok = tim.len() > 3
        && tim.starts_with("tim")
        && tim[3..].bytes().all(|b| b.is_ascii_digit())
        && ch.len() > 2
        && ch.starts_with("ch")
        && ch[2..].bytes().all(|b| b.is_ascii_digit());
    ok.then_some(tim)
}

fn build_requests(board: &BoardDef, mcu: &McuDef, r: &mut Report) -> Vec<Request> {
    let mut reqs = Vec::new();

    for name in board.bus.keys().filter(|n| bus_kind(n) == Some("spi")) {
        for dir in ["rx", "tx"] {
            let req = format!("{name}_{dir}");
            let Some(d) = mcu.dma.get(&req) else {
                r.resource(format!(
                    "bus.{name}: DMA isteği {req} {} tablosunda yok",
                    mcu.mcu.name
                ));
                continue;
            };
            reqs.push(Request {
                name: req,
                options: d
                    .options
                    .iter()
                    .map(|s| Choice {
                        label: s.to_string(),
                        res: std::vec![Res::Exclusive(stream_key(s))],
                    })
                    .collect(),
            });
        }
    }

    for (name, o) in &board.out {
        let proto = format!("{:?}", o.protocol).to_lowercase();
        for (i, text) in o.pins.iter().enumerate() {
            let place = format!("out.{name}[{i}]");
            let Some(caps) = mcu.pin.get(text) else {
                continue; // Şema hatası zaten yazıldı.
            };
            let mut options = Vec::new();
            let mut missing_dma = Vec::new();
            let timers: Vec<(&str, &str)> = caps
                .af
                .keys()
                .filter_map(|af| timer_of(af).map(|t| (af.as_str(), t)))
                .collect();
            for &(ch, tim) in &timers {
                let base = std::vec![
                    Res::Exclusive(ch.to_string()),
                    Res::Shared(tim.to_string(), proto.clone()),
                ];
                if !o.protocol.needs_dma() {
                    options.push(Choice {
                        label: ch.to_string(),
                        res: base,
                    });
                    continue;
                }
                match mcu.dma.get(ch) {
                    None => missing_dma.push(ch),
                    Some(d) => {
                        for s in &d.options {
                            let mut res = base.clone();
                            res.push(Res::Exclusive(stream_key(s)));
                            options.push(Choice {
                                label: format!("{ch} + {s}"),
                                res,
                            });
                        }
                    }
                }
            }
            if timers.is_empty() {
                r.resource(format!(
                    "{place} = {text}: pin hiçbir timer kanalına düşmüyor"
                ));
            } else if options.is_empty() {
                r.resource(format!(
                    "{place} = {text}: {proto} DMA ister, ama pindeki timer kanallarının ({}) DMA isteği tabloda yok",
                    missing_dma.join(", ")
                ));
            } else {
                reqs.push(Request {
                    name: format!("{place} {text}"),
                    options,
                });
            }
        }
    }
    reqs
}

fn stream_key(s: &crate::DmaSlot) -> String {
    format!("dma{}.s{}", s.dma, s.stream)
}

fn compatible(held: &[(Res, usize)], res: &[Res]) -> bool {
    res.iter().all(|x| {
        held.iter().all(|(h, _)| match (h, x) {
            (Res::Exclusive(a), Res::Exclusive(b)) => a != b,
            (Res::Shared(a, va), Res::Shared(b, vb)) => a != b || va == vb,
            _ => true,
        })
    })
}

/// İlk `reqs.len()` isteğe çakışmasız seçim; bulunursa seçenek indeksleri.
fn solve(reqs: &[Request]) -> Option<Vec<usize>> {
    fn go(reqs: &[Request], k: usize, held: &mut Vec<(Res, usize)>, pick: &mut Vec<usize>) -> bool {
        let Some(req) = reqs.get(k) else { return true };
        for (i, c) in req.options.iter().enumerate() {
            if !compatible(held, &c.res) {
                continue;
            }
            let mark = held.len();
            held.extend(c.res.iter().cloned().map(|x| (x, k)));
            pick.push(i);
            if go(reqs, k + 1, held, pick) {
                return true;
            }
            pick.pop();
            held.truncate(mark);
        }
        false
    }
    let mut pick = Vec::new();
    go(reqs, 0, &mut Vec::new(), &mut pick).then_some(pick)
}

fn solve_and_report(reqs: &[Request], r: &mut Report) {
    if let Some(pick) = solve(reqs) {
        r.assignment = reqs
            .iter()
            .zip(&pick)
            .map(|(q, &i)| (q.name.clone(), q.options[i].label.clone()))
            .collect();
        return;
    }
    // Teşhis: çözümsüz olan en kısa öneki bul; son eklenen isteğin her
    // seçeneği için önekin bir çözümünde o kaynağı kimin tuttuğunu yaz.
    let Some(k) = (1..=reqs.len()).find(|&n| solve(&reqs[..n]).is_none()) else {
        return;
    };
    let bad = &reqs[k - 1];
    let prefix = &reqs[..k - 1];
    let pick = solve(prefix).unwrap_or_default();
    let mut held: Vec<(Res, usize)> = Vec::new();
    for (j, &i) in pick.iter().enumerate() {
        held.extend(prefix[j].options[i].res.iter().cloned().map(|x| (x, j)));
    }
    let detail: Vec<String> = bad
        .options
        .iter()
        .map(|c| {
            let who: Vec<&str> = held
                .iter()
                .filter(|(h, _)| !compatible(&[(h.clone(), 0)], &c.res))
                .map(|(_, j)| prefix[*j].name.as_str())
                .collect();
            format!("{} (tutan: {})", c.label, who.join(", "))
        })
        .collect();
    r.resource(format!(
        "{}: çakışmasız timer/DMA seçeneği yok; seçenekler: {}",
        bad.name,
        detail.join("; ")
    ));
}

fn warn_unverified(
    usages: &[Usage],
    reqs: &[Request],
    board: &BoardDef,
    mcu: &McuDef,
    r: &mut Report,
) {
    let mut pins: Vec<Pin> = usages
        .iter()
        .map(|u| u.pin)
        .filter(|p| mcu.pin.get(&p.to_string()).is_some_and(|c| !c.verified))
        .collect();
    pins.sort();
    pins.dedup();
    let pins: Vec<String> = pins.iter().map(Pin::to_string).collect();

    // Kullanılan DMA istekleri: SPI rx/tx ve DShot çıkışlarının timer
    // kanalları (atamada seçilen kanal belli değilse adayların hepsi).
    let mut dma: Vec<String> = reqs
        .iter()
        .filter(|q| mcu.dma.contains_key(&q.name))
        .map(|q| q.name.clone())
        .collect();
    for o in board.out.values().filter(|o| o.protocol.needs_dma()) {
        for p in &o.pins {
            if let Some(c) = mcu.pin.get(p) {
                dma.extend(c.af.keys().filter(|a| timer_of(a).is_some()).cloned());
            }
        }
    }
    dma.retain(|d| mcu.dma.get(d).is_some_and(|x| !x.verified));
    dma.sort();
    dma.dedup();

    if !pins.is_empty() || !dma.is_empty() {
        r.push(
            Severity::Warning,
            Level::Resource,
            format!(
                "doğrulanmamış {} girdileri kullanılıyor — pin: [{}], dma: [{}]",
                mcu.mcu.name,
                pins.join(", "),
                dma.join(", ")
            ),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MCU: &str = r#"
[mcu]
name = "deneme"
source = "test"
[pin.PA0]
af = { tim1_ch1 = 1, tim1_ch1n = 2 }
verified = true
[pin.PA1]
af = { tim1_ch2 = 1 }
verified = true
[pin.PA2]
af = { tim2_ch1 = 1 }
[dma.tim1_ch1]
options = [{ dma = 1, stream = 0, channel = 1 }]
verified = true
[dma.tim1_ch2]
options = [{ dma = 1, stream = 1, channel = 1 }]
verified = true
"#;

    fn kos(kart: &str) -> Report {
        let mcu = crate::mcu::parse(MCU).unwrap();
        let text = std::format!("[board]\nname = \"T\"\nmcu = \"deneme\"\nuid = \"t\"\n{kart}");
        let drivers =
            crate::drivers::DriverCatalog::parse(include_str!("../../drivers/manifest.toml"))
                .unwrap();
        lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers)
    }

    #[test]
    fn log_flash_on_the_imu_bus_is_rejected() {
        let r = kos("[bus.spi1]
sck = \"PA0\"
miso = \"PA1\"
mosi = \"PA2\"
             [sensor.imu0]
type = \"icm42688p\"
bus = \"spi1\"
cs = \"PA3\"
             [sensor.flash0]
type = \"w25q\"
bus = \"spi1\"
cs = \"PA4\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error && d.message.contains("own SPI bus")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn pwm_cikisi_dma_istemez() {
        // PA2'nin timer kanalı için DMA girdisi yok: PWM'de sorun değil.
        let r = kos("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert_eq!(r.assignment[0].1, "tim2_ch1");
    }

    #[test]
    fn dshot_cikisi_dma_girdisi_olmadan_reddedilir() {
        let r = kos("[out.motor]\npins = [\"PA2\"]\nprotocol = \"dshot300\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("DMA isteği tabloda yok"))
        );
    }

    #[test]
    fn farkli_protokoller_ayni_timeri_paylasamaz() {
        let r = kos("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("tutan: out.motor[0] PA0"))
        );
    }

    #[test]
    fn tumleyen_kanal_motor_cikisi_sayilmaz() {
        let r = kos("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"");
        assert_eq!(
            r.assignment,
            std::vec![("out.motor[0] PA0".into(), "tim1_ch1".into())]
        );
    }

    #[test]
    fn dogrulanmamis_girdi_uyari_uretir_hata_degil() {
        let r = kos("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
        assert!(!r.has_errors());
        let u: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Warning)
            .collect();
        assert_eq!(u.len(), 1);
        assert!(u[0].message.contains("PA2"));
    }

    #[test]
    fn ayni_kart_ayni_atamayi_uretir() {
        let k = "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"dshot600\"";
        assert_eq!(kos(k).assignment, kos(k).assignment);
    }
}
