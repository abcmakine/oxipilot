# Çok Alanlı Açık Kaynak Otopilot Projesi — Kapsamlı Plan

*Hazırlanma tarihi: 10 Eylül 2026*

---

## 0. Yönetici Özeti — Tez

Mevcut açık kaynak otopilot dünyası ikiye bölünmüş durumda ve ortada büyük bir boşluk var:

- **Betaflight/INAV** ucuz donanımda mükemmel çalışıyor ama otonomi ve çok-araçlılık yok.
- **ArduPilot** her şeyi yapıyor ama GPLv3 telifi dağınık, kod tabanı 18 yıllık teknik borç taşıyor, ucuz donanımda zorlanıyor.
- **PX4** modern ama mimarisi ağır; F405 sınıfı çiplerde çalışmıyor, sertifikasyon yolu (PX4 Pro / DO-178) fiilen tek bir ticari aktörün kontrolünde.
- **DJI ve kapalı ticari otopilotlar** (MicroPilot, UAV Navigation, Embention) sertifikalı ama pahalı ve kapalı.

**Boşluk:** Tek kod tabanından hem 5 dolarlık F405 kartında hem sertifikasyona aday H7/Cortex-A kartında çalışan, hava-kara-deniz için ortak çekirdek sunan, telifi tek elde toplanmış, GPLv3 + ticari çift lisanslı bir otopilot yok.

**Zamanlama:** Türkiye 31 Temmuz 2027'ye kadar tüm kayıtlı İHA'lar için **yazılım sertifikasyonu, geofence, uzaktan tanımlama ve İHATTYS entegrasyonu** zorunluluğu getirdi. 90.000+ kayıtlı araç ve ~2 milyon pilotluk bir pazar, 11 ay içinde uyumlu yazılıma geçmek zorunda. Bu, yerli menşeli, denetlenebilir kaynak koduna sahip bir otopilot için dünyada eşi zor bulunur bir pazara giriş penceresi.

---

## 1. Pazar Analizi

### 1.1 Büyüklük ve büyüme

Tanım farkları nedeniyle rakamlar geniş bir aralıkta oynuyor; üç farklı katmanı ayırt etmek gerekiyor:

| Katman | 2025/26 | Projeksiyon | CAGR |
|---|---|---|---|
| UAV otopilot (donanım+firmware tanımı) | ~2,33 Mrd $ (2025) | ~4,75 Mrd $ | ~9–12% |
| Drone uçuş kontrolcü sistemi (geniş tanım) | ~9,12 Mrd $ (2026) | ~14,7 Mrd $ (2030) | ~12,7% |
| Otonom USV (deniz) | ~0,87–1,83 Mrd $ (2026) | 2,3–6,9 Mrd $ (2034/35) | ~13–16% |

Kritik yapısal veri: **açık platformlar 2024–25'te yeni Ar-Ge benimsemelerinin yaklaşık %28'ini** oluşturdu. Yani açık kaynak, bu pazarda marjinal değil, varsayılan başlangıç noktası.

### 1.2 Segmentler ve her birinin gerçek ihtiyacı

**A. Hobi / FPV (hacim büyük, para küçük)**
- İhtiyaç: ucuz donanım, kolay kurulum, iyi uçuş hissi, hızlı flash.
- Bu segment gelir kaynağı değil, **dağıtım ve test kaynağı**. Binlerce kullanıcı = ücretsiz saha testi ve topluluk.
- Rakip: Betaflight (11,2k yıldız), INAV. Yeni: NexusFlight (Rust'ta yazılmış, 29 kart / 5 MCU ailesi, sıfır heap) — bu projenin doğrudan öncülü ve rakibi, yakından izlenmeli.

**B. Ticari/endüstriyel (asıl para burada)**
- Tarımsal ilaçlama, haritalama, altyapı denetimi, kargo.
- İhtiyaç: güvenilirlik, log/denetim izi, mevzuat uyumu, destek.
- Türkiye'de bu segment ezici çoğunlukla DJI'a bağımlı. Yeni SHT-İHA + küresel NDAA benzeri ayrışma bu bağımlılığı sorunlu hale getiriyor.

**C. Savunma ve kamu**
- En yüksek marj, en yüksek giriş engeli, en yüksek politik risk.
- GPLv3 burada doğrudan sorun: kaynak açma yükümlülüğü. **Ticari lisansın birincil müşterisi tam olarak bu segment.**
- Referans: Auterion Eylül 2025'te 130 M$ topladı; ABD DIU 2020'de Blue sUAS için PX4+MAVLink'i standart kabul etti.

**D. Kara (rover, tarım robotu, AGV)**
- ArduPilot Rover pratikte tek ciddi açık seçenek ve hava tarafının artığı gibi ele alınıyor.
- Fırsat: kara için birinci sınıf destek (Ackermann, diferansiyel, paletli, çok-akslı) sunan tek proje olmak.

**E. Deniz (USV/ASV)**
- En hızlı büyüyen segment (%13–16 CAGR) ve en az açık kaynak rekabeti olan alan.
- Bilimsel avantaj: InEKF literatürü deniz araçları için de olgunlaşmış durumda (dalga altında kısmi yönelim ölçümü ile ASV kestirimi). Aynı kestirim çekirdeği hem hava hem deniz için kullanılabilir.

### 1.3 Rekabet haritası ve zayıf noktaları

| Oyuncu | Güç | Sömürülebilir zayıflık |
|---|---|---|
| ArduPilot | Özellik zenginliği, olgunluk, GPLv3 topluluğu | Dağınık telif → çift lisans imkânsız; F4'te sıkışıyor; kart başına build; mimari borç |
| PX4 | Modern, ROS2/DDS entegre, BSD | F405'te çalışmıyor; uORB+POSIX ağır; sertifikasyon yolu tek şirkete bağlı |
| Betaflight/INAV | Ucuz donanım, unified target | Otonomi yok, tek alan (hava) |
| DJI | Ürün kalitesi, dikey entegrasyon | Kapalı, jeopolitik risk, özelleştirilemez |
| Auterion | Sermaye, savunma erişimi | PX4'e bağımlı, BSD nedeniyle savunma yok |
| MicroPilot / UAV Navigation / Embention | Sertifikalı | Pahalı, kapalı, hobi/akademi tabanı yok |

**Kimse şunu birden yapmıyor:** ucuz donanım + çok alan + tek telif sahibi + sertifikasyona hazır mimari.

---

## 2. Regülasyon Penceresi (Planın Zamanlama Ekseni)

### 2.1 Türkiye — SHT-İHA (yürürlükte, Temmuz 2026)

Bu, planın en kritik girdisi. Yeni talimat:

- Ağırlık temelli sınıflandırma (İHA0–3) yerine **risk temelli M0–M3** sınıfları getirdi.
- Uçuş yetkisini pilot lisans seviyesine bağladı: **P0 (amatör), P1 (ticari), P2 (ileri seviye)**.
- **Zorunlu hale getirdi:** coğrafi sınırlama (geofence — yalnızca uyaran değil, fiilen engelleyen), uzaktan tanımlama (Remote ID), **yazılım sertifikasyonu**, **uyum yazılım modülü**, **İHATTYS entegrasyonu**.
- Kayıt yükümlülüğüne tabi tüm İHA'ların Genel Müdürlükçe belirlenen yazılım sertifikasyon testlerini geçmesi esas.
- Uzun menzil ve otonom uçuş için **İHA koridorları** tanımlandı.
- **Geçiş süresi: 31 Temmuz 2027.**

**Bunun stratejik anlamı:**

1. Türkiye'deki her ticari İHA operatörü 11 ay içinde sertifikalı yazılıma geçmek zorunda.
2. Kapalı kaynaklı yabancı otopilotlarda geofence ve İHATTYS entegrasyonunu **operatör kendi yapamaz**. Açık kaynak + yerli menşe burada yapısal avantaj.
3. Sertifikasyon testi bir kez geçildiğinde bu, taklit edilmesi zor bir engel oluşturur.
4. Mimari zorunluluk: **uyum modülü (geofence + Remote ID + İHATTYS) izole, deterministik, ayrıca doğrulanabilir bir bileşen olmalı.** Kontrol döngüsüne serpiştirilmiş kontroller sertifikasyon sürecinde felaket olur.

### 2.2 ABD — FAA Part 108

- Ağustos 2025'te NPRM yayımlandı, 3.100'den fazla görüş geldi.
- 10 Temmuz 2026'da nihai kural OIRA'ya gitti; Eylül 2026 itibarıyla hâlâ yayımlanmadı. Gerçekçi pencere geç 2026 – erken 2027, ardından 6–12 ay geçiş.
- Getirdikleri: detect-and-avoid, Remote ID, sürekli konum takibi, UTM entegrasyonu, ve **üreticinin uçuşa elverişliliği kendisinin göstermesi** (tip sertifikası yerine).
- Anlamı: "üretici beyanı" modeli, küçük ekiplerin sertifikasyona girmesini mümkün kılıyor — ama izlenebilir gereksinim/test kanıtı üretmek zorunlu hale geliyor.

### 2.3 İhracat kontrolü

Wassenaar Genel Yazılım Notu ve AB 2021/821 düzenlemesi, **kamuya açık yayımlanmış yazılımı** kontrol dışı bırakıyor. Bu, planın lisans mimarisi açısından önemli bir asimetri yaratıyor:

- **Açık GPLv3 çekirdek:** yayımlanmış olduğu için kontrol dışı kalma ihtimali yüksek → serbest küresel dağıtım.
- **Kapalı ticari sürüm ve askeri entegrasyonlar:** kontrol kapsamına girebilir → ayrı süreç, ayrı hukuki danışmanlık.

Not: "Catch-all" maddeleri (AB Madde 4) askeri son kullanım bilindiğinde listelenmemiş kalemleri de kapsayabiliyor. Askeri müşteriye geçildiğinde mutlaka ihracat kontrolü uzmanı devreye alınmalı.

---

## 3. Bilimsel Temel — Farklılaşmayı Taşıyacak Dört Sütun

Bu proje "yine bir PID otopilotu" olmamalı. Son 5 yılın literatüründe, bu projenin tam olarak ihtiyacı olan dört olgun teknik var:

### 3.1 InEKF (Invariant Extended Kalman Filter) — çok alanlılığın matematiksel temeli

Lie grupları üzerinde formüle edilen kestirim. Klasik EKF'ten farkı: hata dinamikleri **mevcut duruma bağlı değil**. Sonuçları:

- Hatalı başlangıç durumundan bile garantili yakınsama.
- Jacobian'lar yörüngeye bağlı olmadığı için tutarlılık korunuyor.
- VIO uygulamalarında RMS doğrulukta %50'ye varan iyileşme rapor edilmiş.
- **En önemlisi:** aynı çerçeve sabit kanat İHA, multikopter, bacaklı robot, sualtı aracı (DVL+derinlik) ve su üstü aracı (kısmi yönelim ölçümü) için kanıtlanmış.

**Neden bu proje için kritik:** Hava-kara-deniz ortak çekirdeği fikri, InEKF ile "pazarlama iddiası" olmaktan çıkıp matematiksel olarak savunulabilir bir mimari kararına dönüşüyor. Araç tipi değişince kestirimci değişmiyor; sadece ölçüm modelleri ekleniyor/çıkarılıyor.

### 3.2 INDI (Incremental Nonlinear Dynamic Inversion) — model bağımsızlığı

Sensör tabanlı kontrol yaklaşımı. Aracın detaylı modeline ihtiyaç duymuyor; sadece **kontrol etkinlik matrisi** ve açısal ivme kestirimi yetiyor.

- Rüzgâr tünelinde ve dış ortamda PID'e göre belirgin daha iyi gust reddi gösterilmiş.
- 15 m/s'ye kadar agresif yörünge takibinde PID üzerinde ciddi iyileşme.
- Aktüatör gecikmesi ve değişen kontrol etkinliği için çözümler literatürde mevcut.
- İki karşıt rotorun tamamen kaybı gibi arıza senaryolarında bile toleranslı sürümleri var.

**Neden kritik:** Kullanıcı yeni bir araç bağladığında uzun tuning turu gerekmiyor. Bu, "kolay benimsenebilirlik" hedefinin doğrudan teknik karşılığı. Ayrıca kara ve deniz araçlarına genellenmesi PID kaskatlarından çok daha temiz.

### 3.3 TinyMPC — ucuz MCU'da model öngörülü kontrol

ICRA 2024 En İyi Bildiri. ADMM tabanlı, MPC probleminin yapısını sömüren gömülü çözücü.

- **MIT lisanslı** → GPLv3 projeye sorunsuz entegre edilir, telif sorununa yol açmaz.
- OSQP'ye göre ~10x hız; ECOS'a göre 10,6x–142,7x hızlanma ve bir mertebe daha az bellek.
- **27 gramlık Crazyflie üzerinde donanımda kanıtlanmış** — yani STM32F405 sınıfı çipte MPC gerçekten çalışıyor.
- Conic-TinyMPC (ICRA 2026) ikinci dereceden koni kısıtları getiriyor: iniş konisi, güvenlik zarfı, hız kısıtları.

**Neden kritik:** Bu, "ucuz donanım = kısıtlı özellik" varsayımını yıkan tek somut kanıt. F405'te MPC çalıştırabilen bir otopilot, pazarda anlatısı olan bir üründür.

### 3.4 Öğrenme tabanlı kontrol — 3. faz opsiyonu

- Swift (Nature 2023): sadece yerleşik sensörlerle insan dünya şampiyonlarını yenen RL politikası.
- 2025 A2RL x DCL şampiyonasında uçtan uca sinirsel kontrolcü insan şampiyonları geçti.
- SkyDreamer (2025): model tabanlı RL ile yorumlanabilir uçtan uca görsel kontrol.

**Konumlandırma:** Bunu çekirdeğe koymayın. **Politika çalıştırma altyapısını** (sabit boyutlu, heap'siz sinir ağı inferansı + güvenlik filtresi) çekirdeğe koyun, politikanın kendisi eklenti olsun. Sertifikasyon anlatısı: öğrenilmiş politika asla doğrudan aktüatöre gitmez; TinyMPC tabanlı **öngörülü güvenlik filtresinden** geçer.

### 3.5 Ferrocene — sertifikalanabilir Rust

- İlk nitelendirilmiş Rust derleyici zinciri, TÜV SÜD onaylı.
- ISO 26262 ASIL D, IEC 61508 SIL 3, IEC 62304 Class C nitelendirmesi; **DO-178C DAL C** için müşteri sertifikasyon çalışmalarını destekliyor.
- Rust `core` kütüphanesinin bir alt kümesi IEC 61508 SIL 2 ve ISO 26262 ASIL B sertifikalı (26.02.0, Şubat 2026).
- **Bare metal Armv7E-M hedefi destekleniyor** → Cortex-M4/M7, yani STM32F4/F7/H7 doğrudan kapsamda.
- Kaynak kodu MIT/Apache-2.0, sertifikasyon belgeleri dahil açık.

**Sonuç:** 2023'te "Rust ile sertifikasyon" bir risk kalemiydi. 2026'da somut bir yol. Bu, dil seçimindeki en büyük itirazı ortadan kaldırıyor.

---

## 4. Konumlandırma — Beş Farklılaşma Sütunu

1. **Tek binary, konfigürasyonla kart desteği.** Betaflight unified target modelinin otonom otopilota taşınması. Yeni kart = birkaç satır tanım dosyası, derleme yok.
2. **Kademeli yetenek, tek kod tabanı.** F405'ten Cortex-A'ya kadar aynı kaynak; derleme zamanı özellik seçimi ile ölçekleniyor.
3. **Alan-bağımsız çekirdek.** InEKF kestirimci + INDI/MPC kontrolcü; araç tipi yalnızca "araç eklentisi" katmanında yaşıyor.
4. **Doğuştan mevzuat-uyumlu.** Geofence, Remote ID, uyum modülü ve trafik yönetim entegrasyonu birinci sınıf, izole, ayrıca doğrulanabilir bileşenler.
5. **Tek telif sahibi + GPLv3 + ticari lisans.** Hobi ve akademi bedava kullanır; kaynak açamayan endüstri öder.

---

## 5. Teknik Mimari

### 5.1 Katmanlar ve bağımlılık yönü

```
┌──────────────────────────────────────────────────┐
│  Görev / Navigasyon (3B hava, 2B kara-deniz soyut)│
├──────────────────────────────────────────────────┤
│  Kontrol: INDI  |  TinyMPC  |  Güvenlik filtresi  │
├──────────────────────────────────────────────────┤
│  Tahsis (allocation) + Araç Eklentisi ★           │  ← araç tipine özel TEK yer
├──────────────────────────────────────────────────┤
│  Kestirim: InEKF çekirdeği + ölçüm modelleri      │
├──────────────────────────────────────────────────┤
│  Uyum Modülü: geofence · Remote ID · İHATTYS ★    │  ← izole, ayrıca doğrulanır
├──────────────────────────────────────────────────┤
│  Statik Mesaj Bus (derleme zamanı çözümlenir)     │
├──────────────────────────────────────────────────┤
│  Sürücüler (IMU, GNSS, baro, mag, ESC, RC, telem) │
├──────────────────────────────────────────────────┤
│  HAL — DAR YÜZEY (aşağıda listeli)                │
├──────────────────────────────────────────────────┤
│  MCU / Kart tanımı (runtime konfigürasyon)        │
└──────────────────────────────────────────────────┘
```

Bağımlılıklar **yalnızca aşağı doğru**. Üst katman alt katmanın somut tipini bilmez.

### 5.2 HAL yüzeyi — bilinçli olarak dar

Yeni MCU portlama maliyeti bu listenin uzunluğuyla doğru orantılıdır. Hedef: **en fazla 8 trait, toplam ~40 fonksiyon.**

| Trait | Kapsam |
|---|---|
| `Clock` | sistem saati kurulumu, monotonik zaman (µs çözünürlük) |
| `Gpio` | in/out/alternate, pull, hız |
| `SerialPort` | UART + DMA rx/tx, baud değişimi |
| `SpiBus` | transfer, DMA, CS yönetimi |
| `I2cBus` | write/read/write_read, DMA |
| `PwmOut` | frekans, duty, senkron çıkış grubu (DShot dahil) |
| `Storage` | parametre alanı + log alanı (dahili flash / harici QSPI / SD) |
| `Rng` + `UniqueId` | kripto ve Remote ID için |

Bunun dışında kalan her şey (CAN, USB, ADC) **opsiyonel trait** olarak tanımlanır; desteklenmeyen MCU'da o özellik derlenmez.

Rust tarafında bu yüzeyin çoğu `embedded-hal` trait'leriyle zaten standart; Embassy hem F4'ü hem H7'yi destekliyor ve `svd2rust` üretici SVD dosyasından register katmanını otomatik üretiyor. **Yeni MCU portu = SVD → PAC → clock+DMA ince katmanı.** Gerçekçi hedef: 2–4 hafta.

### 5.3 Kart tanım formatı (unified target)

Tek binary, karta özel davranış runtime'da yüklenen tanımdan gelir:

```toml
[board]
name = "SpeedyBee F405 V4"
mcu  = "stm32f405rg"
uid  = "sbf405v4"

[bus.spi1]
sck = "PA5"; miso = "PA6"; mosi = "PA7"

[sensor.imu0]
type = "icm42688p"; bus = "spi1"; cs = "PA4"; int = "PC4"
rotation = "yaw270"

[sensor.baro0]
type = "bmp280"; bus = "i2c1"; addr = 0x76

[out.motor]
pins = ["PB0","PB1","PA3","PA2"]; protocol = "dshot600"

[uart.telem1]
tx = "PA9"; rx = "PA10"; default = "mavlink2"
```

**Kural:** Yeni kart PR'ı yalnızca bu dosyayı içerir. Kod değişikliği gerektiren bir kart, ya yeni bir sensör sürücüsü ya da yeni bir MCU demektir — o zaman ayrı bir iş kalemi olarak ele alınır.

### 5.4 Kaynak disiplini — F405'e sığmanın kuralları

Bunlar doküman değil, **derleme ve CI hataları** olarak uygulanmalı:

1. **Init sonrası dinamik bellek yok.** Linker'da global allocator tanımlanmaz; `alloc` kullanan crate derlenmez.
2. **Statik mesaj bus.** Publisher/subscriber ilişkileri derleme zamanında çözülür, sabit boyutlu ring buffer'lar. Runtime topic keşfi yok.
3. **defmt tarzı ikili loglama.** Format string'leri binary'e girmez, host tarafında çözülür. Tek başına 20–40 KB kazandırır.
4. **Az thread, tek zamanlayıcı.** Rate-monotonic; 4–6 öncelik yeterli. Her modüle thread verilmez.
5. **Derleme zamanı özellik seçimi.** Cargo feature'ları ile: `tier0` profilinde 21-durumlu InEKF yerine 15-durumlu indirgenmiş kestirimci derlenir.
6. **Boyut bütçesi CI kapısı.** Her PR'da F405 build'i ölçülür; flash veya RAM eşiği aşılırsa **PR otomatik reddedilir.** Bu tek mekanizma, "sonradan sığdırırız" tuzağını kökten keser.

### 5.5 Kademeli yetenek profilleri

| | **Tier 0** | **Tier 1** | **Tier 2** |
|---|---|---|---|
| Hedef | F405/F411 (1 MB / 192 KB) | F7/H7 (2 MB / 1 MB) | Linux / Cortex-A |
| Kestirim | İndirgenmiş InEKF (15 durum) | Tam InEKF + çoklu sensör | VIO / SLAM füzyonu |
| Kontrol | INDI + kaskad | INDI + TinyMPC | + öğrenilmiş politika |
| Log | İkili, harici flash | Yüksek hız, SD | Tam telemetri |
| Yedeklilik | Tek IMU | Çoklu IMU + oylama | Çift kanal |
| Uyum modülü | ✔ tam | ✔ tam | ✔ tam |

**Kritik ilke:** Tier 0 birinci sınıf vatandaştır, "kırpılmış sürüm" değil. Uyum modülü her üç seviyede de tamdır — mevzuat uyumu bir premium özellik değildir.

### 5.6 Araç eklentisi arayüzü

Yeni araç tipi eklemek şu üç şeyi tanımlamayı gerektirir, başka hiçbir yere dokunmaz:

```rust
trait Vehicle {
    /// Kontrol etkinlik matrisi (INDI için) — B matrisi
    fn effectiveness(&self, state: &State) -> Matrix<CTRL_DIM, ACT_DIM>;

    /// İstenen genelleştirilmiş kuvvet → aktüatör komutları
    fn allocate(&self, wrench: Wrench, sat: &mut SatFlags) -> Actuators;

    /// Serbestlik dereceleri ve kısıtlar (2B/3B, holonomik mi?)
    fn dof() -> DofSpec;

    /// Güvenli durum (failsafe) davranışı
    fn safe_state(&self) -> Actuators;
}
```

İlk sürümde: `Quadrotor`, `Hexarotor`, `FixedWing`, `AckermannRover`, `DifferentialRover`, `SurfaceVessel`.

### 5.7 Haberleşme

- **MAVLink 2** birincil protokol. Kendi protokolünüzü yazmayın — QGroundControl, Mission Planner, MAVSDK ekosisteminden kopmak, benimseme açısından ölümcül.
- Tier 1+ için **uXRCE-DDS köprüsü** (ROS 2 entegrasyonu). PX4 v1.16 bunu standartlaştırdı; aynı yolda olmak entegratörler için maliyeti düşürür.
- **DroneCAN/Cyphal** periferi için (GNSS, ESC telemetri, hava veri).
- **İHATTYS** entegrasyonu uyum modülünün içinde ayrı bir adaptör olarak — protokol yayımlandığında yalnızca o adaptör değişir.

---

## 6. Teknoloji, Kod Tabanı ve Genişletilebilirlik Kararları

| Karar | Seçim | Gerekçe | Risk / karşı önlem |
|---|---|---|---|
| Dil | **Rust** | Bellek güvenliği; Ferrocene ile DO-178C DAL C yolu açık; `svd2rust` ile MCU portu ucuz; `embedded-hal` standart yüzey | Gömülü Rust geliştirici havuzu dar → akademik iş birliği ve iyi doküman ile telafi |
| Runtime | **Embassy** (async, no-std) — yalnızca I/O için | Statik task tahsisi (`pool_size` derleme zamanında), F4–H7 desteği, RTOS yükü yok | Sürüm 1.0 öncesi → git revizyonuna pin, `Cargo.lock` commit, planlı yükseltme |
| Kontrol döngüsü | **Executor dışında, kesme tabanlı** | WCET analizi ve jitter kontrolü için deterministik yol gerekli | Bkz. 6.1 |
| RTOS | **Yok (bare-metal)**, ama çekirdek RTOS-bağımsız | Tier 0 bütçesi; ayrıca çekirdeğin taşınabilirliğini koruma | Bkz. 6.2 |
| Sertifikasyon zinciri | **Ferrocene** | TÜV SÜD nitelendirmesi, Armv7E-M bare metal, açık sertifikasyon belgeleri | Ticari lisans maliyeti → Faz 3'e ertelenir. **Rust sürüm uyumu Faz 0'da doğrulanır** |
| Matematik | **nalgebra** (`no_std` + `libm`), sabit boyutlu | Const generics ile heap'siz matris; SO(3)/SE₂(3) işlemleri kendi kodunuz | F405 FPU tek duyarlıklı → `f32` disiplini, `f64` kaçakları CI'da yakalanır |
| Mesaj bus | **Kendi statik implementasyonu** (~300–500 satır) | Derleme zamanında çözülen pub/sub, sabit ring buffer; uORB tam burada şişiyor | — |
| Loglama | **defmt** (debug/trace) + ayrı ikili uçuş logu | Format string'leri binary'e girmiyor; tek başına 20–40 KB kazanç | Uçuş logu ayrı şema — defmt analiz formatı değil |
| MPC çözücü | **TinyMPC (MIT)** | Crazyflie'de kanıtlanmış, lisans uyumlu, kod üretimi var | Faz 2'de FFI ile dene; **Faz 3 öncesi ADMM çekirdeğini Rust'a port et** (karışık dil sertifikasyonda ek kanıt yükü) |
| Kestirim | **InEKF, kendi implementasyonu** | Telif sahipliği için sıfırdan yazılmalı; literatür açık | Referans implementasyonlarla doğrulama (yalnızca doğrulama, kopya değil) |
| Simülasyon | **Gazebo/Ignition + kendi hızlı SITL'i** | Gazebo entegrasyon için; kendi hafif simülatörü CI'da binlerce koşu için | — |
| Yer istasyonu | **QGroundControl uyumluluğu**; kendi GCS'i Tauri+Rust ile Faz 2'de | MAVLink kodu firmware ile paylaşılır; Electron'a göre makul boyut | Faz 2'den önce kendi GCS'ine başlanmaz |
| Donanım | **İlk 2 yıl kendi kartını tasarlama** | Sermaye ve zaman; Pixhawk FMUv6 + yaygın F405 kartlarında koş | Faz 3'te referans kart |

### 6.1 Kontrol döngüsü ile I/O ayrımı — bağlayıcı kural

Embassy'nin async executor'ı geliştirme hızı için seçildi, ama **görev zamanlaması derleyicinin ürettiği state machine'e gömülü olduğu için WCET analizi zor.** Bu nedenle:

- **Deterministik yol:** Timer kesmesi doğrudan `estimator.update()` → `controller.step()` → `allocator.write()` zincirini çağırır. Bu zincir `async` değildir, `await` içermez, heap'e dokunmaz. Sabit periyot, ölçülebilir WCET.
- **Async yol:** Yalnızca telemetri, uçuş logu yazma, GNSS ayrıştırma, konfigürasyon, USB, İHATTYS iletişimi.

Bu sınır sonradan çizilemez. Bir kez "şu kontrol adımını async yapayım" denirse deterministik yol geri dönülemez şekilde kirlenir.

RTIC bu ayrımı dil seviyesinde zorlar (statik öncelik, analiz edilebilir zamanlama). Embassy + katı disiplin ile aynı sonuca ulaşılabilir; Faz 1 sonunda WCET ölçümleri tatmin edici değilse **RTIC'e geçiş yedek plan olarak açık tutulur.**

### 6.2 Zephyr kararı — düzeltilmiş gerekçe

Önceki taslakta Zephyr'in elenme gerekçesi olarak "HAL soyutlamasını sahiplenmemek, çift lisansı zorlaştırır" yazılmıştı. **Bu yanlıştı ve geri alındı.** Zephyr Apache-2.0'dır; üzerine yazılan kodun telifi tamamen sizde kalır ve GPLv3 + ticari çift lisansı hiçbir şekilde engellemez.

Gerçek gerekçe dil seçiminin bir sonucudur:

- Zephyr'de Rust desteği 4.1.0 (Mart 2025) ile geldi, hâlâ **opsiyonel bir modül** ve yalnızca sınırlı sayıda hedef destekliyor (`modules/lang/rust/etc/platforms.txt`).
- Destek **uygulama seviyesinde**: çekirdek, sürücüler ve devicetree katmanı C kalır, Rust üstte uygulama yazar.
- Yani Rust seçildiğinde Zephyr'in asıl cazibesi (geniş hazır sürücü ve kart havuzu) FFI arkasına düşer.
- Sertifikasyonda karışık dil problemi doğar: Ferrocene Rust tarafını çözer, Zephyr'in C çekirdeği için ayrı kanıt gerekir.

**Karışık yol (Zephyr üstünde Rust uygulama) her iki tarafın maliyetini alıp faydaların yarısını verdiği için önerilmez.**

### 6.3 Çekirdek RTOS-bağımsızlığı — kilitlenmeyi önleyen tasarım

Tek gerçek kilitlenme noktası dildir; RTOS kilitlenmek zorunda değil. Bu nedenle:

- **Çekirdek** (kestirim + kontrol + tahsis + uyum modülü) hiçbir Embassy tipine dokunmaz. Saf hesaplama: durum girer, komut çıkar. `embassy_time::Instant` yerine projeye ait `Timestamp` tipi kullanılır; dönüşüm platform katmanında yapılır.
- **Platform katmanı** ince bir adaptördür. İlk implementasyonu Embassy'dir; gerekirse Zephyr veya RTIC implementasyonu yazılır, çekirdeğe dokunulmaz.

İki kazanç: (1) Tier 1/2'de Zephyr gerekirse geçiş maliyeti platform katmanıyla sınırlı kalır, (2) çekirdek host üzerinde saf birim testiyle test edilebilir — bu tek başına ek işi karşılar.

---

### 6.4 Kod tabanı yapısı — çürümeyi engelleyen sınırlar

Otopilot projelerinde çürüme hep aynı yerden başlar: kontrol kodu zamanla üç gizli bağımlılık edinir — **gerçek zamana**, **gerçek donanıma**, **global duruma**. Bunlar sızdığında SITL ile uçuş davranışı ayrışır; ayrıştığı an testlere güven biter, güven bitince test yazılmaz ve proje "yalnızca uçarak test edilen" bir şeye döner.

Bu bağımlılıklar önerilerle değil, **imkânsız kılınarak** engellenir. Üç bağlayıcı kural:

1. **Çekirdek crate'ler HAL'i göremez.** `core-*` crate'lerinin bağımlılıklarında `hal`, `platform-*` veya `embassy-*` bulunamaz. CI'da bağımlılık grafiği kontrolüyle zorlanır; ihlal build'i kırar.
2. **Zaman argümandır, çağrı değil.** Çekirdek kodda `now()`, `Instant::now()`, `millis()` yasaktır. Zaman `step()` fonksiyonuna parametre olarak girer. SITL'i hızlandırılmış koşmayı ve replay'i mümkün kılan tek kural budur.
3. **Global değiştirilebilir durum yok.** `static mut`, singleton, lazy_static yok. Aynı süreçte iki otopilot örneği yan yana koşabilmelidir (sürü simülasyonu ve paralel CI için gerekli).

**Merkezi sözleşme:**

```rust
pub struct Autopilot { /* tüm durum burada */ }

impl Autopilot {
    pub fn step(&mut self, t: Timestamp, input: &Inputs) -> Outputs;
}
```

`Inputs`: sensör örnekleri, RC kanalları, gelen komutlar, parametre değişiklikleri.
`Outputs`: aktüatör komutları, giden telemetri, log kayıtları, uyum modülü kararları.

Yan etki yok, I/O yok, uyku yok, tahsis yok. Bu sözleşme tutulduğu sürece SITL, HIL ve gerçek uçuş **aynı kodu** çalıştırır; yalnızca `step`'i kimin çağırdığı ve `Inputs`'u kimin doldurduğu değişir.

**Sensör soyutlaması ölçüm seviyesindedir.** Sürücüler bus üzerinde jeneriktir, ama çekirdek `ImuSample` tüketir, `SpiBus` değil:

```
Gerçek uçuş:  SPI → ICM42688 sürücüsü → ImuSample → çekirdek
SITL:         fizik motoru        → ImuSample → çekirdek
HIL:          UART (host'tan)     → ImuSample → çekirdek (gerçek MCU'da)
```

Soyutlama bus seviyesinde kalırsa HIL için sahte SPI cihazı simüle etmek gerekir — kaçınılması gereken bilinen tuzak.

**Workspace düzeni:**

```
crates/
  core-types/        # Timestamp, State, Inputs, Outputs, birimler — sıfır bağımlılık
  core-math/         # SO(3), SE₂(3), kuaterniyon, filtreler
  core-estimator/    # InEKF
  core-control/      # INDI, kaskad, MPC sarmalayıcı
  core-allocation/   # mixer, doyum yönetimi
  core-vehicle/      # Vehicle trait + implementasyonlar
  core-mission/      # waypoint, navigasyon
  core-failsafe/     # durum makinesi
  core-compliance/   # geofence, Remote ID, İHATTYS — yalnızca core-types'a bağımlı
  ─────────────────────────────────  no_std, HAL bağımlılığı YOK, host'ta test edilir
  bus/  params/  log/  board/
  hal/               # yalnızca trait'ler
  drivers/           # hal trait'leri üzerinde jenerik
  platform-embassy/  platform-host/  platform-hil/
  firmware/          # binary — her şeyi bağlayan tek yer
sim/
  physics/           # no_std — hem host hem SIH'te koşar
  vehicles/  sensors/  runner/
scenarios/
  regression/  stress/  golden/
tools/
  logdec/  replay/  paramgen/  sizecheck/  boardlint/
boards/              # kart tanım TOML'ları
mcu/                 # MCU yetenek tabloları
docs/adr/            # mimari karar kayıtları
```

`core-compliance` diğer core crate'lerine bağımlı **olmamalıdır** — böylece SHGM sertifikasyonunda bağımsız analiz edilebilir.

`docs/adr/`: her mimari karar numaralı kısa dosya olarak yazılır (Embassy neden, kontrol döngüsü neden executor dışında, Zephyr neden elendi). Altı ay sonraki "bunu neden böyle yapmıştık" sorusunun cevabı ve sertifikasyonda gereksinim gerekçesi olarak doğrudan kullanılır.

### 6.5 Doğrulama altyapısı — SITL, SIH, HIL, replay

**Dört koşum noktası, tek kod:**

| Mod | Fizik | Çekirdek | Ne test eder |
|---|---|---|---|
| Unit / property | yok | host | Matematik, sınır durumları |
| **SITL** | host | host | Kontrol, görev, failsafe mantığı |
| **SIH** (sim-in-hardware) | MCU | MCU | Zamanlama, bütçe, gerçek zamanlı davranış |
| **HIL** | host | MCU | Sürücüler, kesme yükü, gerçek ESC sinyalleri |
| Uçuş | gerçek | MCU | Her şey |

SIH atlanmamalı: F405 bütçesinde "kod doğru ama döngüye yetişmiyor" hatasını yakalayan tek katman odur. `sim/physics` `no_std` yazılırsa bedava gelir.

**Kayıt/tekrar oynatma (replay) — en yüksek getirili tek karar.**

Şart: log şeması çekirdeği yeniden koşturmaya yetecek kadar **girdi** içermeli. Çoğu proje yalnızca çıktı logluyor (tahmini durum, motor komutları) ve replay yapamıyor. `Inputs`'un tamamı loglanır: ham sensör örnekleri, zaman damgaları, RC, komutlar, parametre değişiklikleri.

Kazanç: her gerçek uçuş bir CI regresyon testine dönüşür; kestirimci değiştiğinde 200 uçuş logu üzerinde etki ölçülür; kaza analizinde "o anda ne düşünüyordu" sorusu kesin cevaplanır.

**Altın log seti:** `scenarios/golden/` altında versiyonlanmış uçuş logları + beklenen çıktı özetleri; her PR'da koşar.

**Determinizm tuzakları** (replay ve golden-log ancak deterministikse çalışır):
- RNG daima tohumlu, tohum log'a yazılır.
- HashMap yerine sıralı yapılar — iterasyon sırası davranışı etkilemesin.
- `f32` aynı işlemler aynı sırada yapılırsa deterministiktir, ancak FMA birleştirmesi ve optimizasyon seviyesi sonucu değiştirebilir → golden karşılaştırması **tolerans bantlı** yapılır, bit-bit eşitlik beklenmez.
- Çekirdekte paralellik yok.

**Senaryolar kod değil, veridir.** TOML/RON dosyaları olarak yazılır:

```toml
[scenario]
name = "gnss_kaybi_rtl_sirasinda"
vehicle = "quad_x_2kg"
wind = { mean = 8.0, gust = 4.0 }

[[events]]
t = 45.0
kind = "sensor_fault"
target = "gnss0"
mode = "dropout"

[[assert]]
within = 3.0
condition = "mode == AltHold"
[[assert]]
condition = "max_tilt_deg < 35"
```

Böylece senaryolar CI'da otomatik sayılır, katkıcılar Rust bilmeden senaryo ekleyebilir ve **arıza enjeksiyonu ilk günden birinci sınıf** olur. Sonradan eklenen arıza enjeksiyonu hiçbir zaman yeterince kapsamlı olmuyor.

**CI kapıları:**

| Kapı | Ne zaman | Kırılırsa |
|---|---|---|
| `cargo test` (host) | Her PR | Red |
| Bağımlılık grafiği (core → HAL yok) | Her PR | Red |
| F405 boyut bütçesi | Her PR | Red |
| No-alloc doğrulaması | Her PR | Red |
| `boardlint` (tüm kart tanımları) | Her PR | Red |
| Regresyon senaryoları | Her PR | Red |
| Golden log replay | Her PR | Red |
| Stres senaryoları (binlerce koşu, rastgele tohum) | Gecelik | Uyarı |
| SIH zamanlama testi | Gecelik | Uyarı |
| HIL tezgâhı | Sürüm öncesi | Blok |

### 6.6 Genişletilebilirlik — üç eksen, üç maliyet

| Eksen | Hedef maliyet | Çıktı |
|---|---|---|
| Yeni FCU (mevcut MCU + mevcut sensör) | **Saatler**, kod yok, derleme yok | Tek TOML dosyası |
| Yeni sensör | **1–3 gün** | Sürücü modülü + manifest satırı |
| Yeni MCU ailesi | **2–4 hafta** | Platform crate'i + uygunluk testini geçmek |

Bu hedefler tutmuyorsa mekanizma yanlıştır.

**Dispatch stratejisi: enum, vtable değil.**

Runtime konfigürasyon ile no-alloc'ı bağdaştırmanın yolu enum dispatch'tir. `Box<dyn Imu>` heap gerektirir (elenir); `&'static mut dyn Imu` vtable üzerinden dolaylı çağrı yapar ve WCET analizini zorlaştırır. Derlemeye giren tüm sürücüler bir enum'un varyantı olur: tahsis yok, vtable yok, çağrı statik çözülür, denetçiye gösterilebilir.

Enum elle yazılmaz; `build.rs` bir manifest dosyasından üretir:

```toml
# drivers/manifest.toml
[[imu]]
id     = "icm42688p"
module = "drivers::imu::icm42688p"
bus    = "spi"
tier   = 0            # varsayılan F405 paketine girer
```

`build.rs` bundan `ImuDevice` enum'unu, `create()` fabrikasını ve `impl Imu for ImuDevice` match bloklarını üretir. Sürücü eklemek = modülü yazmak + manifest'e üç satır.

**Yeni FCU eklemek — üç seviye doğrulama**

Tek çıktı bir TOML, ama doğrulama olmadan bu sistem çöp toplar:

1. **Şema (CI, offline):** alanlar geçerli mi, pin isimleri tanımlı mı, referans verilen bus var mı, sensör `id`'si manifest'te mevcut mu.
2. **Kaynak çakışması (CI, offline):** STM32'de asıl acı burada. Aynı pin iki yerde mi, motor çıkışları hangi timer/kanala düşüyor, aynı DMA stream'ini iki periferik mi istiyor, seçilen SPI o pinlerde alternate function olarak var mı. Bu, MCU başına bir **yetenek tablosu** gerektirir:

```toml
# mcu/stm32f405.toml   (veri sayfasından bir kez çıkarılır)
[pin.PA5]
af = { spi1_sck = 5, tim2_ch1 = 1 }
[dma.spi1_rx]
options = [ { stream = 0, channel = 3 }, { stream = 2, channel = 3 } ]
```

`tools/boardlint` kart TOML'unu bu tabloyla çakıştırır ve **tüm kart tanımları her PR'da lint'lenir** — bir MCU tablosu düzeltildiğinde bozulan eski kartlar anında görünür.

3. **Açılışta doğrulama:** firmware boot'ta gerekli sürücünün bu binary'de derli olup olmadığını ve sensörün WHO_AM_I cevabını kontrol eder. Sessizce başarısız olmaz; GCS'te okunabilir hata mesajı üretir.

**Kabul kuralı:** kart PR'ı yalnızca TOML + "bu kartta test edildi" beyanı içerir. Kod değişikliği gerektiren bir kart, ya yeni sensör ya yeni MCU demektir; ayrı iş kalemine ayrılır. Bu kural katı tutulmalı — en çok buradan kaçak olur.

**Yeni sensör eklemek**

```rust
pub trait Imu {
    fn init(&mut self, bus: &mut impl SpiBus) -> Result<(), DriverError>;
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, ImuError>;
    fn caps(&self) -> ImuCaps;   // örnekleme hızı, aralık, dahili filtre
}
```

**Donanımsız test — kritik parça.** Sürücü, bus işlem izi (transaction trace) ile test edilir:

```
tests/traces/icm42688p_init.trace
  > W 0x76 0x00          # bank select
  > R 0x75 -> 0x47       # WHO_AM_I
```

Sahte bir `SpiBus` bu izi oynatır; sürücü beklenmeyen bir işlem yaparsa test kırılır. İzler gerçek donanımdan bir kez kaydedilir (logic analyzer veya enstrümante bus katmanı), sonra kalıcı regresyon testi olur.

Yanına **sensör davranış modeli** gelir (`sim/sensors/`): gürültü, bias kayması, ölçek hatası, kuantalama, gecikme, dropout.

**Kabul kriteri:** izleme testi + davranış modeli + manifest satırı + en az bir kart tanımında kullanım. Biri eksikse merge edilmez.

**Yeni MCU ailesi eklemek — uygunluk test paketi**

Portlamanın "bitti mi?" sorusu hisle değil ölçümle cevaplanır. `hal-conformance` ayrı bir firmware binary'sidir, hedefte koşar ve rapor üretir:

| Test | Ölçtüğü |
|---|---|
| Monotonik saat | Sapma, çözünürlük, taşma davranışı |
| Kesme gecikmesi | Min / ort / maks, jitter |
| SPI DMA | Verim, tamamlanma bildirimi, hata yolu |
| I2C | Clock stretching, NACK, bus kurtarma |
| UART DMA | Kayıpsız yüksek hızlı rx, idle-line tespiti |
| PWM / DShot | Zamanlama doğruluğu |
| Flash yazma | Süre, kesme kilitleme süresi |
| Kritik bölüm | Maks kesme kapalı kalma süresi |

Port ancak bu paketi tanımlı eşiklerle geçerse "desteklenen" sayılır. Geçmeyen port `experimental` etiketiyle merge edilebilir ama kart tanımları ona bağlanamaz.

**Port kontrol listesi:** (1) `svd2rust` ile PAC üretimi — otomatik, (2) clock ağacı kurulumu — en zahmetli kısım, (3) HAL trait implementasyonu — 8 trait / ~40 fonksiyon, (4) linker script + bellek haritası + vektör tablosu, (5) bootloader/DFU, (6) `mcu/<isim>.toml` yetenek tablosu, (7) uygunluk paketini geçmek, (8) en az bir gerçek kart + uçuş.

**Tier 0'da paket problemi**

F405'e 40 sürücü sığmaz; enum dispatch derlemeye giren her sürücüyü binary'e koyar. İki katmanlı çözüm:

- **Varsayılan paketler:** `tier = 0` işaretli sürücüler (en yaygın 6–8 IMU, 4 baro, 3 mag, 2 GNSS protokolü) standart F405 binary'sine girer. Kullanıcıların çoğunluğu bunu indirir, kart TOML'unu yükler, biter.
- **Özel yapı:** kart TOML'undan gerekli sürücüler okunarak yalnızca onlar derlenir. Başlangıçta yerel (`cargo make firmware --board X`), Faz 2'de bulut derleme servisi.

Manifest'teki `tier` alanı bu seçimi veriyle yönetir; kod değişmez.

### 6.7 Destek seviyeleri ve bakım yönetişimi

Katkı sistemi açıldığı an bakım yükü patlar. Seviyeler baştan tanımlanır ve her kart / sürücü / port dosyasında `support` ve `maintainer` alanları bulunur:

| Seviye | Şart | Söz |
|---|---|---|
| **Core** | Ekip test ediyor, HIL tezgâhında var | Regresyon garantisi, sürümü bloklar |
| **Community** | Uygunluk / izleme testleri geçiyor, bakımcısı var | CI'da derlenir, kırılırsa bakımcıya bildirilir |
| **Experimental** | Derleniyor, test eksik | Uyarıyla dağıtılır, sürümü bloklamaz |
| **Deprecated** | 12 ay bakımsız | Bir sürüm uyarı, sonra çıkarılır |

Bu olmadan üç yıl sonra kimsenin sahiplenmediği onlarca kart tanımıyla kalırsınız — ArduPilot'un bugün yaşadığı sorunun tam olarak kaynağı budur.

---

## 7. Yol Haritası

### Faz 0 — Temel (0–3 ay)

**Hedef:** İlk gerçek algoritma yazılmadan önce, onu test edecek ve tekrar oynatacak altyapıyı kurmak.

**Sıra bağlayıcıdır.** Ters çevrildiğinde altyapı hiçbir zaman geri dönüp yazılmıyor:

1. Depo yapısı, lisans başlıkları, SPDX politikası (bkz. Bölüm 8).
2. CLA altyapısı ve TÜRKPATENT marka başvurusu.
3. `core-types`: `Timestamp`, `Inputs`, `Outputs`, birimler.
4. `Autopilot::step()` sözleşmesi — boş iskelet.
5. Platform katmanı sınırı; HAL trait'lerinin tanımı (kod değil, **arayüz sözleşmesi**).
6. `sim/physics` + `sim/runner` — lockstep, hızlandırılmış zaman, `no_std`.
7. Log şeması (girdi-tam) + `tools/logdec` + `tools/replay`.
8. Senaryo formatı ve koşucusu; ilk arıza enjeksiyon senaryoları.
9. Kart tanım formatı + `mcu/stm32f405.toml` yetenek tablosu + `tools/boardlint`.
10. Sürücü manifest'i ve `build.rs` enum üretici iskeleti.
11. CI kapılarının tamamı (bkz. 6.5 tablosu).
12. **Ancak bundan sonra** InEKF'e başlanır — önce host tarafında, `std` ile.

**Kapı:** F405'te derlenen boş firmware, ölçülmüş taban flash/RAM tüketimi, çalışan boyut bütçesi kapısı, SITL'de doğrulanmış InEKF, lint'lenen ilk kart tanımı.

### Faz 1 — İlk uçuş (3–9 ay)

- HAL: STM32F4 portu.
- Sürücüler: ICM-42688P, BMP280/DPS310, u-blox GNSS, SBUS/CRSF, DShot.
- InEKF çekirdeği (indirgenmiş) — önce SITL'de, sonra kayıt oynatma (log replay) ile doğrulama.
- INDI attitude kontrolcüsü.
- Quadrotor araç eklentisi.
- MAVLink 2 + QGroundControl uyumluluğu.
- Uyum modülü v1: geofence (fiilen engelleyen), temel Remote ID.
- İkili loglama + host tarafı çözücü.

**Kapı:** F405 kartında stabilize + pozisyon tutma uçuşu; 20 saat kümülatif uçuş; flash bütçesinin altında.

### Faz 2 — Çok araçlılık ve topluluk (9–18 ay)

- Rover eklentisi (Ackermann + diferansiyel) — **soyutlamanın gerçek sınavı burada.**
- USV eklentisi; InEKF'e dalga/su akıntısı ölçüm modeli.
- Sabit kanat + VTOL geçiş.
- H7 portu → Tier 1 profili; tam InEKF; TinyMPC entegrasyonu.
- Kart tanımlarının topluluk katkısıyla çoğalması (hedef: 20+ kart, 3 MCU ailesi).
- Kendi konfigüratörü (masaüstü, Tauri/Rust).
- Görev/waypoint sistemi, failsafe matrisi.
- Akademik yayın: "Tek kestirim çekirdeğiyle hava-kara-deniz otonomisi" — üniversite iş birliği ile.

**Kapı:** Üç alanda da kanıtlanmış uçuş/sürüş/seyir; 100+ aktif kullanıcı; dış katkı ile eklenmiş en az 5 kart.

### Faz 3 — Sertifikasyon ve ticarileşme (18–36 ay)

- SHGM yazılım sertifikasyon testlerine başvuru ve geçiş.
- İHATTYS entegrasyonunun tamamlanması.
- Ferrocene'e geçiş; gereksinim izlenebilirliği (requirements traceability) altyapısı; DO-178C DAL C "hazır" seviyesi.
- Yapısal kapsam analizi (MC/DC), statik analiz, HIL test tezgâhı.
- Ticari lisans programının başlatılması.
- Referans donanım kartı (opsiyonel, talep varsa).

**Kapı:** İlk ödeyen ticari lisans müşterisi; SHGM sertifikasyonu.

---

## 8. Lisans ve Fikri Mülkiyet Mimarisi

Bu bölüm, hedefinizin ("lisansı bende olacak") gerçekleşmesi için en kritik kısım. Teknik hatalar düzeltilebilir; lisans hataları düzeltilemez.

### 8.1 Temiz başlangıç zorunluluğu

- **ArduPilot kodundan hiçbir satır alınamaz.** GPLv3 türev eser telifi onlarda kalır ve çift lisans imkânsız hale gelir.
- **PX4 kodundan (BSD-3) alınabilir ama alınmamalı.** Alınırsa o parçaların telifi sizde olmaz ve BSD atıf yükümlülüğü kalıcı olarak taşınır.
- Her ikisi de **yalnızca referans mimari olarak okunmalı.** Ekip için yazılı bir "temiz oda" politikası yazın: kim hangi kaynağı okudu, ne yazdı — kayıt tutun.
- Üçüncü taraf bağımlılıklarında yalnızca **MIT / Apache-2.0 / BSD** kabul edin. Bir SPDX tarayıcısını CI'a koyun; GPL/LGPL/AGPL bağımlılık girerse build kırılsın.

### 8.2 Depo ve lisans katmanları

| Depo | Lisans | Gerekçe |
|---|---|---|
| `core-firmware` | **GPLv3 + ticari** (çift lisans) | Asıl değer; ticari lisansın konusu |
| `hal-traits`, `mavlink-types`, `board-defs` | **Apache-2.0** | Arayüz katmanı; eklenti ve GCS yazarları copyleft korkusu yaşamasın |
| `configurator` (GCS) | **Apache-2.0** | Yaygınlaşma önceliği |
| `sitl` / test araçları | **Apache-2.0** | Akademik kullanım kolaylığı |
| `board-configs` | **CC0 / Apache-2.0** | Üreticilerin kart eklemesini sürtünmesiz kılmak |

**Neden bu ayrım:** GPLv3 çekirdeğe eklenti bağlamak türev eser sayılır. Arayüz katmanını permissive tutmak, eklenti ekosistemini mümkün kılar. Bunu netleştirmek için çekirdeğe açık bir **bağlama istisnası (linking exception)** metni ekleyin — belirsizlik ticari müşteriyi kaçırır.

### 8.3 CLA — Türkiye hukuku özelinde

Çift lisansın taşıyıcı duvarı telif konsolidasyonudur. CLA'sız bir proje, **her katkıcıya veto hakkı vermiş** demektir.

Türkiye'de FSEK çerçevesinde dikkat edilmesi gerekenler:

- **Mali haklar yazılı sözleşmeyle devredilebilir**; devredilen hakların tek tek sayılması gerekir (işleme, çoğaltma, yayma, temsil, umuma iletim).
- **Manevi haklar devredilemez** — ama kullanım yetkisi devredilebilir. CLA metni bunu doğru kurgulamalı.
- Bu nedenle "copyright assignment" yerine **geniş kapsamlı, geri alınamaz, alt lisans verilebilir, dünya çapında, süresiz kullanım hakkı devri** modeli (Apache ICLA benzeri, artı yeniden lisanslama yetkisi) Türkiye için daha sağlam.
- Mutlaka bir fikri mülkiyet avukatına yazdırın. Şablon kopyalamayın.

**Uygulama:** CLA-assistant tipi bir bot ile her PR'da imza zorunlu. **İlk PR'dan itibaren.** Sonradan geriye dönük toplamak pratikte imkânsız.

### 8.4 Marka

Pratikte kodunuzdan çok **isim sizi korur.**

- TÜRKPATENT: Sınıf 9 (yazılım) + Sınıf 42 (yazılım hizmetleri).
- Ardından EUIPO ve USPTO (Madrid Protokolü üzerinden).
- Bir **marka kullanım politikası** yayımlayın: fork'lar kodu kullanabilir ama isminizi kullanamaz. Bu, ArduPilot ve Betaflight'ın da uyguladığı standart yaklaşımdır.

### 8.5 GPLv3'ün anti-tivoization tuzağı — ve neden bu bir özellik

GPLv3'ün 6. maddesi, "User Product" (tüketici ürünü) ile dağıtılan yazılımda **kurulum bilgisi** (Installation Information) sağlanmasını şart koşar: kullanıcı, değiştirilmiş firmware'i cihaza yükleyebilmelidir.

- Hobi kartları için sorun yok — zaten flash edilebiliyorlar.
- Tüketiciye satılan kapalı bir drone için ciddi yük.
- Endüstriyel/B2B ürünlerin "User Product" sayılıp sayılmayacağı tartışmalı — belirsizliğin kendisi hukuk departmanlarını ürkütür.

**Bu bir kusur değil, iş modelinin motorudur.** Ticari lisans tam olarak bu belirsizliği satın alır.

### 8.6 Katkıcı algısını yönetmek

Çift lisansın bilinen maliyeti: katkıcılar "sahip ikinci lisansı kullanabiliyor, ben kullanamıyorum, ikinci sınıfım" hisseder. Karşı önlemler:

- Şeffaf yönetişim: teknik yol haritası kararları açık, ticari kararlar ayrı.
- Katkıcı tanınırlığı: CONTRIBUTORS dosyası, sürüm notlarında isim.
- Ticari gelirin bir kısmını topluluk fonuna aktarma taahhüdü (ArduPilot'un öneri temelli fon modeli iyi bir örnek).
- Ne olursa olsun **asla lisans değiştirme.** GPLv3 sözü verildiyse GPLv3 kalır.

---

## 9. İş Modeli

### 9.1 Gelir akışları (öncelik sırasıyla)

**1. Ticari lisans (çekirdek)**
- Müşteri: kaynak açamayan entegratörler, savunma yüklenicileri, tüketici ürünü üreticileri.
- Fiyatlama: ürün başına yıllık lisans veya tek seferlik + bakım. Tipik aralık: cihaz başına 5–50 $ (hacme göre) veya proje başına 25–150 k$.
- Bu, GPLv3'ün doğrudan ürünüdür.

**2. SHGM sertifikasyon uyumu (Türkiye'ye özel, zamanlı)**
- 31 Temmuz 2027 son tarihi olan zorunlu bir ihtiyaç.
- "Sertifikalı yazılım + entegrasyon + belgelendirme desteği" paketi.
- Mevcut filoların (tarımsal ilaçlama şirketleri, haritalama firmaları) retrofit ihtiyacı.

**3. Mühendislik hizmetleri**
- Özel araç tipi entegrasyonu, yeni MCU portu, sensör sürücüsü.
- Erken dönemde nakit akışının ana kaynağı olacaktır. Buna hazırlıklı olun.

**4. Sertifikasyon paketi**
- DO-178C / SHGM artefaktları: gereksinim izlenebilirlik matrisi, test kanıtları, yapısal kapsam raporları.
- Yüksek marjlı, tekrarlanabilir ürün.

**5. Referans donanım (opsiyonel, geç)**
- Marj düşük, sermaye ihtiyacı yüksek. Yalnızca talep kanıtlandıysa.

### 9.2 Yapmamanız gerekenler

- **SaaS/bulut filo yönetimi ile başlamayın.** Farklı bir şirket kurmak demektir; odağı böler.
- **Donanım üretimine erken girmeyin.** Tedarik zinciri sizi yer.
- **Savunma pazarına erken girmeyin.** İhracat kontrolü, güvenlik soruşturması ve satın alma döngüleri küçük ekibi boğar. Faz 3'ten önce değil.

---

## 10. Ekip ve Kaynak

### Minimum çekirdek (Faz 1)

| Rol | Kritiklik | Not |
|---|---|---|
| Gömülü sistem mühendisi (Rust) | Zorunlu | HAL, sürücüler, zamanlama |
| Kontrol/kestirim mühendisi | Zorunlu | InEKF, INDI, sistem tanılama |
| Test/altyapı mühendisi | Yüksek | SITL, CI, HIL — bu rol atlanırsa proje çöker |
| Uçuş test pilotu | Orta | Yarı zamanlı olabilir |

İki kişiyle başlanabilir ama **test altyapısı rolü atlanmamalı.** Bu projede en sık yapılan hata, test altyapısını "sonra" bırakmaktır.

### Bütçe büyüklük mertebesi (Faz 0–2, 18 ay, Türkiye)

Kaba tahmin; kesin rakam değil:

- İnsan kaynağı: 3 kişi × 18 ay → hâkim maliyet kalemi.
- Donanım: 15–25 k$ (çeşitli kartlar, sensörler, 3–4 test aracı, HIL tezgâhı, kaza yedekleri).
- Bulut/CI: yıllık 2–5 k$.
- Hukuk (CLA, marka, lisans metinleri): 10–20 k$.
- Ferrocene ticari lisansı: Faz 3'te, ayrı kalem.

Finansman seçenekleri: TÜBİTAK 1507/1501, KOSGEB Ar-Ge desteği, TEKNOFEST bağlantılı programlar, teknokent muafiyetleri. Erken aşamada mühendislik hizmetleriyle kendini finanse etme (bootstrapping) en gerçekçi yol.

---

## 11. Riskler ve Karşı Önlemler

| Risk | Olasılık | Etki | Karşı önlem |
|---|---|---|---|
| Kapsam patlaması (üç alan aynı anda) | Yüksek | Kritik | Faz kapıları katı; Faz 1 bitmeden Faz 2'ye geçilmez |
| F405 bütçesinin aşılması | Yüksek | Yüksek | CI boyut kapısı ilk günden; ihlal = PR reddi |
| Rust geliştirici bulamama | Orta | Yüksek | Üniversite iş birliği; mükemmel doküman; küçük "good first issue" havuzu |
| ArduPilot/PX4'ten farksız algılanma | Orta | Yüksek | InEKF + F405'te MPC + unified target — üçü birden gösterilebilir demo |
| Telif kirlenmesi (kod sızması) | Düşük | Kritik | Temiz oda politikası + SPDX CI taraması + katkıcı beyanı |
| CLA'nın geç kurulması | Orta | Kritik | Faz 0'da, ilk PR'dan önce |
| SHGM sertifikasyon kriterlerinin beklenenden ağır olması | Orta | Yüksek | Erken SHGM teması; taslak sürecine görüş bildirme; uyum modülünü izole tutma |
| NexusFlight benzeri rakibin öne geçmesi | Orta | Orta | Onlar hobi/FPV odaklı; siz otonomi + çok alan + sertifikasyonda farklılaşın |
| Topluluk çift lisansa tepki | Orta | Orta | Şeffaf yönetişim, permissive arayüz katmanı, gelir paylaşım taahhüdü |
| Kaza / can-mal kaybı | Düşük | Kritik | Sigorta, kontrollü test sahası, konservatif failsafe varsayılanları |
| Embassy kırıcı sürüm değişikliği (1.0 öncesi) | Yüksek | Orta | Git revizyonuna pin + `Cargo.lock` commit; yükseltme planlı iş kalemi, asla otomatik |
| Async executor'ın WCET analizini engellemesi | Orta | Yüksek | Kontrol döngüsü executor dışında (6.1); Faz 1 sonunda ölçüm yetersizse RTIC'e geçiş |
| TinyMPC'nin C kökeninin sertifikasyonda ek kanıt yükü doğurması | Orta | Orta | Faz 3 öncesi ADMM çekirdeğinin Rust'a portu planlı iş kalemi |
| Çekirdeğe zaman/donanım/global durum bağımlılığı sızması | Yüksek | Kritik | 6.4'teki üç kural CI'da zorlanır; öneri değil, build kapısı |
| SITL ile uçuş davranışının ayrışması | Orta | Kritik | Tek `step()` sözleşmesi; girdi-tam log + golden replay |
| Kart tanımlarının kod değişikliğine kaçması | Yüksek | Orta | `boardlint` her PR'da; kod gerektiren kart ayrı iş kalemine ayrılır |
| Bakımsız kart/sürücü birikmesi | Yüksek | Orta | Destek seviyeleri + `maintainer` alanı + 12 ay deprecation kuralı |
| Tier 0 binary'sine sürücü şişmesi | Orta | Yüksek | `tier` alanı ile varsayılan paket; özel yapı yolu Faz 2'de bulut derleme |

---

## 12. İlk 90 Gün — Somut Eylem Listesi

**Hafta 1–2**
- [ ] Fikri mülkiyet avukatıyla görüşme: CLA modeli (FSEK uyumlu), çift lisans yapısı, ticari lisans şablonu.
- [ ] Marka adı belirleme ve TÜRKPATENT ön araştırması.
- [ ] Temiz oda politikasının yazılması ve ekipçe imzalanması.

**Hafta 3–4**
- [ ] Depo yapısının kurulması, lisans başlıkları, SPDX politikası.
- [ ] CLA botunun devreye alınması.
- [ ] `hal-traits` arayüz sözleşmesinin yazılması (kod değil, imzalar ve doküman).
- [ ] **Platform katmanı sınırının tanımlanması:** çekirdeğin kullanacağı `Timestamp`, `Scheduler`, `Bus` tipleri — Embassy tiplerinden bağımsız.
- [ ] **Ferrocene ↔ Embassy uyum doğrulaması:** Embassy'nin ihtiyaç duyduğu dil özellikleri nitelendirilmiş Ferrocene sürümünde var mı? (Faz 3'te değil, şimdi.)

**Hafta 5–8**
- [ ] `core-types` ve `Autopilot::step()` sözleşmesinin yazılması (boş iskelet).
- [ ] `sim/physics` + `sim/runner`: rijit cisim + IMU/GNSS/baro modelleri, lockstep, hızlandırılmış zaman.
- [ ] **Girdi-tam log şeması** + `tools/logdec` + `tools/replay`.
- [ ] Senaryo formatı ve koşucusu; ilk arıza enjeksiyon senaryoları.
- [ ] Statik mesaj bus'ın yazılması ve host'ta test edilmesi.

**Hafta 9–10 (ek)**
- [ ] Kart tanım formatı, `mcu/stm32f405.toml` yetenek tablosu, `tools/boardlint`.
- [ ] Sürücü manifest'i ve `build.rs` enum üretici iskeleti.
- [ ] InEKF'in **önce host tarafında** (std ile) yazılıp SITL'de doğrulanması — çekirdeğin RTOS-bağımsızlığı burada sınanır.

**Hafta 9–12**
- [ ] STM32F405 HAL portunun başlangıcı (clock, GPIO, UART, SPI, timer).
- [ ] CI: matris derleme + F405 boyut bütçesi kapısı + no-alloc doğrulaması.
- [ ] Boş firmware'in F405'te çalıştırılması ve taban tüketiminin ölçülmesi.
- [ ] SHGM ile ilk temas: yazılım sertifikasyon testlerinin kapsamı hakkında bilgi talebi.

**90. gün kapısı:** F405'te çalışan bir iskelet, ölçülmüş bütçe, doğrulanmış InEKF (simülasyonda), imzalanmış CLA altyapısı, başvurulmuş marka.

---

## 13. Kaynaklar

**Pazar**
- Research and Markets — Drone Flight Controller System Market Report 2026
- Drone Intelligence — Drone Autopilot Market 2026 Forecast
- Straits Research / Business Research Insights — USV Market 2026–2035

**Regülasyon**
- SHGM — İnsansız Hava Aracı Sistemleri Talimatı (SHT-İHA), Temmuz 2026
  `https://web.shgm.gov.tr/tr/genel-duyurular/7645-insansiz-hava-araci-sistemleri-talimati-sht-iha-yayimlanmistir`
- FAA Docket FAA-2025-1908 — Part 108 NPRM
- AB Regulation 2021/821 — Dual-use, General Software Note

**Bilimsel**
- Barrau & Bonnabel — Invariant Extended Kalman Filter (temel teori)
- "Semi-Aerodynamic Model Aided Invariant Kalman Filtering for UAV Full-State Estimation", arXiv:2310.01844
- "Invariant Extended Kalman Filter for Autonomous Surface Vessels with Partial Orientation Measurements", arXiv:2506.10850
- Smeur, Chu, de Croon — Adaptive INDI for Attitude Control of MAVs, JGCD
- "Cascaded INDI Control for MAV Disturbance Rejection", arXiv:1701.07254
- Chinese Journal of Aeronautics, Kasım 2025 — INDI Survey Part I & II
- Nguyen, Schoedel, Manchester et al. — TinyMPC, arXiv:2310.16985 (ICRA 2024 Best Paper)
- Mahajan et al. — Conic-TinyMPC, ICRA 2026
- Kaufmann et al. — Champion-level drone racing using deep RL, Nature 2023
- SkyDreamer, arXiv:2510.14783

**Araçlar**
- Ferrocene — `https://ferrocene.dev/` (TÜV SÜD nitelendirilmiş Rust, DO-178C DAL C desteği)
- TinyMPC — `https://tinympc.org/` (MIT)
- Betaflight Unified Targets — `https://github.com/betaflight/unified-targets`
