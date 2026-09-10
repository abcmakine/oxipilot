# Oxipilot

Hava, kara ve deniz araçları için tek çekirdekten çalışan, Rust ile yazılmış
açık kaynak otopilot.

**Durum:** Faz 0 (temel altyapı). Henüz uçmaz. İlk gerçek algoritma yazılmadan
önce onu test edecek ve tekrar oynatacak altyapı kuruluyor; bu sıra bilinçlidir
(bkz. docs/plan altındaki proje planı, Faz 0).

## Neden

- **Tek binary, konfigürasyonla kart desteği.** Yeni uçuş kontrolcüsü eklemek
  bir TOML dosyası yazmaktır; kod değişikliği ve yeniden derleme gerekmez.
- **Kademeli yetenek, tek kod tabanı.** F405'ten Cortex-A'ya kadar aynı kaynak;
  derleme zamanı özellik seçimiyle ölçeklenir. Tier 0 kırpılmış sürüm değildir.
- **Alan-bağımsız çekirdek.** InEKF kestirimci + INDI/MPC kontrolcü. Araç tipi
  yalnızca araç eklentisi katmanında yaşar: quadrotor, sabit kanat, rover, USV.
- **Doğuştan mevzuat uyumlu.** Geofence, Remote ID ve İHATTYS entegrasyonu
  izole, ayrıca doğrulanabilir bir modüldür; kontrol döngüsüne serpiştirilmez.

## Kademeli profiller

| | Tier 0 | Tier 1 | Tier 2 |
|---|---|---|---|
| Hedef | F405/F411 | F7/H7 | Linux / Cortex-A |
| Kestirim | İndirgenmiş InEKF (15 durum) | Tam InEKF | VIO / SLAM füzyonu |
| Kontrol | INDI + kaskad | INDI + TinyMPC | + öğrenilmiş politika |
| Uyum modülü | tam | tam | tam |

## Depo yapısı

    crates/core-*          çekirdek: kestirim, kontrol, tahsis, görev, uyum
                           no_std, HAL bağımlılığı YOK, host'ta test edilir
    crates/hal             yalnızca trait'ler (Apache-2.0)
    crates/drivers         hal trait'leri üzerinde jenerik sürücüler
    crates/platform-*      host / hil / embassy adaptörleri
    crates/firmware        binary: her şeyi bağlayan tek yer
    sim/                   fizik, sensör modelleri, koşucu
    scenarios/             regresyon, stres, golden log setleri
    tools/                 logdec, replay, paramgen, sizecheck, boardlint
    boards/                kart tanım TOML'ları
    mcu/                   MCU yetenek tabloları
    docs/adr/              mimari karar kayıtları

## Bağlayıcı kurallar

Bunlar öneri değil, CI kapısıdır (ADR-0002, ADR-0003):

1. Çekirdek crate'ler HAL'i göremez.
2. Zaman argümandır, çağrı değil: çekirdekte now() yasak.
3. Global değiştirilebilir durum yok; iki otopilot örneği yan yana koşabilir.
4. Init sonrası dinamik bellek tahsisi yok.
5. F405 boyut bütçesi aşılırsa PR reddedilir.

## Geliştirme

    cargo test                      # host testleri
    cargo clippy --all-targets      # lint
    cargo run -p boardlint -- boards/    # kart tanımlarını doğrula
    cd crates/firmware && cargo build --release   # F405 hedefi

Araç zinciri rust-toolchain.toml ile pinlenmiştir; deterministik derleme
golden-log karşılaştırmasının önkoşuludur.

## Lisans

İki katman: çekirdek **GPL-3.0-or-later** (ticari lisans ayrıca mevcuttur),
arayüz ve araç katmanı **Apache-2.0**. Ayrıntı: docs/lisanslama.md ve ADR-0004.

Katkı göndermek için CLA imzası gereklidir (CONTRIBUTING.md).
