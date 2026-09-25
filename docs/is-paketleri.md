# İş paketleri panosu

Planın (`docs/plan/otopilot-proje-plani.md`) Faz 0 maddeleri uygulanabilir iş
paketlerine bölünmüştür. **Bu dosya projenin tek doğruluk kaynağıdır:** bir
paketin durumu burada güncellenmeden kapatılmış sayılmaz.

Paket sırası bağlayıcıdır (plan §7): altyapı önce, algoritma sonra. Ters
çevrildiğinde altyapı hiçbir zaman geri dönüp yazılmıyor.

## Faz 0 — Temel

| # | Paket | Durum | Çıktı |
|---|---|---|---|
| A0 | Depo iskeleti, lisans katmanları, ADR'ler | **bitti** | 26 crate'lik workspace, ADR-0001..0009, SPDX politikası, F405'te derlenen boş firmware (flash 1148 B / RAM 0 B) |
| A1 | `core-types`: zaman, birimler, `Inputs`/`Outputs` | **bitti** | 14 modül, 54 test, `no_std` + thumbv7em doğrulandı |
| A2 | `Autopilot::step()` sözleşmesi (iskelet) | **bitti** | Yeni `core-autopilot` crate'i, 13 test; firmware'e bağlı, flash 3284 B / statik RAM 0 B |
| A3 | HAL trait yüzeyi (8 trait / ~40 fonksiyon) | sırada | `crates/hal`: Clock, Gpio, SerialPort, SpiBus, I2cBus, PwmOut, Storage, Rng+UniqueId |
| A4 | Statik mesaj bus | bekliyor | Derleme zamanı pub/sub, sabit ring buffer, ~300-500 satır |
| A5 | `sim/physics` + `sim/runner` | bekliyor | Rijit cisim, lockstep, hızlandırılmış zaman, `no_std` (SIH için şart) |
| A6 | Girdi-tam log şeması + `logdec` + `replay` | bekliyor | ADR-0006: `Inputs`'un tamamı loglanır |
| A7 | Senaryo formatı + koşucu + arıza enjeksiyonu | bekliyor | TOML senaryolar, Rust bilmeden katkı |
| A8 | Kart tanımı + `mcu/stm32f405.toml` + `boardlint` | bekliyor | ADR-0008 üç seviyeli doğrulama |
| A9 | Sürücü manifesti + `build.rs` enum üretici | bekliyor | ADR-0007 enum dispatch |
| A10 | CI kapıları | bekliyor | Plan §6.5 tablosunun tamamı |
| A11 | `core-math` + InEKF (host'ta, SITL doğrulamalı) | bekliyor | Faz 0'ın son maddesi: altyapı bitmeden başlanmaz |

**Faz 0 kapısı:** F405'te derlenen boş firmware ✔, ölçülmüş taban bütçe ✔,
çalışan boyut bütçesi kapısı (A10), SITL'de doğrulanmış InEKF (A11), lint'lenen
ilk kart tanımı (A8).

## Boyut ölçüm geçmişi (F405, release, `opt-level = "z"`, LTO)

| Paket | Flash | Statik RAM | Not |
|---|---|---|---|
| A0 | 1148 B | 0 B | Boş firmware (vector table 1024 + text 124) |
| A2 | 3284 B | 0 B | `Autopilot::step()` bağlı (text 2244 + rodata 16); `Autopilot` yığında |

Bütçe: 1 MB flash / 128 KB SRAM. Ölçüm her pakette tekrarlanır; A10'da bu
tablo CI kapısına dönüşür.

## A2 notları

- `Autopilot::step()` kestirimci olmadan dürüst davranır: arm ve uçuş komutları
  `EstimatorNotReady` ile reddedilir, aktüatörler daima güvenli durumdadır.
  Katmanlar eklendikçe yalnızca bu reddin koşulu daralır.
- Parametre tablosu yok: değişiklikler `ParamRejected` üretir (sessizce
  yutulmaz). Tablo A6 log şemasıyla birlikte gelecek.
- Firmware döngüsündeki yapay zaman **geçicidir** (Faz 1'de timer kesmesine
  taşınacak, ADR-0002); firmware şu hâliyle kart üstünde anlamlı bir iş yapmaz.

## Bana kapalı, proje sahibine ait paketler

Bunlar kod işi değildir ve yazılım tarafından tamamlanamaz. Kod tarafındaki
yerleri hazırlanmıştır (dosya ve politika iskeletleri mevcut).

| Paket | Neden dışarıda | Hazırlanan yer |
|---|---|---|
| CLA metninin FSEK uyumlu yazdırılması | Fikri mülkiyet avukatı gerekir; şablon kopyalanmayacak | `CONTRIBUTING.md` (gereksinimler yazılı) |
| Bağlama istisnası (linking exception) metni | Aynı | `docs/lisanslama.md` §5 |
| TÜRKPATENT marka başvurusu (Sınıf 9 + 42) | Resmî başvuru | `docs/lisanslama.md` §6 |
| SHGM ile ilk temas, sertifikasyon test kapsamı sorgusu | Kurumsal yazışma | `core-compliance` izole tutuldu |
| Gerçek F405 kartında flash ve uçuş testi | Fiziksel donanım | `crates/firmware` derleniyor, flash edilmeye hazır |
| HIL test tezgâhı kurulumu | Fiziksel donanım | `crates/platform-hil` iskeleti |
| Ferrocene ticari lisansı | Satın alma; Faz 3 kalemi | `rust-toolchain.toml` pinli, sürüm uyumu izlenebilir |

## Faz 1'e taşınan açık sorular

Bunlar şimdi karara bağlanmaz, ölçümle kapanır:

1. **Embassy WCET'i yeterli mi?** Faz 1 sonunda ölçülür; yetersizse RTIC'e
   geçilir (ADR-0002 yedek planı).
2. **Tier 0 sürücü paketi kaç sürücü taşıyabilir?** Boyut kapısı ölçtükçe
   netleşir (ADR-0007).
3. **İHATTYS protokolü** yayımlanmadı; adaptör sınırı çizildi, içi boş.
