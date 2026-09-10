# Katkı rehberi

## Önce: CLA

Katkı gönderebilmek için Katkıcı Lisans Sözleşmesi (CLA) imzalanması gereklidir.
Proje GPLv3 + ticari çift lisansla dağıtılır; bu ancak mali hakların tek elde
toplanmasıyla mümkündür. CLA olmadan bir proje her katkıcıya fiilen veto hakkı
vermiş olur.

**Durum: CLA metni henüz hazır değil.** Türkiye hukuku (FSEK) çerçevesinde
gözetilecek noktalar:

- Mali haklar yazılı sözleşmeyle devredilebilir ve devredilen haklar tek tek
  sayılmalıdır (işleme, çoğaltma, yayma, temsil, umuma iletim).
- Manevi haklar devredilemez; ancak kullanım yetkisi devredilebilir.
- Bu nedenle "copyright assignment" yerine geniş kapsamlı, geri alınamaz, alt
  lisans verilebilir, dünya çapında ve süresiz kullanım hakkı devri modeli
  (Apache ICLA benzeri + yeniden lisanslama yetkisi) tercih edilir.

Metin bir fikri mülkiyet avukatı tarafından yazılacaktır; şablon
kopyalanmayacaktır. CLA botu **ilk PR'dan itibaren** zorunlu olacaktır —
sonradan geriye dönük toplamak pratikte imkânsızdır.

## Temiz oda

[Temiz oda politikası](docs/temiz-oda-politikasi.md) okunmalı ve kabul
edilmelidir. Başka otopilot projelerinden kod kopyalanamaz.

## Katkı türleri ve kabul kriterleri

### Yeni kart tanımı — hedef: saatler, kod yok

PR **yalnızca** `boards/` altında bir TOML dosyası ve "bu kartta test edildi"
beyanı içerir. `boardlint` geçmelidir. Kod değişikliği gerektiren bir kart, ya
yeni sensör ya yeni MCU demektir; ayrı iş kalemine ayrılır. Bu kural katı
tutulur, en çok buradan kaçak olur.

### Yeni sensör sürücüsü — hedef: 1-3 gün

Dördü birden gerekir, biri eksikse merge edilmez:

1. Sürücü modülü (HAL trait'leri üzerinde jenerik).
2. Bus işlem izi testi (`tests/traces/` altında).
3. Sensör davranış modeli (`sim/sensors/`): gürültü, bias, ölçek, gecikme,
   dropout.
4. `crates/drivers/manifest.toml` satırı + en az bir kart tanımında kullanım.

### Yeni MCU ailesi — hedef: 2-4 hafta

Platform crate'i + `mcu/<isim>.toml` yetenek tablosu + `hal-conformance` test
paketini tanımlı eşiklerle geçmek. Geçmeyen port `experimental` etiketiyle merge
edilebilir ama kart tanımları ona bağlanamaz.

### Yeni senaryo

`scenarios/` altına bir TOML dosyası. Rust bilmek gerekmez.

## Destek seviyeleri

Her kart, sürücü ve port dosyası `support` ve `maintainer` alanı taşır:

| Seviye | Şart | Söz |
|---|---|---|
| `core` | Ekip test ediyor, HIL tezgâhında var | Regresyon garantisi, sürümü bloklar |
| `community` | Uygunluk/iz testleri geçiyor, bakımcısı var | CI'da derlenir, kırılırsa bakımcıya bildirilir |
| `experimental` | Derleniyor, test eksik | Uyarıyla dağıtılır, sürümü bloklamaz |
| `deprecated` | 12 ay bakımsız | Bir sürüm uyarı, sonra çıkarılır |

Bu olmadan üç yıl sonra kimsenin sahiplenmediği onlarca kart tanımıyla
kalınır — ArduPilot'un bugün yaşadığı sorunun kaynağı tam olarak budur.

## PR kapıları

Aşağıdakiler kırmızıysa PR merge edilmez: `cargo test`, bağımlılık grafiği
(çekirdek → HAL bağımlılığı yok), F405 boyut bütçesi, no-alloc doğrulaması,
`boardlint`, regresyon senaryoları, golden log replay, SPDX ve lisans taraması.

## Kod stili

```
cargo fmt --all
cargo clippy --all-targets -- -D warnings
```

Çekirdek kodda `f64` kullanılmaz (F405 FPU tek duyarlıklıdır). Çekirdekte
`now()`, `static mut` ve dinamik tahsis yasaktır (ADR-0003).
