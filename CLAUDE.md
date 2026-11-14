# Oxipilot — çalışma notları

Hava/kara/deniz için tek çekirdekten çalışan Rust otopilot. Rust 1.94 pinli,
hedefler: host (test) + `thumbv7em-none-eabihf` (F405).

## Nereye bakmalı

| Soru | Dosya |
|---|---|
| Ne yapıyoruz, hangi paket sırada | `docs/is-paketleri.md` ← **önce buraya bak** |
| Sistem bugün nasıl çalışıyor (geliştirici kitabı, İngilizce) | `docs/book/` (mdBook; `mdbook serve docs/book`) |
| Bir karar neden böyle verildi | `docs/adr/` (0001..0015) |
| Bütün plan (892 satır, pazar + regülasyon + yol haritası) | `docs/plan/otopilot-proje-plani.md` |
| Lisans hangi crate'te ne | `docs/lisanslama.md` |
| Kod kopyalama kuralları | `docs/temiz-oda-politikasi.md` |
| Çekirdeğin giriş noktası (`Autopilot::step`) | `crates/core-autopilot` |
| Ortak tipler (`Inputs`/`Outputs`, zaman, olaylar) | `crates/core-types` |
| Donanım yüzeyi (port sözleşmesi) | `crates/hal` + ADR-0010 |
| Görevler arası mesajlaşma (platform tarafı; çekirdek görmez) | `crates/bus` |
| Simülasyon (fizik/araç/sensör Apache; koşucu GPL) | `sim/*`, koşucu: `sim/runner` |
| Yer istasyonu (GCS) | ayrı depo `abcmakine/oxideck` (ADR-0011); sözleşme MAVLink 2 |

Planın tamamını her oturumda okumak gerekmez; `docs/is-paketleri.md` + ilgili
ADR yeterlidir.

## Bağlayıcı kurallar (öneri değil, CI kapısı)

1. **Çekirdek HAL'i göremez.** `core-*` crate'lerinin bağımlılık ağacında
   `oxi-hal`, `platform-*`, `embassy-*` bulunamaz (ADR-0003). Ters yönde de:
   Apache-2.0 arayüz crate'leri (`oxi-hal`, `oxi-board`) GPL crate'e bağımlı
   olamaz — HAL bu yüzden `Timestamp` değil `u64` µs kullanır (ADR-0010).
   Çekirdeği çalıştıran araçlar (`sim-runner`, `replay`) bu yüzden GPL'dir;
   `sim-physics`/`sim-sensors`/`sim-vehicles` Apache kalır ve kendi küçük
   vektör tiplerini taşır (ADR-0004 güncellemesi).
2. **Zaman argümandır.** Çekirdekte `now()`, `Instant::now()`, `millis()` yok.
   Zaman `step()`'e parametre girer. `core-types::time` bilinçli olarak bir
   `now()` sunmaz.
3. **Global değiştirilebilir durum yok.** `static mut`, singleton, `lazy_static`
   yok — iki otopilot örneği aynı süreçte yan yana koşabilmeli.
4. **Init sonrası tahsis yok.** `alloc` kullanan crate çekirdeğe girmez.
5. **`f64` yok.** F405 FPU'su tek duyarlıklı. Enlem/boylam tamsayı ölçekli
   (`lat_1e7`).
6. **Çekirdekte panik yok.** Sınır dışı indeks `None` döner, sıfıra bölme
   nötr değer üretir, `NaN` girdi güvenli tarafa çekilir.
7. **F405 boyut bütçesi.** Aşılırsa PR reddedilir. Son ölçüm ve geçmiş:
   `docs/is-paketleri.md` → "Boyut ölçüm geçmişi".
8. **Kontrol döngüsü async değildir** (ADR-0002). Async yalnızca I/O için.

## Komutlar

```
cargo test                                   # host testleri (workspace)
cargo clippy --all-targets -- -D warnings    # lint kapısı
cargo check -p <crate> --target thumbv7em-none-eabihf   # no_std doğrulaması
cd crates/firmware && cargo build --release  # F405 binary
cargo run --release -p fwstamp -- target/flash/oxipilot-f405.bin   # stamp length + CRC (after objcopy)
cargo run --release -p sim-runner -- --alt 10 --duration 3   # SITL
cargo run --release -p sim-runner -- --duration 3 --log target/u.oxl   # SITL + girdi-tam log
cargo run --release -p replay -- target/u.oxl   # logu çekirdekte yeniden koştur
cargo run --release -p msp-bench -- --port COM6 --seconds 20   # Betaflight board sensors into the host core (bench)
cargo run --release -p sim-runner -- --scenario scenarios   # TOML senaryoları (0 geçti / 1 kaldı / 2 geçersiz)
bash tools/ci/kapilar.sh [kapı...]           # CI kapılarının tamamı veya biri
bash tools/ci/kapilar.sh jsbsim              # JSBSim'de uçuş (venv: target/simvenv)
```

Her pakette geliştirici kitabının ilgili sayfası aynı PR'da güncellenir;
parametre sayfası elle yazılmaz: `cargo run -p paramgen -- --write
docs/book/src/reference/parameters.md`. `docs` kapısı ikisini de denetler.

CI (`.github/workflows/ci.yml`) yalnızca bu betiği çağırır; yeni bir kapı
betiğe eklenir, iş akışına bir adım olarak bağlanır.

`crates/firmware` ve `crates/platform-embassy` ana workspace'in **dışındadır**
(farklı hedefe derlenir, `exclude` listesinde).

Boyut ölçümü:

```
llvm-size -A crates/firmware/target/thumbv7em-none-eabihf/release/firmware
# llvm-size: ~/.rustup/toolchains/1.94.0-*/lib/rustlib/*/bin/llvm-size.exe
```

## Kod stili ve dil

- **Everything public-facing is English** (decided 2026-11-10): file/dir/script
  names, identifiers, test names, doc and code comments, `docs/`, ADRs, README,
  commit messages, PR text, log/error strings. Existing Turkish content
  (`kapilar.sh`, test names, comments, docs…) is migrated gradually: no bulk
  pass; translate what you touch or what stands out. Conversation with the owner stays Turkish.
- Her kaynak dosyanın ilk satırı SPDX başlığı: çekirdek `GPL-3.0-or-later`,
  arayüz/araç/veri `Apache-2.0`.
- Birim, alan adının son ekinde: `_rps`, `_mps2`, `_pa`, `_m`, `_mm`, `_1e7`.
  Newtype sarmalayıcı kullanılmıyor (matris matematiğinde sürtünme yaratıyor).
- Çerçeve de alan adında: `_ned` (dünya) veya `_body` (gövde).
- Testler davranışı anlatır, alan atamasını değil: "sıfıra bölme panik etmez",
  "bilinmeyen konum izin değildir".

## Bilinen ortam tuzakları

- Bash heredoc içinde backtick veya çok satırlı markdown kod bloğu ayrıştırma
  hatası veriyor; dosya yazarken Write/Edit kullan.
- `.gitignore`'da `target/` (kök `/target` değil): `crates/firmware/target`
  ayrı bir dizin.
