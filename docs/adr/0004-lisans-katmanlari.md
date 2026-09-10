# ADR-0004: İki lisans katmanı: GPLv3 çekirdek, Apache-2.0 arayüz

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
İş modeli GPLv3 + ticari çift lisansa dayanıyor; bu ancak telif tek elde
toplanırsa mümkündür (bkz. docs/lisanslama.md ve CLA). Aynı zamanda eklenti,
yer istasyonu ve kart tanımı katkılarının copyleft korkusuyla engellenmemesi
gerekiyor.

## Karar
Depo içinde iki lisans katmanı bulunur:

| Kapsam | Lisans |
|---|---|
| crates/core-*, bus, params, log, drivers, platform-*, firmware | GPL-3.0-or-later (+ ticari) |
| crates/hal, crates/board, sim/*, tools/*, boards/*, mcu/* | Apache-2.0 |

Her kaynak dosya bir SPDX başlığı taşır; her Cargo.toml license alanını
doldurur. Üçüncü taraf bağımlılıklarda yalnızca MIT / Apache-2.0 / BSD kabul
edilir; GPL/LGPL/AGPL bağımlılık girerse CI build'i kırar.

## Sonuçlar
- Arayüz katmanı permissive olduğu için eklenti ve GCS ekosistemi mümkün.
- Çekirdek GPLv3 kaldığı için ticari lisansın satacağı bir şey vardır.
- Kart tanımları için ayrıca CC0 kullanılmaz: tek permissive lisans yönetmek
  daha basit ve CLA veri katkısını zaten kapsıyor.
- GPLv3 madde 6 (anti-tivoization) tüketici ürünlerinde kurulum bilgisi
  zorunluluğu doğurur. **Bu bir kusur değil, iş modelinin motorudur;** ticari
  lisans tam olarak bu belirsizliği satın alır.
- **Asla lisans değiştirilmez.** GPLv3 sözü verildiyse GPLv3 kalır.
