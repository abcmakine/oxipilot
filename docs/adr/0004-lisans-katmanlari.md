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
| crates/core-*, bus, params, log, drivers, platform-*, firmware, sim/runner, tools/replay | GPL-3.0-or-later (+ ticari) |
| crates/hal, crates/board, sim/physics, sim/sensors, sim/vehicles, diğer tools/*, boards/*, mcu/* | Apache-2.0 |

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

## Güncelleme — 2026-09-25: çekirdeği çalıştıran araçlar GPL'dir

İlk sürüm sim/* ve tools/* dizinlerini toptan Apache-2.0 saymıştı. Ancak
sim/runner (SITL koşucusu) ve tools/replay (log tekrar oynatıcı) GPL çekirdeği
(core-autopilot) link etmek zorundadır; çekirdeğe bağlanan binary GPL
yükümlülüğü taşır ve Apache olarak dağıtılamaz.

Karar: bu iki crate GPL-3.0-or-later'dır. Çekirdeğe bağlanmayan sim/physics,
sim/sensors ve sim/vehicles Apache-2.0 kalır; akademik kullanıcılar fizik ve
sensör modellerini copyleft'siz kullanabilir. Bedeli: Apache crate'ler GPL
core-types'ı kullanamadığı için simülasyon kendi küçük vektör/kuaterniyon
tiplerini taşır; sim tiplerinden core-types'a dönüşüm GPL sim/runner içinde
yapılır.

Genel kural: **Apache-2.0 bir crate GPL crate'e bağımlı olamaz.** Bir aracın
çekirdeği çalıştırması gerekiyorsa o araç GPL'dir.
