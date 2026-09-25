# Lisanslama ve fikri mülkiyet politikası

Teknik hatalar düzeltilebilir; lisans hataları düzeltilemez. Bu dosya bağlayıcı
politikadır. Karar gerekçesi: [ADR-0004](adr/0004-lisans-katmanlari.md).

## 1. Katmanlar

| Kapsam | Lisans | Gerekçe |
|---|---|---|
| `crates/core-*`, `bus`, `params`, `log`, `drivers`, `platform-*`, `firmware` | GPL-3.0-or-later + ticari | Asıl değer; ticari lisansın konusu |
| `sim/runner`, `tools/replay` | GPL-3.0-or-later | Çekirdeği link ederler; çekirdeğe bağlanan binary GPL yükümlülüğü taşır |
| `crates/hal`, `crates/board` | Apache-2.0 | Arayüz katmanı; eklenti yazarları copyleft korkusu yaşamasın |
| `sim/physics`, `sim/sensors`, `sim/vehicles`, diğer `tools/*` | Apache-2.0 | Akademik kullanım ve test kolaylığı |

**Kural:** Apache-2.0 bir crate GPL bir crate'e bağımlı olamaz. Bir aracın
çekirdeği çalıştırması gerekiyorsa o araç GPL'dir (ADR-0004 güncellemesi).
| `boards/*`, `mcu/*` | Apache-2.0 | Üreticilerin kart eklemesini sürtünmesiz kılmak |

Her kaynak dosyanın ilk satırı bir SPDX tanımlayıcısıdır:

```
// SPDX-License-Identifier: GPL-3.0-or-later
```

## 2. Temiz başlangıç: kod alınamayacak kaynaklar

- **ArduPilot kodundan hiçbir satır alınamaz.** GPLv3 türev eser telifi onlarda
  kalır ve çift lisansı imkânsız hale getirir.
- **PX4 kodundan (BSD-3) alınabilir ama alınmaz.** Alınırsa o parçaların telifi
  projede olmaz ve BSD atıf yükümlülüğü kalıcı olarak taşınır.
- Her ikisi de **yalnızca referans mimari olarak** okunur. Bkz.
  [temiz oda politikası](temiz-oda-politikasi.md).

## 3. Üçüncü taraf bağımlılıklar

Kabul edilen: MIT, Apache-2.0, BSD-2/3, Unicode, Zlib, ISC.
Reddedilen: GPL, LGPL, AGPL, MPL ve tüm ticari-kısıtlı lisanslar.

Bu kural CI'da taranır. Bir GPL/LGPL bağımlılık girerse build kırılır; istisna
için ADR yazılması gerekir.

Bilinçli seçimler:

- **TinyMPC (MIT):** GPLv3 çekirdeğe sorunsuz entegre edilir. Faz 2'de FFI ile
  denenir, Faz 3 öncesi ADMM çekirdeği Rust'a portlanır — karışık dil
  sertifikasyonda ek kanıt yükü doğurur.
- **InEKF:** referans implementasyon kopyalanmaz, sıfırdan yazılır. Literatür
  açıktır; referanslar yalnızca doğrulama için kullanılır.

## 4. GPLv3 madde 6 (anti-tivoization)

Tüketici ürünüyle dağıtılan yazılımda kurulum bilgisi sağlanması şarttır:
kullanıcı değiştirilmiş firmware'i cihaza yükleyebilmelidir.

- Hobi kartları için sorun yok, zaten flash edilebiliyorlar.
- Tüketiciye satılan kapalı bir drone için ciddi yük.
- Endüstriyel/B2B ürünlerin "User Product" sayılıp sayılmayacağı tartışmalıdır;
  belirsizliğin kendisi hukuk departmanlarını ürkütür.

**Bu bir kusur değil, iş modelinin motorudur.** Ticari lisans tam olarak bu
belirsizliği satın alır.

## 5. Bağlama istisnası (linking exception)

GPLv3 çekirdeğe eklenti bağlamak türev eser sayılır. Eklenti ekosistemini
mümkün kılmak için çekirdeğe açık bir bağlama istisnası metni eklenecektir.
Belirsizlik ticari müşteriyi kaçırır.

**AÇIK İŞ (proje sahibi):** İstisna metni fikri mülkiyet avukatı tarafından
yazılmalıdır. Şablon kopyalanmayacaktır.

## 6. Marka

Pratikte kodundan çok isim korur.

- TÜRKPATENT: Sınıf 9 (yazılım) + Sınıf 42 (yazılım hizmetleri).
- Ardından EUIPO ve USPTO (Madrid Protokolü).
- Marka kullanım politikası yayımlanır: fork'lar kodu kullanabilir, ismi
  kullanamaz. ArduPilot ve Betaflight'ın uyguladığı standart yaklaşım.

**AÇIK İŞ (proje sahibi):** Marka başvurusu.

## 7. İhracat kontrolü

Wassenaar Genel Yazılım Notu ve AB 2021/821, kamuya açık yayımlanmış yazılımı
kontrol dışı bırakır.

- Açık GPLv3 çekirdek: yayımlanmış olduğu için kontrol dışı kalma ihtimali
  yüksek, serbest küresel dağıtım.
- Kapalı ticari sürüm ve askeri entegrasyonlar: kapsama girebilir, ayrı süreç.

AB Madde 4 "catch-all" hükümleri askeri son kullanım bilindiğinde listelenmemiş
kalemleri de kapsayabilir. Askeri müşteriye geçildiğinde ihracat kontrolü
uzmanı devreye alınmalıdır.

## 8. Lisans değişmezliği

Projeye GPLv3 sözü verilmiştir. **Çekirdeğin açık lisansı hiçbir koşulda
değiştirilmez veya geri alınmaz.** Ticari lisans, açık lisansın yerine değil
yanına satılır.
