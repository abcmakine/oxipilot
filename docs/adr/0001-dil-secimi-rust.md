# ADR-0001: Uygulama dili Rust

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
Otopilot yazılımı hem F405 sınıfı (1 MB flash / 192 KB RAM) donanımda çalışmak
hem de ileride DO-178C DAL C hedefleyen bir sertifikasyon yoluna girmek
zorunda. C/C++ bu alanda hâkim dil; ancak bellek güvenliği hataları uçuş
kontrol yazılımında doğrudan can-mal riski.

2023'te "Rust ile sertifikasyon" bir risk kalemiydi. 2026'da durum değişti:
Ferrocene TÜV SÜD tarafından nitelendirilmiş ilk Rust derleyici zinciri olarak
ISO 26262 ASIL D, IEC 61508 SIL 3, IEC 62304 Class C kapsamına sahip ve
DO-178C DAL C müşteri sertifikasyon çalışmalarını destekliyor. Bare metal
Armv7E-M hedefi destekleniyor, yani STM32F4/F7/H7 doğrudan kapsamda.

## Karar
Tüm çekirdek, sürücü ve platform kodu Rust ile yazılır. Unsafe kullanımı
platform katmanına sınırlanır ve her bloğu gerekçelendirilir
(clippy::undocumented_unsafe_blocks uyarı olarak açıktır).

## Sonuçlar
- Bellek güvenliği sınıfı hatalar derleme zamanında elenir.
- svd2rust ile yeni MCU portu ucuzlar: SVD'den PAC otomatik üretilir.
- embedded-hal standart trait yüzeyi hazır ekosistem sağlar.
- Maliyet: gömülü Rust geliştirici havuzu C'ye göre dar. Karşı önlem:
  akademik iş birliği, iyi doküman, küçük "good first issue" havuzu.
- Dil, projenin tek bilinçli kilitlenme noktasıdır. RTOS kilitlenmesi
  ayrıca reddedilmiştir (bkz. ADR-0003).

## Alternatifler ve neden elendiler
- C/C++: ekosistem geniş ama bellek güvenliği yok; ArduPilot ve PX4'ün
  teknik borcu büyük ölçüde buradan besleniyor.
- Ada/SPARK: sertifikasyon açısından güçlü, ancak sürücü ekosistemi ve
  katkıcı havuzu bu proje için fazla dar.
