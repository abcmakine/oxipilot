# ADR-0006: Girdi-tam log ve deterministik replay

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
Çoğu otopilot projesi yalnızca **çıktı** logluyor (kestirilen durum, motor
komutları) ve bu nedenle replay yapamıyor. Replay yapılamadığında her gerçek
uçuş tek kullanımlık bir veri noktası olarak kalıyor.

## Karar
Log şeması çekirdeği yeniden koşturmaya yetecek kadar **girdi** içerir:
Inputs'un tamamı loglanır. Ham sensör örnekleri, zaman damgaları, RC kanalları,
gelen komutlar, parametre değişiklikleri ve RNG tohumu.

Determinizm kuralları:

- RNG daima tohumlu; tohum log'a yazılır.
- HashMap yerine sıralı yapılar; iterasyon sırası davranışı etkilemesin.
- Çekirdekte paralellik yok.
- f32 aynı işlemler aynı sırada yapılırsa deterministiktir; ancak FMA
  birleştirmesi ve optimizasyon seviyesi sonucu değiştirebilir. Bu nedenle
  golden karşılaştırması **tolerans bantlı** yapılır, bit-bit eşitlik
  beklenmez.

## Sonuçlar
- Her gerçek uçuş bir CI regresyon testine dönüşür.
- Kestirimci değiştiğinde etkisi mevcut uçuş logları üzerinde ölçülebilir.
- Kaza analizinde "o anda ne düşünüyordu" sorusu kesin cevaplanır.
- Maliyet: log bant genişliği artar; Tier 0'da harici flash gerekebilir.
