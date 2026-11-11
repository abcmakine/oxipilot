# ADR-0007: Sürücü dağıtımı enum ile yapılır, vtable ile değil

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
Kart desteği runtime konfigürasyonundan gelir (ADR-0008), ama init sonrası
dinamik bellek tahsisi yasaktır. Bu ikisini bağdaştırmak gerekiyor.

## Karar
Derlemeye giren tüm sürücüler bir enum'un varyantı olur. Enum elle yazılmaz;
build.rs bunu drivers/manifest.toml dosyasından üretir.

## Sonuçlar
- Tahsis yok, vtable yok, çağrı statik çözülür, denetçiye gösterilebilir.
- Sürücü eklemek = modülü yazmak + manifest'e üç satır.
- Maliyet: derlemeye giren her sürücü binary'e girer. Tier 0'da manifest tier
  alanı ile varsayılan paket (en yaygın 6-8 IMU, 4 baro, 3 mag, 2 GNSS
  protokolü) sınırlanır; özel yapı yolu --board X ile açıktır.

## Alternatifler ve neden elendiler
- Box<dyn Imu>: heap gerektirir, elenir.
- 'static mut dyn Imu referansı: vtable üzerinden dolaylı çağrı yapar ve WCET
  analizini zorlaştırır.
