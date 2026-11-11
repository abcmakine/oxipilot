# ADR-0009: Kademeli yetenek profilleri (Tier 0/1/2)

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
Aynı kod tabanının 1 MB flash / 192 KB RAM'lik F405'ten Cortex-A sınıfı Linux
kartlara kadar ölçeklenmesi gerekiyor.

## Karar
Derleme zamanı özellik seçimi (cargo feature) ile üç profil tanımlanır:

| | Tier 0 | Tier 1 | Tier 2 |
|---|---|---|---|
| Hedef | F405/F411 | F7/H7 | Linux / Cortex-A |
| Kestirim | İndirgenmiş InEKF (15 durum) | Tam InEKF + çoklu sensör | VIO / SLAM füzyonu |
| Kontrol | INDI + kaskad | INDI + TinyMPC | + öğrenilmiş politika |
| Yedeklilik | Tek IMU | Çoklu IMU + oylama | Çift kanal |
| Uyum modülü | tam | tam | tam |

**Kritik ilke:** Tier 0 birinci sınıf vatandaştır, "kırpılmış sürüm" değil.
Uyum modülü her üç seviyede de tamdır; mevzuat uyumu premium özellik değildir.

## Sonuçlar
- F405 boyut bütçesi CI kapısı her PR'da ölçülür; eşik aşılırsa PR reddedilir.
  Bu tek mekanizma "sonradan sığdırırız" tuzağını kökten keser.
- Öğrenilmiş politika çekirdeğe konmaz: çekirdeğe yalnızca sabit boyutlu,
  heap'siz inferans altyapısı ve güvenlik filtresi girer; politika eklentidir.
  Sertifikasyon anlatısı: öğrenilmiş politika asla doğrudan aktüatöre gitmez,
  öngörülü güvenlik filtresinden geçer.
