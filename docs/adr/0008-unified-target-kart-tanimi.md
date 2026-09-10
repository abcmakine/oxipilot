# ADR-0008: Kart desteği tek binary + runtime kart tanımı ile sağlanır

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
ArduPilot ve PX4'te kart başına ayrı build gerekir; bu, kart sayısı arttıkça
bakım maliyetini doğrusal büyütür. Betaflight'ın unified target modeli bu
sorunu hobi tarafında çözdü; aynı model otonom otopilota taşınabilir.

## Karar
Karta özel davranış runtime'da yüklenen bir TOML tanımından gelir. Yeni kart
PR'ı **yalnızca** bu dosyayı ve "bu kartta test edildi" beyanını içerir.

Doğrulama üç seviyelidir:

1. **Şema (CI, offline):** alanlar, pin isimleri, referans verilen bus, sensör
   id'sinin manifest'te varlığı.
2. **Kaynak çakışması (CI, offline):** tools/boardlint kart TOML'unu
   mcu/<isim>.toml yetenek tablosuyla çakıştırır. Aynı pin iki yerde mi, motor
   çıkışları hangi timer ve kanala düşüyor, aynı DMA stream'ini iki periferik
   mi istiyor, seçilen alternate function o pinde var mı.
3. **Açılışta doğrulama:** firmware boot'ta sürücünün bu binary'de derli olup
   olmadığını ve sensörün WHO_AM_I cevabını kontrol eder; sessizce başarısız
   olmaz, GCS'te okunabilir hata üretir.

## Sonuçlar
- Yeni FCU eklemek saatler sürer, kod ve derleme gerektirmez.
- **Tüm kart tanımları her PR'da lint'lenir;** bir MCU tablosu düzeltildiğinde
  bozulan eski kartlar anında görünür.
- **Kabul kuralı katı tutulmalıdır:** kod değişikliği gerektiren bir kart, ya
  yeni sensör ya yeni MCU demektir; ayrı iş kalemine ayrılır. En çok buradan
  kaçak olur.
