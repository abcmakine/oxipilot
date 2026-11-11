# ADR-0010: HAL yüzeyi — standart trait'ler yeniden kullanılır, zaman `u64` µs

**Durum:** Kabul edildi
**Tarih:** 2026-09-25

## Bağlam
Yeni MCU portlama maliyeti HAL yüzeyinin genişliğiyle doğru orantılıdır; plan
hedefi en fazla 8 trait / ~40 fonksiyondur (plan §5.2). Rust gömülü
ekosisteminde bu yüzeyin büyük kısmı `embedded-hal` 1.0 ve `embedded-io` ile
standartlaşmıştır ve STM32 HAL'leri bu trait'leri zaten uygular.

İkinci kısıt lisans yönüdür: `oxi-hal` Apache-2.0'dır (ADR-0004), çekirdek
tipleri (`core-types`) GPL'dir. Apache katmanın GPL crate'e bağımlı olması,
arayüz katmanını fiilen copyleft'e bağlar.

## Karar
1. **Standart karşılığı olan yerde `embedded-hal` 1.0 / `embedded-io` 0.6
   trait'leri olduğu gibi yeniden dışa aktarılır:** GPIO, SPI (`SpiDevice`),
   I2C, seri veri yolu. Kendi eşdeğerleri yazılmaz.
2. **Yalnızca standart karşılığı olmayan yüzey bu crate'te tanımlanır:**
   `Clock`, `SerialConfig`, `PwmOut` (DShot dahil), `Storage` (bölgeli, NOR
   semantiği), `Rng`, `UniqueId`.
3. **`oxi-hal` GPL crate'e bağımlı olamaz.** Zaman `core-types::Timestamp`
   yerine `u64` mikrosaniye olarak verilir; `Timestamp`'e dönüşüm platform
   katmanında yapılır.
4. Planın "SpiBus" adı `embedded-hal`'in `SpiDevice`'ına karşılık gelir (CS
   yönetimi dahil). `embedded-hal::SpiBus` (CS'siz ham bus) yalnızca paylaşımlı
   bus'ı yöneten platform katmanında kullanılır.
5. ADC ve CAN opsiyonel özelliklerdir (`adc`, `can`). USB Faz 2'ye bırakıldı.
   `embedded-can` değerlendirildi ama `nb` tabanlı API'si DroneCAN yığınlarıyla
   örtüşmüyor; CAN yüzeyi DroneCAN yığını seçilince yeniden ele alınacak.

## Sonuçlar
- Zorunlu yüzey ~25 fonksiyon (varsayılanlarla ~36); hedefin altında.
- Hazır bir STM32 HAL'i GPIO/SPI/I2C/UART'ı bedavaya sağlar; port işi saat,
  motor çıkışı, depolama ve kimliğe iner.
- **Güvenlik kuralı trait sözleşmesinde:** DShot 1..=47 ESC komutlarıdır
  (dönüş yönü dahil) ve `PwmOut::write_raw` bunları reddetmek zorundadır;
  geçersiz değer içeren yazma hiçbir kanalı değiştirmez. Ortak doğrulama
  `pwm::validate_raw` ile tek yerdedir.
- **Maliyet:** iki dış bağımlılık (`embedded-hal`, `embedded-io`; ikisi de
  MIT/Apache-2.0). `embedded-io` 1.0 öncesidir; `Cargo.lock` ile pinlidir,
  yükseltme planlı iş kalemidir.
- CI (A10) şu yönü zorlar: `core-*` → `oxi-hal` bağımlılığı yok;
  `oxi-hal` → GPL bağımlılığı yok.

## Alternatifler ve neden elendiler
- **Tüm yüzeyi kendimiz tanımlamak:** tam kontrol sağlar ama her port hazır
  HAL'i sarmalamak için adaptör yazmak zorunda kalır; port maliyetini artırır.
- **`embassy-*` trait'lerini doğrudan kullanmak:** HAL'i tek bir runtime'a
  bağlar; ADR-0003'ün çekirdek/platform ayrımına ve RTIC yedek planına aykırı.
