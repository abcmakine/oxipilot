# ADR-0002: Kontrol döngüsü async executor'ın dışındadır

**Durum:** Kabul edildi (bağlayıcı kural)
**Tarih:** 2026-09-10

## Bağlam
Embassy geliştirme hızı ve statik task tahsisi için seçildi (ADR-0003).
Ancak async görev zamanlaması derleyicinin ürettiği state machine'e gömülü
olduğu için WCET (en kötü durum yürütme süresi) analizi zordur. Uçuş kontrol
döngüsünde jitter ve WCET ölçülebilir olmak zorundadır.

## Karar
İki ayrı yol tanımlanır ve karıştırılmaz:

- **Deterministik yol:** Timer kesmesi doğrudan şu zinciri çağırır:

      estimator.update() -> controller.step() -> allocator.write()

  Bu zincir async değildir, await içermez, heap'e dokunmaz. Sabit periyot,
  ölçülebilir WCET.

- **Async yol:** Yalnızca telemetri, uçuş logu yazma, GNSS ayrıştırma,
  konfigürasyon, USB ve İHATTYS iletişimi.

## Sonuçlar
- Kontrol yolunun WCET'i ölçülebilir kalır; SIH zamanlama testi anlamlı olur.
- **Bu sınır sonradan çizilemez.** Bir kez "şu kontrol adımını async yapayım"
  denirse deterministik yol geri dönülemez şekilde kirlenir. Bu nedenle kural
  bağlayıcıdır, öneri değildir.
- Yedek plan: Faz 1 sonunda WCET ölçümleri tatmin edici değilse RTIC'e geçiş
  açık tutulur; RTIC bu ayrımı dil seviyesinde zorlar.
