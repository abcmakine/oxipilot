# ADR-0003: Çekirdek RTOS'tan ve donanımdan bağımsızdır

**Durum:** Kabul edildi (bağlayıcı kural)
**Tarih:** 2026-09-10

## Bağlam
Otopilot projelerinde çürüme hep aynı yerden başlar: kontrol kodu zamanla üç
gizli bağımlılık edinir: gerçek zamana, gerçek donanıma ve global duruma.
Bunlar sızdığında SITL ile uçuş davranışı ayrışır; ayrıştığı an testlere güven
biter, güven bitince test yazılmaz ve proje "yalnızca uçarak test edilen" bir
şeye döner.

Bu bağımlılıklar önerilerle değil, imkânsız kılınarak engellenir.

## Karar
Üç kural CI kapısı olarak zorlanır:

1. **Çekirdek crate'ler HAL'i göremez.** core-* crate'lerinin bağımlılık
   ağacında oxi-hal, platform-* veya embassy-* bulunamaz.
2. **Zaman argümandır, çağrı değil.** Çekirdek kodda now(), Instant::now(),
   millis() yasaktır. Zaman step() fonksiyonuna parametre olarak girer.
3. **Global değiştirilebilir durum yok.** static mut, singleton, lazy_static
   yok. Aynı süreçte iki otopilot örneği yan yana koşabilmelidir (sürü
   simülasyonu ve paralel CI için gerekli).

Merkezi sözleşme:

      impl Autopilot {
          pub fn step(&mut self, t: Timestamp, input: &Inputs) -> Outputs;
      }

Yan etki yok, I/O yok, uyku yok, tahsis yok.

## Sonuçlar
- SITL, SIH, HIL ve gerçek uçuş **aynı kodu** çalıştırır; yalnızca step()
  çağrısını kimin yaptığı ve Inputs'u kimin doldurduğu değişir.
- Çekirdek host üzerinde saf birim testiyle test edilebilir.
- Tier 1/2'de RTOS değişimi gerekirse maliyet platform katmanıyla sınırlı kalır.
- Maliyet: platform katmanında ek adaptör kodu ve Timestamp dönüşümü.
