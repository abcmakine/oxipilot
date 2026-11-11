# ADR-0005: Zephyr kullanılmaz (bare-metal + ince platform katmanı)

**Durum:** Kabul edildi
**Tarih:** 2026-09-10

## Bağlam
Zephyr geniş bir hazır sürücü ve kart havuzu sunar. Erken bir taslakta eleme
gerekçesi olarak "HAL soyutlamasını sahiplenmemek çift lisansı zorlaştırır"
yazılmıştı. **Bu gerekçe yanlıştı ve geri alındı:** Zephyr Apache-2.0'dır,
üzerine yazılan kodun telifi tamamen projede kalır ve GPLv3 + ticari çift
lisansı hiçbir şekilde engellemez.

## Karar
Zephyr kullanılmaz. Gerçek gerekçe dil seçiminin (ADR-0001) sonucudur:

- Zephyr'de Rust desteği 4.1.0 (Mart 2025) ile geldi, hâlâ opsiyonel bir modül
  ve yalnızca sınırlı sayıda hedefi destekliyor.
- Destek uygulama seviyesindedir: çekirdek, sürücüler ve devicetree katmanı C
  kalır, Rust üstte uygulama yazar.
- Yani Rust seçildiğinde Zephyr'in asıl cazibesi (hazır sürücü havuzu) FFI
  arkasına düşer.
- Sertifikasyonda karışık dil problemi doğar: Ferrocene Rust tarafını çözer,
  Zephyr'in C çekirdeği için ayrı kanıt gerekir.

Karışık yol her iki tarafın maliyetini alıp faydaların yarısını verir.

## Sonuçlar
- Sürücüler kendimiz yazılır; bu maliyet kabul edilmiştir.
- Çekirdek RTOS-bağımsız kaldığı için (ADR-0003) bu karar geri alınabilir:
  gerekirse Zephyr veya RTIC platform katmanı yazılır, çekirdeğe dokunulmaz.
