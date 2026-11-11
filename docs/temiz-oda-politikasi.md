# Temiz oda politikası

Amaç: çift lisansın önkoşulu olan telif temizliğini korumak. Bir tek satır
kopyalanmış GPLv3 kod, ticari lisans imkânını kalıcı olarak yok eder.

Bu politika projeye katkı veren herkes tarafından okunur ve kabul edilir.

## Kurallar

1. **Kod kopyalanmaz.** ArduPilot, PX4, Betaflight, INAV veya başka bir
   otopilot projesinden kaynak kodu kopyalanamaz, satır satır çevrilemez,
   yapıştırılıp yeniden adlandırılamaz. Bu, yorumlar ve tablo verileri için de
   geçerlidir.

2. **Referans olarak okumak serbesttir.** Mimari fikirler, protokol yorumları ve
   algoritma yaklaşımları okunabilir. Fikirler telifli değildir; ifade
   telifidir.

3. **Sensör veri sayfaları birincil kaynaktır.** Register haritaları ve
   başlatma dizileri üreticinin veri sayfasından çıkarılır, başka bir projenin
   sürücüsünden değil. Kaynak, sürücü modülünün doküman başlığında belirtilir.

4. **Kayıt tutulur.** Aşağıdaki tabloya kim hangi kaynağı okudu ve ne yazdı
   kaydedilir. Sertifikasyonda ve olası bir telif iddiasında birincil savunma
   budur.

5. **Şüphe varsa sorulur.** Bir parçanın kökeni konusunda tereddüt varsa merge
   edilmez.

## Okuma kaydı

| Tarih | Kişi | Okunan kaynak | Yazılan modül | Not |
|---|---|---|---|---|
| 2026-09-10 | (proje sahibi) | Betaflight unified target — yalnızca format yaklaşımı | `boards/` TOML şeması | Kod okunmadı, yalnızca konfigürasyonla kart tanımlama fikri referans alındı |
| 2026-11-01 | Claude (A8) | ST DS8626 (alternate function mapping), ST RM0090 (DMA request mapping) — belgeler bu oturumda açılamadı, yazarın ST belgeleri bilgisinden | `mcu/stm32f405.toml` | Başka otopilot projesinin hedef/pin dosyası okunmadı. Tüm girdiler `verified = false`; belgeyle karşılaştırılmadan donanıma gitmez |
| 2026-11-01 | Claude (A8) | Plan §5.3 ve §6.6 (proje içi) | `oxi-board`, `tools/boardlint`, `boards/ornek-f405.toml` | Örnek kart hayalidir; pin dizilimi gerçek bir ürününkinden alınmadı |
| 2026-11-11 | Claude (F12) | Public datasheets: TDK ICM-42688-P, Infineon DPS310, Bosch BMP280; u-blox interface descriptions; public SBUS/CRSF/DShot frame descriptions | `crates/drivers` | No driver code of another project read; ICM-42688-P and DPS310 traces written from datasheets, to be replaced by hardware recordings |
| 2026-11-11 | Claude (F13) | PX4 and ArduPilot user documentation on geofence actions (from prior knowledge) | `core-compliance` | Cause and effect only; no source file read |

## Bağımlılık ekleme kuralı

Yeni bir crate eklemek lisans kararıdır. Kabul kriteri:

- Lisans MIT / Apache-2.0 / BSD / ISC / Zlib olmalı.
- Bağımlılık ağacı da aynı kriteri geçmeli (CI taraması bunu zorlar).
- `no_std` desteği olmalı (çekirdek ve sürücü katmanı için).
- Bakımlı olmalı; terk edilmiş crate'ler vendor edilmez, gerekiyorsa yeniden
  yazılır.
