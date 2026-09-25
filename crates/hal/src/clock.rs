// SPDX-License-Identifier: Apache-2.0
//! Monotonik saat.
//!
//! Zaman okuyan tek yer platform katmanıdır: `Clock::now_us()` değeri
//! `Timestamp`'e çevrilip çekirdeğe **argüman olarak** verilir. Çekirdek bu
//! trait'i hiç görmez (ADR-0003).

/// Boot'tan itibaren monotonik zaman kaynağı.
///
/// # Sözleşme
///
/// - Dönen değer **asla azalmaz**. 32 bitlik bir donanım sayacı kullanan
///   implementasyon taşmaları sayarak 64 bite genişletmekle yükümlüdür; ham
///   32 bit değer döndürmek ~71 dakikada (1 MHz) geri sarmaya yol açar ve
///   çekirdek bunu `TimeRegression` olarak görür.
/// - Kesme bağlamından çağrılabilir olmalıdır (kontrol döngüsü timer
///   kesmesinden koşar, ADR-0002) ve bloklamamalıdır.
/// - Uygunluk testi (`hal-conformance`) sapmayı, çözünürlüğü ve taşma
///   davranışını ölçer.
pub trait Clock {
    /// Boot'tan itibaren geçen süre, mikrosaniye.
    fn now_us(&self) -> u64;

    /// Saatin gerçek çözünürlüğü, nanosaniye. 1 MHz'lik bir sayaç 1000 döner.
    ///
    /// Kestirimci entegrasyon hatasını ve jitter ölçümlerinin anlamını bu
    /// değere göre değerlendirir.
    fn resolution_ns(&self) -> u32;
}
