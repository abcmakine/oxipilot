// SPDX-License-Identifier: GPL-3.0-or-later
//! Statik mesaj bus'ı.
//!
//! # Mimarideki yeri
//!
//! Çekirdek bus'ı **görmez**: `Autopilot::step()` girdisini `Inputs`, çıktısını
//! `Outputs` olarak alır (ADR-0003). Bus, platform tarafındaki görevleri
//! birbirine bağlar:
//!
//! ```text
//! IMU sürücüsü ──publish──▶ [imu]  ──drain──▶ kontrol kesmesi ─▶ Inputs ─▶ step()
//! GNSS görevi  ──publish──▶ [gnss] ──drain──┘                         │
//!                                                                    ▼
//! telemetri, log görevleri ◀──subscribe── [outputs] ◀──publish── Outputs
//! ```
//!
//! # Derleme zamanı çözümleme
//!
//! Bir konu (topic), bir struct'ın alanıdır. Çalışma zamanında isimle konu
//! arama, konu kaydı veya dinamik abone listesi yoktur; yanlış yazılmış bir
//! konu adı derleme hatasıdır. uORB'nin şiştiği yer tam olarak bu çalışma
//! zamanı keşif mekanizmasıdır (plan §6).
//!
//! ```
//! use oxi_bus::Topic;
//!
//! struct Bus {
//!     imu: Topic<[f32; 6], 16>,
//!     baro_pa: Topic<f32, 4>,
//! }
//!
//! let bus = Bus { imu: Topic::new(), baro_pa: Topic::new() };
//! let mut abone = bus.baro_pa.subscribe();
//! bus.baro_pa.publish(101_325.0);
//! assert_eq!(abone.try_recv(), Some(101_325.0));
//! ```
//!
//! # Semantik
//!
//! - Yayımlama **asla beklemez**: arabellek doluysa en eski mesajın üzerine
//!   yazılır. Yavaş bir log görevi IMU sürücüsünü durduramaz.
//! - Her abone kendi imlecini taşır; abone sayısı sınırsızdır ve tahsis yoktur.
//! - Geride kalan abone kaybettiği mesajları **sayar** ([`Subscriber::lost`]);
//!   kayıp sessiz değildir.
//! - Birden fazla yayımcı güvenlidir; sıralama kritik bölüme giriş sırasıdır.
//!
//! # Eşzamanlılık
//!
//! Konu içi durum `critical-section` ile korunur: yayımcı kesme bağlamında,
//! okuyucular görevlerde olabilir. Kritik bölüm tek bir mesajın kopyalanması
//! kadar sürer; büyük mesaj tipleri (ör. `Outputs`) için bu süre SIH zamanlama
//! testinde ölçülür. `Topic` `Sync`'tir: platform katmanı bir bus'ı `static`
//! olarak tutabilir — `static mut` gerekmez. Çekirdekte ise hiçbir `static`
//! yoktur (ADR-0003 kural 3).
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use core::cell::RefCell;
use critical_section::Mutex;

struct Ring<T, const N: usize> {
    slots: [Option<T>; N],
    /// Bugüne kadar yayımlanan toplam mesaj sayısı; bir sonraki yazılacak
    /// sıra numarası. `u64`: 8 kHz'de taşması ~73 milyon yıl sürer, sarma
    /// aritmetiğine gerek yoktur.
    written: u64,
}

/// Sabit kapasiteli yayın konusu.
///
/// `N` halka arabelleğin kapasitesidir ve sıfırdan büyük olmalıdır (sıfır
/// kapasite derleme hatasıdır). Kapasite, en yavaş abonenin kaç mesaj geride
/// kalabileceğini belirler; RAM bütçesi `N * size_of::<T>()` kadar büyür.
pub struct Topic<T: Copy, const N: usize> {
    ring: Mutex<RefCell<Ring<T, N>>>,
}

impl<T: Copy, const N: usize> Default for Topic<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy, const N: usize> Topic<T, N> {
    /// Boş konu. `const` olduğu için `static` başlatıcıda kullanılabilir.
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(N > 0, "Topic kapasitesi sıfır olamaz") };
        Self {
            ring: Mutex::new(RefCell::new(Ring {
                slots: [const { None }; N],
                written: 0,
            })),
        }
    }

    /// Kapasite.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }

    /// Sıra numarasını halka indeksine çevirir.
    #[allow(
        clippy::cast_possible_truncation,
        reason = "mod N sonucu N'den küçüktür"
    )]
    const fn slot(seq: u64) -> usize {
        (seq % N as u64) as usize
    }

    /// Mesaj yayımlar. Beklemez, başarısız olmaz, panik etmez.
    pub fn publish(&self, msg: T) {
        critical_section::with(|cs| {
            let mut r = self.ring.borrow_ref_mut(cs);
            let idx = Self::slot(r.written);
            r.slots[idx] = Some(msg);
            r.written += 1;
        });
    }

    /// Bugüne kadar yayımlanan toplam mesaj sayısı.
    #[must_use]
    pub fn published(&self) -> u64 {
        critical_section::with(|cs| self.ring.borrow_ref(cs).written)
    }

    /// En son yayımlanan mesaj (imleçsiz okuma).
    ///
    /// Durum niteliğindeki konular için (ör. son `Outputs`): okuyucu yalnızca
    /// en güncel değeri ister, aradaki mesajları kaçırması sorun değildir.
    #[must_use]
    pub fn latest(&self) -> Option<T> {
        critical_section::with(|cs| {
            let r = self.ring.borrow_ref(cs);
            if r.written == 0 {
                None
            } else {
                r.slots[Self::slot(r.written - 1)]
            }
        })
    }

    /// Yalnızca bundan sonra yayımlanacak mesajları görecek abone.
    #[must_use]
    pub fn subscribe(&self) -> Subscriber<'_, T, N> {
        Subscriber {
            topic: self,
            next: self.published(),
            lost: 0,
        }
    }

    /// Arabellekte hâlâ duran en eski mesajdan başlayan abone.
    ///
    /// Açılışta sonradan başlayan bir log görevinin, kendisinden önce gelen
    /// örnekleri de yazabilmesi içindir.
    #[must_use]
    pub fn subscribe_from_oldest(&self) -> Subscriber<'_, T, N> {
        let written = self.published();
        Subscriber {
            topic: self,
            next: written.saturating_sub(N as u64),
            lost: 0,
        }
    }

    /// `seq` numaralı mesajı okur.
    ///
    /// Dönüş: `Ok(Some)` mesaj, `Ok(None)` henüz yayımlanmadı,
    /// `Err(oldest)` mesajın üzerine yazıldı ve arabellekteki en eski sıra
    /// `oldest`.
    fn read(&self, seq: u64) -> Result<Option<T>, u64> {
        critical_section::with(|cs| {
            let r = self.ring.borrow_ref(cs);
            if seq >= r.written {
                return Ok(None);
            }
            let oldest = r.written.saturating_sub(N as u64);
            if seq < oldest {
                return Err(oldest);
            }
            Ok(r.slots[Self::slot(seq)])
        })
    }
}

/// Bir konunun abonesi. Kendi imlecini taşır; konuya yalnızca okuma erişimi
/// vardır.
pub struct Subscriber<'a, T: Copy, const N: usize> {
    topic: &'a Topic<T, N>,
    next: u64,
    lost: u64,
}

impl<T: Copy, const N: usize> Subscriber<'_, T, N> {
    /// Sıradaki mesaj. Yoksa `None`.
    ///
    /// Abone geride kaldıysa kaçırılan mesajlar [`lost`](Self::lost) sayacına
    /// eklenir ve okuma arabellekteki en eski mesajdan sürer.
    pub fn try_recv(&mut self) -> Option<T> {
        loop {
            match self.topic.read(self.next) {
                Ok(Some(m)) => {
                    self.next += 1;
                    return Some(m);
                }
                Ok(None) => return None,
                Err(oldest) => {
                    self.lost += oldest - self.next;
                    self.next = oldest;
                }
            }
        }
    }

    /// Bekleyen mesajları `buf`'a sırayla boşaltır; yazılan sayıyı döner.
    ///
    /// Kontrol kesmesinin bir adımda gelen tüm IMU örneklerini `Inputs::imu`
    /// dilimine toplamasının yoludur. `buf` dolarsa kalan mesajlar arabellekte
    /// bekler, kaybolmaz.
    pub fn drain_into(&mut self, buf: &mut [T]) -> usize {
        let mut n = 0;
        while n < buf.len() {
            match self.try_recv() {
                Some(m) => {
                    buf[n] = m;
                    n += 1;
                }
                None => break,
            }
        }
        n
    }

    /// Bekleyen (okunmamış) mesaj sayısı; üzerine yazılmışlar dahil değil.
    #[must_use]
    pub fn pending(&self) -> u64 {
        let written = self.topic.published();
        let oldest = written.saturating_sub(N as u64);
        written - self.next.max(oldest)
    }

    /// Bu abonenin şimdiye kadar kaçırdığı toplam mesaj sayısı.
    ///
    /// Sıfırdan farklıysa ya konu kapasitesi yetersizdir ya da abone görevi
    /// yetişemiyordur; her ikisi de telemetriye çıkması gereken bir bilgidir.
    #[must_use]
    pub const fn lost(&self) -> u64 {
        self.lost
    }
}

#[cfg(test)]
mod tests;
