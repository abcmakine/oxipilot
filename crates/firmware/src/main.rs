// SPDX-License-Identifier: GPL-3.0-or-later
//! Firmware giriş noktası.
//!
//! Faz 0 kapısı: F405'te derlenen firmware + ölçülmüş flash/RAM tüketimi.
//! Gerçek başlatma platform katmanına (`platform-embassy`) girecek, çekirdek
//! ise donanımı hiç görmeyecek (bkz. docs/adr/0003-cekirdek-rtos-bagimsizligi.md).
//!
//! A2 itibarıyla `Autopilot::step()` binary'e bağlıdır; amaç çalışan bir
//! uçuş döngüsü değil, çekirdeğin boyut bütçesine ilk gerçek ölçümüdür.
#![no_std]
#![no_main]

use core::panic::PanicInfo;
use core_autopilot::{Autopilot, Config};
use core_types::{Duration, Inputs, Outputs, Timestamp};
use cortex_m_rt::entry;
use oxi_bus::Topic;

/// Son `Outputs`; telemetri ve log görevleri buradan okuyacak (Faz 1).
/// `static` ama `static mut` değil: `Topic` kendi içinde kritik bölümle
/// korunur. Çekirdekte `static` yoktur; bu, platform tarafındadır.
static OUTPUTS: Topic<Outputs, 2> = Topic::new();

/// Panik davranışı: uçuşta yeniden başlatma yerine güvenli durdurma.
/// Faz 1'de failsafe durum makinesine bağlanacak.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {
        cortex_m::asm::nop();
    }
}

#[entry]
fn main() -> ! {
    let mut ap = Autopilot::new(Config::multirotor_default());
    let dt = Duration::from_hz(ap.config().loop_rate_hz);
    let mut t = Timestamp::ZERO;
    // GEÇİCİ (Faz 1): Bu döngü timer kesmesine taşınacak ve zaman donanım
    // sayacından gelecek (ADR-0002). Şimdilik zaman yapay olarak ilerletilir;
    // aktüatörlere hiçbir şey yazılmaz. `black_box`, LTO'nun çekirdeği ölü kod
    // diye silip boyut ölçümünü anlamsızlaştırmasını engeller. Girdi de
    // `black_box`'tan geçer: aksi hâlde derleyici boş dilimleri görüp
    // kestirimcinin öngörü/düzeltme yollarını (A11) ölçümden düşürür.
    loop {
        let input = core::hint::black_box(Inputs::empty());
        OUTPUTS.publish(ap.step(t, &input));
        core::hint::black_box(OUTPUTS.latest());
        t = t + dt;
    }
}
