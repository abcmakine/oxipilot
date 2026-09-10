// SPDX-License-Identifier: GPL-3.0-or-later
//! Firmware giriş noktası.
//!
//! Faz 0 kapısı: F405'te derlenen boş firmware + ölçülmüş taban flash/RAM
//! tüketimi. Bu dosya bilinçli olarak neredeyse boştur: gerçek başlatma
//! platform katmanına (`platform-embassy`) girecek, çekirdek ise donanımı
//! hiç görmeyecek (bkz. docs/adr/0003-cekirdek-rtos-bagimsizligi.md).
#![no_std]
#![no_main]

use core::panic::PanicInfo;
use cortex_m_rt::entry;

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
    loop {
        cortex_m::asm::wfi();
    }
}
