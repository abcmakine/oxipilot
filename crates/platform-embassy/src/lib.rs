// SPDX-License-Identifier: GPL-3.0-or-later
//! Embassy tabanlı platform katmanı (Faz 1).
//!
//! Bağlayıcı kural (plan §6.1): Embassy'nin async executor'ı **yalnızca I/O**
//! içindir — telemetri, log yazma, GNSS ayrıştırma, konfigürasyon, USB,
//! İHATTYS. Kontrol döngüsü executor dışındadır: timer kesmesi doğrudan
//! `Autopilot::step()` çağırır, `async`/`await` içermez.
//!
//! Bu sınır sonradan çizilemez; bir kez "şu kontrol adımını async yapayım"
//! denirse deterministik yol geri dönülemez şekilde kirlenir.
#![no_std]
