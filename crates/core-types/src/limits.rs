// SPDX-License-Identifier: GPL-3.0-or-later
//! Derleme zamanı boyut sınırları.
//!
//! Init sonrası dinamik bellek tahsisi yasak olduğu için (ADR-0003) her
//! koleksiyonun bir üst sınırı olmak zorundadır. Bu sınırlar tek yerde tutulur
//! ki F405 RAM bütçesi tek bir dosyaya bakılarak akıl yürütülebilsin.
//!
//! Sınırları büyütmek RAM bütçesini doğrudan etkiler ve boyut kapısı bunu her
//! PR'da ölçer; bu nedenle büyütme bir bütçe kararıdır, konfor kararı değildir.

/// Aynı anda okunabilecek IMU sayısı.
///
/// Tier 0 tek IMU kullanır; sınır 3'tür çünkü Tier 1 çoklu IMU oylaması yapar
/// ve aynı tip tanımı her iki profilde de kullanılır (yalnızca dolu eleman
/// sayısı değişir).
pub const MAX_IMU: usize = 3;

/// Manyetometre sayısı (biri kart üstü, biri GNSS modülünde tipik).
pub const MAX_MAG: usize = 2;

/// Barometre sayısı.
pub const MAX_BARO: usize = 2;

/// GNSS alıcısı sayısı (ikili yerleşim RTK yön bulma için).
pub const MAX_GNSS: usize = 2;

/// Mesafe sensörü sayısı (lidar, sonar).
pub const MAX_RANGE: usize = 2;

/// Motor çıkışı sayısı. 12: oktokopter + koaksiyel yerleşimlere yeter.
pub const MAX_MOTORS: usize = 12;

/// Servo çıkışı sayısı. Sabit kanat (aileron/elevator/rudder/flap) ve VTOL
/// eğilme mekanizmaları için 8 yeterlidir.
pub const MAX_SERVOS: usize = 8;

/// Toplam aktüatör kanalı.
pub const MAX_ACTUATORS: usize = MAX_MOTORS + MAX_SERVOS;

/// RC kanal sayısı (SBUS 16 + 2 dijital; CRSF 16).
pub const MAX_RC_CHANNELS: usize = 18;

/// Bir `step()` çağrısında üretilebilecek olay sayısı.
///
/// Olaylar taşarsa en eskisi düşürülmez, **sayaç artırılır**: bir olayın
/// sessizce kaybolması kaza analizinde en kötü senaryodur (bkz.
/// [`crate::event::EventQueue`]).
pub const MAX_EVENTS_PER_STEP: usize = 8;

/// Bir `step()` çağrısında işlenebilecek parametre değişikliği sayısı.
pub const MAX_PARAM_UPDATES_PER_STEP: usize = 4;

/// Bir `step()` çağrısında işlenebilecek komut sayısı.
pub const MAX_COMMANDS_PER_STEP: usize = 4;

/// Geofence çokgeninin köşe sayısı üst sınırı (Tier 0).
///
/// SHT-İHA geofence'in yalnızca uyarmasını değil fiilen engellemesini
/// istediğinden bu sınır uyum modülünün gerçek kapasitesidir ve kart
/// dokümantasyonunda ilan edilir.
pub const MAX_GEOFENCE_VERTICES: usize = 32;

/// Aynı anda tanımlı geofence bölgesi sayısı (dahil + hariç bölgeler).
pub const MAX_GEOFENCE_ZONES: usize = 8;

/// Görev (mission) öğesi sayısı üst sınırı, Tier 0.
pub const MAX_MISSION_ITEMS: usize = 64;
