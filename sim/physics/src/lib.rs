// SPDX-License-Identifier: Apache-2.0
//! Rijit cisim dinamiği ve ortam modeli.
//!
//! `no_std`: aynı kod host'ta (SITL) ve MCU üzerinde (SIH, sim-in-hardware)
//! koşar. SIH, "kod doğru ama döngüye yetişmiyor" hatasını yakalayan tek
//! katmandır (plan §6.5); fizik `no_std` yazıldığı için bedava gelir.
//!
//! # Çerçeveler
//!
//! - Dünya: NED (x kuzey, y doğu, z aşağı). Yer yüzeyi `z = ground_z_m`;
//!   yükseklik `-z`'dir.
//! - Gövde: FRD (x ileri, y sağ, z aşağı).
//! - Yönelim `att`, gövdeden dünyaya dönüşümdür.
//!
//! # Lisans notu
//!
//! Bu crate Apache-2.0'dır ve GPL `core-types`'ı kullanamaz; bu yüzden kendi
//! küçük [`math`] modülünü taşır (ADR-0004 güncellemesi). Simülasyon tiplerinden
//! çekirdek tiplerine dönüşüm GPL `sim-runner` içinde yapılır.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod body;
pub mod math;

pub use body::{
    BodyParams, BodyState, Environment, MAX_CONTACT_DECEL_MPS2, StepInfo, Wrench, step,
};
pub use math::{Quat, V3};
