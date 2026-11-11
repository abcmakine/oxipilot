// SPDX-License-Identifier: GPL-3.0-or-later
//! SO(3)/SE_2(3) Lie grubu işlemleri, kuaterniyon, sabit boyutlu matris yardımcıları.
//!
//! `core-types` yalnızca veri tiplerini taşır; aşkın fonksiyon gerektiren her
//! şey (`sqrt`, `sin`, `atan2`) buradadır ve `libm` ile `no_std`'de çalışır.
//!
//! - [`ext`]: `Vec3`/`Quat` için norm, normalizasyon, kuaterniyon çarpımı,
//!   döndürme, Euler dönüşümleri (uzantı trait'leri).
//! - [`mat`]: sabit boyutlu, yığında yaşayan matris tipi `Mat<R, C>`.
//! - [`so3`]: SO(3) üstel/logaritma eşlemeleri ve sol Jacobian.
//! - [`se23`]: SE₂(3) (yönelim + hız + konum) grup işlemleri.
//!
//! Kurallar çekirdekle aynıdır: yalnızca `f32`, tahsis yok, panik yok. Sıfır
//! uzunluklu vektörün normalizasyonu gibi tanımsız durumlar nötr değer döner.
#![no_std]
#![forbid(clippy::mem_forget)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod ext;
pub mod filter;
pub mod mat;
pub mod se23;
pub mod so3;

pub use ext::{QuatExt, Vec3Ext};
pub use mat::{Mat, Mat3};
pub use se23::Se23;

#[cfg(test)]
mod tests;
