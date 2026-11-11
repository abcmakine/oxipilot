// SPDX-License-Identifier: Apache-2.0
//! CAN bus (opsiyonel, `can` özelliği).
//!
//! DroneCAN/Cyphal çevre birimleri (GNSS, ESC telemetrisi, hava verisi) için.
//! Şimdilik yalnızca klasik CAN (8 bayt) tanımlıdır; CAN FD, DroneCAN yığını
//! seçildiğinde (Faz 2) eklenecek. `embedded-can` crate'i değerlendirildi ama
//! `nb` tabanlı ve öncelik-değiştirme semantiği DroneCAN yığınlarıyla örtüşmüyor;
//! karar Faz 2'de yığınla birlikte yeniden ele alınacak (ADR-0010).

use crate::error::Error;

/// Klasik CAN çerçevesi.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct CanFrame {
    /// Tanımlayıcı: standart (11 bit) veya genişletilmiş (29 bit).
    pub id: u32,
    /// Genişletilmiş tanımlayıcı mı. DroneCAN daima genişletilmiş kullanır.
    pub extended: bool,
    /// Veri.
    pub data: [u8; 8],
    /// Geçerli veri uzunluğu, 0..=8.
    pub len: u8,
}

impl CanFrame {
    /// Veri dilimi (`len` 8'i aşsa bile panik etmez).
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        let n = usize::from(self.len).min(8);
        &self.data[..n]
    }
}

/// CAN arabirimi. Bloklamaz.
pub trait Can {
    /// Hata tipi (bus-off, arabellek dolu).
    type Error: Error;

    /// Çerçeveyi gönderim kuyruğuna koyar. Kuyruk doluysa `Busy`.
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), Self::Error>;

    /// Alınmış bir çerçeve varsa döner.
    fn receive(&mut self) -> Result<Option<CanFrame>, Self::Error>;
}
