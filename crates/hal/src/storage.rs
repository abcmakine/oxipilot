// SPDX-License-Identifier: Apache-2.0
//! Kalıcı depolama: parametre alanı ve uçuş logu alanı.
//!
//! Arka uç dahili flash, harici QSPI/SPI NOR veya SD olabilir; trait NOR flash
//! semantiğini esas alır çünkü en kısıtlayıcı olan odur: yazmadan önce silme
//! gerekir ve silme blok hizalıdır. SD kart gibi daha serbest bir arka uç bu
//! sözleşmeyi kolayca sağlar; tersi doğru değildir.

use crate::error::{Error, ErrorKind};

/// Depolama bölgesi.
///
/// İki bölge fiziksel olarak ayrı tutulur: log bölgesinin dolması veya bozulması
/// parametreleri **asla** etkilememelidir. Bir kaza sonrası log kurtarmaya
/// çalışırken kalibrasyonun kaybolması kabul edilemez.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Region {
    /// Parametre tablosu ve kalibrasyon. Küçük, seyrek yazılır.
    Params,
    /// Girdi-tam uçuş logu (ADR-0006). Büyük, sürekli yazılır.
    Log,
}

/// Kalıcı depolama.
///
/// # Sözleşme
///
/// - Tüm ofsetler bölge başına görelidir (`0..capacity(region)`).
/// - `write` yalnızca silinmiş alana yapılır. Silinmemiş alana yazma
///   `InvalidState` döndürebilir; sonucun tanımsız olmasına izin verilmez.
/// - `erase` ofset ve uzunluğu `erase_size` katı olmalıdır; aksi hâlde
///   `Misaligned`. Kısmi blok silme yapılmaz.
/// - Flash yazma/silme kesmeleri kilitleyebilir. Bu süre uygunluk testiyle
///   ölçülür ve bu işlemler **asla** kontrol döngüsünden çağrılmaz.
pub trait Storage {
    /// Hata tipi.
    type Error: Error;

    /// Bölgenin bayt cinsinden kapasitesi.
    fn capacity(&self, region: Region) -> u32;

    /// Bölgenin silme bloğu boyutu, bayt.
    fn erase_size(&self, region: Region) -> u32;

    /// Okur.
    fn read(&mut self, region: Region, offset: u32, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// Silinmiş alana yazar.
    fn write(&mut self, region: Region, offset: u32, data: &[u8]) -> Result<(), Self::Error>;

    /// Blok hizalı alanı siler.
    fn erase(&mut self, region: Region, offset: u32, len: u32) -> Result<(), Self::Error>;
}

/// `[offset, offset + len)` aralığının kapasite içinde olduğunu doğrular.
///
/// # Errors
///
/// Aralık kapasiteyi aşarsa veya toplama taşarsa [`ErrorKind::OutOfBounds`].
pub fn check_range(capacity: u32, offset: u32, len: usize) -> Result<(), ErrorKind> {
    let len = u32::try_from(len).map_err(|_| ErrorKind::OutOfBounds)?;
    match offset.checked_add(len) {
        Some(end) if end <= capacity => Ok(()),
        _ => Err(ErrorKind::OutOfBounds),
    }
}

/// Silme isteğini doğrular: aralık kapasite içinde ve blok hizalı olmalı.
///
/// # Errors
///
/// Kapasite dışı: `OutOfBounds`. Hizasız veya `erase_size == 0`: `Misaligned`.
pub fn check_erase(capacity: u32, erase_size: u32, offset: u32, len: u32) -> Result<(), ErrorKind> {
    check_range(capacity, offset, len as usize)?;
    if erase_size == 0 || !offset.is_multiple_of(erase_size) || !len.is_multiple_of(erase_size) {
        return Err(ErrorKind::Misaligned);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::MemStorage;

    #[test]
    fn aralik_kontrolu_tasmayi_yakalar() {
        assert_eq!(check_range(100, 90, 10), Ok(()));
        assert_eq!(check_range(100, 90, 11), Err(ErrorKind::OutOfBounds));
        assert_eq!(check_range(100, u32::MAX, 2), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn silme_hizalamasi() {
        assert_eq!(check_erase(4096, 1024, 1024, 2048), Ok(()));
        assert_eq!(
            check_erase(4096, 1024, 100, 1024),
            Err(ErrorKind::Misaligned)
        );
        assert_eq!(check_erase(4096, 1024, 0, 1000), Err(ErrorKind::Misaligned));
        assert_eq!(check_erase(4096, 0, 0, 0), Err(ErrorKind::Misaligned));
        assert_eq!(
            check_erase(4096, 1024, 4096, 1024),
            Err(ErrorKind::OutOfBounds)
        );
    }

    #[test]
    fn silinmemis_alana_yazma_reddedilir() {
        let mut s = MemStorage::<256, 1024>::new(64);
        s.write(Region::Params, 0, &[1, 2, 3]).unwrap();
        assert_eq!(
            s.write(Region::Params, 1, &[9]),
            Err(ErrorKind::InvalidState)
        );
        s.erase(Region::Params, 0, 64).unwrap();
        s.write(Region::Params, 1, &[9]).unwrap();
        let mut b = [0u8; 3];
        s.read(Region::Params, 0, &mut b).unwrap();
        assert_eq!(b, [0xFF, 9, 0xFF]);
    }

    #[test]
    fn log_bolgesi_parametreleri_etkilemez() {
        let mut s = MemStorage::<256, 1024>::new(64);
        s.write(Region::Params, 0, &[0xAB; 16]).unwrap();
        // Log bölgesini doldur ve tamamen sil.
        s.write(Region::Log, 0, &[0x11; 1024]).unwrap();
        s.erase(Region::Log, 0, 1024).unwrap();
        let mut b = [0u8; 16];
        s.read(Region::Params, 0, &mut b).unwrap();
        assert_eq!(b, [0xAB; 16]);
    }

    #[test]
    fn bolge_disi_okuma_panik_etmez() {
        let mut s = MemStorage::<256, 1024>::new(64);
        let mut b = [0u8; 8];
        assert_eq!(
            s.read(Region::Params, 252, &mut b),
            Err(ErrorKind::OutOfBounds)
        );
    }
}
