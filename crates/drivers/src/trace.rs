// SPDX-License-Identifier: GPL-3.0-or-later
//! Bus işlem izi (transaction trace) ile donanımsız sürücü testi (plan §6.6).
//!
//! İz bir metin dosyasıdır; her satır bir SPI işlemidir (`transaction`):
//!
//! ```text
//! # yorum
//! > W 0x10 0x01          # [0x10, 0x01] yaz
//! > R 0x0F -> 0x4F       # [0x0F | okuma bayrağı] yaz, 1 bayt oku -> 0x4F
//! ```
//!
//! [`TraceSpi`] izi sırayla oynatır. Sürücü beklenenden farklı bir işlem
//! yaparsa (yanlış register, yanlış değer, fazladan veya eksik işlem) ilk
//! sapma kaydedilir, bus hata döner ve [`TraceSpi::finish`] `Err` verir.
//! İzler gerçek donanımdan bir kez kaydedilir (logic analyzer veya
//! enstrümante bus), sonra kalıcı regresyon testi olur.
//!
//! Tahsis yapmaz: iz metni satır satır, istendikçe ayrıştırılır.

use core::str::Lines;

use oxi_hal::i2c;
use oxi_hal::spi::{self, Operation, SpiDevice};

/// Bir satırdaki en fazla veri baytı.
pub const MAX_BYTES: usize = 32;

/// İzden ilk sapma. `line` iz dosyasındaki 1 tabanlı satır numarasıdır.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Deviation {
    /// Sürücü `line`'daki işlemden farklı bir şey yaptı. `got`: sürücünün
    /// yazdığı ilk bayt (varsa).
    Unexpected {
        /// Beklenen işlemin satırı.
        line: usize,
        /// Sürücünün yazdığı ilk bayt.
        got: Option<u8>,
    },
    /// İz bitti ama sürücü işlem yapmaya devam etti.
    Extra {
        /// Sürücünün yazdığı ilk bayt.
        got: Option<u8>,
    },
    /// Sürücü `line`'daki işleme gelmeden durdu.
    Missing {
        /// Yapılmayan ilk işlemin satırı.
        line: usize,
    },
    /// İz satırı ayrıştırılamadı (iz dosyası hatalı).
    BadTrace {
        /// Hatalı satır.
        line: usize,
    },
}

/// İz oynatıcının bus hatası. Sürücüye yalnızca "bus arızalı" görünür;
/// ayrıntı [`TraceSpi::finish`]'tedir.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TraceError;

impl spi::Error for TraceError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Dir {
    Write,
    Read,
}

struct Step {
    line: usize,
    dir: Dir,
    reg: u8,
    data: [u8; MAX_BYTES],
    len: usize,
}

impl Step {
    fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }
}

/// İzi oynatan sahte SPI cihazı.
pub struct TraceSpi<'a> {
    lines: Lines<'a>,
    line: usize,
    read_flag: u8,
    deviation: Option<Deviation>,
}

impl<'a> TraceSpi<'a> {
    /// `read_flag`: okuma işleminde register adresine OR'lanan bayrak (çoğu
    /// SPI sensörde `0x80`). İz dosyası register'ı bayraksız yazar.
    pub fn new(trace: &'a str, read_flag: u8) -> Self {
        Self {
            lines: trace.lines(),
            line: 0,
            read_flag,
            deviation: None,
        }
    }

    /// Oynatmayı bitirir: iz tamamen ve sapmasız tüketildiyse `Ok`.
    ///
    /// # Errors
    /// İlk sapma veya tüketilmemiş ilk işlem.
    pub fn finish(mut self) -> Result<(), Deviation> {
        if let Some(d) = self.deviation {
            return Err(d);
        }
        match self.next_step() {
            None => Ok(()),
            Some(Ok(s)) => Err(Deviation::Missing { line: s.line }),
            Some(Err(d)) => Err(d),
        }
    }

    fn next_step(&mut self) -> Option<Result<Step, Deviation>> {
        loop {
            let raw = self.lines.next()?;
            self.line += 1;
            let text = raw.split('#').next().unwrap_or("").trim();
            if text.is_empty() {
                continue;
            }
            return Some(parse(text, self.line).ok_or(Deviation::BadTrace { line: self.line }));
        }
    }

    fn check(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), Deviation> {
        let got = match ops.first() {
            Some(Operation::Write(w)) => w.first().copied(),
            _ => None,
        };
        let step = match self.next_step() {
            None => return Err(Deviation::Extra { got }),
            Some(s) => s?,
        };
        let unexpected = Deviation::Unexpected {
            line: step.line,
            got,
        };
        match (step.dir, ops) {
            (Dir::Write, [Operation::Write(w)])
                if w.first() == Some(&step.reg) && &w[1..] == step.data() =>
            {
                Ok(())
            }
            (Dir::Read, [Operation::Write(w), Operation::Read(r)])
                if *w == [step.reg | self.read_flag] && r.len() == step.len =>
            {
                r.copy_from_slice(step.data());
                Ok(())
            }
            _ => Err(unexpected),
        }
    }
}

/// `W reg b...` veya `R reg -> b...`; başta `>` zorunlu.
fn parse(text: &str, line: usize) -> Option<Step> {
    let mut tok = text.strip_prefix('>')?.split_whitespace();
    let dir = match tok.next()? {
        "W" => Dir::Write,
        "R" => Dir::Read,
        _ => return None,
    };
    let reg = byte(tok.next()?)?;
    if dir == Dir::Read && tok.next()? != "->" {
        return None;
    }
    let mut step = Step {
        line,
        dir,
        reg,
        data: [0; MAX_BYTES],
        len: 0,
    };
    for t in tok {
        *step.data.get_mut(step.len)? = byte(t)?;
        step.len += 1;
    }
    if dir == Dir::Read && step.len == 0 {
        return None;
    }
    Some(step)
}

fn byte(t: &str) -> Option<u8> {
    match t.strip_prefix("0x") {
        Some(h) => u8::from_str_radix(h, 16).ok(),
        None => t.parse().ok(),
    }
}

impl spi::ErrorType for TraceSpi<'_> {
    type Error = TraceError;
}

impl SpiDevice for TraceSpi<'_> {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), TraceError> {
        if self.deviation.is_some() {
            return Err(TraceError);
        }
        self.check(ops).map_err(|d| {
            self.deviation = Some(d);
            TraceError
        })
    }
}

/// Kurulamayan I2C tipi: yalnızca SPI sürücüleri test edilirken
/// `ImuDevice<S, I>`'nın `I` parametresini doldurur.
pub enum NoI2c {}

impl i2c::ErrorType for NoI2c {
    type Error = core::convert::Infallible;
}

impl i2c::I2c for NoI2c {
    fn transaction(
        &mut self,
        _address: u8,
        _operations: &mut [i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        match *self {}
    }
}
