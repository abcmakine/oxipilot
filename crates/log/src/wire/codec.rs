// SPDX-License-Identifier: BSD-3-Clause
//! The encoder, the decoder, the `Wire` trait, its primitive impls and
//! the `wire_struct!`/`wire_enum!` macros the other files use.

use core_types::{Duration, EscRpmSample, ParamId, SensorId, Timestamp};

/// Decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DecodeError {
    /// The data ended earlier than expected.
    Truncated,
    /// Unknown enum tag.
    BadTag(u8),
    /// A count exceeds the allowed capacity.
    TooMany,
    /// Bytes were left over after the payload was decoded: a schema mismatch.
    TrailingBytes,
    /// The header magic bytes or the schema version do not match.
    BadHeader,
    /// A logged parameter's value fails its definition in this build
    /// (a name this build does not have is counted, not an error).
    BadParam,
}

/// A writer that writes into a fixed buffer and does not panic. If the buffer
/// is too small, [`Writer::overflowed`] is set and later writes are ignored.
pub struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
    overflow: bool,
}

impl<'a> Writer<'a> {
    /// A new writer.
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            pos: 0,
            overflow: false,
        }
    }

    /// Writes raw bytes.
    pub fn bytes(&mut self, b: &[u8]) {
        if self.overflow {
            return;
        }
        match self.buf.get_mut(self.pos..self.pos + b.len()) {
            Some(dst) => {
                dst.copy_from_slice(b);
                self.pos += b.len();
            }
            None => self.overflow = true,
        }
    }

    /// Number of bytes written.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.pos
    }

    /// Whether nothing was written.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.pos == 0
    }

    /// Whether the buffer overflowed.
    #[must_use]
    pub const fn overflowed(&self) -> bool {
        self.overflow
    }
}

/// A reader that reads from a slice.
pub struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    /// A new reader.
    #[must_use]
    pub const fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    /// Reads `n` bytes.
    ///
    /// # Errors
    ///
    /// [`DecodeError::Truncated`] if there is not enough data.
    pub fn bytes(&mut self, n: usize) -> Result<&'a [u8], DecodeError> {
        let b = self
            .buf
            .get(self.pos..self.pos + n)
            .ok_or(DecodeError::Truncated)?;
        self.pos += n;
        Ok(b)
    }

    /// Whether every byte was read (a record's optional tail, schema 32).
    #[cfg(feature = "nn")]
    #[must_use]
    pub const fn at_end(&self) -> bool {
        self.pos >= self.buf.len()
    }

    /// Returns an error if unread bytes are left.
    ///
    /// # Errors
    ///
    /// [`DecodeError::TrailingBytes`] if bytes are left.
    pub const fn finish(&self) -> Result<(), DecodeError> {
        if self.pos == self.buf.len() {
            Ok(())
        } else {
            Err(DecodeError::TrailingBytes)
        }
    }
}

/// A type that can be encoded into the log schema.
pub trait Wire: Sized {
    /// Encodes.
    fn put(&self, w: &mut Writer<'_>);
    /// Decodes.
    ///
    /// # Errors
    ///
    /// Corrupt data or data that does not match the schema.
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError>;
}

macro_rules! wire_int {
    ($($t:ty),*) => {$(
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                w.bytes(&self.to_le_bytes());
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                let mut a = [0u8; size_of::<$t>()];
                a.copy_from_slice(r.bytes(size_of::<$t>())?);
                Ok(<$t>::from_le_bytes(a))
            }
        }
    )*};
}
wire_int!(u8, u16, u32, u64, i16, i32, i64);

impl Wire for f32 {
    fn put(&self, w: &mut Writer<'_>) {
        self.to_bits().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u32::get(r).map(f32::from_bits)
    }
}

impl Wire for bool {
    fn put(&self, w: &mut Writer<'_>) {
        u8::from(*self).put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(false),
            1 => Ok(true),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}

impl<T: Wire> Wire for Option<T> {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            None => 0u8.put(w),
            Some(v) => {
                1u8.put(w);
                v.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(None),
            1 => T::get(r).map(Some),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}

impl<T: Wire + Copy + Default, const N: usize> Wire for [T; N] {
    fn put(&self, w: &mut Writer<'_>) {
        for v in self {
            v.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let mut a = [T::default(); N];
        for v in &mut a {
            *v = T::get(r)?;
        }
        Ok(a)
    }
}

impl Wire for Timestamp {
    fn put(&self, w: &mut Writer<'_>) {
        self.as_micros().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u64::get(r).map(Timestamp::from_micros)
    }
}

/// ESC replies (schema 20): the time, the output count, then only the
/// reported outputs' periods (a quad writes 8 + 1 + 8 bytes, not 25).
impl Wire for EscRpmSample {
    fn put(&self, w: &mut Writer<'_>) {
        self.t.put(w);
        let n = usize::from(self.n).min(core_types::MAX_ESC_OUTPUTS);
        #[allow(clippy::cast_possible_truncation, reason = "at most MAX_ESC_OUTPUTS")]
        (n as u8).put(w);
        for p in self.period_us.iter().take(n) {
            p.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let t = Timestamp::get(r)?;
        let n = u8::get(r)?;
        if usize::from(n) > core_types::MAX_ESC_OUTPUTS {
            return Err(DecodeError::TooMany);
        }
        let mut period_us = [0u16; core_types::MAX_ESC_OUTPUTS];
        for p in period_us.iter_mut().take(usize::from(n)) {
            *p = u16::get(r)?;
        }
        Ok(Self { t, n, period_us })
    }
}

impl Wire for Duration {
    fn put(&self, w: &mut Writer<'_>) {
        self.as_micros().put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        i64::get(r).map(Duration::from_micros)
    }
}

impl Wire for SensorId {
    fn put(&self, w: &mut Writer<'_>) {
        self.0.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        u8::get(r).map(SensorId)
    }
}

impl Wire for ParamId {
    fn put(&self, w: &mut Writer<'_>) {
        w.bytes(self.as_bytes());
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        <[u8; 16]>::get(r).map(ParamId::from_bytes)
    }
}

/// Structs whose fields are encoded in order. The field order is the schema.
macro_rules! wire_struct {
    ($t:ident { $($f:ident),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                $( self.$f.put(w); )*
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                Ok(Self { $( $f: Wire::get(r)?, )* })
            }
        }
    };
    // Fields encoded in order; the rest (not in this record) from `$rest`.
    ($t:ident { $($f:ident),* $(,)? } .. $rest:expr) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                $( self.$f.put(w); )*
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                Ok(Self { $( $f: Wire::get(r)?, )* ..$rest })
            }
        }
    };
}

/// Enums that carry no data: one fixed `u8` tag per variant.
macro_rules! wire_enum {
    ($t:ident { $($v:ident = $n:literal),* $(,)? }) => {
        impl Wire for $t {
            fn put(&self, w: &mut Writer<'_>) {
                let tag: u8 = match self { $( $t::$v => $n, )* };
                tag.put(w);
            }
            fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
                match u8::get(r)? {
                    $( $n => Ok($t::$v), )*
                    t => Err(DecodeError::BadTag(t)),
                }
            }
        }
    };
}
