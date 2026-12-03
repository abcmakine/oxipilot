// SPDX-License-Identifier: BSD-3-Clause
//! The protobuf wire format, read only: fields of one message, each a
//! number and a value. Every read is bounds-checked; a malformed byte
//! string gives an error, never a panic.

/// One field's value as the wire carries it.
#[derive(Clone, Copy)]
pub enum Value<'a> {
    /// Wire type 0.
    Varint(u64),
    /// Wire type 1 (eight bytes; no field nngen reads has it, so the
    /// value is skipped).
    Fixed64,
    /// Wire type 2: a string, bytes, a message or a packed list.
    Bytes(&'a [u8]),
    /// Wire type 5 (four bytes, little-endian).
    Fixed32(u32),
}

impl Value<'_> {
    fn kind(self) -> &'static str {
        match self {
            Self::Varint(_) => "varint",
            Self::Fixed64 => "64-bit",
            Self::Bytes(_) => "length-delimited",
            Self::Fixed32(_) => "32-bit",
        }
    }
}

/// The fields of one message, in order.
pub struct Fields<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Fields<'a> {
    /// The fields of `buf`.
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn byte(&mut self) -> Result<u8, String> {
        let b = *self
            .buf
            .get(self.pos)
            .ok_or_else(|| format!("truncated at byte {}", self.pos))?;
        self.pos += 1;
        Ok(b)
    }

    fn varint(&mut self) -> Result<u64, String> {
        let mut v = 0_u64;
        for k in 0..10 {
            let b = self.byte()?;
            v |= u64::from(b & 0x7F) << (7 * k);
            if b & 0x80 == 0 {
                return Ok(v);
            }
        }
        Err(format!("varint longer than 10 bytes at byte {}", self.pos))
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|e| *e <= self.buf.len())
            .ok_or_else(|| {
                format!(
                    "{n} bytes asked at byte {}, {} left",
                    self.pos,
                    self.buf.len() - self.pos
                )
            })?;
        let s = &self.buf[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    /// The next field, `None` at the end of the message.
    pub fn next_field(&mut self) -> Result<Option<(u32, Value<'a>)>, String> {
        if self.pos >= self.buf.len() {
            return Ok(None);
        }
        let key = self.varint()?;
        let number = u32::try_from(key >> 3)
            .ok()
            .filter(|n| *n > 0)
            .ok_or_else(|| format!("field number {} not valid", key >> 3))?;
        let value = match key & 7 {
            0 => Value::Varint(self.varint()?),
            1 => {
                self.take(8)?;
                Value::Fixed64
            }
            2 => {
                let n = usize::try_from(self.varint()?).map_err(|_| "length too large")?;
                Value::Bytes(self.take(n)?)
            }
            5 => {
                let b = self.take(4)?;
                let mut a = [0_u8; 4];
                a.copy_from_slice(b);
                Value::Fixed32(u32::from_le_bytes(a))
            }
            w => {
                return Err(format!(
                    "field {number}: wire type {w} not read (groups are not used by ONNX)"
                ));
            }
        };
        Ok(Some((number, value)))
    }
}

fn wrong(what: &str, v: Value<'_>, want: &str) -> String {
    format!("{what}: {} on the wire, {want} expected", v.kind())
}

/// A varint field.
pub fn varint(what: &str, v: Value<'_>) -> Result<u64, String> {
    match v {
        Value::Varint(x) => Ok(x),
        _ => Err(wrong(what, v, "varint")),
    }
}

/// A signed 64-bit integer field (`int64`, two's complement varint).
pub fn int64(what: &str, v: Value<'_>) -> Result<i64, String> {
    // `int64` is the varint's bits as two's complement.
    #[allow(clippy::cast_possible_wrap)]
    varint(what, v).map(|x| x as i64)
}

/// A length-delimited field: bytes or a message.
pub fn bytes<'a>(what: &str, v: Value<'a>) -> Result<&'a [u8], String> {
    match v {
        Value::Bytes(b) => Ok(b),
        _ => Err(wrong(what, v, "length-delimited")),
    }
}

/// A UTF-8 string field.
pub fn string(what: &str, v: Value<'_>) -> Result<String, String> {
    let b = bytes(what, v)?;
    String::from_utf8(b.to_vec()).map_err(|_| format!("{what}: not UTF-8"))
}

/// A `float` field.
pub fn float(what: &str, v: Value<'_>) -> Result<f32, String> {
    match v {
        Value::Fixed32(x) => Ok(f32::from_bits(x)),
        _ => Err(wrong(what, v, "32-bit")),
    }
}

/// A `repeated int64`, packed or one value per field; appended to `out`.
pub fn int64s(what: &str, v: Value<'_>, out: &mut Vec<i64>) -> Result<(), String> {
    match v {
        Value::Bytes(b) => {
            let mut f = Fields::new(b);
            while f.pos < b.len() {
                // `int64` is the varint's bits as two's complement.
                #[allow(clippy::cast_possible_wrap)]
                out.push(f.varint().map_err(|e| format!("{what}: {e}"))? as i64);
            }
            Ok(())
        }
        _ => {
            out.push(int64(what, v)?);
            Ok(())
        }
    }
}

/// A `repeated float`, packed or one value per field; appended to `out`.
pub fn floats(what: &str, v: Value<'_>, out: &mut Vec<f32>) -> Result<(), String> {
    match v {
        Value::Bytes(b) => {
            if b.len() % 4 != 0 {
                return Err(format!(
                    "{what}: {} bytes, not a whole number of floats",
                    b.len()
                ));
            }
            out.extend(
                b.chunks_exact(4)
                    .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])),
            );
            Ok(())
        }
        _ => {
            out.push(float(what, v)?);
            Ok(())
        }
    }
}
