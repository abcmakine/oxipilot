// SPDX-License-Identifier: BSD-3-Clause
//! Payload helpers and the `msg!` macro every message is declared with.

pub(crate) struct W<'a>(pub(crate) &'a mut [u8], pub(crate) usize);
impl W<'_> {
    pub(crate) fn b(&mut self, x: &[u8]) {
        self.0[self.1..self.1 + x.len()].copy_from_slice(x);
        self.1 += x.len();
    }
}

/// Reads a short payload after filling it out with zeros.
pub(crate) struct R<'a>(pub(crate) &'a [u8], pub(crate) usize);
impl R<'_> {
    pub(crate) fn take<const K: usize>(&mut self) -> [u8; K] {
        let mut a = [0u8; K];
        for (i, x) in a.iter_mut().enumerate() {
            *x = self.0.get(self.1 + i).copied().unwrap_or(0);
        }
        self.1 += K;
        a
    }
}

macro_rules! msg {
    // `@plain`: the message is also `oxi_plain::Plain` with the feature
    // `plain` (a topic that may cross images, ADR-0031 P6).
    (@plain $($rest:tt)*) => {
        msg!(#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))] $($rest)*);
    };
    (
        $(#[$doc:meta])* $name:ident, id = $id:literal, crc = $crc:literal, len = $len:literal,
        { $( $(#[$fdoc:meta])* $f:ident : $t:ty ),* $(,)? }
    ) => {
        $(#[$doc])*
        #[derive(Clone, Copy, PartialEq, Debug, Default)]
        pub struct $name {
            $( $(#[$fdoc])* pub $f: $t, )*
        }
        impl Message for $name {
            const ID: u32 = $id;
            const CRC_EXTRA: u8 = $crc;
            const LEN: usize = $len;
            fn write(&self, out: &mut [u8]) {
                let mut w = W(out, 0);
                $( w.b(&self.$f.to_le_bytes()); )*
            }
            fn read(p: &[u8]) -> Self {
                let mut r = R(p, 0);
                Self { $( $f: <$t>::from_le_bytes(r.take()), )* }
            }
        }
    };
}
