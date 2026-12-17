// SPDX-License-Identifier: BSD-3-Clause
//! The shape fingerprint (documented at the declaration in the crate root).

const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const PRIME: u64 = 0x0000_0100_0000_01b3;

/// The fingerprint so far, `h`, extended by the bytes of `s` and a
/// terminating zero (so `"ab", "c"` differs from `"a", "bc"`).
#[must_use]
pub const fn text(mut h: u64, s: &str) -> u64 {
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        h = (h ^ b[i] as u64).wrapping_mul(PRIME);
        i += 1;
    }
    (h ^ 0xff).wrapping_mul(PRIME)
}

/// `h` extended by the eight bytes of `v`, low first.
#[must_use]
pub const fn mix(mut h: u64, v: u64) -> u64 {
    let mut i = 0;
    while i < 8 {
        h = (h ^ ((v >> (8 * i)) & 0xff)).wrapping_mul(PRIME);
        i += 1;
    }
    h
}

/// A fresh fingerprint of one name.
#[must_use]
pub const fn named(s: &str) -> u64 {
    text(OFFSET, s)
}
