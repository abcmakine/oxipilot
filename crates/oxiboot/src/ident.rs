// SPDX-License-Identifier: BSD-3-Clause
//! The identity the host reads before a download (ADR-0042 part 7 and 9.3
//! step 1): OxiBoot's USB product string.
//!
//! `OxiBoot 0.1.0 dev=413 layout=L1-1a2b3c4d board=geprc-f405-hd`
//!
//! Version, device id (hex), layout name and id (hex), the board uid from
//! the board image (`-` without one). A host tool parses the `key=value`
//! words and refuses an image for another chip or layout before it sends
//! anything; OxiBoot refuses it again from the image's first block.

use crate::layout::Chip;

/// Room for the string (a USB string descriptor holds 126 characters).
pub const LEN: usize = 96;

struct Out<'a> {
    b: &'a mut [u8; LEN],
    n: usize,
}

impl Out<'_> {
    fn s(&mut self, s: &str) {
        for &c in s.as_bytes() {
            if self.n < LEN {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
    }
    fn dec(&mut self, mut v: u32) {
        let mut d = [0u8; 10];
        let mut i = d.len();
        loop {
            i -= 1;
            d[i] = b'0' + (v % 10) as u8;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        self.s(core::str::from_utf8(&d[i..]).unwrap_or(""));
    }
    fn hex(&mut self, v: u32, digits: u32) {
        for k in (0..digits).rev() {
            let x = (v >> (4 * k)) & 0xF;
            let c = if x < 10 {
                b'0' + x as u8
            } else {
                b'a' + (x - 10) as u8
            };
            self.s(core::str::from_utf8(&[c]).unwrap_or(""));
        }
    }
}

/// Writes the product string into `buf`; returns it.
pub fn product<'a>(buf: &'a mut [u8; LEN], chip: &Chip, version: u32, uid: &str) -> &'a str {
    let mut o = Out { b: buf, n: 0 };
    o.s("OxiBoot ");
    o.dec(version >> 24);
    o.s(".");
    o.dec((version >> 16) & 0xFF);
    o.s(".");
    o.dec(version & 0xFFFF);
    o.s(" dev=");
    o.hex(chip.dev_id, 3);
    o.s(" layout=");
    o.s(chip.layout_name);
    o.s("-");
    o.hex(chip.layout_id, 8);
    o.s(" board=");
    let printable = !uid.is_empty() && uid.bytes().all(|c| c.is_ascii_graphic());
    o.s(if printable { uid } else { "-" });
    let n = o.n;
    core::str::from_utf8(&buf[..n]).unwrap_or("OxiBoot")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::tests::L1;

    #[test]
    fn the_string_names_version_chip_layout_and_board() {
        let mut b = [0; LEN];
        let s = product(&mut b, &L1, 0x0001_0002, "geprc-f405-hd");
        let want = format!(
            "OxiBoot 0.1.2 dev=413 layout=L1-{:08x} board=geprc-f405-hd",
            L1.layout_id
        );
        assert_eq!(s, want);
        let s = product(&mut b, &L1, 0x0100_0000, "");
        assert!(s.starts_with("OxiBoot 1.0.0 dev=413 "));
        assert!(s.ends_with(" board=-"));
    }

    #[test]
    fn a_long_or_strange_uid_never_overflows() {
        let mut b = [0; LEN];
        let s = product(&mut b, &L1, 0, "bad uid\u{7f}");
        assert!(s.ends_with("board=-"));
        let long = "x".repeat(200);
        assert_eq!(product(&mut b, &L1, 0, &long).len(), LEN);
    }
}
