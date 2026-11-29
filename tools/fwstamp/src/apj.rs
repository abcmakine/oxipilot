// SPDX-License-Identifier: BSD-3-Clause
//! The `.apj` upload file of a board still loaded through the bootloader it
//! shipped with (`[boot.interim]`, ADR-0042 part 9.2 stage 1; ADR-0033
//! BC7e).
//!
//! The file is JSON: the bootloader's board id, a magic word, and the
//! image as base64 of a zlib stream (the PX4/ArduPilot upload format, as
//! their uploaders read it: `image`, `board_id`, `image_size`,
//! `image_maxsize`). The image is the stamped firmware at slot A's start,
//! `0xFF` up to the board image's address, then the board image, so one
//! upload writes both: that bootloader erases every application sector on
//! each upload. The zlib stream uses stored (uncompressed) blocks, which
//! every zlib reader accepts; no compression library is needed.

/// What goes into one `.apj`.
pub struct Apj<'a> {
    /// The bootloader's board id (`[boot.interim] board_id`).
    pub board_id: u32,
    /// `magic`: `APJFWv1` for ArduPilot's bootloader, `PX4FWv1` for PX4's.
    pub magic: &'a str,
    /// `summary` and `description`.
    pub summary: &'a str,
    /// The flash the bootloader may write, bytes from slot A's start.
    pub image_maxsize: u32,
    /// `version`: the firmware's version (`fwstamp apj --version`).
    pub version: &'a str,
}

/// The upload image: `fw` at offset 0, `board` at `board_at` (offset from
/// slot A's start), `0xFF` between, padded with `0xFF` to `align`.
///
/// # Errors
/// The firmware reaches the board image, or the whole exceeds `max`.
pub fn image(
    fw: &[u8],
    board: &[u8],
    board_at: usize,
    align: usize,
    max: u32,
) -> Result<Vec<u8>, String> {
    if fw.len() > board_at {
        return Err(format!(
            "firmware {} bytes reaches the board image at offset {board_at:#x}",
            fw.len()
        ));
    }
    let mut img = Vec::with_capacity(board_at + board.len() + align);
    img.extend_from_slice(fw);
    img.resize(board_at, 0xFF);
    img.extend_from_slice(board);
    let a = align.max(1);
    img.resize(img.len().div_ceil(a) * a, 0xFF);
    if img.len() > max as usize {
        return Err(format!(
            "upload image {} bytes exceeds the bootloader's {max} bytes",
            img.len()
        ));
    }
    Ok(img)
}

/// The `.apj` text for `img`.
#[must_use]
pub fn json(a: &Apj<'_>, img: &[u8]) -> String {
    let s = escape(a.summary);
    format!(
        "{{\n    \"board_id\": {},\n    \"magic\": \"{}\",\n    \"description\": \"Oxipilot firmware for {s}\",\n    \"image\": \"{}\",\n    \"build_time\": 0,\n    \"summary\": \"{s}\",\n    \"version\": \"{}\",\n    \"image_size\": {},\n    \"image_maxsize\": {},\n    \"git_identity\": \"\",\n    \"board_revision\": 0\n}}\n",
        a.board_id,
        escape(a.magic),
        base64(&zlib_stored(img)),
        escape(a.version),
        img.len(),
        a.image_maxsize
    )
}

fn escape(s: &str) -> String {
    s.chars()
        .filter(|c| !c.is_control())
        .flat_map(|c| match c {
            '"' | '\\' => vec!['\\', c],
            _ => vec![c],
        })
        .collect()
}

/// A zlib stream (RFC 1950) of stored deflate blocks (RFC 1951 3.2.4).
#[must_use]
pub fn zlib_stored(data: &[u8]) -> Vec<u8> {
    const MAX: usize = 0xFFFF;
    let mut out = Vec::with_capacity(data.len() + data.len() / MAX * 5 + 16);
    out.extend_from_slice(&[0x78, 0x01]); // deflate, 32 KB window, no dictionary
    let mut chunks = data.chunks(MAX).peekable();
    if chunks.peek().is_none() {
        out.extend_from_slice(&[1, 0, 0, 0xFF, 0xFF]);
    }
    while let Some(c) = chunks.next() {
        out.push(u8::from(chunks.peek().is_none())); // BFINAL, BTYPE 00
        #[allow(clippy::cast_possible_truncation, reason = "chunks of at most 0xFFFF")]
        let n = c.len() as u16;
        out.extend_from_slice(&n.to_le_bytes());
        out.extend_from_slice(&(!n).to_le_bytes());
        out.extend_from_slice(c);
    }
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

/// Adler-32 (RFC 1950 8.2).
#[must_use]
pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    b << 16 | a
}

/// Standard base64 with padding (RFC 4648 4).
#[must_use]
pub fn base64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut s = String::with_capacity(data.len().div_ceil(3) * 4);
    for c in data.chunks(3) {
        let w = u32::from(c[0]) << 16
            | u32::from(c.get(1).copied().unwrap_or(0)) << 8
            | u32::from(c.get(2).copied().unwrap_or(0));
        for i in 0..4 {
            if i <= c.len() {
                s.push(char::from(T[(w >> (18 - 6 * i) & 63) as usize]));
            } else {
                s.push('=');
            }
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_matches_the_rfc_vectors() {
        for (i, o) in [
            ("", ""),
            ("f", "Zg=="),
            ("fo", "Zm8="),
            ("foo", "Zm9v"),
            ("foob", "Zm9vYg=="),
            ("fooba", "Zm9vYmE="),
            ("foobar", "Zm9vYmFy"),
        ] {
            assert_eq!(base64(i.as_bytes()), o);
        }
    }

    #[test]
    fn adler32_of_wikipedia_is_the_known_value() {
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }

    #[test]
    fn a_firmware_that_reaches_the_board_image_is_refused() {
        assert!(image(&[0; 9], &[1], 8, 4, 100).is_err());
        assert!(image(&[0; 8], &[1; 200], 8, 4, 100).is_err());
        let i = image(&[0; 3], &[1, 2], 8, 32, 100).unwrap();
        assert_eq!(i.len(), 32);
        assert_eq!(&i[..10], &[0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 1, 2]);
        assert!(i[10..].iter().all(|&b| b == 0xFF));
    }

    #[test]
    fn the_upload_file_carries_the_firmware_version_it_was_given() {
        let a = Apj {
            board_id: 140,
            magic: "APJFWv1",
            summary: "x",
            image_maxsize: 64,
            version: "0.1.0",
        };
        assert!(json(&a, &[0; 4]).contains("\"version\": \"0.1.0\","));
    }
}
