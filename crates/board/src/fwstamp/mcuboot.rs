// SPDX-License-Identifier: BSD-3-Clause
//! The firmware image format (ADR-0042 part 6, Decision 7): MCUboot's
//! header and TLV layout, written here from MCUboot's published design
//! document (its "Image format" and "Protected TLVs" sections; read log in
//! `docs/clean-room-policy.md`), not from its code.
//!
//! ```text
//! 0            header (32 bytes), zero padding up to `hdr_size`
//! hdr_size     the firmware (`img_size` bytes; its own 16-byte stamp inside)
//! +img_size    protected TLV area: info 0x6908 + our identity TLVs
//! +protect     TLV area: info 0x6907 + SHA-256 [+ key hash + ED25519]
//! ```
//!
//! All fields little endian. The SHA-256 TLV covers the header, its
//! padding, the firmware and the protected TLV area (info included): so
//! the identity cannot be changed without the hash failing.
//!
//! **Identity preview** (ADR-0042 OB2 notes, DL130): the packer also copies
//! the protected TLV area, byte for byte, into the header's padding at
//! offset [`HEADER_LEN`]. MCUboot's design only says the header is padded
//! to `hdr_size`, so a standard reader ignores the copy, and the hash
//! covers it. OxiBoot receives an image as a stream and has to refuse a
//! foreign one before it erases anything, which it cannot do from TLVs
//! that arrive last; [`preview`] reads the copy from the first block, and
//! OxiBoot checks after the download that the copy and the real area are
//! the same bytes ([`preview_matches`]).
//!
//! **First word last**: OxiBoot writes everything but the magic, checks the
//! image with [`parse_unsealed`], then writes the magic (PX4's rule in our
//! header's form), so a cut download never reads as an image. The
//! signature's format is fixed now ([`TLV_KEYHASH`] and [`TLV_ED25519`]
//! over the 32-byte hash, as the design's diagram says: "only hash"); it
//! is carried and read, not verified (ADR-0042 S5, a later package).
//!
//! Our identity rides in vendor TLVs (`0x00A0..=0x00FF`, the range the
//! design reserves for vendors), each a `u32`:
//! [`TLV_DEV_ID`], [`TLV_LAYOUT_ID`], [`TLV_BOARD_CLASS`],
//! [`TLV_VEHICLES`], [`TLV_MIN_OXIBOOT`]. A TLV type the reader does not
//! know is skipped (a later firmware may carry more); one of ours twice
//! is refused.
//!
//! [`parse`] is `no_std` and allocates nothing (OxiBoot will run it);
//! [`pack`] needs `std` (the host packer, `tools/fwstamp`).

#[cfg(feature = "std")]
mod pack;

#[cfg(feature = "std")]
pub use pack::{Pack, PackError, pack};

/// `ih_magic`.
pub const IMAGE_MAGIC: u32 = 0x96f3_b83d;
/// The header struct's size, bytes.
pub const HEADER_LEN: usize = 32;
/// Info header of the (unprotected) TLV area.
pub const TLV_INFO_MAGIC: u16 = 0x6907;
/// Info header of the protected TLV area.
pub const TLV_PROT_INFO_MAGIC: u16 = 0x6908;
/// SHA-256 of the public key that signed the image (32 bytes).
pub const TLV_KEYHASH: u16 = 0x0001;
/// SHA-256 of header, firmware and protected TLVs (32 bytes).
pub const TLV_SHA256: u16 = 0x0010;
/// ED25519 signature of the SHA-256 (64 bytes).
pub const TLV_ED25519: u16 = 0x0024;
/// Ours: the chip's `DEV_ID` (`[mcu] dev_id`).
pub const TLV_DEV_ID: u16 = 0x00A0;
/// Ours: the layout id the firmware was linked for ([`crate::layout`]).
pub const TLV_LAYOUT_ID: u16 = 0x00A1;
/// Ours: the board class; [`BOARD_CLASS_ANY`] for a firmware that runs on
/// every board of the chip (its board data comes from the board image).
pub const TLV_BOARD_CLASS: u16 = 0x00A2;
/// Ours: the vehicle classes the firmware supports, bit `i` =
/// [`VEHICLES`]`[i]`.
pub const TLV_VEHICLES: u16 = 0x00A3;
/// Ours: the oldest OxiBoot that may start it, `major << 24 | minor << 16
/// | revision`.
pub const TLV_MIN_OXIBOOT: u16 = 0x00A4;
/// [`TLV_BOARD_CLASS`]: any board of the chip.
pub const BOARD_CLASS_ANY: u32 = 0;
/// Names of the [`TLV_VEHICLES`] bits, in bit order.
pub const VEHICLES: [&str; 5] = ["copter", "plane", "vtol", "rover", "boat"];

/// `ih_ver`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Version {
    /// `iv_major`.
    pub major: u8,
    /// `iv_minor`.
    pub minor: u8,
    /// `iv_revision`.
    pub revision: u16,
    /// `iv_build_num`.
    pub build: u32,
}

impl Version {
    /// `major.minor.revision+build` (the last two optional), as `imgtool`
    /// writes it.
    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        let (v, build) = match s.split_once('+') {
            Some((v, b)) => (v, b.parse().ok()?),
            None => (s, 0),
        };
        let mut it = v.split('.');
        let major = it.next()?.parse().ok()?;
        let minor = it.next().map_or(Some(0), |x| x.parse().ok())?;
        let revision = it.next().map_or(Some(0), |x| x.parse().ok())?;
        if it.next().is_some() {
            return None;
        }
        Some(Self {
            major,
            minor,
            revision,
            build,
        })
    }
}

/// The header (`struct image_header`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Header {
    /// `ih_load_addr`: where the image (its header) lies, slot A's start.
    /// MCUboot reads it only with `IMAGE_F_RAM_LOAD`, which we never set.
    pub load_addr: u32,
    /// `ih_hdr_size`: the firmware's offset from the header's start.
    pub hdr_size: u16,
    /// `ih_protect_tlv_size`: the protected TLV area, its info included.
    pub protect_tlv_size: u16,
    /// `ih_img_size`: the firmware's length, header not included.
    pub img_size: u32,
    /// `ih_flags` (0: a plain bootable image).
    pub flags: u32,
    /// `ih_ver`.
    pub version: Version,
}

/// Our protected TLVs. `None`: absent.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Identity {
    /// [`TLV_DEV_ID`].
    pub dev_id: Option<u32>,
    /// [`TLV_LAYOUT_ID`].
    pub layout_id: Option<u32>,
    /// [`TLV_BOARD_CLASS`].
    pub board_class: Option<u32>,
    /// [`TLV_VEHICLES`].
    pub vehicles: Option<u32>,
    /// [`TLV_MIN_OXIBOOT`].
    pub min_oxiboot: Option<u32>,
}

/// The signature TLVs (format fixed, not verified yet).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Signature {
    /// [`TLV_KEYHASH`].
    pub key_hash: [u8; 32],
    /// [`TLV_ED25519`].
    pub ed25519: [u8; 64],
}

/// A parsed image whose hash matched.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Image {
    /// The header.
    pub header: Header,
    /// Our identity TLVs.
    pub identity: Identity,
    /// The hash TLV's value (it matched the content).
    pub sha256: [u8; 32],
    /// The signature, when present (not verified).
    pub signature: Option<Signature>,
    /// Bytes from the header's start to the end of the TLV area.
    pub len: usize,
}

impl Image {
    /// The firmware inside `img` (the slice [`parse`] read).
    #[must_use]
    pub fn payload<'a>(&self, img: &'a [u8]) -> &'a [u8] {
        let at = usize::from(self.header.hdr_size);
        img.get(at..at + self.header.img_size as usize)
            .unwrap_or(&[])
    }
}

/// Why an image was refused.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// No [`IMAGE_MAGIC`] at the start.
    BadMagic,
    /// `hdr_size` smaller than the header struct.
    BadHeaderSize,
    /// The data ends before the sizes say.
    Truncated,
    /// A TLV info header with the wrong magic or size, or a TLV that runs
    /// past its area.
    BadTlvArea,
    /// A TLV with the wrong length for its type, or one of ours twice.
    BadTlv(u16),
    /// No SHA-256 TLV.
    NoHash,
    /// The SHA-256 does not match: the image is not what was packed.
    HashMismatch,
    /// No identity preview in the header's padding ([`preview`]).
    NoPreview,
}

fn u16_at(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at + 2)?.try_into().ok()?))
}
pub(super) fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

/// Reads the header at the start of `b`.
///
/// # Errors
/// [`Error::BadMagic`], [`Error::Truncated`], [`Error::BadHeaderSize`].
pub fn header(b: &[u8]) -> Result<Header, Error> {
    header_with(b, true)
}

fn header_with(b: &[u8], sealed: bool) -> Result<Header, Error> {
    if b.len() < HEADER_LEN {
        return Err(
            if sealed && b.len() >= 4 && u32_at(b, 0) != Some(IMAGE_MAGIC) {
                Error::BadMagic
            } else {
                Error::Truncated
            },
        );
    }
    let w = |at| u32_at(b, at).unwrap_or(0);
    let h = |at| u16_at(b, at).unwrap_or(0);
    if sealed && w(0) != IMAGE_MAGIC {
        return Err(Error::BadMagic);
    }
    let hdr = Header {
        load_addr: w(4),
        hdr_size: h(8),
        protect_tlv_size: h(10),
        img_size: w(12),
        flags: w(16),
        version: Version {
            major: b[20],
            minor: b[21],
            revision: h(22),
            build: w(24),
        },
    };
    if usize::from(hdr.hdr_size) < HEADER_LEN {
        return Err(Error::BadHeaderSize);
    }
    Ok(hdr)
}

/// Walks the TLVs of one area `[at, end)` after its info header.
fn tlvs(
    b: &[u8],
    mut at: usize,
    end: usize,
    mut f: impl FnMut(u16, &[u8]) -> Result<(), Error>,
) -> Result<(), Error> {
    while at < end {
        let (Some(t), Some(l)) = (u16_at(b, at), u16_at(b, at + 2)) else {
            return Err(Error::BadTlvArea);
        };
        let data_end = at + 4 + usize::from(l);
        if data_end > end {
            return Err(Error::BadTlvArea);
        }
        f(t, &b[at + 4..data_end])?;
        at = data_end;
    }
    Ok(())
}

fn word(t: u16, d: &[u8], slot: &mut Option<u32>) -> Result<(), Error> {
    if d.len() != 4 || slot.is_some() {
        return Err(Error::BadTlv(t));
    }
    *slot = Some(u32::from_le_bytes([d[0], d[1], d[2], d[3]]));
    Ok(())
}

/// Reads one protected TLV area `[at, at + size)` (its info included).
fn protected(b: &[u8], at: usize, size: u16) -> Result<Identity, Error> {
    let end = at + usize::from(size);
    if end > b.len() {
        return Err(Error::Truncated);
    }
    if u16_at(b, at) != Some(TLV_PROT_INFO_MAGIC) || u16_at(b, at + 2) != Some(size) {
        return Err(Error::BadTlvArea);
    }
    let mut identity = Identity::default();
    tlvs(b, at + 4, end, |t, d| match t {
        TLV_DEV_ID => word(t, d, &mut identity.dev_id),
        TLV_LAYOUT_ID => word(t, d, &mut identity.layout_id),
        TLV_BOARD_CLASS => word(t, d, &mut identity.board_class),
        TLV_VEHICLES => word(t, d, &mut identity.vehicles),
        TLV_MIN_OXIBOOT => word(t, d, &mut identity.min_oxiboot),
        _ => Ok(()),
    })?;
    Ok(identity)
}

/// The header and the identity preview from the first bytes of an image
/// (the first block of a download): enough to refuse a foreign image before
/// anything is erased. Nothing is hashed here; [`parse`] or
/// [`parse_unsealed`] check the whole image afterwards.
///
/// # Errors
/// [`Error::NoPreview`] when the image has no protected area or its copy is
/// not in the padding; the errors of [`header`]; a malformed copy.
pub fn preview(b: &[u8]) -> Result<(Header, Identity), Error> {
    let h = header(b)?;
    if h.protect_tlv_size == 0
        || HEADER_LEN + usize::from(h.protect_tlv_size) > usize::from(h.hdr_size)
        || u16_at(b, HEADER_LEN) != Some(TLV_PROT_INFO_MAGIC)
    {
        return Err(Error::NoPreview);
    }
    Ok((h, protected(b, HEADER_LEN, h.protect_tlv_size)?))
}

/// The protected TLV area and its preview in the padding are the same
/// bytes (`false` when either is missing).
#[must_use]
pub fn preview_matches(b: &[u8], h: &Header) -> bool {
    let n = usize::from(h.protect_tlv_size);
    let real = usize::from(h.hdr_size) + h.img_size as usize;
    match (b.get(HEADER_LEN..HEADER_LEN + n), b.get(real..real + n)) {
        (Some(a), Some(r)) => n != 0 && a == r,
        _ => false,
    }
}

/// Reads and checks a packed image: header, both TLV areas, the hash.
///
/// # Errors
/// See [`Error`].
pub fn parse(b: &[u8]) -> Result<Image, Error> {
    parse_with(b, true)
}

/// As [`parse`], for an image whose first word (the magic) is not written
/// yet: the first four bytes are taken to be [`IMAGE_MAGIC`], whatever they
/// hold (erased flash), for the header and for the hash.
///
/// # Errors
/// See [`Error`] ([`Error::BadMagic`] never).
pub fn parse_unsealed(b: &[u8]) -> Result<Image, Error> {
    parse_with(b, false)
}

/// As [`parse`], for an image whose first `head.len()` bytes are not
/// written yet and are held in `head` (OxiBoot on the STM32H7 holds back
/// the whole first 32-byte flash word, which cannot be programmed twice):
/// the header and the hash's first bytes come from `head`, the rest from
/// `b`. `head` is at most one header long and holds the magic.
///
/// # Errors
/// See [`Error`]; [`Error::Truncated`] when `head` is shorter than four
/// bytes or longer than a header, or `b` shorter than a header.
#[cfg(any(feature = "std", feature = "held-word"))]
pub fn parse_held(b: &[u8], head: &[u8]) -> Result<Image, Error> {
    if head.len() < 4 || head.len() > HEADER_LEN {
        return Err(Error::Truncated);
    }
    let mut first = [0u8; HEADER_LEN];
    first.copy_from_slice(b.get(..HEADER_LEN).ok_or(Error::Truncated)?);
    first[..head.len()].copy_from_slice(head);
    let header = header_with(&first, true)?;
    body(b, header, head)
}

fn parse_with(b: &[u8], sealed: bool) -> Result<Image, Error> {
    let header = header_with(b, sealed)?;
    let img_end = usize::from(header.hdr_size)
        .checked_add(header.img_size as usize)
        .ok_or(Error::Truncated)?;
    if img_end > b.len() {
        return Err(Error::Truncated);
    }
    let mut identity = Identity::default();
    let mut at = img_end;
    if header.protect_tlv_size != 0 {
        identity = protected(b, at, header.protect_tlv_size)?;
        at += usize::from(header.protect_tlv_size);
    }
    let hashed = at;
    if u16_at(b, at) != Some(TLV_INFO_MAGIC) {
        return Err(Error::BadTlvArea);
    }
    let tot = usize::from(u16_at(b, at + 2).ok_or(Error::Truncated)?);
    if tot < 4 {
        return Err(Error::BadTlvArea);
    }
    let end = at + tot;
    if end > b.len() {
        return Err(Error::Truncated);
    }
    let mut sha = None;
    let mut key_hash = None;
    let mut sig = None;
    tlvs(b, at + 4, end, |t, d| {
        let fixed = |n: usize| {
            if d.len() == n {
                Ok(())
            } else {
                Err(Error::BadTlv(t))
            }
        };
        match t {
            TLV_SHA256 => {
                fixed(32)?;
                sha = Some(<[u8; 32]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            TLV_KEYHASH => {
                fixed(32)?;
                key_hash = Some(<[u8; 32]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            TLV_ED25519 => {
                fixed(64)?;
                sig = Some(<[u8; 64]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            _ => {}
        }
        Ok(())
    })?;
    let sha256 = sha.ok_or(Error::NoHash)?;
    let mut h = crate::sha256::Sha256::new();
    h.update(&IMAGE_MAGIC.to_le_bytes());
    h.update(&b[4..hashed]);
    if h.finish() != sha256 {
        return Err(Error::HashMismatch);
    }
    let signature = match (key_hash, sig) {
        (Some(key_hash), Some(ed25519)) => Some(Signature { key_hash, ed25519 }),
        (None, None) => None,
        _ => return Err(Error::BadTlv(TLV_ED25519)),
    };
    Ok(Image {
        header,
        identity,
        sha256,
        signature,
        len: end,
    })
}

#[cfg(any(feature = "std", feature = "held-word"))]
/// The TLV areas and the hash of an image whose header is read; the hash
/// starts with `head` in place of `b`'s first `head.len()` bytes.
/// The walk of [`parse_with`], kept as a second copy on purpose: sharing
/// one function moved the F405 OxiBoot binary (whose bytes are held
/// constant, ADR-0042 "H7 family"). A change to one is made to both; the
/// test `parse_held_agrees_with_parse` holds them together.
fn body(b: &[u8], header: Header, head: &[u8]) -> Result<Image, Error> {
    let img_end = usize::from(header.hdr_size)
        .checked_add(header.img_size as usize)
        .ok_or(Error::Truncated)?;
    if img_end > b.len() {
        return Err(Error::Truncated);
    }
    let mut identity = Identity::default();
    let mut at = img_end;
    if header.protect_tlv_size != 0 {
        identity = protected(b, at, header.protect_tlv_size)?;
        at += usize::from(header.protect_tlv_size);
    }
    let hashed = at;
    if u16_at(b, at) != Some(TLV_INFO_MAGIC) {
        return Err(Error::BadTlvArea);
    }
    let tot = usize::from(u16_at(b, at + 2).ok_or(Error::Truncated)?);
    if tot < 4 {
        return Err(Error::BadTlvArea);
    }
    let end = at + tot;
    if end > b.len() {
        return Err(Error::Truncated);
    }
    let mut sha = None;
    let mut key_hash = None;
    let mut sig = None;
    tlvs(b, at + 4, end, |t, d| {
        let fixed = |n: usize| {
            if d.len() == n {
                Ok(())
            } else {
                Err(Error::BadTlv(t))
            }
        };
        match t {
            TLV_SHA256 => {
                fixed(32)?;
                sha = Some(<[u8; 32]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            TLV_KEYHASH => {
                fixed(32)?;
                key_hash = Some(<[u8; 32]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            TLV_ED25519 => {
                fixed(64)?;
                sig = Some(<[u8; 64]>::try_from(d).map_err(|_| Error::BadTlv(t))?);
            }
            _ => {}
        }
        Ok(())
    })?;
    let sha256 = sha.ok_or(Error::NoHash)?;
    let mut h = crate::sha256::Sha256::new();
    h.update(head);
    h.update(&b[head.len()..hashed]);
    if h.finish() != sha256 {
        return Err(Error::HashMismatch);
    }
    let signature = match (key_hash, sig) {
        (Some(key_hash), Some(ed25519)) => Some(Signature { key_hash, ed25519 }),
        (None, None) => None,
        _ => return Err(Error::BadTlv(TLV_ED25519)),
    };
    Ok(Image {
        header,
        identity,
        sha256,
        signature,
        len: end,
    })
}

#[cfg(all(test, feature = "std"))]
mod tests;
