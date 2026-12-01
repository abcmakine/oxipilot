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
fn u32_at(b: &[u8], at: usize) -> Option<u32> {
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

/// What [`pack`] writes besides the firmware.
#[cfg(feature = "std")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pack {
    /// `ih_load_addr`: slot A's start.
    pub load_addr: u32,
    /// `ih_hdr_size`: at least [`HEADER_LEN`]; the packer uses the vector
    /// table's alignment so the firmware's vectors stay aligned.
    pub hdr_size: u16,
    /// `ih_ver`.
    pub version: Version,
    /// The protected identity TLVs (absent ones are not written).
    pub identity: Identity,
    /// A signature to carry (the packer signs nothing yet).
    pub signature: Option<Signature>,
}

/// Why [`pack`] refused.
#[cfg(feature = "std")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PackError {
    /// `hdr_size` below [`HEADER_LEN`].
    HeaderTooSmall,
    /// The firmware is longer than `u32`, or a TLV area than `u16`.
    TooLarge,
    /// The firmware starts with [`IMAGE_MAGIC`]: it is packed already.
    AlreadyPacked,
}

/// Wraps a built firmware (its own stamp already filled) in the header and
/// the TLVs.
///
/// # Errors
/// See [`PackError`].
#[cfg(feature = "std")]
pub fn pack(firmware: &[u8], p: &Pack) -> Result<std::vec::Vec<u8>, PackError> {
    use std::vec::Vec;
    if usize::from(p.hdr_size) < HEADER_LEN {
        return Err(PackError::HeaderTooSmall);
    }
    if u32_at(firmware, 0) == Some(IMAGE_MAGIC) {
        return Err(PackError::AlreadyPacked);
    }
    let img_size = u32::try_from(firmware.len()).map_err(|_| PackError::TooLarge)?;
    let tlv = |out: &mut Vec<u8>, t: u16, d: &[u8]| {
        out.extend_from_slice(&t.to_le_bytes());
        out.extend_from_slice(&u16::try_from(d.len()).unwrap_or(u16::MAX).to_le_bytes());
        out.extend_from_slice(d);
    };
    let mut prot = Vec::new();
    let id = &p.identity;
    for (t, v) in [
        (TLV_DEV_ID, id.dev_id),
        (TLV_LAYOUT_ID, id.layout_id),
        (TLV_BOARD_CLASS, id.board_class),
        (TLV_VEHICLES, id.vehicles),
        (TLV_MIN_OXIBOOT, id.min_oxiboot),
    ] {
        if let Some(v) = v {
            tlv(&mut prot, t, &v.to_le_bytes());
        }
    }
    let protect_tlv_size = if prot.is_empty() {
        0
    } else {
        u16::try_from(prot.len() + 4).map_err(|_| PackError::TooLarge)?
    };
    let mut out = Vec::with_capacity(usize::from(p.hdr_size) + firmware.len() + 256);
    out.extend_from_slice(&IMAGE_MAGIC.to_le_bytes());
    out.extend_from_slice(&p.load_addr.to_le_bytes());
    out.extend_from_slice(&p.hdr_size.to_le_bytes());
    out.extend_from_slice(&protect_tlv_size.to_le_bytes());
    out.extend_from_slice(&img_size.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.push(p.version.major);
    out.push(p.version.minor);
    out.extend_from_slice(&p.version.revision.to_le_bytes());
    out.extend_from_slice(&p.version.build.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    let mut prot_area = Vec::new();
    if protect_tlv_size != 0 {
        prot_area.extend_from_slice(&TLV_PROT_INFO_MAGIC.to_le_bytes());
        prot_area.extend_from_slice(&protect_tlv_size.to_le_bytes());
        prot_area.extend_from_slice(&prot);
    }
    // The identity preview: the protected area again in the padding, when
    // it fits (it does with a vector-table-aligned header).
    if !prot_area.is_empty() && HEADER_LEN + prot_area.len() <= usize::from(p.hdr_size) {
        out.extend_from_slice(&prot_area);
    }
    out.resize(usize::from(p.hdr_size), 0);
    out.extend_from_slice(firmware);
    out.extend_from_slice(&prot_area);
    let hash = crate::sha256::digest(&out);
    let mut area = Vec::new();
    tlv(&mut area, TLV_SHA256, &hash);
    if let Some(s) = &p.signature {
        tlv(&mut area, TLV_KEYHASH, &s.key_hash);
        tlv(&mut area, TLV_ED25519, &s.ed25519);
    }
    let tot = u16::try_from(area.len() + 4).map_err(|_| PackError::TooLarge)?;
    out.extend_from_slice(&TLV_INFO_MAGIC.to_le_bytes());
    out.extend_from_slice(&tot.to_le_bytes());
    out.extend_from_slice(&area);
    Ok(out)
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn firmware() -> Vec<u8> {
        let mut f: Vec<u8> = (0..1000u32).map(|i| (i * 13).to_le_bytes()[0]).collect();
        f[200..208].copy_from_slice(&super::super::MAGIC);
        f[208..216].fill(0);
        super::super::stamp(&mut f).unwrap();
        f
    }

    fn params() -> Pack {
        Pack {
            load_addr: 0x0801_0000,
            hdr_size: 0x200,
            version: Version::parse("0.3.1+42").unwrap(),
            identity: Identity {
                dev_id: Some(0x413),
                layout_id: Some(0xDEAD_BEEF),
                board_class: Some(BOARD_CLASS_ANY),
                vehicles: Some(0b1),
                min_oxiboot: Some(1 << 24),
            },
            signature: None,
        }
    }

    #[test]
    fn a_packed_image_reads_back_with_every_field() {
        let fw = firmware();
        let img = pack(&fw, &params()).unwrap();
        let r = parse(&img).unwrap();
        assert_eq!(r.header.load_addr, 0x0801_0000);
        assert_eq!(r.header.hdr_size, 0x200);
        assert_eq!(r.header.img_size, 1000);
        assert_eq!(r.header.flags, 0);
        assert_eq!(
            r.header.version,
            Version {
                major: 0,
                minor: 3,
                revision: 1,
                build: 42
            }
        );
        assert_eq!(r.identity, params().identity);
        // Five 8-byte TLVs plus the 4-byte info header.
        assert_eq!(r.header.protect_tlv_size, 44);
        assert_eq!(r.payload(&img), &fw[..]);
        assert_eq!(r.len, img.len());
        assert_eq!(r.signature, None);
        assert_eq!(&img[..4], &[0x3d, 0xb8, 0xf3, 0x96]);
    }

    #[test]
    fn the_old_stamp_inside_still_verifies() {
        let img = pack(&firmware(), &params()).unwrap();
        let r = parse(&img).unwrap();
        let fw = r.payload(&img);
        let (at, s) = super::super::find(fw).unwrap();
        assert_eq!(super::super::verify(fw, at, &s), super::super::Verdict::Ok);
    }

    #[test]
    fn a_changed_byte_anywhere_in_the_hashed_part_is_refused() {
        let img = pack(&firmware(), &params()).unwrap();
        // header, padding, firmware, a protected TLV's value
        for at in [12, 100, 0x200 + 500, 0x200 + 1000 + 12] {
            let mut bad = img.clone();
            bad[at] ^= 1;
            assert!(parse(&bad).is_err(), "byte {at}");
        }
        let mut bad = img.clone();
        bad[0x200 + 1000 + 8] ^= 1;
        assert_eq!(parse(&bad), Err(Error::HashMismatch));
    }

    #[test]
    fn a_signature_is_carried_and_read_back() {
        let mut p = params();
        p.signature = Some(Signature {
            key_hash: [7; 32],
            ed25519: [9; 64],
        });
        let img = pack(&firmware(), &p).unwrap();
        assert_eq!(parse(&img).unwrap().signature, p.signature);
        // TLV area: info 4 + sha 36 + key hash 36 + signature 68.
        let r = parse(&img).unwrap();
        let tlv_at = 0x200 + 1000 + usize::from(r.header.protect_tlv_size);
        assert_eq!(u16_at(&img, tlv_at + 2), Some(4 + 36 + 36 + 68));
    }

    #[test]
    fn the_identity_is_readable_from_the_first_block() {
        let img = pack(&firmware(), &params()).unwrap();
        // 76 bytes: the header and the preview, no firmware, no TLV area.
        let (h, id) = preview(&img[..HEADER_LEN + 44]).unwrap();
        assert_eq!(id, params().identity);
        assert_eq!(h.load_addr, 0x0801_0000);
        assert!(preview_matches(&img, &h));
        // Without the copy (a standard packer zero-fills the padding).
        let mut plain = img.clone();
        plain[HEADER_LEN..HEADER_LEN + 44].fill(0);
        assert_eq!(preview(&plain), Err(Error::NoPreview));
        assert!(!preview_matches(&plain, &h));
        let mut p = params();
        p.identity = Identity::default();
        let bare = pack(&firmware(), &p).unwrap();
        assert_eq!(preview(&bare), Err(Error::NoPreview));
    }

    #[test]
    fn an_unsealed_image_checks_without_its_first_word() {
        let img = pack(&firmware(), &params()).unwrap();
        let mut held = img.clone();
        held[..4].fill(0xFF);
        assert_eq!(parse(&held), Err(Error::BadMagic));
        assert_eq!(parse_unsealed(&held), parse(&img));
        held[0x200 + 3] ^= 1;
        assert_eq!(parse_unsealed(&held), Err(Error::HashMismatch));
    }

    #[test]
    fn parse_held_agrees_with_parse() {
        let img = pack(&firmware(), &params()).unwrap();
        let mut erased = img.clone();
        erased[..32].fill(0xFF);
        assert!(parse_unsealed(&erased).is_err());
        assert_eq!(parse_held(&erased, &img[..32]), parse(&img));
        assert_eq!(parse_held(&erased[..4], &img[..32]), Err(Error::Truncated));
        assert_eq!(parse_held(&erased, &img[..2]), Err(Error::Truncated));
        let mut bad = img[..32].to_vec();
        bad[12] ^= 1; // img_size
        assert!(parse_held(&erased, &bad).is_err());
        erased[0x200 + 3] ^= 1;
        assert_eq!(parse_held(&erased, &img[..32]), Err(Error::HashMismatch));
    }

    #[test]
    fn an_image_without_identity_has_no_protected_area() {
        let mut p = params();
        p.identity = Identity::default();
        let img = pack(&firmware(), &p).unwrap();
        let r = parse(&img).unwrap();
        assert_eq!(r.header.protect_tlv_size, 0);
        assert_eq!(r.identity, Identity::default());
    }

    #[test]
    fn broken_images_are_refused_without_a_panic() {
        let img = pack(&firmware(), &params()).unwrap();
        assert_eq!(parse(&img[..10]), Err(Error::Truncated));
        assert_eq!(parse(&img[..img.len() - 1]), Err(Error::Truncated));
        assert_eq!(parse(&firmware()), Err(Error::BadMagic));
        assert_eq!(parse(&[]), Err(Error::Truncated));
        let mut small = img.clone();
        small[8] = 16;
        small[9] = 0;
        assert_eq!(parse(&small), Err(Error::BadHeaderSize));
        let mut p = params();
        p.hdr_size = 16;
        assert_eq!(pack(&firmware(), &p), Err(PackError::HeaderTooSmall));
        assert_eq!(pack(&img, &params()), Err(PackError::AlreadyPacked));
        // Every prefix: an error, never a panic.
        for n in 0..img.len() {
            assert!(parse(&img[..n]).is_err());
        }
    }

    #[test]
    fn versions_parse_as_imgtool_writes_them() {
        assert_eq!(
            Version::parse("1.2.3+4"),
            Some(Version {
                major: 1,
                minor: 2,
                revision: 3,
                build: 4
            })
        );
        assert_eq!(
            Version::parse("2"),
            Some(Version {
                major: 2,
                ..Version::default()
            })
        );
        assert_eq!(Version::parse("1.2.3.4"), None);
        assert_eq!(Version::parse("300.0.0"), None);
    }
}
