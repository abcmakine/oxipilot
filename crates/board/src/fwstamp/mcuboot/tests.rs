// SPDX-License-Identifier: BSD-3-Clause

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
