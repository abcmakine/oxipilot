// SPDX-License-Identifier: BSD-3-Clause
//! The `.apj` upload file end to end (ADR-0033 BC7e): a firmware linked
//! for the Cube Orange's slot A and its board image in, a file out that a
//! PX4/ArduPilot-style uploader reads, decoded here by its own small
//! readers (JSON field, base64, zlib stored blocks), not the writer's.

use std::path::{Path, PathBuf};
use std::process::Command;

use oxi_board::fwstamp;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn run(args: &[&str]) -> (bool, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_fwstamp"))
        .args(args)
        .output()
        .unwrap();
    (
        o.status.success(),
        String::from_utf8_lossy(&o.stdout).into_owned() + &String::from_utf8_lossy(&o.stderr),
    )
}

fn firmware_at(dir: &Path, base: u32) -> PathBuf {
    let mut f: Vec<u8> = (0..4096u32).map(|i| (i * 7).to_le_bytes()[0]).collect();
    f[0..4].copy_from_slice(&0x2002_0000u32.to_le_bytes());
    f[4..8].copy_from_slice(&(base + 0x299).to_le_bytes());
    f[1024..1032].copy_from_slice(&fwstamp::MAGIC);
    f[1032..1040].fill(0);
    let p = dir.join(format!("fw-{base:x}.bin"));
    std::fs::write(&p, f).unwrap();
    p
}

/// The value of `"key": ...` in the file: a number or a string's text.
fn field<'a>(json: &'a str, key: &str) -> &'a str {
    let k = format!("\"{key}\": ");
    let at = json.find(&k).unwrap_or_else(|| panic!("no {key}")) + k.len();
    let rest = &json[at..];
    if let Some(s) = rest.strip_prefix('"') {
        &s[..s.find('"').unwrap()]
    } else {
        rest[..rest.find([',', '\n']).unwrap()].trim()
    }
}

fn unbase64(s: &str) -> Vec<u8> {
    let v = |c: u8| match c {
        b'A'..=b'Z' => c - b'A',
        b'a'..=b'z' => c - b'a' + 26,
        b'0'..=b'9' => c - b'0' + 52,
        b'+' => 62,
        b'/' => 63,
        _ => panic!("not base64: {c}"),
    };
    let mut out = Vec::new();
    for q in s.as_bytes().chunks(4) {
        let n = q.iter().filter(|&&c| c != b'=').count();
        let w = q[..n]
            .iter()
            .enumerate()
            .fold(0u32, |w, (i, &c)| w | u32::from(v(c)) << (18 - 6 * i));
        out.extend_from_slice(&w.to_be_bytes()[1..n]);
    }
    out
}

/// Inflates a zlib stream of stored blocks, checking its header and
/// Adler-32 the way RFC 1950 states them.
fn inflate_stored(z: &[u8]) -> Vec<u8> {
    assert_eq!(z[0] & 0x0F, 8, "deflate");
    assert_eq!((u16::from(z[0]) << 8 | u16::from(z[1])) % 31, 0, "FCHECK");
    let mut i = 2;
    let mut out = Vec::new();
    loop {
        let hdr = z[i];
        assert_eq!(hdr >> 1 & 3, 0, "stored block");
        let n = usize::from(u16::from_le_bytes([z[i + 1], z[i + 2]]));
        let nn = u16::from_le_bytes([z[i + 3], z[i + 4]]);
        assert_eq!(!nn as usize, n, "NLEN");
        out.extend_from_slice(&z[i + 5..i + 5 + n]);
        i += 5 + n;
        if hdr & 1 == 1 {
            break;
        }
    }
    let (mut a, mut b) = (1u32, 0u32);
    for &x in &out {
        a = (a + u32::from(x)) % 65521;
        b = (b + a) % 65521;
    }
    assert_eq!(&z[i..i + 4], &(b << 16 | a).to_be_bytes(), "Adler-32");
    assert_eq!(z.len(), i + 4);
    out
}

#[test]
fn the_cube_upload_file_carries_its_board_id_the_firmware_and_the_board_image() {
    let dir = std::env::temp_dir().join(format!("fwstamp-apj-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let fw = firmware_at(&dir, 0x0802_0000);
    let oxb = dir.join("cube.oxb");
    std::fs::write(&oxb, b"OXB1 board image bytes").unwrap();
    let out = dir.join("cube.apj");
    let board = root().join("boards/cube-orange.toml");
    let mcu = root().join("mcu/stm32h743.toml");
    let (ok, text) = run(&[
        "apj",
        "--board",
        board.to_str().unwrap(),
        "--mcu",
        mcu.to_str().unwrap(),
        "--image",
        oxb.to_str().unwrap(),
        fw.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(ok, "{text}");
    let json = std::fs::read_to_string(&out).unwrap();
    // The Cube Orange's bootloader id (the Orange+ is 1063).
    assert_eq!(field(&json, "board_id"), "140");
    assert_eq!(field(&json, "magic"), "APJFWv1");
    // Bank 1 sector 1 to the end of bank 2: 2 MB less the 128 KB loader.
    assert_eq!(field(&json, "image_maxsize"), "1966080");
    let img = inflate_stored(&unbase64(field(&json, "image")));
    assert_eq!(field(&json, "image_size"), img.len().to_string());
    // The firmware at slot A's start, stamped (length and CRC filled).
    let (at, s) = fwstamp::find(&img[..4096]).expect("stamp");
    assert_eq!(at, 1024);
    assert_eq!(s.len, 4096);
    assert_eq!(fwstamp::verify(&img[..4096], at, &s), fwstamp::Verdict::Ok);
    assert_eq!(&img[0..4], &0x2002_0000u32.to_le_bytes());
    // 0xFF up to sector 6, the board image there, 0xFF to a flash word.
    let board_at = 0x080C_0000 - 0x0802_0000;
    assert!(img[4096..board_at].iter().all(|&b| b == 0xFF));
    assert_eq!(&img[board_at..board_at + 22], b"OXB1 board image bytes");
    assert_eq!(img.len() % 32, 0);
    assert!(img[board_at + 22..].iter().all(|&b| b == 0xFF));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_board_loaded_through_oxiboot_gets_no_upload_file() {
    let dir = std::env::temp_dir().join(format!("fwstamp-apj-no-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let fw = firmware_at(&dir, 0x0801_0200);
    let oxb = dir.join("g.oxb");
    std::fs::write(&oxb, b"x").unwrap();
    let out = dir.join("g.apj");
    let (ok, text) = run(&[
        "apj",
        "--board",
        root().join("boards/geprc-f405-hd.toml").to_str().unwrap(),
        "--mcu",
        root().join("mcu/stm32f405.toml").to_str().unwrap(),
        "--image",
        oxb.to_str().unwrap(),
        fw.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(!ok && text.contains("no [boot.interim]"), "{text}");
    assert!(!out.exists());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_firmware_not_linked_for_slot_a_is_refused_for_the_cube() {
    let dir = std::env::temp_dir().join(format!("fwstamp-apj-hdr-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // Linked at the flash base (the F405's old place), not at slot A.
    let fw = firmware_at(&dir, 0x0800_0000);
    let oxb = dir.join("c.oxb");
    std::fs::write(&oxb, b"x").unwrap();
    let out = dir.join("c.apj");
    let (ok, text) = run(&[
        "apj",
        "--board",
        root().join("boards/cube-orange.toml").to_str().unwrap(),
        "--mcu",
        root().join("mcu/stm32h743.toml").to_str().unwrap(),
        "--image",
        oxb.to_str().unwrap(),
        fw.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(!ok && text.contains("not in slot A"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}
