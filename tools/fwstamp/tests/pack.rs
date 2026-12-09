// SPDX-License-Identifier: BSD-3-Clause
//! The packer end to end: a built firmware in, an MCUboot-format image out
//! that the reader accepts with the F405's identity and layout.

use std::path::{Path, PathBuf};
use std::process::Command;

use oxi_board::fwstamp::{self, mcuboot};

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

/// A fake built firmware: some bytes with the stamp placeholder inside,
/// its vector table linked for slot A of layout L1 (`0x08010200`).
fn firmware(dir: &Path) -> PathBuf {
    firmware_at(dir, 0x0801_0200, "fw.bin")
}

/// The same, linked with its vector table at `base`.
fn firmware_at(dir: &Path, base: u32, name: &str) -> PathBuf {
    let mut f: Vec<u8> = (0..4096u32).map(|i| (i * 31).to_le_bytes()[0]).collect();
    f[0..4].copy_from_slice(&0x2002_0000u32.to_le_bytes());
    f[4..8].copy_from_slice(&(base + 0x199).to_le_bytes());
    f[1024..1032].copy_from_slice(&fwstamp::MAGIC);
    f[1032..1040].fill(0);
    let p = dir.join(name);
    std::fs::write(&p, f).unwrap();
    p
}

#[test]
fn a_firmware_not_linked_for_slot_a_is_refused() {
    let dir = std::env::temp_dir().join(format!("fwstamp-base-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mcu = root().join("mcu/stm32f405.toml");
    let out = dir.join("fw.img");
    // Linked at the flash base (before OB3): OxiBoot would never start it.
    let old = firmware_at(&dir, 0x0800_0000, "old.bin");
    let (ok, text) = run(&[
        "pack",
        "--mcu",
        mcu.to_str().unwrap(),
        old.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(!ok && text.contains("not in slot A"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_packed_f405_firmware_carries_the_chip_and_layout_l1() {
    let dir = std::env::temp_dir().join(format!("fwstamp-pack-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let fw = firmware(&dir);
    let out = dir.join("fw.img");
    let mcu = root().join("mcu/stm32f405.toml");
    let (ok, text) = run(&[
        "pack",
        "--mcu",
        mcu.to_str().unwrap(),
        "--version",
        "0.4.0+7",
        "--vehicles",
        "copter,plane",
        fw.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(ok, "{text}");
    let img = std::fs::read(&out).unwrap();
    let r = mcuboot::parse(&img).unwrap();
    let table = oxi_board::mcu::load(&mcu).unwrap();
    let layout = oxi_board::layout::resolve(&table).unwrap().unwrap();
    assert_eq!(r.header.load_addr, 0x0801_0000);
    assert_eq!(r.header.hdr_size, 0x200);
    assert_eq!(r.header.version.build, 7);
    assert_eq!(r.identity.dev_id, Some(0x413));
    assert_eq!(r.identity.layout_id, Some(layout.id));
    assert_eq!(r.identity.vehicles, Some(0b11));
    assert_eq!(r.identity.board_class, Some(mcuboot::BOARD_CLASS_ANY));
    // The firmware inside is stamped and its own boot check passes.
    let inner = r.payload(&img);
    let (at, s) = fwstamp::find(inner).unwrap();
    assert_eq!(fwstamp::verify(inner, at, &s), fwstamp::Verdict::Ok);

    let (ok, text) = run(&["show", out.to_str().unwrap()]);
    assert!(
        ok && text.contains("MCUboot image") && text.contains("dev_id 0x413"),
        "{text}"
    );
    // `pack` leaves its input as it was; stamped in place, it reads as format 1.
    let (ok, _) = run(&["show", fw.to_str().unwrap()]);
    assert!(!ok);
    assert!(run(&[fw.to_str().unwrap()]).0);
    let (ok, text) = run(&["show", fw.to_str().unwrap()]);
    assert!(ok && text.contains("stamped firmware (format 1)"), "{text}");
    // A firmware linked for one chip's layout is not packed for another's.
    let (ok, text) = run(&[
        "pack",
        "--mcu",
        root().join("mcu/stm32h757.toml").to_str().unwrap(),
        fw.to_str().unwrap(),
        out.to_str().unwrap(),
    ]);
    assert!(!ok && text.contains("is not in slot A"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn the_plain_stamp_still_works_as_before() {
    let dir = std::env::temp_dir().join(format!("fwstamp-plain-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let fw = firmware(&dir);
    let (ok, text) = run(&[fw.to_str().unwrap()]);
    assert!(ok && text.contains("4096 bytes"), "{text}");
    assert_eq!(
        fwstamp::format(&std::fs::read(&fw).unwrap()),
        fwstamp::Format::Stamp
    );
    let _ = std::fs::remove_dir_all(&dir);
}
