// SPDX-License-Identifier: BSD-3-Clause
//! The firmware version file, shared by `build.rs` here and
//! `crates/firmware-k3/build.rs`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// The firmware's version (`OUT_DIR/version.rs`): the numbers of this
/// crate's `version` in Cargo.toml (the one source of the number) and the
/// git commit the build was made from, `git rev-parse --short=8 HEAD`,
/// with "-dirty" when tracked files differ from it. Without git (or
/// outside a checkout) the hash is "unknown" and the build goes on.
/// `src`: the firmware's sources, relative to the package (an edit there
/// makes the tree dirty).
pub fn write_version(dir: &Path, out: &Path, src: &str) {
    let num = |k: &str| -> u8 {
        env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("{k} is not a number under 256"))
    };
    let (major, minor, patch) = (
        num("CARGO_PKG_VERSION_MAJOR"),
        num("CARGO_PKG_VERSION_MINOR"),
        num("CARGO_PKG_VERSION_PATCH"),
    );
    let git = |args: &[&str]| -> Option<String> {
        let o = std::process::Command::new("git")
            .args(args)
            .current_dir(dir)
            .output()
            .ok()?;
        o.status
            .success()
            .then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
    };
    let hash = git(&["rev-parse", "--short=8", "HEAD"])
        .filter(|h| !h.is_empty() && h.bytes().all(|b| b.is_ascii_hexdigit()));
    let dirty = hash.is_some()
        && git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|s| !s.is_empty());
    let hash = hash.unwrap_or_else(|| "unknown".to_string());
    let build = if dirty {
        format!("{hash}-dirty")
    } else {
        hash.clone()
    };
    // A new commit, a checkout or a staged change: HEAD, the branch's ref
    // and the index move. Only files that exist (a missing one would rerun
    // every build).
    let mut watch = vec![];
    if let Some(g) = git(&["rev-parse", "--absolute-git-dir"]) {
        watch.push(PathBuf::from(&g).join("HEAD"));
        watch.push(PathBuf::from(&g).join("index"));
    }
    if let Some(c) = git(&["rev-parse", "--path-format=absolute", "--git-common-dir"]) {
        watch.push(PathBuf::from(&c).join("packed-refs"));
        if let Some(r) = git(&["symbolic-ref", "-q", "HEAD"]) {
            watch.push(PathBuf::from(&c).join(r));
        }
    }
    for w in watch.iter().filter(|w| w.exists()) {
        println!("cargo:rerun-if-changed={}", w.display());
    }
    // An edit to the firmware's sources makes the tree dirty.
    println!("cargo:rerun-if-changed={src}");
    println!("cargo:rerun-if-changed=Cargo.toml");
    let mut custom = [0u8; 8];
    for (d, s) in custom.iter_mut().zip(hash.bytes()) {
        *d = s;
    }
    fs::write(
        out.join("version.rs"),
        format!(
            "/// Cargo.toml's version, major.\n\
             pub const MAJOR: u8 = {major};\n\
             /// Minor.\n\
             pub const MINOR: u8 = {minor};\n\
             /// Patch.\n\
             pub const PATCH: u8 = {patch};\n\
             /// The version as text.\n\
             pub const VERSION: &str = \"{major}.{minor}.{patch}\";\n\
             /// The build: the git commit's first 8 characters, \"-dirty\" when\n\
             /// tracked files had changes, or \"unknown\" without git.\n\
             pub const BUILD: &str = \"{build}\";\n\
             /// The commit hash alone, ASCII, zero-padded (`flight_custom_version`).\n\
             pub const HASH: [u8; 8] = {custom:?};\n"
        ),
    )
    .expect("write version.rs");
}
