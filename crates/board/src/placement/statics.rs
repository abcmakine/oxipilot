// SPDX-License-Identifier: BSD-3-Clause
//! State shared outside the bus (ADR-0031 P5): the `[[shared]]` checks
//! and the scan of the sources for `static` items.

use super::manifest::{CONTROL_CORE_ENDS, SHARE_KINDS, TaskManifest};
use crate::lint::Report;
use std::collections::{BTreeMap, BTreeSet};
use std::format;
use std::string::String;
use std::vec::Vec;

/// `[[shared]]` checks of the manifest alone (names, declarations).
pub(super) fn check_shared(m: &TaskManifest, r: &mut Report) {
    let mut seen = BTreeSet::new();
    for (i, s) in m.shared.iter().enumerate() {
        let first = s.statics.first().map_or("(none)", String::as_str);
        let at = format!("tasks.toml: [[shared]] {first}");
        if s.statics.is_empty() {
            r.placement(format!("tasks.toml: [[shared]] #{}: no statics", i + 1));
        }
        for st in &s.statics {
            if !static_path_ok(st) {
                r.placement(format!(
                    "{at}: \"{st}\" is not <module>::<NAME> (lower snake case modules, an upper case name)"
                ));
            }
            if !seen.insert(st.as_str()) {
                r.placement(format!(
                    "tasks.toml: [[shared]]: static \"{st}\" is listed twice"
                ));
            }
        }
        if !SHARE_KINDS.contains(&s.share.as_str()) {
            r.placement(format!(
                "{at}: share = \"{}\" is unknown (known: {})",
                s.share,
                SHARE_KINDS.join(", ")
            ));
            continue;
        }
        let mut ends = BTreeSet::new();
        for e in s.ends() {
            if !CONTROL_CORE_ENDS.contains(&e.as_str()) && m.get(e).is_none() {
                r.placement(format!(
                    "{at}: \"{e}\" is neither a task nor {}",
                    CONTROL_CORE_ENDS.join(" nor ")
                ));
            }
            if !ends.insert(e.as_str()) {
                r.placement(format!("{at}: \"{e}\" is listed twice in writes and reads"));
            }
        }
        if s.work.is_some() && s.share != "core" {
            r.placement(format!(
                "{at}: work is stated for share = \"core\" only (share = \"{}\")",
                s.share
            ));
        }
        match s.share.as_str() {
            "const" if !ends.is_empty() => r.placement(format!(
                "{at}: share = \"const\" has no writes and no reads (nothing to check)"
            )),
            "image" => {
                let writers: Vec<&str> = s
                    .writes
                    .iter()
                    .map(String::as_str)
                    .filter(|w| *w != "boot")
                    .collect();
                if writers.len() > 1 && !writers.iter().all(|w| m.on_control_core(w)) {
                    r.placement(format!(
                        "{at}: share = \"image\" needs one writer, or writers all on the control core by the manifest; written by {}",
                        writers.join(", ")
                    ));
                }
            }
            "core" if s.work.is_none() => {
                let ends: Vec<&str> = ends.into_iter().collect();
                if !m.pinned_together(&ends) {
                    r.placement(format!(
                        "{at}: share = \"core\" but a placement may put {} on different cores; state what it needs (work = \"...\")",
                        ends.join(", ")
                    ));
                }
            }
            _ => {}
        }
    }
}

/// `module::NAME` (one or more lower snake case modules, an upper snake
/// case name).
fn static_path_ok(p: &str) -> bool {
    let parts: Vec<&str> = p.split("::").collect();
    let lower = |s: &str| {
        s.starts_with(|c: char| c.is_ascii_lowercase())
            && s.bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
    };
    let upper = |s: &str| {
        s.starts_with(|c: char| c.is_ascii_uppercase())
            && s.bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
    };
    parts.len() >= 2
        && parts[..parts.len() - 1].iter().all(|s| lower(s))
        && parts.last().is_some_and(|s| upper(s))
}

/// One `static` item found in a source file by [`scan_statics`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FoundStatic {
    /// `<module>::<NAME>`, as `[[shared]]` names it.
    pub path: String,
    /// Its type as written (whitespace collapsed).
    pub kind: String,
    /// `file:line`.
    pub at: String,
}

impl FoundStatic {
    /// A topic: its type is a generated alias (`crate::topic::<Name>`), so
    /// its definition is a `[topic.*]` of the manifest.
    pub fn is_topic(&self) -> bool {
        self.kind.starts_with("crate::topic::")
    }
}

/// Every `static` item of a Rust source file (`pub`, `pub(..)`, `mut`, at
/// any indentation, inside a function too), with comments, string and
/// character literals left out. `module` is the path the manifest uses for
/// the file (`main`, `platform_embassy::f4::bdshot`).
///
/// A text scan, not a parser: it sees every `static` written in the file,
/// whatever its type (a new wrapper type cannot hide one), but not statics
/// that a macro expands to (task pools, `bind_interrupts!`), nor generated
/// files (`OUT_DIR`), nor a `static` keyword at the end of a line with its
/// name on the next.
pub fn scan_statics(module: &str, file: &str, src: &str) -> Vec<FoundStatic> {
    let code = strip_comments_and_literals(src);
    let mut found = Vec::new();
    let mut offset = 0;
    for (i, line) in code.split('\n').enumerate() {
        let start = offset;
        offset += line.len() + 1;
        let mut rest = line.trim_start();
        if let Some(r) = rest.strip_prefix("pub") {
            let r2 = r.trim_start();
            rest = match r2.strip_prefix('(') {
                Some(x) => match x.find(')') {
                    Some(k) if x[k + 1..].starts_with(char::is_whitespace) => {
                        x[k + 1..].trim_start()
                    }
                    _ => continue,
                },
                None if r.starts_with(char::is_whitespace) => r2,
                None => continue,
            };
        }
        let Some(r) = rest.strip_prefix("static") else {
            continue;
        };
        if !r.starts_with(char::is_whitespace) {
            continue;
        }
        let mut r = r.trim_start();
        if let Some(x) = r.strip_prefix("mut")
            && x.starts_with(char::is_whitespace)
        {
            r = x.trim_start();
        }
        let name: String = r
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        if name.is_empty() {
            continue;
        }
        // The type runs from the colon to the `=`, possibly over lines.
        let after = start + (line.len() - r.len()) + name.len();
        let tail = &code[after..];
        let kind = match (tail.find(':'), tail.find('=')) {
            (Some(c), Some(e)) if c < e => tail[c + 1..e]
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" "),
            _ => String::new(),
        };
        found.push(FoundStatic {
            path: format!("{module}::{name}"),
            kind,
            at: format!("{file}:{}", i + 1),
        });
    }
    found
}

/// The text with comments and the contents of string and character
/// literals blanked (line breaks kept, so line numbers stay).
fn strip_comments_and_literals(src: &str) -> String {
    let b = src.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let blank = |c: u8| if c == b'\n' { b'\n' } else { b' ' };
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        let next = b.get(i + 1).copied();
        if c == b'/' && next == Some(b'/') {
            while i < b.len() && b[i] != b'\n' {
                out.push(b' ');
                i += 1;
            }
        } else if c == b'/' && next == Some(b'*') {
            let mut depth = 0;
            while i < b.len() {
                if b[i] == b'/' && b.get(i + 1) == Some(&b'*') {
                    depth += 1;
                    out.extend_from_slice(b"  ");
                    i += 2;
                } else if b[i] == b'*' && b.get(i + 1) == Some(&b'/') {
                    depth -= 1;
                    out.extend_from_slice(b"  ");
                    i += 2;
                    if depth == 0 {
                        break;
                    }
                } else {
                    out.push(blank(b[i]));
                    i += 1;
                }
            }
        } else if c == b'r'
            && matches!(next, Some(b'"' | b'#'))
            && !(i > 0 && (b[i - 1].is_ascii_alphanumeric() || b[i - 1] == b'_'))
        {
            // A raw string: r"..", r#".."#.
            let mut j = i + 1;
            let mut hashes = 0;
            while b.get(j) == Some(&b'#') {
                hashes += 1;
                j += 1;
            }
            if b.get(j) != Some(&b'"') {
                out.push(c);
                i += 1;
                continue;
            }
            out.extend(core::iter::repeat_n(b' ', j + 1 - i));
            i = j + 1;
            while i < b.len() {
                if b[i] == b'"' && (0..hashes).all(|k| b.get(i + 1 + k) == Some(&b'#')) {
                    out.extend(core::iter::repeat_n(b' ', 1 + hashes));
                    i += 1 + hashes;
                    break;
                }
                out.push(blank(b[i]));
                i += 1;
            }
        } else if c == b'"' {
            out.push(b' ');
            i += 1;
            while i < b.len() && b[i] != b'"' {
                if b[i] == b'\\' && i + 1 < b.len() {
                    out.push(b' ');
                    i += 1;
                }
                out.push(blank(b[i]));
                i += 1;
            }
            out.push(b' ');
            i += 1;
        } else if c == b'\'' {
            // A character literal ('x', '\n', '\u{..}'); a lifetime has no
            // closing quote right after its first character.
            let close = if next == Some(b'\\') {
                b.get(i + 3..)
                    .and_then(|t| t.iter().position(|&x| x == b'\''))
                    .map(|p| i + 3 + p)
            } else if b.get(i + 2) == Some(&b'\'') {
                Some(i + 2)
            } else {
                None
            };
            match close {
                Some(e) if e > i + 1 => {
                    out.extend(core::iter::repeat_n(b' ', e + 1 - i));
                    i = e + 1;
                }
                _ => {
                    out.push(c);
                    i += 1;
                }
            }
        } else {
            out.push(c);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Checks the manifest's `[[shared]]` inventory against the statics found
/// in the source ([`scan_statics`]): every static that is not a topic is
/// listed, no listed static is missing from the source, and a topic static
/// is not listed (its definition is its `[topic.*]`).
pub fn check_inventory(m: &TaskManifest, found: &[FoundStatic], r: &mut Report) {
    let listed: BTreeSet<&str> = m
        .shared
        .iter()
        .flat_map(|s| &s.statics)
        .map(String::as_str)
        .collect();
    let mut paths: BTreeMap<&str, &str> = BTreeMap::new();
    for f in found {
        if let Some(other) = paths.insert(&f.path, &f.at) {
            r.placement(format!(
                "{}: a second static named {} (first at {other}); the inventory names statics by file and name",
                f.at, f.path
            ));
        }
        match (f.is_topic(), listed.contains(f.path.as_str())) {
            (false, false) => r.placement(format!(
                "{}: static {} ({}) is not in the tasks.toml inventory ([[shared]], ADR-0031 P5): state who writes and reads it and how it may be shared",
                f.at, f.path, f.kind
            )),
            (true, true) => r.placement(format!(
                "{}: static {} is a topic ({}); its definition is its [topic.*], not [[shared]]",
                f.at, f.path, f.kind
            )),
            _ => {}
        }
    }
    for p in listed {
        if !paths.contains_key(p) {
            r.placement(format!(
                "tasks.toml: [[shared]] names {p}, which the scanned sources do not have"
            ));
        }
    }
}
