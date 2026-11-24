# SPDX-License-Identifier: BSD-3-Clause
#
# The unsafe inventory behind the `unsafe` gate (tools/ci/kapilar.sh).
#
# Input: Rust source files. Output, on stdout:
#
#   count <path> <n>          lines of code in <path> that use `unsafe` or
#                             declare a `static mut` (line comments skipped)
#   forbid <path>             <path> carries `#![forbid(unsafe_code)]`
#   missing <path>:<line>     an `unsafe` block, impl or fn with no SAFETY
#                             note on that line or in the WINDOW lines above
#
# A text scan, not a parser: an `unsafe` inside a string literal counts (the
# firmware's build script writes one into generated code, which is real),
# and a note further up than WINDOW lines does not. Clippy's
# `undocumented_unsafe_blocks` is the strict per-block check where it runs;
# this scan also covers the crates outside the workspace.

BEGIN { WINDOW = 10 }

FNR == 1 {
    if (file != "" && n > 0) printf "count %s %d\n", file, n
    file = FILENAME
    n = 0
    split("", note)
}

{
    raw = $0
    code = raw
    sub(/\/\/.*/, "", code)

    if (raw ~ /SAFETY|# Safety/) note[FNR] = 1
    if (code ~ /^#!\[forbid\(unsafe_code\)\]/) printf "forbid %s\n", FILENAME

    uses = code ~ /(^|[^A-Za-z0-9_])unsafe([^A-Za-z0-9_]|$)/
    global = code ~ /(^|[^'A-Za-z0-9_])static[ \t]+mut[ \t]/
    if (!uses && !global) next
    n++

    # Attributes (`#[unsafe(link_section = ..)]`) and the `static mut` they
    # sit on are covered by the note at the accesses.
    if (!uses || code ~ /#\[unsafe\(/) next
    found = 0
    for (i = FNR; i >= FNR - WINDOW && i >= 1; i--) {
        if (i in note) { found = 1; break }
    }
    if (!found) printf "missing %s:%d\n", FILENAME, FNR
}

END { if (file != "" && n > 0) printf "count %s %d\n", file, n }
