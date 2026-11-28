#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# CI gates (plan §6.5, work package A10).
#
# The "a rule, not a suggestion: it is a CI gate" rules in the README and the
# ADRs are enforced here. The same script runs both on GitHub Actions and
# locally:
#
#     bash tools/ci/kapilar.sh            # all gates (the tier "full")
#     bash tools/ci/kapilar.sh bagimlilik # only one
#     bash tools/ci/kapilar.sh firmware   # a tier: quick, core, firmware,
#                                         # boot, boards, protocols, docs, full
#     bash tools/ci/kapilar.sh --dry-run core   # the gates a name runs
#
# The tier "docs" (docs bicim) also takes the name of the docs gate: a
# change touching only docs/ and *.md files runs it.
#
# Gates: bicim, lint, test, loom, nostd, bagimlilik, lisans, yasakli, unsafe, boyut, hotpath,
# h7, senaryo, boardlint, docs, jsbsim, oxiboot
# (the gate names are referenced by CLAUDE.md, the docs and the CI workflow,
# so they are kept as they are)
#
# Gates that do not exist yet (they will come with the relevant package): golden log replay (A6).

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

TARGET="thumbv7em-none-eabihf"

# F405 size budget, bytes. For now the physical limits (1 MB flash, 128 KB
# SRAM; CCM separate). Narrowing it is a budget decision: the value is changed
# here or with a CI environment variable, the measurement history is in docs/work-packages.md.
FLASH_BUTCE_B="${FLASH_BUTCE_B:-1048576}"
RAM_BUTCE_B="${RAM_BUTCE_B:-131072}"

# The accepted third-party licences (docs/lisanslama.md §3: MIT, Apache-2.0,
# BSD-2/3, Unicode, Zlib, ISC), as SPDX identifiers. This is the only list:
# a licence expression passes when it holds with these alone.
LICENCES_ACCEPTED="MIT,Apache-2.0,BSD-2-Clause,BSD-3-Clause,Unicode-3.0,Unicode-DFS-2016,Zlib,ISC"
# There is no exception: the one workspace that had one (a host tool whose
# GUI embedded OFL and Ubuntu font licence fonts, audit finding L08) left
# the repository on 2026-11-26 (DL248).

# Panic lints denied by the `lint` gate: "lints|crates" rows (see kapi_lint).
# Not here yet, with the count of 2026-11-26 (target/panic-lints/counts.txt):
#   panic                    core-estimator 1 (a const fn, compile time)
#   arithmetic_side_effects  core-types 20, core-math 17, core-estimator 195,
#                            core-control 3, core-allocation 2,
#                            core-autopilot 30, oxi-params 50, oxi-plain 13,
#                            oxi-report 1
#   indexing_slicing         core-types 10, core-math 30, core-estimator 239,
#                            core-control 7, core-allocation 129,
#                            core-vehicle 8, core-mission 2,
#                            core-autopilot 33, oxi-params 94, oxi-plain 10
PANIC_LINTS_DENIED="unwrap_used expect_used|core-types core-math core-estimator core-control core-allocation core-vehicle core-mission core-failsafe core-compliance core-autopilot oxi-params oxi-plain oxi-report
panic|core-types core-math core-control core-allocation core-vehicle core-mission core-failsafe core-compliance core-autopilot oxi-params oxi-plain oxi-report
arithmetic_side_effects|core-vehicle core-mission core-failsafe core-compliance
indexing_slicing|core-failsafe core-compliance oxi-report"

FAILURES=()

section() { printf '\n=== %s\n' "$1"; }
fail() {
    printf 'ERROR: %s\n' "$1" >&2
    FAILURES+=("$1")
}
summary() {
    # GitHub Actions job summary; ignored locally.
    if [[ -n "${GITHUB_STEP_SUMMARY:-}" ]]; then
        printf '%s\n' "$1" >>"$GITHUB_STEP_SUMMARY"
    fi
}

# Workspace members: "name|license" lines.
# These three helpers return non-zero when cargo fails (or names no core
# crate), and cargo's own message stays visible: a caller that gets an
# empty list from a broken tool must fail, not pass (DL243).
members() {
    local out
    out="$(cargo tree --workspace --depth 0 --prefix none --format '{p}|{l}')" || return 1
    echo "$out" | sed -E 's/ v[0-9][^|]*\|/|/' | grep -v '^$' | sort -u
}

# A crate's normal (not dev/build) dependency tree, "name v1.2.3 (path)"
# lines (the path only for local crates): for every target, not only the
# host's, and with all of the crate's features on, so a dependency behind
# `cfg(target_...)` or behind a feature is seen too.
tree_of() {
    local out
    out="$(cargo tree -p "$1" -e normal --target all --all-features --prefix none --format '{p}')" ||
        return 1
    echo "$out" | sed -E 's/ \(\*\)$//' | grep -v '^$' | sort -u
}

# Core: the crates that cannot see the HAL, the platform and the RTOS, and must be no_std.
core_crates() {
    local m
    m="$(members)" || return 1
    echo "$m" | cut -d'|' -f1 | grep -E '^core-'
}

# What ADR-0003 keeps out of the core's dependency tree, by crate name.
FORBIDDEN_IN_CORE='^(oxi-hal|platform-|embassy)'

# The source folders the core's rules apply to, relative to the root: every
# local crate in the dependency tree of a core-* crate (today core-*,
# oxi-params, oxi-plain), without proc-macro crates (they run on the host
# at build time).
core_source_dirs() {
    local cores c t root dirs=""
    cores="$(core_crates)" || return 1
    root="$ROOT"
    command -v cygpath >/dev/null && root="$(cygpath -m "$ROOT")"
    for c in $cores; do
        t="$(tree_of "$c")" || return 1
        dirs+="$(echo "$t" | sed -nE 's/^.* \((([A-Za-z]:)?[\\/][^()]*)\)$/\1/p' | tr '\\' '/')"$'\n'
    done
    echo "$dirs" | grep -v '^$' | sort -u | while read -r c; do
        grep -qE '^proc-macro *= *true' "$c/Cargo.toml" && continue
        echo "${c#"$root"/}/src"
    done
}

kapi_bicim() {
    section "format (cargo fmt)"
    cargo fmt --all --check || fail "format: run 'cargo fmt --all'"
}

kapi_lint() {
    section "lint (clippy -D warnings)"
    cargo clippy --workspace --all-targets -- -D warnings || fail "clippy warnings"

    # Binding rule 6 (no panics in the core), as far as it holds today
    # (DL245): each row denies its lints in the library code (not the tests)
    # of the crates it names. A crate is on a row only if it counted zero
    # hits for that lint on 2026-11-26 (bash tools/ci/panic-lints.sh), so a
    # row keeps a clean crate clean. Add a crate to a row when its count
    # reaches zero; never take one off to make a change pass.
    # --no-deps: the flags would otherwise reach the crate's local
    # dependencies too.
    section "panic lints in the core (rule 6, the clean part)"
    local row lints crates args c l
    while IFS='|' read -r lints crates; do
        [[ -n "$lints" ]] || continue
        args=()
        for c in $crates; do args+=(-p "$c"); done
        row=()
        for l in $lints; do row+=(-D "clippy::$l"); done
        cargo clippy "${args[@]}" --lib --no-deps -- -D warnings "${row[@]}" ||
            fail "panic lint ($lints) in a crate that was clean: see above"
    done <<<"$PANIC_LINTS_DENIED"
}

kapi_test() {
    section "host tests"
    cargo test --workspace || fail "tests failed"
}

kapi_loom() {
    # ADR-0031 P3: the Smp cell of oxi-bus under the loom model checker
    # (every interleaving within the preemption bound). A separate target
    # dir, because --cfg loom changes every crate's build.
    section "bus cell under loom"
    RUSTFLAGS="--cfg loom" cargo test -p oxi-bus --release --lib --target-dir target/loom ||
        fail "loom: the Smp cell failed a model-checked test"
}

kapi_senaryo() {
    # All the TOML scenarios under scenarios/ (A7). Exit 1 = a check
    # failed, 2 = an invalid scenario; both break the gate.
    section "regression scenarios"
    cargo run --release -q -p sim-runner -- --scenario scenarios || fail "scenarios failed"
}

kapi_nostd() {
    # The core, bus, HAL, drivers and physics (for SIH) must build for the MCU target.
    # Access to std and alloc becomes a build error here.
    section "no_std ($TARGET)"
    local args=() cores
    cores="$(core_crates)" || {
        fail "no_std: the workspace's core crates could not be listed"
        return
    }
    for c in $cores oxi-bus oxi-plain oxi-hal oxi-drivers oxi-board oxi-mavlink oxi-report oxi-osd oxi-esc oxi-crtp oxi-simlink sim-physics sim-sensors sim-vehicles; do
        args+=(-p "$c")
    done
    cargo check --target "$TARGET" "${args[@]}" || fail "no_std build"
}

kapi_bagimlilik() {
    section "dependency direction (ADR-0003)"
    local c violation cores tree n=0

    # Self-test of the name filter: three forbidden names, one allowed.
    [[ "$(printf 'oxi-hal\nplatform-embassy\nembassy-time\nlibm\noxi-params\n' |
        grep -cE "$FORBIDDEN_IN_CORE")" == 3 ]] ||
        fail "bagimlilik: self-test, the forbidden-name filter is broken"

    cores="$(core_crates)" || {
        fail "bagimlilik: the workspace's core crates could not be listed"
        return
    }

    # Rule 1: the core cannot see the HAL, the platform or Embassy: in the
    # normal dependency tree of each core crate, on any target, with any of
    # its features.
    for c in $cores; do
        tree="$(tree_of "$c")" || {
            fail "bagimlilik: cargo tree failed for $c"
            continue
        }
        n=$((n + 1))
        violation="$(echo "$tree" | cut -d' ' -f1 | grep -E "$FORBIDDEN_IN_CORE" || true)"
        if [[ -n "$violation" ]]; then
            fail "$c forbidden dependency: $(echo "$violation" | tr '\n' ' ')"
        fi
        # core-compliance may depend only on core-types (plan §6.4):
        # so that it can be analysed independently in the SHGM certification.
        if [[ "$c" == core-compliance ]]; then
            violation="$(echo "$tree" | cut -d' ' -f1 | grep -E '^core-' |
                grep -vE '^(core-compliance|core-types)$' || true)"
            if [[ -n "$violation" ]]; then
                fail "core-compliance depends on another core crate: $(echo "$violation" | tr '\n' ' ')"
            fi
        fi
    done

    echo "$n core crates checked (all targets, all features)"
}

kapi_lisans() {
    # Only permissive licenses among the third-party dependencies
    # (docs/lisanslama.md §3). Local crates carry a path and are excluded.
    #
    # Every committed Cargo.lock is scanned (the main workspace and the ones
    # outside it: firmware, platform layer, OxiBoot), entry by entry,
    # against the registry's unpacked sources: offline, for every target,
    # build and dev dependencies included (tools/ci/licence.awk, DL240).
    # A licence passes only through LICENCES_ACCEPTED; anything else fails.
    # A scan that cannot run is a failure, never an empty result. An entry
    # whose source is not in the offline cache is named ("not checked");
    # LISANS_STRICT=1 turns that into a failure.
    section "third-party licenses"
    local bad lock ws out regs="" d n_ok n_wait n_miss
    for d in "${CARGO_HOME:-$HOME/.cargo}"/registry/src/*/; do
        [[ -d "$d" ]] && regs+="${regs:+;}${d%/}"
    done
    [[ -n "$regs" ]] || fail "lisans: no registry sources under ${CARGO_HOME:-$HOME/.cargo}/registry/src"

    # The scan is tested against a fixture first: a copyleft licence is
    # rejected, a permissive arm of a dual licence is enough, a font licence
    # is "pending" only where a pending list is given, a manifest with no
    # licence and an entry that is not cached are each named, and a file
    # that is not a lock file is an error.
    local fx=tools/ci/fixtures/licence
    out="$(awk -v regs="$fx/registry" -v accepted="MIT,Apache-2.0" -v pending="OFL-1.1,Ubuntu-font-1.0" \
        -f tools/ci/licence.awk "$fx/lock.toml")" &&
        diff <(tr -d '\r' <"$fx/expected.txt") <(echo "$out") ||
        fail "lisans: self-test, the verdicts differ from $fx/expected.txt"
    # The verdicts are read whole before grep: `awk | grep -q` under
    # pipefail fails at random when grep exits first and awk gets SIGPIPE.
    out="$(awk -v regs="$fx/registry" -v accepted="MIT,Apache-2.0" -v pending="" \
        -f tools/ci/licence.awk "$fx/lock.toml")"
    grep -q '^bad.fonts ' <<<"$out" ||
        fail "lisans: self-test, a pending licence passed without a pending list"
    if awk -v regs="$fx/registry" -v accepted="MIT" -f tools/ci/licence.awk "$fx/expected.txt" >/dev/null; then
        fail "lisans: self-test, a file with no package was not an error"
    fi

    out="$(git ls-files '*Cargo.lock')" || fail "lisans: git ls-files failed"
    [[ -n "$out" ]] || fail "lisans: no Cargo.lock found"
    for lock in $out; do
        ws="$(dirname "$lock")"
        [[ "$ws" == "." ]] && ws="main workspace"
        # No pending list: a licence not on the accepted list fails.
        if ! out="$(awk -v regs="$regs" -v accepted="$LICENCES_ACCEPTED" -v pending="" \
            -f tools/ci/licence.awk "$lock")"; then
            fail "lisans: the scan of $lock did not run"
            continue
        fi
        n_ok="$(echo "$out" | grep -c '^ok' || true)"
        n_wait="$(echo "$out" | grep -c '^pending' || true)"
        n_miss="$(echo "$out" | grep -c '^unresolved' || true)"
        printf '%s: %d third-party packages, %d accepted, %d awaiting decision, %d not checked\n' \
            "$ws" "$(echo "$out" | grep -c . || true)" "$n_ok" "$n_wait" "$n_miss"
        echo "$out" | awk -F'\t' '$1 == "pending" { printf "  awaiting decision: %s (%s)\n", $2, $3 }
            $1 == "unresolved" { printf "  not checked: %s (%s)\n", $2, $3 }'
        bad="$(echo "$out" | awk -F'\t' '$1 == "bad" { printf "%s (%s); ", $2, $3 }')"
        [[ -z "$bad" ]] || fail "license not on the accepted list in $ws: $bad"
        bad="$(echo "$out" | awk -F'\t' '$1 == "nolicence" { printf "%s; ", $2 }')"
        [[ -z "$bad" ]] || fail "dependency with no license stated in $ws: $bad"
        if [[ "${LISANS_STRICT:-0}" == 1 && "$n_miss" -gt 0 ]]; then
            fail "lisans: $n_miss entries of $lock could not be checked offline"
        fi
    done

    # The project's own licence (ADR-0040): every manifest and every SPDX
    # header says BSD-3-Clause, and the text is the root LICENSE file.
    section "own licence (ADR-0040)"
    bad="$(git ls-files '*Cargo.toml' ':!tools/ci/fixtures' | while read -r f; do
        # A manifest with no [package] (the workspace root) has no licence key.
        grep -qE '^license = "BSD-3-Clause"$' "$f" ||
            ! grep -qE '^\[package\]' "$f" || echo "$f"
    done)"
    if [[ -n "$bad" ]]; then
        fail "manifest without license = \"BSD-3-Clause\": $(echo "$bad" | tr '\n' ' ')"
    fi
    bad="$(git grep -n 'SPDX-License-Identifier:' -- . ':!tools/ci/kapilar.sh' |
        grep -v 'SPDX-License-Identifier: BSD-3-Clause' | cut -d: -f1,2 || true)"
    if [[ -n "$bad" ]]; then
        fail "SPDX header is not BSD-3-Clause: $(echo "$bad" | tr '\n' ' ')"
    fi
    bad="$(git ls-files '*.rs' '*.sh' '*.py' 'boards/*.toml' 'mcu/*.toml' |
        while read -r f; do
            head -n 2 "$f" | grep -q 'SPDX-License-Identifier: BSD-3-Clause' || echo "$f"
        done)"
    if [[ -n "$bad" ]]; then
        fail "source file without an SPDX header: $(echo "$bad" | tr '\n' ' ')"
    fi
    if ! grep -q 'Redistribution and use in source and binary forms' LICENSE 2>/dev/null ||
        [[ -n "$(git ls-files 'LICENSE-*' 'COPYING*')" ]]; then
        fail "the root LICENSE must be the BSD-3-Clause text, and the only licence file"
    fi
    if ! grep -qE '^Copyright \(c\) [0-9]{4}(-[0-9]{4})?, [^<]+$' LICENSE 2>/dev/null; then
        fail "the root LICENSE does not name its copyright holder"
    fi
    echo "ok"
}

kapi_yasakli() {
    # In the core: no f64, no global mutable state, no clock reads, no
    # allocation, no async (CLAUDE.md binding rules 2-5 and 8; ADR-0002,
    # ADR-0003). A text search, comment lines excluded, of every local crate
    # the core links (core_source_dirs: core-*, oxi-params, oxi-plain) and
    # of the two other crates of the core's area and data path that are
    # no_std (crates/report, crates/bus).
    #
    # One alternative per rule:
    #   f64                      rule 5
    #   static mut, lazy_static, once_cell, OnceLock/OnceCell, LazyLock/
    #   LazyCell, thread_local!, a `static` whose type holds an atomic, a
    #   cell or a lock          rule 3 (global mutable state)
    #   Instant::, SystemTime, now(), millis()   rule 2 (time is an argument)
    #   extern crate alloc, alloc::              rule 4
    #   async, .await                            rule 8
    #
    # There is no allow list: the search has no hit today (2026-11-26). If
    # a hit must stay, list its "file:text" here with the reason, not by
    # loosening a pattern.
    section "forbidden patterns in the core"
    local found dirs d fx=tools/ci/fixtures/yasakli
    local pattern='\bf64\b|\bstatic[[:space:]]+mut\b|lazy_static|once_cell|\bOnce(Lock|Cell)\b|\bLazy(Lock|Cell)\b|thread_local!|\bstatic[[:space:]]+[A-Za-z_0-9]+[[:space:]]*:[^=]*(Atomic|Cell|Mutex|RwLock)|\bInstant::|\bSystemTime\b|\bnow\(\)|\bmillis\(\)|extern[[:space:]]+crate[[:space:]]+alloc|\balloc::|\basync\b|\.await\b'
    local comment='^([^:]+:[0-9]+:)?[[:space:]]*//'

    # Self-test: every line of the first fixture is a violation, no line of
    # the second one is.
    found="$(grep -vE "$comment" "$fx/forbidden.txt" | grep -vnE "$pattern" || true)"
    [[ -z "$found" ]] || fail "yasakli: self-test, not caught: $(echo "$found" | tr '\n' ' ')"
    found="$(grep -vE "$comment" "$fx/allowed.txt" | grep -nE "$pattern" || true)"
    [[ -z "$found" ]] || fail "yasakli: self-test, wrongly caught: $(echo "$found" | tr '\n' ' ')"

    dirs="$(core_source_dirs)" || {
        fail "yasakli: the core's crates could not be listed"
        return
    }
    dirs="$(printf '%s\ncrates/report/src\ncrates/bus/src\n' "$dirs" | sort -u)"
    for d in $dirs; do
        [[ -d "$d" ]] || {
            fail "yasakli: $d does not exist"
            return
        }
    done
    # shellcheck disable=SC2086
    found="$(grep -rnE "$pattern" $dirs --include='*.rs' | grep -vE "$comment" || true)"
    if [[ -n "$found" ]]; then
        echo "$found"
        fail "forbidden pattern in the core"
    else
        echo "ok: $(echo "$dirs" | tr '\n' ' ')"
    fi
}

kapi_unsafe() {
    # Every use of `unsafe` is on a list (owner's policy, 2026-11-21: unsafe
    # is allowed where the architecture and a measurement call for it, with
    # precautions). tools/ci/unsafe.awk counts, per file, the lines that use
    # `unsafe` or declare a `static mut`, lists the crate roots that carry
    # `#![forbid(unsafe_code)]`, and reports unsafe code with no SAFETY note
    # near it. The counts and the forbid list must equal the committed
    # baseline, so new unsafe (or a dropped forbid) shows up in the diff.
    # Accept a deliberate change: UNSAFE_WRITE=1 bash tools/ci/kapilar.sh unsafe
    # (commit tools/ci/unsafe-baseline.txt, say why in the PR).
    section "unsafe inventory"
    local baseline=tools/ci/unsafe-baseline.txt scan missing current
    scan="$(git ls-files '*.rs' | xargs awk -f tools/ci/unsafe.awk | LC_ALL=C sort)"
    missing="$(echo "$scan" | grep '^missing ' || true)"
    current="$(echo "$scan" | grep -v '^missing ' || true)"
    if [[ -n "$missing" ]]; then
        echo "$missing"
        fail "unsafe: code with no SAFETY note"
    fi
    if [[ "${UNSAFE_WRITE:-0}" == 1 ]]; then
        printf '%s\n' "$current" >"$baseline"
        echo "baseline written: $baseline"
    elif ! diff <(tr -d '\r' <"$baseline") <(echo "$current"); then
        fail "unsafe: the inventory differs from $baseline ('<' baseline, '>' now)"
    fi
    echo "$current" | awk '$1 == "count" { f++; n += $3 } $1 == "forbid" { c++ }
        END { printf "%d lines in %d files; %d crate roots forbid unsafe\n", n, f, c }'
}

kapi_boyut() {
    section "F405 size budget"
    (cd crates/firmware && cargo build --release) || {
        fail "firmware did not build"
        return
    }
    local host size elf
    host="$(rustc -vV | sed -n 's/^host: //p')"
    size="$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-size"
    [[ -x "$size" ]] || size="$size.exe"
    elf="crates/firmware/target/$TARGET/release/firmware"
    if [[ ! -x "$size" ]]; then
        fail "llvm-size not found (is the llvm-tools component installed?)"
        return
    fi

    local measured flash ram
    measured="$("$size" -A "$elf")"
    echo "$measured"
    # Flash: vector table + code + read-only data + the initial image of
    # .data. RAM: .data + .bss (stack excluded).
    flash="$(echo "$measured" | awk '$1 ~ /^\.(vector_table|text|rodata|data)$/ { s += $2 } END { print s + 0 }')"
    ram="$(echo "$measured" | awk '$1 ~ /^\.(data|bss|uninit)$/ { s += $2 } END { print s + 0 }')"

    printf 'flash: %d / %d B   ram: %d / %d B\n' "$flash" "$FLASH_BUTCE_B" "$ram" "$RAM_BUTCE_B"
    summary "### F405 size"
    summary ""
    summary "| | Measured | Budget |"
    summary "|---|---|---|"
    summary "| Flash | $flash B | $FLASH_BUTCE_B B |"
    summary "| Static RAM | $ram B | $RAM_BUTCE_B B |"

    ((flash <= FLASH_BUTCE_B)) || fail "flash budget exceeded: $flash > $FLASH_BUTCE_B"
    ((ram <= RAM_BUTCE_B)) || fail "RAM budget exceeded: $ram > $RAM_BUTCE_B"
}

kapi_h7() {
    # ADR-0033: the second MCU family is built in every gate run (BC7c:
    # type-check; BC7d: a release build that links). The firmware for the
    # H7 reference board is built and its flash and static RAM measured
    # against the regions of the memory.x its build.rs generated from the
    # MCU table's [link] (the FLASH region after the board's offset, RAM).
    # Cargo cannot pick a feature from an environment variable, so the MCU
    # feature is read here from the board file's `mcu`; the firmware's
    # build.rs checks that feature against the board and the MCU table.
    # H7_BOARDS="cube-orange ..." builds other H7 boards.
    section "H7 firmware (build and size)"
    local board mcu dir elf memx measured flash ram flash_max ram_max host size
    host="$(rustc -vV | sed -n 's/^host: //p')"
    size="$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-size"
    [[ -x "$size" ]] || size="$size.exe"
    for board in ${H7_BOARDS:-cube-orange}; do
        mcu="$(sed -n 's/^mcu *= *"\([^"]*\)".*/\1/p' "boards/$board.toml" | head -1)"
        if [[ -z "$mcu" ]]; then
            fail "h7: boards/$board.toml names no mcu"
            continue
        fi
        dir="target/$mcu-$board"
        (cd crates/firmware && OXI_BOARD="../../boards/$board.toml" cargo build --release \
            --no-default-features --features "mcu-$mcu" --target-dir "$dir") || {
            fail "h7: the firmware does not build for $board (mcu-$mcu)"
            continue
        }
        elf="crates/firmware/$dir/$TARGET/release/firmware"
        memx="$(ls -t crates/firmware/"$dir"/$TARGET/release/build/firmware-*/out/memory.x 2>/dev/null | head -1)"
        if [[ ! -x "$size" || -z "$memx" ]]; then
            fail "h7: llvm-size or the generated memory.x not found ($board)"
            continue
        fi
        flash_max="$(awk '$1 == "FLASH" { for (i = 1; i <= NF; i++) if ($i == "LENGTH") { v = $(i + 2); sub(/,$/, "", v); print strtonum(v) } }' "$memx")"
        ram_max="$(awk '$1 == "RAM" { for (i = 1; i <= NF; i++) if ($i == "LENGTH") { v = $(i + 2); sub(/,$/, "", v); print strtonum(v) } }' "$memx")"
        measured="$("$size" -A "$elf")"
        flash="$(echo "$measured" | awk '$1 ~ /^\.(vector_table|text|rodata|data)$/ { s += $2 } END { print s + 0 }')"
        ram="$(echo "$measured" | awk '$1 ~ /^\.(data|bss|uninit)$/ { s += $2 } END { print s + 0 }')"
        printf '%s (%s): flash %d / %d B   ram %d / %d B (stack in its own region)\n' \
            "$board" "$mcu" "$flash" "$flash_max" "$ram" "$ram_max"
        ((flash <= flash_max)) || fail "h7: flash budget exceeded on $board: $flash > $flash_max"
        ((ram <= ram_max)) || fail "h7: RAM budget exceeded on $board: $ram > $ram_max"
    done
}

kapi_hotpath() {
    # ADR-0026: the control step's machine code must not depend on what else
    # is in the binary. The code reachable from the control interrupt in the
    # default board's release firmware is compared, per function, with the
    # committed baseline: instruction count (2 % or 8 instructions per
    # function, 1 % in total) and out-of-line call sites (exact).
    # Accept a deliberate change: HOTPATH_WRITE=1 bash tools/ci/kapilar.sh hotpath
    # (commit tools/hotpath/baseline.txt, say why in the PR).
    # HOTPATH_BOARDS="crazyflie-2-1 ..." also builds those boards and checks
    # them against the same baseline. Since DM2 an image compiles only the
    # drivers its board file names, so a board with other sensors (the
    # Crazyflie's IMU) has a different step and does not match the default
    # board's baseline.
    section "control-step machine code (hotpath)"
    local baseline=tools/hotpath/baseline.txt write=() tool board
    [[ "${HOTPATH_WRITE:-0}" == 1 ]] && write=(--write)
    (cd crates/firmware && cargo build --release) || {
        fail "hotpath: firmware did not build"
        return
    }
    cargo build --quiet --release -p hotpath || {
        fail "hotpath: the tool did not build"
        return
    }
    tool=target/release/hotpath
    [[ -x "$tool.exe" ]] && tool="$tool.exe"
    "$tool" --elf "crates/firmware/target/$TARGET/release/firmware" --baseline "$baseline" "${write[@]}" ||
        fail "hotpath: the control step's machine code changed (default board)"
    for board in ${HOTPATH_BOARDS:-}; do
        (cd crates/firmware && OXI_BOARD="../../boards/$board.toml" cargo build --release --target-dir "target/$board") || {
            fail "hotpath: firmware did not build for $board"
            continue
        }
        "$tool" --elf "crates/firmware/target/$board/$TARGET/release/firmware" --baseline "$baseline" ||
            fail "hotpath: the control step's machine code differs on $board"
    done
}

kapi_boardlint() {
    # ADR-0008 levels 1-2: ALL the board definitions in the repository are linted on every PR;
    # old boards broken when an MCU table is corrected show up here.
    section "board definitions (boardlint)"
    local boards=(boards/*.toml)
    if [[ ! -e "${boards[0]}" ]]; then
        fail "no board definition under boards/"
        return
    fi
    mkdir -p target/boards
    # --statics: the shared-state inventory in crates/firmware/tasks.toml
    # must name every static of the firmware and its platform layer that is
    # not a topic (ADR-0031 P5).
    cargo run --quiet --release -p boardlint -- --mcu-dir mcu --image-dir target/boards \
        --statics crates/firmware/src --statics platform_embassy=crates/platform-embassy/src \
        "${boards[@]}" ||
        fail "boardlint: board definition rejected, or the shared-state inventory is incomplete"
}

kapi_docs() {
    # The developer guide (docs/book): generated reference pages must match
    # the code, and the book must build (mdBook, pinned in CI).
    section "developer guide (docs)"
    cargo run --quiet -p paramgen -- --check docs/book/src/reference/parameters.md ||
        fail "docs: parameter reference is stale"
    if command -v mdbook >/dev/null; then
        mdbook build docs/book >/dev/null || fail "docs: mdbook build failed"
    else
        fail "docs: mdbook not installed (cargo install mdbook --locked --version 0.4.40)"
    fi
    # Placeholder decision-log ids: a branch may hold them, consistent; the
    # coordinator sets DOCS_FINAL=1 before a merge, after dl-assign.sh.
    if [[ "${DOCS_FINAL:-0}" == 1 ]]; then
        bash tools/ci/dl-assign.sh --final ||
            fail "docs: placeholder decision-log ids left (DOCS_FINAL=1): run tools/ci/dl-assign.sh"
    else
        bash tools/ci/dl-assign.sh --check ||
            fail "docs: placeholder decision-log ids are inconsistent"
    fi
}

kapi_jsbsim() {
    # The external simulator bridge (oxi-simlink) with an independent physics engine:
    # an AltHold profile is flown in JSBSim, and the log must stay identical
    # in replay with tolerance 0. JSBSim (LGPL) is a separate process; it is not a dependency of the project.
    section "JSBSim bridge"
    local venv=target/simvenv py=""
    for c in "$venv/bin/python" "$venv/Scripts/python.exe"; do
        [[ -x "$c" ]] && py="$c"
    done
    if [[ -z "$py" ]]; then
        local sys_py
        sys_py="$(command -v python3 || command -v python)" || {
            fail "jsbsim: python not found"
            return
        }
        "$sys_py" -m venv "$venv" || {
            fail "jsbsim: could not create the virtual environment"
            return
        }
        for c in "$venv/bin/python" "$venv/Scripts/python.exe"; do
            [[ -x "$c" ]] && py="$c"
        done
    fi
    "$py" -c "import jsbsim" 2>/dev/null ||
        "$py" -m pip install -q --only-binary :all: "jsbsim==${JSBSIM_VERSION:-1.3.3}" || {
        fail "jsbsim: could not install the package"
        return
    }
    cargo build --quiet --release -p sim-runner -p replay || {
        fail "jsbsim: build"
        return
    }
    local ext="" port="${JSBSIM_PORT:-9002}" log=target/jsbsim.oxl
    [[ -x target/release/sim-runner.exe ]] && ext=.exe
    local output=target/jsbsim_autopilot.txt
    "target/release/sim-runner$ext" --external "127.0.0.1:$port" --expect-hover --log "$log" \
        >"$output" 2>&1 &
    local pid=$!
    # The adapter is not started until the autopilot has opened its socket and
    # reported that it is ready (a freshly built .exe may start late on Windows on first launch).
    local i
    for i in $(seq 1 300); do
        grep -q "waiting for external simulator" "$output" 2>/dev/null && break
        sleep 0.1
    done
    "$py" sim/jsbsim/oxi_jsbsim.py --server "127.0.0.1:$port" --duration 40 >/dev/null ||
        fail "jsbsim: the adapter failed"
    wait "$pid" || fail "jsbsim: the hover criteria were not met"
    grep -E "hold|tilt|touchdown|result|FAILED" "$output"
    "target/release/replay$ext" "$log" --tol 0 | tail -1 ||
        fail "jsbsim: not identical in log replay"
}

kapi_oxiboot() {
    # ADR-0042 OB2: OxiBoot, the project's bootloader, outside the main
    # workspace (crates/oxiboot). Its library (decision, request word,
    # board-image reader, write path) is formatted, linted and tested on
    # the host; the binary is built for every MCU table that has a
    # [boot_layout] and an `mcu-<name>` feature in crates/oxiboot, linted
    # for the MCU, and its flash and static RAM measured against the
    # memory.x its build.rs generated (FLASH = the layout's OxiBoot region).
    # A table with a layout and no feature yet is reported, not failed
    # (the H7 build is OB6).
    section "OxiBoot (host tests, build and size per chip family)"
    local host size mcu memx elf measured flash ram flash_max ram_max
    (cd crates/oxiboot && cargo fmt --check) || fail "oxiboot: run 'cargo fmt' in crates/oxiboot"
    (cd crates/oxiboot && cargo clippy --all-targets -- -D warnings) || fail "oxiboot: clippy (host)"
    (cd crates/oxiboot && cargo test) || fail "oxiboot: host tests failed"
    host="$(rustc -vV | sed -n 's/^host: //p')"
    size="$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-size"
    [[ -x "$size" ]] || size="$size.exe"
    for t in mcu/*.toml; do
        grep -q '^\[boot_layout\]' "$t" || continue
        mcu="$(basename "$t" .toml)"
        if ! grep -q "^mcu-$mcu *=" crates/oxiboot/Cargo.toml; then
            echo "$mcu: has a [boot_layout], no OxiBoot build yet"
            continue
        fi
        (cd crates/oxiboot && cargo clippy --release --target "$TARGET" --no-default-features \
            --features "mcu-$mcu" --target-dir "target/$mcu" -- -D warnings) ||
            fail "oxiboot: clippy ($mcu)"
        (cd crates/oxiboot && cargo build --release --target "$TARGET" --no-default-features \
            --features "mcu-$mcu" --target-dir "target/$mcu") || {
            fail "oxiboot: does not build for $mcu"
            continue
        }
        elf="crates/oxiboot/target/$mcu/$TARGET/release/oxiboot"
        memx="$(ls -t crates/oxiboot/target/"$mcu"/$TARGET/release/build/oxiboot-*/out/memory.x 2>/dev/null | head -1)"
        if [[ ! -x "$size" || -z "$memx" ]]; then
            fail "oxiboot: llvm-size or the generated memory.x not found ($mcu)"
            continue
        fi
        flash_max="$(awk '$1 == "FLASH" { for (i = 1; i <= NF; i++) if ($i == "LENGTH") { v = $(i + 2); sub(/,$/, "", v); print strtonum(v) } }' "$memx")"
        ram_max="$(awk '$1 == "RAM" { for (i = 1; i <= NF; i++) if ($i == "LENGTH") { v = $(i + 2); sub(/,$/, "", v); print strtonum(v) } }' "$memx")"
        measured="$("$size" -A "$elf")"
        flash="$(echo "$measured" | awk '$1 ~ /^\.(vector_table|text|rodata|data)$/ { s += $2 } END { print s + 0 }')"
        ram="$(echo "$measured" | awk '$1 ~ /^\.(data|bss|uninit)$/ { s += $2 } END { print s + 0 }')"
        printf 'oxiboot %s: flash %d / %d B   ram %d / %d B (stack excluded)\n' \
            "$mcu" "$flash" "$flash_max" "$ram" "$ram_max"
        ((flash <= flash_max)) || fail "oxiboot: does not fit its region on $mcu: $flash > $flash_max"
        ((ram <= ram_max)) || fail "oxiboot: RAM exceeded on $mcu: $ram > $ram_max"
    done
}

ALL_GATES=(bicim lint test loom nostd bagimlilik lisans yasakli unsafe boyut hotpath h7 senaryo boardlint docs jsbsim oxiboot)
# Tiers: named sets of gates (decision of 2026-11-27). One per area of
# CLAUDE.md's Areas table; `docs` is the docs gate with bicim, enough for a
# change that touches only docs/ and *.md files; `full` is every gate.
tier_gates() {
    case "$1" in
    quick) echo "bicim lint test" ;;
    core) echo "bicim lint test nostd hotpath senaryo yasakli" ;;
    firmware) echo "bicim lint test boyut hotpath h7 unsafe boardlint" ;;
    boot) echo "bicim lint test oxiboot unsafe nostd" ;;
    boards) echo "bicim lint test boardlint" ;;
    protocols) echo "bicim lint test nostd loom" ;;
    docs) echo "docs bicim" ;;
    full) echo "${ALL_GATES[*]}" ;;
    *) return 1 ;;
    esac
}
TIERS="quick core firmware boot boards protocols docs full"

DRY_RUN=0
ARGS=()
for a in "$@"; do
    if [[ "$a" == --dry-run ]]; then DRY_RUN=1; else ARGS+=("$a"); fi
done
[[ ${#ARGS[@]} -eq 0 ]] && ARGS=(full)

# Names expand to gates, in order, each gate once.
SELECTED=()
for a in "${ARGS[@]}"; do
    if gates="$(tier_gates "$a")"; then
        read -r -a expanded <<<"$gates"
    else
        expanded=("$a")
    fi
    for g in "${expanded[@]}"; do
        [[ " ${SELECTED[*]} " == *" $g "* ]] || SELECTED+=("$g")
    done
done

if [[ $DRY_RUN == 1 ]]; then
    for k in "${SELECTED[@]}"; do
        declare -F "kapi_$k" >/dev/null || fail "unknown gate: $k (valid: ${ALL_GATES[*]}; tiers: $TIERS)"
    done
    printf 'dry run: %s -> %s\n' "${ARGS[*]}" "${SELECTED[*]}"
    [[ ${#FAILURES[@]} -eq 0 ]] || exit 1
    exit 0
fi

for k in "${SELECTED[@]}"; do
    if declare -F "kapi_$k" >/dev/null; then
        "kapi_$k"
    else
        fail "unknown gate: $k (valid: ${ALL_GATES[*]}; tiers: $TIERS)"
    fi
done

if [[ ${#FAILURES[@]} -gt 0 ]]; then
    printf '\n%d gates failed:\n' "${#FAILURES[@]}" >&2
    printf '  - %s\n' "${FAILURES[@]}" >&2
    exit 1
fi
printf '\nAll gates passed: %s\n' "${SELECTED[*]}"
