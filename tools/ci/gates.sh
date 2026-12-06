#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# CI gates (plan §6.5, work package A10).
#
# The "a rule, not a suggestion: it is a CI gate" rules in the README and the
# ADRs are enforced here. The same script runs both on GitHub Actions and
# locally:
#
#     bash tools/ci/gates.sh            # all gates (the tier "full")
#     bash tools/ci/gates.sh deps # only one
#     bash tools/ci/gates.sh firmware   # a tier: quick, core, firmware,
#                                         # boot, boards, protocols, docs, full
#     bash tools/ci/gates.sh --dry-run core   # the gates a name runs
#
# The tier "docs" (docs fmt) also takes the name of the docs gate: a
# change touching only docs/ and *.md files runs it.
#
# Gates: fmt, lint, test, loom, nostd, deps, licence, forbidden, unsafe, size, hotpath,
# scenarios, boardlint, docs, jsbsim, oxiboot (none names a board or a chip
# family: they loop over boards/*.toml and mcu/*.toml, ADR-0049)
# (the gate names are referenced by CLAUDE.md, the docs and the CI workflow,
# so they are kept as they are)
#
# Gates that do not exist yet (they will come with the relevant package): golden log replay (A6).

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

# The accepted third-party licences (docs/licensing.md §3: MIT, Apache-2.0,
# BSD-2/3, Unicode, Zlib, ISC), as SPDX identifiers. This is the only list:
# a licence expression passes when it holds with these alone.
LICENCES_ACCEPTED="MIT,Apache-2.0,BSD-2-Clause,BSD-3-Clause,Unicode-3.0,Unicode-DFS-2016,Zlib,ISC"
# There is no exception: the one workspace that had one (a host tool whose
# GUI embedded OFL and Ubuntu font licence fonts, audit finding L08) left
# the repository on 2026-11-26 (DL248).

# Panic lints denied by the `lint` gate: "lints|crates" rows (see gate_lint).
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

# What a gate needs of an MCU table's cores (ADR-0049): every `[[core]]`
# as "target toolchain" lines ("-" when the pinned toolchain builds it).
core_targets() {
    awk 'function out() { if (t != "") print t, (tc == "" ? "-" : tc); t = ""; tc = "" }
        /^\[\[core\]\]/ { out(); c = 1; next }
        /^\[/ { out(); c = 0; next }
        c && $1 == "target" { t = $3; gsub(/"/, "", t) }
        c && $1 == "toolchain" { tc = $3; gsub(/"/, "", tc) }
        END { out() }' "$1"
}

# The cargo arguments that pick a core's toolchain and, for a target the
# toolchain carries no prebuilt core library for, build it from source.
# Prints nothing and returns 1 when the toolchain is not installed. A
# named toolchain's own tool directories (the Xtensa linker of `esp`)
# are put on PATH by toolchain_path.
toolchain_args() {
    local target="$1" tc="$2" sysroot
    if [[ "$tc" == - ]]; then
        sysroot="$(rustc --print sysroot)"
    else
        rustup toolchain list | grep -q "^$tc\b" || return 1
        sysroot="$(rustc "+$tc" --print sysroot)" || return 1
        printf '%s\n' "+$tc"
    fi
    sysroot="$(cygpath -u "$sysroot" 2>/dev/null || echo "$sysroot")"
    [[ -d "$sysroot/lib/rustlib/$target" ]] || printf '%s\n' "-Zbuild-std=core"
}
# toolchain_args' words in two arrays: TC_PLUS (`+<toolchain>`, before the
# cargo subcommand) and TC_Z (`-Z` flags, after it: `cargo clippy` runs
# `cargo check` again and drops the flags given before the subcommand).
TC_PLUS=() TC_Z=()
split_toolchain_args() {
    local w
    TC_PLUS=() TC_Z=()
    for w in $1; do
        case "$w" in
        +*) TC_PLUS+=("$w") ;;
        *) TC_Z+=("$w") ;;
        esac
    done
}
toolchain_path() {
    local tc="$1" sysroot d p=""
    [[ "$tc" == - ]] && return 0
    sysroot="$(rustc "+$tc" --print sysroot)" || return 0
    sysroot="$(cygpath -u "$sysroot" 2>/dev/null || echo "$sysroot")"
    for d in "$sysroot"/*/bin; do
        [[ -d "$d" && "$d" != "$sysroot/bin" ]] && p="$d:$p"
    done
    printf '%s' "$p"
}

# The crates outside the workspace that `fmt` and `lint` also check
# (crates/oxiboot has its own, in the gate oxiboot).
FW_CRATES="crates/firmware crates/platform-embassy"

# The firmware builds `lint` checks: one line "<mcu> <board> <target>
# <firmware features> <platform-embassy features>" per set of firmware
# features the board files ask for (the first board file of each set),
# for the MCU tables that have a firmware feature mcu-<mcu>. The
# firmware's features are chosen as tools/fw-build.sh chooses them (the
# MCU's, the board's classes, `nn` from the [nn] budgets); keep the two in
# step. platform-embassy's are those the firmware's mcu-<mcu> feature
# turns on (its own family feature and the Embassy chip). No board or chip
# family is named here (ADR-0049).
fw_lint_set() {
    local f board mcu table classes c features target line pe w macs backend bmacs bbackend
    local -A seen=()
    nn_of() { # file key: the value of `key` in the file's [nn] table
        awk -v k="$2" '/^\[nn\]/ { s = 1; next } /^\[/ { s = 0 }
            s && $1 == k { v = $3; gsub(/"/, "", v); print v; exit }' "$1"
    }
    for f in boards/*.toml; do
        board="$(basename "$f" .toml)"
        mcu="$(sed -n 's/^mcu *= *"\([^"]*\)".*/\1/p' "$f" | head -1)"
        table="mcu/$mcu.toml"
        [[ -n "$mcu" && -f "$table" ]] || continue
        line="$(grep "^mcu-$mcu *=" crates/firmware/Cargo.toml)" || continue
        classes="$(awk '/^\[board\]/ { b = 1; next } /^\[/ { b = 0 }
            b && $1 == "classes" { sub(/^[^=]*=/, ""); sub(/#.*/, ""); gsub(/[][", ]+/, " "); print; exit }' "$f")"
        features="mcu-$mcu"
        for c in ${classes:-multirotor}; do
            grep -q "^class-$c *=" crates/firmware/Cargo.toml || continue 2
            features="$features,class-$c"
        done
        macs="$(nn_of "$table" step_macs_per_ms)"
        backend="$(nn_of "$table" backend)"
        bmacs="$(nn_of "$f" step_macs_per_ms)"
        bbackend="$(nn_of "$f" backend)"
        [[ -n "$bmacs" && -n "$macs" && "$bmacs" -lt "$macs" ]] && macs="$bmacs"
        [[ "$bbackend" == none ]] && backend=none
        [[ -n "$macs" && "$macs" -gt 0 && -n "$backend" && "$backend" != none ]] &&
            features="$features,nn"
        target="$(awk '/^\[\[core\]\]/ { c = 1; next } /^\[/ { c = 0 }
            c && $1 == "target" { gsub(/"/, "", $3); print $3; exit }' "$table")"
        [[ -n "$target" && -z "${seen[$features]:-}" ]] || continue
        pe=""
        for w in $(echo "$line" | sed 's/^[^=]*=//; s/[][",]/ /g'); do
            case "$w" in
            platform-embassy/*) pe="$pe,${w#platform-embassy/}" ;;
            */*) pe="$pe,$w" ;;
            esac
        done
        seen[$features]=1
        echo "$mcu $board $target $features ${pe#,}"
    done
}

gate_fmt() {
    section "format (cargo fmt)"
    cargo fmt --all --check || fail "format: run 'cargo fmt --all'"
    local d
    for d in $FW_CRATES; do
        (cd "$d" && cargo fmt --check) || fail "format: run 'cargo fmt' in $d"
    done
}

gate_lint() {
    section "lint (clippy -D warnings)"
    cargo clippy --workspace --all-targets -- -D warnings || fail "clippy warnings"
    lint_fw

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

# Clippy on the crates outside the workspace, for the embedded target: the
# firmware once per feature set of fw_lint_set, platform-embassy once per
# MCU. One target directory, target/fw-lint, for both.
lint_fw() {
    section "lint, firmware and platform-embassy (clippy -D warnings, each MCU with a firmware feature)"
    local set mcu board target features pe dir="$ROOT/target/fw-lint"
    local -A pe_done=()
    set="$(fw_lint_set)"
    [[ -n "$set" ]] || {
        fail "lint: no MCU table has a firmware feature, the firmware was not linted"
        return
    }
    while read -r mcu board target features pe; do
        echo "-- $mcu (board file $board): firmware [$features], platform-embassy [$pe]"
        (cd crates/firmware && OXI_BOARD="../../boards/$board.toml" cargo clippy --target "$target" \
            --no-default-features --features "$features" --target-dir "$dir" -- -D warnings) ||
            fail "clippy warnings in crates/firmware ($mcu, $features)"
        [[ -z "${pe_done[$mcu]:-}" ]] || continue
        pe_done[$mcu]=1
        (cd crates/platform-embassy && cargo clippy --target "$target" \
            --features "$pe" --target-dir "$dir" -- -D warnings) ||
            fail "clippy warnings in crates/platform-embassy ($mcu)"
    done <<<"$set"
}

gate_test() {
    section "host tests"
    cargo test --workspace || fail "tests failed"
}

gate_loom() {
    # ADR-0031 P3: the Smp cell of oxi-bus under the loom model checker
    # (every interleaving within the preemption bound). A separate target
    # dir, because --cfg loom changes every crate's build.
    section "bus cell under loom"
    RUSTFLAGS="--cfg loom" cargo test -p oxi-bus --release --lib --target-dir target/loom ||
        fail "loom: the Smp cell failed a model-checked test"
}

gate_scenarios() {
    # All the TOML scenarios under scenarios/ (A7). Exit 1 = a check
    # failed, 2 = an invalid scenario; both break the gate.
    section "regression scenarios"
    cargo run --release -q -p sim-runner -- --scenario scenarios || fail "scenarios failed"
}

gate_nostd() {
    # The core, bus, HAL, drivers and physics (for SIH) must build for every
    # MCU target: each distinct `[[core]] target` of mcu/*.toml (ADR-0049),
    # with the toolchain the table names. Access to std and alloc becomes a
    # build error here. A target whose toolchain is not installed is
    # reported "skipped", not failed.
    local args=() cores pair target tc tca path
    cores="$(core_crates)" || {
        section "no_std"
        fail "no_std: the workspace's core crates could not be listed"
        return
    }
    for c in $cores oxi-bus oxi-plain oxi-hal oxi-drivers oxi-board oxi-mavlink oxi-report oxi-osd oxi-esc oxi-crtp oxi-simlink sim-physics sim-sensors sim-vehicles; do
        args+=(-p "$c")
    done
    while read -r target tc; do
        section "no_std ($target)"
        if ! tca="$(toolchain_args "$target" "$tc")"; then
            echo "$target: skipped: toolchain $tc not installed"
            continue
        fi
        path="$(toolchain_path "$tc")"
        split_toolchain_args "$tca"
        PATH="$path$PATH" cargo "${TC_PLUS[@]}" check "${TC_Z[@]}" --target "$target" "${args[@]}" ||
            fail "no_std build ($target)"
    done < <(for t in mcu/*.toml; do core_targets "$t"; done | sort -u)
}

gate_deps() {
    section "dependency direction (ADR-0003)"
    local c violation cores tree n=0

    # Self-test of the name filter: three forbidden names, one allowed.
    [[ "$(printf 'oxi-hal\nplatform-embassy\nembassy-time\nlibm\noxi-params\n' |
        grep -cE "$FORBIDDEN_IN_CORE")" == 3 ]] ||
        fail "deps: self-test, the forbidden-name filter is broken"

    cores="$(core_crates)" || {
        fail "deps: the workspace's core crates could not be listed"
        return
    }

    # Rule 1: the core cannot see the HAL, the platform or Embassy: in the
    # normal dependency tree of each core crate, on any target, with any of
    # its features.
    for c in $cores; do
        tree="$(tree_of "$c")" || {
            fail "deps: cargo tree failed for $c"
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

gate_licence() {
    # Only permissive licenses among the third-party dependencies
    # (docs/licensing.md §3). Local crates carry a path and are excluded.
    #
    # Every committed Cargo.lock is scanned (the main workspace and the ones
    # outside it: firmware, platform layer, OxiBoot), entry by entry,
    # against the registry's unpacked sources: offline, for every target,
    # build and dev dependencies included (tools/ci/licence.awk, DL240).
    # A licence passes only through LICENCES_ACCEPTED; anything else fails.
    # A scan that cannot run is a failure, never an empty result. An entry
    # whose source is not in the offline cache is named ("not checked");
    # LICENCE_STRICT=1 turns that into a failure.
    section "third-party licenses"
    local bad lock ws out regs="" d n_ok n_wait n_miss
    for d in "${CARGO_HOME:-$HOME/.cargo}"/registry/src/*/; do
        [[ -d "$d" ]] && regs+="${regs:+;}${d%/}"
    done
    [[ -n "$regs" ]] || fail "licence: no registry sources under ${CARGO_HOME:-$HOME/.cargo}/registry/src"

    # The scan is tested against a fixture first: a copyleft licence is
    # rejected, a permissive arm of a dual licence is enough, a font licence
    # is "pending" only where a pending list is given, a manifest with no
    # licence and an entry that is not cached are each named, and a file
    # that is not a lock file is an error.
    local fx=tools/ci/fixtures/licence
    out="$(awk -v regs="$fx/registry" -v accepted="MIT,Apache-2.0" -v pending="OFL-1.1,Ubuntu-font-1.0" \
        -f tools/ci/licence.awk "$fx/lock.toml")" &&
        diff <(tr -d '\r' <"$fx/expected.txt") <(echo "$out") ||
        fail "licence: self-test, the verdicts differ from $fx/expected.txt"
    # The verdicts are read whole before grep: `awk | grep -q` under
    # pipefail fails at random when grep exits first and awk gets SIGPIPE.
    out="$(awk -v regs="$fx/registry" -v accepted="MIT,Apache-2.0" -v pending="" \
        -f tools/ci/licence.awk "$fx/lock.toml")"
    grep -q '^bad.fonts ' <<<"$out" ||
        fail "licence: self-test, a pending licence passed without a pending list"
    if awk -v regs="$fx/registry" -v accepted="MIT" -f tools/ci/licence.awk "$fx/expected.txt" >/dev/null; then
        fail "licence: self-test, a file with no package was not an error"
    fi

    out="$(git ls-files '*Cargo.lock')" || fail "licence: git ls-files failed"
    [[ -n "$out" ]] || fail "licence: no Cargo.lock found"
    for lock in $out; do
        ws="$(dirname "$lock")"
        [[ "$ws" == "." ]] && ws="main workspace"
        # No pending list: a licence not on the accepted list fails.
        if ! out="$(awk -v regs="$regs" -v accepted="$LICENCES_ACCEPTED" -v pending="" \
            -f tools/ci/licence.awk "$lock")"; then
            fail "licence: the scan of $lock did not run"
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
        if [[ "${LICENCE_STRICT:-0}" == 1 && "$n_miss" -gt 0 ]]; then
            fail "licence: $n_miss entries of $lock could not be checked offline"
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
    bad="$(git grep -n 'SPDX-License-Identifier:' -- . ':!tools/ci/gates.sh' |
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

gate_forbidden() {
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
    local found dirs d fx=tools/ci/fixtures/forbidden
    local pattern='\bf64\b|\bstatic[[:space:]]+mut\b|lazy_static|once_cell|\bOnce(Lock|Cell)\b|\bLazy(Lock|Cell)\b|thread_local!|\bstatic[[:space:]]+[A-Za-z_0-9]+[[:space:]]*:[^=]*(Atomic|Cell|Mutex|RwLock)|\bInstant::|\bSystemTime\b|\bnow\(\)|\bmillis\(\)|extern[[:space:]]+crate[[:space:]]+alloc|\balloc::|\basync\b|\.await\b'
    local comment='^([^:]+:[0-9]+:)?[[:space:]]*//'

    # Self-test: every line of the first fixture is a violation, no line of
    # the second one is.
    found="$(grep -vE "$comment" "$fx/forbidden.txt" | grep -vnE "$pattern" || true)"
    [[ -z "$found" ]] || fail "forbidden: self-test, not caught: $(echo "$found" | tr '\n' ' ')"
    found="$(grep -vE "$comment" "$fx/allowed.txt" | grep -nE "$pattern" || true)"
    [[ -z "$found" ]] || fail "forbidden: self-test, wrongly caught: $(echo "$found" | tr '\n' ' ')"

    dirs="$(core_source_dirs)" || {
        fail "forbidden: the core's crates could not be listed"
        return
    }
    dirs="$(printf '%s\ncrates/report/src\ncrates/bus/src\n' "$dirs" | sort -u)"
    for d in $dirs; do
        [[ -d "$d" ]] || {
            fail "forbidden: $d does not exist"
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

gate_unsafe() {
    # Every use of `unsafe` is on a list (owner's policy, 2026-11-21: unsafe
    # is allowed where the architecture and a measurement call for it, with
    # precautions). tools/ci/unsafe.awk counts, per file, the lines that use
    # `unsafe` or declare a `static mut`, lists the crate roots that carry
    # `#![forbid(unsafe_code)]`, and reports unsafe code with no SAFETY note
    # near it. The counts and the forbid list must equal the committed
    # baseline, so new unsafe (or a dropped forbid) shows up in the diff.
    # Accept a deliberate change: UNSAFE_WRITE=1 bash tools/ci/gates.sh unsafe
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

# The firmware of every board file, built once per run (ADR-0049): `size`
# and `hotpath` share the builds. fw_build_all fills FW_STATE[<board>]
# with ok, nofeature or failed, and FW_ELF / FW_MEMX with the paths.
declare -A FW_STATE=() FW_ELF=() FW_MEMX=()
FW_BUILT=0
fw_build_all() {
    ((FW_BUILT)) && return 0
    FW_BUILT=1
    local f board out rc
    for f in boards/*.toml; do
        board="$(basename "$f" .toml)"
        out="$(bash tools/fw-build.sh "$board")"
        rc=$?
        case $rc in
        0)
            FW_STATE[$board]=ok
            FW_ELF[$board]="$(echo "$out" | sed -n 1p)"
            FW_MEMX[$board]="$(echo "$out" | sed -n 2p)"
            ;;
        3) FW_STATE[$board]=nofeature ;;
        *) FW_STATE[$board]=failed ;;
        esac
    done
}

# The boards `size` and `hotpath` did not measure, judged from "<board>
# <state>" lines (fw_build_all's states) on stdin: "note <board>" for a
# board whose MCU (or class) has no firmware feature and that has no
# hotpath baseline in <dir> (never built: a board file of a new MCU table),
# "lost <board>" for one that has a baseline (it was built and measured
# before; a feature dropped would otherwise pass in silence), and "none"
# when no board at all was built.
fw_unbuilt() {
    local dir="$1" board state ok=0
    while read -r board state; do
        [[ -n "$board" ]] || continue
        case "$state" in
        ok) ok=$((ok + 1)) ;;
        nofeature)
            if [[ -f "$dir/$board.txt" ]]; then echo "lost $board"; else echo "note $board"; fi
            ;;
        esac
    done
    ((ok)) || echo none
}
# fw_unbuilt's verdicts for one gate, with its self-test first.
fw_check_unbuilt() {
    local gate="$1" fx verdict board
    fx="$(mktemp -d)"
    : >"$fx/old.txt"
    [[ "$(printf 'old nofeature\nnew nofeature\n' | fw_unbuilt "$fx" | tr '\n' ' ')" == "lost old note new none " &&
        -z "$(printf 'a ok\nb failed\nnew nofeature\n' | fw_unbuilt "$fx" | grep -v '^note new$')" &&
        "$(fw_unbuilt "$fx" </dev/null)" == none ]] ||
        fail "$gate: self-test, the verdict on boards not built is broken"
    rm -rf "$fx"
    while read -r verdict board; do
        case "$verdict" in
        note) echo "$board: no firmware feature for its MCU or class yet (not built)" ;;
        lost) fail "$gate: $board has no firmware feature now, but it was built and measured before (tools/hotpath/baseline/$board.txt)" ;;
        none) fail "$gate: no board was built and measured" ;;
        esac
    done < <(for board in "${!FW_STATE[@]}"; do echo "$board ${FW_STATE[$board]}"; done |
        sort | fw_unbuilt tools/hotpath/baseline)
}

# A workspace tool's release binary, built once (sizecheck, hotpath).
host_tool() {
    cargo build --quiet --release -p "$1" || return 1
    if [[ -x "target/release/$1.exe" ]]; then
        echo "target/release/$1.exe"
    else
        echo "target/release/$1"
    fi
}

gate_size() {
    # ADR-0049: every board file is built (tools/fw-build.sh: the feature
    # mcu-<mcu> from the board's `mcu`, the target from the MCU table) and
    # its flash and static RAM are measured against the FLASH and RAM
    # regions of the memory.x its build.rs generated from the MCU table
    # (FLASH is the firmware slot of the [boot_layout], or the board's
    # app offset; the stack is not counted in the RAM figure). It also checks
    # that the stack keeps at least sizecheck's STACK_MIN_B after the static
    # data. There is no budget in this
    # script: the limit is the region. A board whose MCU has no firmware
    # feature yet is reported, not failed, unless it has a hotpath baseline
    # (it was built before); no board built at all fails (fw_check_unbuilt).
    section "firmware size (every board, its MCU's regions)"
    local tool board
    tool="$(host_tool sizecheck)" || {
        fail "size: the sizecheck tool did not build"
        return
    }
    fw_build_all
    fw_check_unbuilt size
    for board in $(printf '%s\n' "${!FW_STATE[@]}" | sort); do
        case "${FW_STATE[$board]}" in
        failed) fail "size: the firmware does not build for $board" ;;
        ok)
            "$tool" --elf "${FW_ELF[$board]}" --memory-x "${FW_MEMX[$board]}" --label "$board" --stack ||
                fail "size: $board does not fit its MCU's regions, or its stack has too little room"
            ;;
        esac
    done
}

gate_hotpath() {
    # ADR-0026: the control step's machine code must not depend on what else
    # is in the binary. For every board file that builds (the builds of
    # `size`, tools/fw-build.sh), the code reachable from the control
    # interrupt is compared, per function, with that board's own baseline
    # tools/hotpath/baseline/<board>.txt (ADR-0049 G3; since DM2 each image
    # carries only its board's drivers, so each board has its own step):
    # instruction count (2 % or 8 instructions per function, 1 % in total)
    # and out-of-line call sites (exact). A board that builds and has no
    # baseline fails until one is written; a board that has a baseline but
    # no firmware feature any more fails, and so does a run that built no
    # board (fw_check_unbuilt).
    # Accept a deliberate change: HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath
    # rewrites every board's baseline; HOTPATH_WRITE="<board> ..." only
    # those boards' (commit the files, say why in the PR).
    section "control-step machine code (hotpath, every board)"
    local tool board baseline write w
    tool="$(host_tool hotpath)" || {
        fail "hotpath: the tool did not build"
        return
    }
    w="${HOTPATH_WRITE:-0}"
    fw_build_all
    fw_check_unbuilt hotpath
    for board in $(printf '%s\n' "${!FW_STATE[@]}" | sort); do
        case "${FW_STATE[$board]}" in
        nofeature) continue ;;
        failed)
            fail "hotpath: the firmware does not build for $board"
            continue
            ;;
        esac
        baseline="tools/hotpath/baseline/$board.txt"
        write=()
        if [[ "$w" == 1 || " $w " == *" $board "* ]]; then
            write=(--write)
        elif [[ ! -f "$baseline" ]]; then
            fail "hotpath: no baseline $baseline (write it with HOTPATH_WRITE=$board)"
            continue
        fi
        printf '%s: ' "$board"
        "$tool" --elf "${FW_ELF[$board]}" --baseline "$baseline" "${write[@]}" ||
            fail "hotpath: the control step's machine code changed on $board"
    done
}

gate_boardlint() {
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

gate_docs() {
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
    # Leftover merge-conflict markers in tracked text (decision-log rows
    # are merged by hand often): `git grep` reads the index, so it is fast
    # and skips build output.
    if git grep -nE '^(<<<<<<<|>>>>>>>)( |$)' -- docs '*.md' '*.toml' >/dev/null; then
        git grep -nE '^(<<<<<<<|>>>>>>>)( |$)' -- docs '*.md' '*.toml' | head -5
        fail "docs: merge-conflict markers left"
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

gate_jsbsim() {
    # The external simulator bridge (oxi-simlink) with an independent physics engine:
    # an AltHold profile (the quad) and a Stabilize and AltHold profile (the flying wing, FW7, FW8)
    # are flown in JSBSim, and each log must stay identical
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
    # The plane profile (ADR-0052 FW7, FW8): the flying wing `oxiwing`, thrown
    # from the hand with launch detection on and flown in Stabilize (level, a
    # roll and a pitch step) and AltHold (hold, a climb), then the RC-loss
    # circle, its replay bit-exact as the quad's.
    local wlog=target/jsbsim_wing.oxl woutput=target/jsbsim_wing_autopilot.txt
    "target/release/sim-runner$ext" --external "127.0.0.1:$port" --vehicle flying-wing \
        --expect-plane --log "$wlog" >"$woutput" 2>&1 &
    pid=$!
    for i in $(seq 1 300); do
        grep -q "waiting for external simulator" "$woutput" 2>/dev/null && break
        sleep 0.1
    done
    "$py" sim/jsbsim/oxi_jsbsim.py --vehicle wing --server "127.0.0.1:$port" --duration 72 \
        >/dev/null || fail "jsbsim: the wing adapter failed"
    wait "$pid" || fail "jsbsim: the plane criteria were not met"
    grep -E "level|step|launch|AltHold|circle|result|FAILED" "$woutput"
    "target/release/replay$ext" "$wlog" --tol 0 | tail -1 ||
        fail "jsbsim: the wing not identical in log replay"
}

gate_oxiboot() {
    # ADR-0042 OB2: OxiBoot, the project's bootloader, outside the main
    # workspace (crates/oxiboot). Its library (decision, request word,
    # board-image reader, write path) is formatted, linted and tested on
    # the host; the binary is built for every MCU table that has a
    # [boot_layout] and an `mcu-<name>` feature in crates/oxiboot, with the
    # target and toolchain of the table's first [[core]] (ADR-0049), linted
    # for it, and its flash measured by sizecheck against the layout's
    # OxiBoot region; its static RAM against the RAM of the memory.x its
    # build.rs generated, where the family links with one (the ESP32 links
    # with its own oxiboot-esp32.x, whose RAM regions the linker checks).
    # A table with a layout and no feature yet is reported, not failed, and
    # so is one whose toolchain is not installed.
    section "OxiBoot (host tests, build and size per chip family)"
    local t mcu target tc tca path elf memx tool memargs
    (cd crates/oxiboot && cargo fmt --check) || fail "oxiboot: run 'cargo fmt' in crates/oxiboot"
    (cd crates/oxiboot && cargo clippy --all-targets -- -D warnings) || fail "oxiboot: clippy (host)"
    (cd crates/oxiboot && cargo test) || fail "oxiboot: host tests failed"
    tool="$(host_tool sizecheck)" || {
        fail "oxiboot: the sizecheck tool did not build"
        return
    }
    for t in mcu/*.toml; do
        grep -q '^\[boot_layout\]' "$t" || continue
        mcu="$(basename "$t" .toml)"
        if ! grep -q "^mcu-$mcu *=" crates/oxiboot/Cargo.toml; then
            echo "$mcu: has a [boot_layout], no OxiBoot build yet"
            continue
        fi
        read -r target tc < <(core_targets "$t")
        if [[ -z "${target:-}" ]]; then
            fail "oxiboot: $t has no [[core]] target"
            continue
        fi
        if ! tca="$(toolchain_args "$target" "$tc")"; then
            echo "$mcu: skipped: toolchain $tc not installed"
            continue
        fi
        path="$(toolchain_path "$tc")"
        split_toolchain_args "$tca"
        (cd crates/oxiboot && PATH="$path$PATH" cargo "${TC_PLUS[@]}" clippy "${TC_Z[@]}" --release --target "$target" \
            --no-default-features --features "mcu-$mcu" --target-dir "target/$mcu" -- -D warnings) ||
            fail "oxiboot: clippy ($mcu)"
        (cd crates/oxiboot && PATH="$path$PATH" cargo "${TC_PLUS[@]}" build "${TC_Z[@]}" --release --target "$target" \
            --no-default-features --features "mcu-$mcu" --target-dir "target/$mcu") || {
            fail "oxiboot: does not build for $mcu"
            continue
        }
        elf="crates/oxiboot/target/$mcu/$target/release/oxiboot"
        memx="$(ls -t crates/oxiboot/target/"$mcu"/"$target"/release/build/oxiboot-*/out/memory.x 2>/dev/null | head -1)"
        memargs=()
        [[ -n "$memx" ]] && memargs=(--memory-x "$memx")
        "$tool" --elf "$elf" --mcu "$t" --region oxiboot "${memargs[@]}" --label "oxiboot $mcu" ||
            fail "oxiboot: does not fit its region on $mcu"
    done
}

ALL_GATES=(fmt lint test loom nostd deps licence forbidden unsafe size hotpath scenarios boardlint docs jsbsim oxiboot)
# Tiers: named sets of gates (decision of 2026-11-27). One per area of
# CLAUDE.md's Areas table; `docs` is the docs gate with fmt, enough for a
# change that touches only docs/ and *.md files; `full` is every gate.
tier_gates() {
    case "$1" in
    quick) echo "fmt lint test" ;;
    core) echo "fmt lint test nostd hotpath scenarios forbidden" ;;
    firmware) echo "fmt lint test size hotpath unsafe boardlint" ;;
    boot) echo "fmt lint test oxiboot unsafe nostd" ;;
    boards) echo "fmt lint test boardlint" ;;
    protocols) echo "fmt lint test nostd loom" ;;
    docs) echo "docs fmt" ;;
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
        declare -F "gate_$k" >/dev/null || fail "unknown gate: $k (valid: ${ALL_GATES[*]}; tiers: $TIERS)"
    done
    printf 'dry run: %s -> %s\n' "${ARGS[*]}" "${SELECTED[*]}"
    [[ ${#FAILURES[@]} -eq 0 ]] || exit 1
    exit 0
fi

for k in "${SELECTED[@]}"; do
    if declare -F "gate_$k" >/dev/null; then
        "gate_$k"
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
