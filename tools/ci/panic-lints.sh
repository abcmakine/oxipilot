#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# Counts, per core crate, the lines the panic lints of clippy would flag
# (binding rule 6, "no panics in the core"; DL245). It measures; it is not a
# gate. The `lint` gate denies the lints that count zero here
# (PANIC_LINTS_DENIED in tools/ci/kapilar.sh); this script says which lint
# can join that list next.
#
#     bash tools/ci/panic-lints.sh          # table on stdout, also written
#                                           # to target/panic-lints/counts.txt
#
# Library targets only: test code may unwrap and index.

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

LINTS="indexing_slicing unwrap_used expect_used arithmetic_side_effects panic"
CRATES="${PANIC_LINT_CRATES:-core-types core-math core-estimator core-control core-allocation core-vehicle core-mission core-failsafe core-compliance core-autopilot oxi-params oxi-plain oxi-report}"

out=target/panic-lints
mkdir -p "$out"

pkgs=()
for c in $CRATES; do pkgs+=(-p "$c"); done
warn=()
for l in $LINTS; do warn+=(-W "clippy::$l"); done

# A target directory of its own: the diagnostics of a crate are replayed
# from the cache with the flags it was first checked with.
if ! cargo clippy "${pkgs[@]}" --lib --message-format=json --target-dir "$out/target" -- "${warn[@]}" \
    >"$out/messages.json" 2>"$out/cargo.err"; then
    tail -20 "$out/cargo.err" >&2
    echo "panic-lints: cargo clippy failed" >&2
    exit 1
fi

awk -v lints="$LINTS" -v crates="$CRATES" '
    /"reason":"compiler-message"/ {
        if (!match($0, /"package_id":"[^"]*"/)) next
        id = substr($0, RSTART + 14, RLENGTH - 15)
        if (!match($0, /"code":\{"code":"clippy::[a-z_]*"/)) next
        lint = substr($0, RSTART + 24, RLENGTH - 25)
        # path+file:///.../crates/params#oxi-params@0.0.1 or .../core-types#0.0.1
        name = id
        if (name ~ /#[^@#]*@/) {
            sub(/^.*#/, "", name); sub(/@.*$/, "", name)
        } else {
            sub(/#.*$/, "", name); sub(/^.*\//, "", name)
        }
        n[name, lint]++
    }
    END {
        nl = split(lints, L, " "); nc = split(crates, C, " ")
        printf "%-16s", "crate"
        for (j = 1; j <= nl; j++) printf " %s", L[j]
        printf "\n"
        for (i = 1; i <= nc; i++) {
            printf "%-16s", C[i]
            for (j = 1; j <= nl; j++) { v = n[C[i], L[j]] + 0; t[j] += v; printf " %*d", length(L[j]), v }
            printf "\n"
        }
        printf "%-16s", "total"
        for (j = 1; j <= nl; j++) printf " %*d", length(L[j]), t[j]
        printf "\n"
    }' "$out/messages.json" | tee "$out/counts.txt"
