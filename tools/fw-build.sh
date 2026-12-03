#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# Build the firmware for one board file (ADR-0049 G1): the one build path
# that the gates (`size`, `hotpath`) and the bench scripts share.
#
#     bash tools/fw-build.sh <board> [cargo build args...]
#
# <board> is a name in boards/ (`cube-orange`) or a path to a board file
# from the repository root.
# Everything comes from the files: the MCU from the board file's `mcu`, the
# feature `mcu-<mcu>` (Cargo cannot pick a feature from an environment
# variable), one feature `class-<name>` per vehicle class of the board
# file's `[board] classes` (absent: multirotor; DL71, ADR-0052), the target from the MCU table's first `[[core]] target`,
# `OXI_BOARD` for the firmware's build.rs, and one target directory per
# board (`crates/firmware/target/<mcu>-<board>`), so boards do not rebuild
# each other.
#
# Out, on stdout, two lines (paths from the repository root): the ELF, then
# the memory.x the firmware's build.rs generated from the MCU table. Cargo's
# own output goes to stderr.
#
# Exit status: 0 built; 1 the build failed or a file is missing; 3 the
# board's MCU has no `mcu-<mcu>` feature, or one of its classes no
# `class-<name>` feature, in crates/firmware/Cargo.toml yet (a gate reports
# that, it does not fail on it).

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [[ $# -lt 1 ]]; then
    echo "usage: fw-build.sh <board> [cargo build args...]" >&2
    exit 2
fi
arg="$1"
shift
if [[ -f "$arg" ]]; then
    file="$arg"
else
    file="boards/$arg.toml"
fi
[[ -f "$file" ]] || { echo "fw-build: no board file $file" >&2; exit 1; }
board="$(basename "$file" .toml)"

mcu="$(sed -n 's/^mcu *= *"\([^"]*\)".*/\1/p' "$file" | head -1)"
[[ -n "$mcu" ]] || { echo "fw-build: $file names no mcu" >&2; exit 1; }
table="mcu/$mcu.toml"
[[ -f "$table" ]] || { echo "fw-build: $file: no MCU table $table" >&2; exit 1; }
if ! grep -q "^mcu-$mcu *=" crates/firmware/Cargo.toml; then
    echo "fw-build: $board: no firmware feature mcu-$mcu yet" >&2
    exit 3
fi
# The vehicle classes: `classes = [...]` of the [board] section, one line.
classes="$(awk '/^\[board\]/ { b = 1; next } /^\[/ { b = 0 }
    b && $1 == "classes" { sub(/^[^=]*=/, ""); sub(/#.*/, ""); gsub(/[][", ]+/, " "); print; exit }' "$file")"
classes="$(echo $classes)"
[[ -n "$classes" ]] || classes="multirotor"
features="mcu-$mcu"
for c in $classes; do
    if ! grep -q "^class-$c *=" crates/firmware/Cargo.toml; then
        echo "fw-build: $board: no firmware feature class-$c yet" >&2
        exit 3
    fi
    features="$features,class-$c"
done
# The neural-network door (ADR-0054 section 6): the feature `nn` when the
# MCU table's [nn] budget, lowered by the board file's [nn], is above zero
# with a backend other than "none" (the firmware's build.rs checks the same
# from the same files: oxi_board::nn).
nn_field() { # file key: the value of `key` in the file's [nn] table
    awk -v k="$2" '/^\[nn\]/ { s = 1; next } /^\[/ { s = 0 }
        s && $1 == k { v = $3; gsub(/"/, "", v); print v; exit }' "$1"
}
nn_macs="$(nn_field "$table" step_macs_per_ms)"
nn_backend="$(nn_field "$table" backend)"
board_macs="$(nn_field "$file" step_macs_per_ms)"
board_backend="$(nn_field "$file" backend)"
[[ -n "$board_macs" && -n "$nn_macs" && "$board_macs" -lt "$nn_macs" ]] && nn_macs="$board_macs"
[[ "$board_backend" == none ]] && nn_backend=none
if [[ -n "$nn_macs" && "$nn_macs" -gt 0 && -n "$nn_backend" && "$nn_backend" != none ]]; then
    features="$features,nn"
fi
# The first [[core]]'s target: the image the control loop runs in.
target="$(awk '/^\[\[core\]\]/ { c = 1; next } /^\[/ { c = 0 }
    c && $1 == "target" { gsub(/"/, "", $3); print $3; exit }' "$table")"
[[ -n "$target" ]] || { echo "fw-build: $table has no [[core]] target" >&2; exit 1; }

dir="target/$mcu-$board"
# Relative to crates/firmware, as the build scripts have always been given
# it (a Git Bash absolute path means nothing to a native cargo).
case "$file" in
/*) rel="$file" ;;
*) rel="../../$file" ;;
esac
(cd crates/firmware && OXI_BOARD="$rel" cargo build --release --target "$target" \
    --no-default-features --features "$features" --target-dir "$dir" "$@") >&2 || {
    echo "fw-build: the firmware does not build for $board ($features)" >&2
    exit 1
}

elf="crates/firmware/$dir/$target/release/firmware"
memx="$(ls -t crates/firmware/"$dir"/"$target"/release/build/firmware-*/out/memory.x 2>/dev/null | head -1)"
[[ -f "$elf" ]] || { echo "fw-build: no ELF at $elf" >&2; exit 1; }
[[ -n "$memx" ]] || { echo "fw-build: no generated memory.x under crates/firmware/$dir" >&2; exit 1; }
echo "$elf"
echo "$memx"
