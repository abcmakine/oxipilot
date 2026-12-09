#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# One bench command for the Cube Orange (boards/cube-orange.toml): regenerate
# its board image, build the H7 firmware, pack it, and load it through the
# Cube's serial bootloader (the coordinator's; decision of 2026-11-27).
#
#     bash tools/bench/cube-flash.sh               # build, pack, load
#     bash tools/bench/cube-flash.sh --pack-only   # build and pack, no port
#     bash tools/bench/cube-flash.sh --port COM7 --oxideck PATH/oxideck.exe
#
#   --port P       the port the running firmware speaks MAVLink on (COM7);
#                  it gets the reboot-to-bootloader command
#   --board B      the board file (default cube-orange; cube-orange-plus for
#                  the Orange+, whose port is not COM7: give --port)
#   --oxideck EXE  reopen OxiDeck on --port with MCP commands after the load
#   --features F   extra firmware features (bench images on the Orange+:
#                  `bench-rescue`, a fault goes back to the bootloader)
#   --dry-run      load step only asks the bootloader who it is: nothing is
#                  erased or written
#
# Out, in target/flash/: oxipilot-cube-orange.{bin,apj,image.bin,crc,
# board_id,elf} and metadata/{general,actuators}.json; the disassembly in target/h7.dis. The load step closes any
# running OxiDeck (it holds the port), reboots the board into its
# bootloader, waits for the bootloader's new port, checks the board id and
# the CRC the bootloader computes, and starts the firmware. The bootloader
# itself is never written.
#
# A two-core MCU (two `[[core]]` in its table, the Orange+'s H757) also
# gets the second core's image (`crates/firmware-m4`), spliced into the
# same upload at its boot address by tools/bench/dual-pack.py (ADR-0031
# P8). To reload without closing OxiDeck, load the packed image with
# tools/bench/bl-load.ps1 after a reboot-to-bootloader command (see
# docs/bench/cube-orange.md, CP4).

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

BOARD=cube-orange
PORT=COM7
OXIDECK=""
LOAD=1
DRY=""
FEATURES=()
while [[ $# -gt 0 ]]; do
    case "$1" in
    --pack-only) LOAD=0 ;;
    --dry-run) DRY=1 ;;
    --port) PORT="$2"; shift ;;
    --oxideck) OXIDECK="$2"; shift ;;
    --board) BOARD="$2"; shift ;;
    --features) FEATURES=(--features "$2"); shift ;;
    *) echo "cube-flash: unknown argument $1" >&2; exit 2 ;;
    esac
    shift
done

MCU="$(sed -n 's/^mcu *= *"\([^"]*\)".*/\1/p' "boards/$BOARD.toml" | head -1)"

# llvm-objcopy and llvm-objdump of the pinned toolchain (rust-toolchain.toml,
# component llvm-tools), else any installed toolchain's, else PATH.
llvm_tool() {
    local name="$1" sysroot found
    sysroot="$(rustc --print sysroot | tr '\\' '/')"
    for found in "$sysroot"/lib/rustlib/*/bin/"$name"{,.exe} \
        "$HOME"/.rustup/toolchains/*/lib/rustlib/*/bin/"$name"{,.exe}; do
        [[ -x "$found" ]] && { echo "$found"; return; }
    done
    command -v "$name" || { echo "cube-flash: $name not found (rustup component add llvm-tools)" >&2; return 1; }
}
OBJCOPY="$(llvm_tool llvm-objcopy)"
OBJDUMP="$(llvm_tool llvm-objdump)"
# The firmware's version, from its Cargo.toml (the one source of the
# number): the .apj's "version" says what the firmware's own
# AUTOPILOT_VERSION and boot line say.
FW_VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' crates/firmware/Cargo.toml | head -1)"

OUT=target/flash
NAME="$OUT/oxipilot-$BOARD"
mkdir -p "$OUT" target/boards

echo "== board image"
cargo run -q --release -p boardlint -- --mcu-dir mcu --image-dir target/boards "boards/$BOARD.toml" 2>&1 | tail -1

echo "== firmware ($MCU)"
# The one build path (ADR-0049 G1): feature, target and target directory
# come from the board file and its MCU table.
if ! bash tools/fw-build.sh "$BOARD" "${FEATURES[@]}" >"$OUT/build.paths" 2>"$OUT/build.log"; then
    grep -E "^(error|warning)|^fw-build" "$OUT/build.log" | head -20 >&2
    echo "cube-flash: the firmware did not build (log: $OUT/build.log)" >&2
    exit 1
fi
grep -E "^warning: unused|Finished" "$OUT/build.log" | head -20
ELF="$(head -1 "$OUT/build.paths")"
[[ -f "$ELF" ]] || { echo "cube-flash: no firmware ELF at $ELF" >&2; exit 1; }

echo "== pack"
"$OBJCOPY" -O binary "$ELF" "$NAME.bin"
cargo run -q --release -p fwstamp -- apj --board "boards/$BOARD.toml" --mcu "mcu/$MCU.toml" \
    --image "target/boards/$BOARD.oxb" --version "$FW_VERSION" "$NAME.bin" "$NAME.apj" | tail -1
perl tools/bench/cube-pack.pl "$NAME.apj" "$NAME.image.bin"
if (( $(grep -c '^\[\[core\]\]' "mcu/$MCU.toml") > 1 )); then
    echo "== second core"
    (cd crates/firmware-m4 && OXI_BOARD="$ROOT/boards/$BOARD.toml" cargo build -q --release) || {
        echo "cube-flash: the second core's image did not build" >&2
        exit 1
    }
    "$OBJCOPY" -O binary crates/firmware-m4/target/thumbv7em-none-eabihf/release/firmware-m4 "$OUT/second-core.bin"
    python tools/bench/dual-pack.py "$NAME.image.bin" "$OUT/second-core.bin"
fi
cp "$ELF" "$NAME.elf"
# The ground station's metadata the image names by CRC (ADR-0048 AO1).
mkdir -p "$OUT/metadata"
cp "target/boards/$BOARD/general.json" "target/boards/$BOARD/actuators.json" "$OUT/metadata/"
"$OBJDUMP" -d -C --no-show-raw-insn "$ELF" >target/h7.dis

if [[ $LOAD == 0 ]]; then
    echo "cube-flash: packed, not loaded (--pack-only): $NAME.image.bin"
    exit 0
fi

echo "== load"
# PowerShell takes Windows paths. The scripts are this repository's own;
# the policy is set for this one process only (local scripts are blocked
# by default on Windows), nothing on the system changes.
win() { cygpath -w "$1" 2>/dev/null || echo "$1"; }
args=(-Port "$PORT" -Image "$(win "$NAME.image.bin")"
    -BoardId "$(cat "$NAME.board_id")" -Crc "$(cat "$NAME.crc")")
[[ -n "$OXIDECK" ]] && args+=(-OxiDeck "$(win "$OXIDECK")")
[[ -n "$DRY" ]] && args+=(-DryRun)
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$(win tools/bench/cube-load.ps1)" "${args[@]}"
