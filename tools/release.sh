#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# Release files for every board file (decision of 2026-12-02): for each
# boards/*.toml, or the boards named, in target/release/<uid>/:
#
#   without bootloader, for a board that already has one:
#     oxipilot-<uid>.bin        the application at its slot address: under
#                               OxiBoot the packed slot-A image (`fwstamp
#                               pack`); under a shipped bootloader
#                               ([boot.interim]) the raw image it programs
#                               (firmware and board image, as cube-flash.sh
#                               loads it); else the stamped firmware
#     oxipilot-<uid>.apj        where the board has [boot.interim] with an
#                               upload format (`fwstamp apj`)
#     oxipilot-<uid>-board.oxb  under OxiBoot: the board image, its own
#                               DFU region
#   with bootloader, from flash address 0 (ROM DFU or SWD):
#     oxipilot-<uid>-with-bl.bin / .hex   OxiBoot for the chip family, the
#                               board image and the packed firmware, each
#                               at its layout address
#   manifest.json               version, commit, chip, addresses, sizes,
#                               CRC-32s, the bootloader, and why a file is
#                               missing
#
#     bash tools/release.sh [board...]
#
# A with-bl file is made only for a board on its MCU's OxiBoot layout
# (`[boot_layout]`, no `[boot.interim]`, no `board.app_offset`) whose
# family OxiBoot builds for (an `mcu-<mcu>` feature in crates/oxiboot);
# otherwise the manifest says why and no such file is written. No board
# or chip is named here: everything comes from the board and MCU files and
# from the build outputs (fw-build.sh's memory.x, fwstamp's report).
# Nothing is flashed and no port is opened. The site pages are generated
# afterwards from the manifests: perl tools/release/site.pl.
#
# Exit status: 0 every board that can be built was built; 1 a build or a
# pack failed (the other boards are still made).

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

llvm_tool() {
    local name="$1" sysroot found
    sysroot="$(rustc --print sysroot | tr '\\' '/')"
    for found in "$sysroot"/lib/rustlib/*/bin/"$name"{,.exe} \
        "$HOME"/.rustup/toolchains/*/lib/rustlib/*/bin/"$name"{,.exe}; do
        [[ -x "$found" ]] && { echo "$found"; return; }
    done
    command -v "$name" || { echo "release: $name not found (rustup component add llvm-tools)" >&2; return 1; }
}
OBJCOPY="$(llvm_tool llvm-objcopy)"
IMAGE="perl tools/release/image.pl"

VERSION="$(sed -n 's/^version = "\(.*\)"/\1/p' crates/firmware/Cargo.toml | head -1)"
COMMIT="$(git rev-parse --short=8 HEAD)"
DIRTY=false
[[ -z "$(git status --porcelain -- crates boards mcu tools 2>/dev/null)" ]] || DIRTY=true
DATE="$(date -u +%Y-%m-%d)"

# One key of a TOML section, one line: `key = value` with quotes and a
# trailing comment taken off.
toml_get() { # file section key
    awk -v s="[$2]" -v k="$3" '$0 == s || index($0, s " ") == 1 || index($0, s "#") == 1 { b = 1; next }
        /^\[/ { b = 0 } b && $1 == k { sub(/^[^=]*= */, ""); sub(/ *#.*/, ""); gsub(/"/, ""); print; exit }' "$1"
}
# The chip's flash size: the [flash] sector lengths of the MCU table, or
# of the family file it extends.
flash_size() { # table
    local t="$1" ext
    if ! grep -q '^\[flash\]' "$t"; then
        ext="$(toml_get "$t" mcu extends)"
        [[ -n "$ext" ]] && t="mcu/$ext.toml"
    fi
    local n=0 v
    for v in $(awk '/^\[flash\]/ { f = 1; next } /^\[/ { f = 0 } f' "$t" 2>/dev/null |
        grep -o 'length *= *0x[0-9A-Fa-f]*' | sed 's/.*= *//'); do
        n=$((n + v))
    done
    echo "$n"
}
json_str() { local s="${1//\\/\\\\}"; s="${s//\"/\\\"}"; printf '"%s"' "$s"; }
# One "files" entry: name, role, address.
file_entry() { # dir name role addr
    local size crc
    read -r size crc < <($IMAGE crc "$1/$2")
    printf '    {"name": %s, "role": %s, "address": %s, "size": %d, "crc32": "%s"}' \
        "$(json_str "$2")" "$(json_str "$3")" "$(json_str "$4")" "$size" "$crc"
}

boards=()
if [[ $# -gt 0 ]]; then
    for b in "$@"; do boards+=("boards/${b%.toml}.toml"); done
else
    boards=(boards/*.toml)
fi

FAILED=()
mkdir -p target/boards target/release
for file in "${boards[@]}"; do
    [[ -f "$file" ]] || { echo "release: no board file $file" >&2; FAILED+=("$file"); continue; }
    board="$(basename "$file" .toml)"
    uid="$(toml_get "$file" board uid)"
    [[ -n "$uid" ]] || uid="$board"
    name="$(toml_get "$file" board name)"
    mcu="$(toml_get "$file" board mcu)"
    table="mcu/$mcu.toml"
    family="$(toml_get "$table" mcu family)"
    [[ -n "$family" ]] || family="$(toml_get "mcu/$(toml_get "$table" mcu extends).toml" mcu family 2>/dev/null || true)"
    fsize="$(flash_size "$table")"
    rom_entry="$(toml_get "$file" boot rom_entry)"
    app_offset="$(toml_get "$file" board app_offset)"
    interim=""
    grep -q '^\[boot\.interim\]' "$file" && interim="$(toml_get "$file" boot.interim loader)"
    layout=""
    grep -q '^\[boot_layout\]' "$table" && layout="$(toml_get "$table" boot_layout name)"
    out="target/release/$uid"
    work="target/release/$uid/work"
    rm -rf "$out"
    mkdir -p "$work"
    echo "== $uid ($mcu)"

    # The bootloader the board runs, as its files say.
    if [[ -n "$interim" ]]; then
        bl_kind=interim
        bl_detail="the bootloader it shipped with ($interim protocol, board id $(toml_get "$file" boot.interim board_id)); OxiBoot is stage 2 (ADR-0042 OB7)"
    elif [[ -n "$app_offset" ]]; then
        bl_kind=maker
        bl_detail="the maker's bootloader, kept below board.app_offset $app_offset"
    elif [[ -n "$layout" ]]; then
        bl_kind=oxiboot
        bl_detail="OxiBoot, layout $layout (ADR-0042)"
    else
        bl_kind=none
        bl_detail="none: the chip has no OxiBoot layout and the board names no bootloader"
    fi

    files=()
    notes=()
    built=true
    reason=""
    withbl=false
    withbl_reason=""
    app_addr=""
    oxiboot_json="null"

    # The board image (also fed to fwstamp apj).
    if ! cargo run -q --release -p boardlint -- --mcu-dir mcu --image-dir target/boards "$file" >"$work/boardlint.log" 2>&1; then
        built=false
        reason="boardlint refused the board file (see $work/boardlint.log)"
        FAILED+=("$uid")
    fi
    set +e
    [[ $built == true ]] && bash tools/fw-build.sh "$file" >"$work/build.paths" 2>"$work/build.log"
    rc=$?
    set -e
    if [[ $built == true && $rc -ne 0 ]]; then
        built=false
        if [[ $rc -eq 3 ]]; then
            reason="$(grep '^fw-build' "$work/build.log" | tail -1 | sed 's/^fw-build: //')"
        else
            reason="the firmware does not build (see $work/build.log)"
            FAILED+=("$uid")
        fi
    fi

    if [[ $built == true ]]; then
        elf="$(sed -n 1p "$work/build.paths")"
        memx="$(sed -n 2p "$work/build.paths")"
        link_origin="$(sed -n 's/.*FLASH *: *ORIGIN *= *\(0x[0-9a-fA-F]*\).*/\1/p' "$memx" | head -1)"
        board_image="$(sed -n 's/^__oxi_board_image *= *\(0x[0-9a-fA-F]*\);.*/\1/p' "$memx" | head -1)"
        "$OBJCOPY" -O binary "$elf" "$work/firmware.bin"
        bin="oxipilot-$uid.bin"
        case "$bl_kind" in
        interim)
            if fwstamp_out="$(cargo run -q --release -p fwstamp -- apj --board "$file" --mcu "$table" \
                --image "target/boards/$uid.oxb" --version "$VERSION" "$work/firmware.bin" "$out/oxipilot-$uid.apj")"; then
                echo "$fwstamp_out" | tail -1
                app_addr="$(echo "$fwstamp_out" | sed -n 's/.* bytes at \(0x[0-9a-f]*\) (firmware.*/\1/p' | tail -1)"
                perl tools/bench/cube-pack.pl "$out/oxipilot-$uid.apj" "$work/upload.image.bin" >/dev/null
                cp "$work/upload.image.bin" "$out/$bin"
                files+=("$(file_entry "$out" "$bin" "application with board image, at slot A" "$app_addr")")
                files+=("$(file_entry "$out" "oxipilot-$uid.apj" "upload file for the shipped bootloader" "$app_addr")")
            else
                FAILED+=("$uid")
                built=false
                reason="fwstamp apj failed"
            fi
            withbl_reason="the board is still on the bootloader it shipped with ([boot.interim], stage 1); a with-bl file waits for OxiBoot's installer for it (ADR-0042 OB7)"
            ;;
        oxiboot)
            if fwstamp_out="$(cargo run -q --release -p fwstamp -- pack --mcu "$table" --version "$VERSION" \
                "$work/firmware.bin" "$out/$bin")"; then
                echo "$fwstamp_out" | tail -1
                app_addr="$(echo "$fwstamp_out" | sed -n 's/.* at \(0x[0-9a-f]*\)$/\1/p' | tail -1)"
                cp "target/boards/$uid.oxb" "$out/oxipilot-$uid-board.oxb"
                files+=("$(file_entry "$out" "$bin" "packed firmware, OxiBoot DFU region firmware (slot A)" "$app_addr")")
                files+=("$(file_entry "$out" "oxipilot-$uid-board.oxb" "board image, OxiBoot DFU region board" "$board_image")")
            else
                FAILED+=("$uid")
                built=false
                reason="fwstamp pack failed"
            fi
            ;;
        *)
            # The firmware as linked (board.app_offset, or the flash base),
            # stamped in place.
            cp "$work/firmware.bin" "$out/$bin"
            cargo run -q --release -p fwstamp -- "$out/$bin" | tail -1
            app_addr="$link_origin"
            files+=("$(file_entry "$out" "$bin" "stamped firmware, at its link address" "$app_addr")")
            if [[ $bl_kind == maker ]]; then
                withbl_reason="the board keeps its maker's bootloader (board.app_offset $app_offset), which OxiBoot does not replace"
            else
                withbl_reason="the chip ($mcu) has no OxiBoot layout ([boot_layout]) in its MCU table"
            fi
            ;;
        esac

        # With bootloader: OxiBoot for the family, the board image and the
        # packed firmware from flash address 0.
        if [[ $built == true && $bl_kind == oxiboot ]]; then
            if ! grep -q "^mcu-$mcu *=" crates/oxiboot/Cargo.toml; then
                withbl_reason="OxiBoot has no build for $mcu yet (no mcu-$mcu feature in crates/oxiboot)"
            else
                target="$(awk '/^\[\[core\]\]/ { c = 1; next } /^\[/ { c = 0 }
                    c && $1 == "target" { gsub(/"/, "", $3); print $3; exit }' "$table")"
                toolchain="$(awk '/^\[\[core\]\]/ { c = 1; next } /^\[/ { c = 0 }
                    c && $1 == "toolchain" { gsub(/"/, "", $3); print $3; exit }' "$table")"
                if [[ -n "$toolchain" ]]; then
                    withbl_reason="OxiBoot for $mcu builds with the $toolchain toolchain, which this script does not drive yet"
                elif (cd crates/oxiboot && cargo build --release --target "$target" --no-default-features \
                    --features "mcu-$mcu" --target-dir "target/$mcu") >"$work/oxiboot.log" 2>&1; then
                    bl_elf="crates/oxiboot/target/$mcu/$target/release/oxiboot"
                    bl_memx="$(ls -t crates/oxiboot/target/"$mcu"/"$target"/release/build/oxiboot-*/out/memory.x 2>/dev/null | head -1)"
                    bl_addr="$(sed -n 's/.*FLASH *: *ORIGIN *= *\(0x[0-9a-fA-F]*\).*/\1/p' "$bl_memx" | head -1)"
                    "$OBJCOPY" -O binary "$bl_elf" "$work/oxiboot.bin"
                    if [[ -z "$bl_addr" || -z "$board_image" || -z "$app_addr" ]]; then
                        withbl_reason="an address is missing (OxiBoot '$bl_addr', board image '$board_image', slot A '$app_addr')"
                        FAILED+=("$uid")
                    elif merged="$($IMAGE merge "$out/oxipilot-$uid-with-bl.bin" "$out/oxipilot-$uid-with-bl.hex" \
                        "$bl_addr=$work/oxiboot.bin" "$board_image=$out/oxipilot-$uid-board.oxb" \
                        "$app_addr=$out/$bin")"; then
                        read -r base _ <<<"$merged"
                        withbl=true
                        files+=("$(file_entry "$out" "oxipilot-$uid-with-bl.bin" "OxiBoot, board image and firmware, from flash address 0" "$base")")
                        files+=("$(file_entry "$out" "oxipilot-$uid-with-bl.hex" "the same as Intel HEX, gaps left out" "$base")")
                        read -r bsize bcrc < <($IMAGE crc "$work/oxiboot.bin")
                        oxiboot_json="{\"address\": \"$bl_addr\", \"size\": $bsize, \"crc32\": \"$bcrc\", \"feature\": \"mcu-$mcu\"}"
                        echo "with bootloader: $out/oxipilot-$uid-with-bl.bin ($merged)"
                    else
                        withbl_reason="the images overlap (see the release log)"
                        FAILED+=("$uid")
                    fi
                else
                    withbl_reason="OxiBoot does not build for $mcu (see $work/oxiboot.log)"
                    FAILED+=("$uid")
                fi
            fi
        fi
    else
        withbl_reason="the firmware was not built for this board"
        echo "not built: $reason"
    fi
    [[ $withbl == true ]] || echo "no with-bl file: $withbl_reason"

    {
        echo "{"
        echo "  \"uid\": $(json_str "$uid"),"
        echo "  \"name\": $(json_str "$name"),"
        echo "  \"board_file\": $(json_str "$file"),"
        echo "  \"version\": $(json_str "$VERSION"),"
        echo "  \"commit\": $(json_str "$COMMIT"),"
        echo "  \"dirty\": $DIRTY,"
        echo "  \"date\": $(json_str "$DATE"),"
        echo "  \"chip\": {\"mcu\": $(json_str "$mcu"), \"family\": $(json_str "$family"), \"flash_bytes\": $fsize},"
        echo "  \"bootloader\": {\"kind\": $(json_str "$bl_kind"), \"detail\": $(json_str "$bl_detail"), \"layout\": $(json_str "$layout"), \"rom_entry\": $(json_str "$rom_entry")},"
        echo "  \"built\": $built,"
        echo "  \"not_built_reason\": $(json_str "$reason"),"
        echo "  \"application_address\": $(json_str "$app_addr"),"
        echo "  \"with_bl\": $withbl,"
        echo "  \"with_bl_reason\": $(json_str "$withbl_reason"),"
        echo "  \"oxiboot\": $oxiboot_json,"
        echo "  \"files\": ["
        n=${#files[@]}
        for ((i = 0; i < n; i++)); do
            if ((i + 1 < n)); then echo "${files[$i]},"; else echo "${files[$i]}"; fi
        done
        echo "  ]"
        echo "}"
    } >"$out/manifest.json"
done

if [[ ${#FAILED[@]} -gt 0 ]]; then
    echo "release: failed: ${FAILED[*]}" >&2
    exit 1
fi
echo "release: done (target/release/<uid>/); pages: perl tools/release/site.pl"
