#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# CI kapıları (plan §6.5, iş paketi A10).
#
# README ve ADR'lerdeki "öneri değil, CI kapısıdır" kuralları burada
# uygulanır. Aynı betik hem GitHub Actions'ta hem yerelde koşar:
#
#     bash tools/ci/kapilar.sh            # tüm kapılar
#     bash tools/ci/kapilar.sh bagimlilik # yalnızca biri
#
# Kapılar: bicim, lint, test, nostd, bagimlilik, lisans, yasakli, boyut, senaryo,
# boardlint, jsbsim
#
# Henüz olmayan kapılar (ilgili paketle gelecek): golden log replay (A6).

set -uo pipefail

KOK="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$KOK"

HEDEF="thumbv7em-none-eabihf"

# F405 boyut bütçesi, bayt. Şimdilik fiziksel sınırlar (1 MB flash, 128 KB
# SRAM; CCM ayrı). Daraltmak bir bütçe kararıdır: değer burada veya CI
# ortam değişkeniyle değiştirilir, ölçüm geçmişi docs/is-paketleri.md'de.
FLASH_BUTCE_B="${FLASH_BUTCE_B:-1048576}"
RAM_BUTCE_B="${RAM_BUTCE_B:-131072}"

HATALAR=()

bolum() { printf '\n=== %s\n' "$1"; }
hata() {
    printf 'HATA: %s\n' "$1" >&2
    HATALAR+=("$1")
}
ozet() {
    # GitHub Actions iş özeti; yerelde yok sayılır.
    if [[ -n "${GITHUB_STEP_SUMMARY:-}" ]]; then
        printf '%s\n' "$1" >>"$GITHUB_STEP_SUMMARY"
    fi
}

# Çalışma alanı üyeleri: "ad|lisans" satırları.
uyeler() {
    cargo tree --workspace --depth 0 --prefix none --format '{p}|{l}' 2>/dev/null |
        sed -E 's/ v[0-9][^|]*\|/|/' | grep -v '^$' | sort -u
}

# Bir crate'in normal (dev/build olmayan) bağımlılık ağacı: "ad|lisans".
agac() {
    cargo tree -p "$1" -e normal --prefix none --format '{p}|{l}' 2>/dev/null |
        sed -E 's/ v[0-9][^|]*\|/|/; s/ \(\*\)$//' | sort -u
}

# Çekirdek: HAL, platform ve RTOS göremeyen, no_std olması gereken crate'ler.
cekirdek_crateleri() { uyeler | cut -d'|' -f1 | grep -E '^core-'; }

kapi_bicim() {
    bolum "biçim (cargo fmt)"
    cargo fmt --all --check || hata "biçim: 'cargo fmt --all' çalıştırın"
}

kapi_lint() {
    bolum "lint (clippy -D warnings)"
    cargo clippy --workspace --all-targets -- -D warnings || hata "clippy uyarıları"
}

kapi_test() {
    bolum "host testleri"
    cargo test --workspace || hata "testler başarısız"
}

kapi_senaryo() {
    # scenarios/ altındaki tüm TOML senaryoları (A7). Çıkış 1 = doğrulama
    # kaldı, 2 = geçersiz senaryo; ikisi de kapıyı kırar.
    bolum "regresyon senaryoları"
    cargo run --release -q -p sim-runner -- --scenario scenarios || hata "senaryolar başarısız"
}

kapi_nostd() {
    # Çekirdek, bus, HAL, sürücüler ve fizik (SIH için) MCU hedefinde derlenmeli.
    # std'ye ve alloc'a erişim burada derleme hatasına döner.
    bolum "no_std ($HEDEF)"
    local args=()
    for c in $(cekirdek_crateleri) oxi-bus oxi-hal oxi-drivers oxi-board oxi-mavlink oxi-simlink sim-physics sim-sensors sim-vehicles; do
        args+=(-p "$c")
    done
    cargo check --target "$HEDEF" "${args[@]}" || hata "no_std derlemesi"
}

kapi_bagimlilik() {
    bolum "bağımlılık yönü (ADR-0003, ADR-0004)"
    local c ihlal

    # Kural 1: çekirdek HAL'i, platformu ve Embassy'yi göremez.
    for c in $(cekirdek_crateleri); do
        ihlal="$(agac "$c" | cut -d'|' -f1 | grep -E '^(oxi-hal|platform-|embassy)' || true)"
        if [[ -n "$ihlal" ]]; then
            hata "$c yasak bağımlılık: $(echo "$ihlal" | tr '\n' ' ')"
        fi
    done

    # core-compliance yalnızca core-types'a bağımlı olabilir (plan §6.4):
    # SHGM sertifikasyonunda bağımsız analiz edilebilmesi için.
    ihlal="$(agac core-compliance | cut -d'|' -f1 | grep -E '^core-' |
        grep -vE '^(core-compliance|core-types)$' || true)"
    if [[ -n "$ihlal" ]]; then
        hata "core-compliance başka çekirdek crate'e bağımlı: $(echo "$ihlal" | tr '\n' ' ')"
    fi

    # Apache-2.0 crate GPL crate'e bağımlı olamaz.
    for c in $(uyeler | grep -E '\|Apache-2\.0$' | cut -d'|' -f1); do
        ihlal="$(agac "$c" | grep -E 'GPL' | cut -d'|' -f1 || true)"
        if [[ -n "$ihlal" ]]; then
            hata "Apache crate $c GPL'e bağımlı: $(echo "$ihlal" | tr '\n' ' ')"
        fi
    done
    echo "tamam"
}

kapi_lisans() {
    # Üçüncü taraf bağımlılıklarda yalnızca izin verici lisanslar
    # (docs/lisanslama.md §3). Yerel crate'ler yol taşır ve hariç tutulur.
    bolum "üçüncü taraf lisansları"
    local satirlar kotu
    satirlar="$(
        {
            cargo tree --workspace -e normal,build --prefix none --format '{p}|{l}'
            (cd crates/firmware && cargo tree -e normal,build --prefix none --format '{p}|{l}')
        } 2>/dev/null | grep -vE '\((/|[A-Za-z]:)' | sed -E 's/ \(\*\)$//' | sort -u
    )"
    kotu="$(echo "$satirlar" | grep -E '\|.*(GPL|MPL|SSPL|BUSL|EUPL|CDDL)' || true)"
    if [[ -n "$kotu" ]]; then
        hata "izin verilmeyen lisans: $(echo "$kotu" | tr '\n' ' ')"
    fi
    kotu="$(echo "$satirlar" | grep -E '\|$' || true)"
    if [[ -n "$kotu" ]]; then
        hata "lisansı belirtilmemiş bağımlılık: $(echo "$kotu" | tr '\n' ' ')"
    fi
    echo "$(echo "$satirlar" | grep -c .) üçüncü taraf paket tarandı"
}

kapi_yasakli() {
    # Çekirdekte: f64 yok, global değiştirilebilir durum yok, saat okuma yok,
    # tahsis yok (CLAUDE.md bağlayıcı kurallar 2-5). Yorum satırları hariç.
    bolum "çekirdekte yasaklı kalıplar"
    local bulunan
    bulunan="$(
        grep -rnE '\bf64\b|static[[:space:]]+mut\b|lazy_static|\bInstant::|\bnow\(\)|\bmillis\(\)|extern[[:space:]]+crate[[:space:]]+alloc|\balloc::' \
            crates/core-*/src --include='*.rs' |
            grep -vE '^[^:]+:[0-9]+:[[:space:]]*//' || true
    )"
    if [[ -n "$bulunan" ]]; then
        echo "$bulunan"
        hata "çekirdekte yasaklı kalıp"
    else
        echo "tamam"
    fi
}

kapi_boyut() {
    bolum "F405 boyut bütçesi"
    (cd crates/firmware && cargo build --release) || {
        hata "firmware derlenmedi"
        return
    }
    local host size elf
    host="$(rustc -vV | sed -n 's/^host: //p')"
    size="$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-size"
    [[ -x "$size" ]] || size="$size.exe"
    elf="crates/firmware/target/$HEDEF/release/firmware"
    if [[ ! -x "$size" ]]; then
        hata "llvm-size bulunamadı (llvm-tools bileşeni kurulu mu?)"
        return
    fi

    local olcum flash ram
    olcum="$("$size" -A "$elf")"
    echo "$olcum"
    # Flash: vektör tablosu + kod + salt okunur veri + .data'nın başlangıç
    # görüntüsü. RAM: .data + .bss (yığın hariç).
    flash="$(echo "$olcum" | awk '$1 ~ /^\.(vector_table|text|rodata|data)$/ { s += $2 } END { print s + 0 }')"
    ram="$(echo "$olcum" | awk '$1 ~ /^\.(data|bss|uninit)$/ { s += $2 } END { print s + 0 }')"

    printf 'flash: %d / %d B   ram: %d / %d B\n' "$flash" "$FLASH_BUTCE_B" "$ram" "$RAM_BUTCE_B"
    ozet "### F405 boyut"
    ozet ""
    ozet "| | Ölçüm | Bütçe |"
    ozet "|---|---|---|"
    ozet "| Flash | $flash B | $FLASH_BUTCE_B B |"
    ozet "| Statik RAM | $ram B | $RAM_BUTCE_B B |"

    ((flash <= FLASH_BUTCE_B)) || hata "flash bütçesi aşıldı: $flash > $FLASH_BUTCE_B"
    ((ram <= RAM_BUTCE_B)) || hata "RAM bütçesi aşıldı: $ram > $RAM_BUTCE_B"
}

kapi_boardlint() {
    # ADR-0008 seviye 1-2: depodaki TÜM kart tanımları her PR'da lint'lenir;
    # bir MCU tablosu düzeltildiğinde bozulan eski kartlar burada görünür.
    bolum "kart tanımları (boardlint)"
    local kartlar=(boards/*.toml)
    if [[ ! -e "${kartlar[0]}" ]]; then
        hata "boards/ altında kart tanımı yok"
        return
    fi
    mkdir -p target/boards
    cargo run --quiet --release -p boardlint -- --mcu-dir mcu --image-dir target/boards "${kartlar[@]}" ||
        hata "boardlint: kart tanımı reddedildi"
}

kapi_docs() {
    # The developer guide (docs/book): generated reference pages must match
    # the code, and the book must build (mdBook, pinned in CI).
    bolum "developer guide (docs)"
    cargo run --quiet -p paramgen -- --check docs/book/src/reference/parameters.md ||
        hata "docs: parameter reference is stale"
    if command -v mdbook >/dev/null; then
        mdbook build docs/book >/dev/null || hata "docs: mdbook build failed"
    else
        hata "docs: mdbook not installed (cargo install mdbook --locked --version 0.4.40)"
    fi
}

kapi_jsbsim() {
    # Dış simülatör köprüsü (oxi-simlink) bağımsız bir fizik motoruyla:
    # JSBSim'de AltHold profili uçulur, log replay'de tolerans 0 ile aynı
    # kalmalıdır. JSBSim (LGPL) ayrı süreçtir; projeye bağımlılık değildir.
    bolum "JSBSim köprüsü"
    local venv=target/simvenv py=""
    for c in "$venv/bin/python" "$venv/Scripts/python.exe"; do
        [[ -x "$c" ]] && py="$c"
    done
    if [[ -z "$py" ]]; then
        local sys_py
        sys_py="$(command -v python3 || command -v python)" || {
            hata "jsbsim: python bulunamadı"
            return
        }
        "$sys_py" -m venv "$venv" || {
            hata "jsbsim: sanal ortam kurulamadı"
            return
        }
        for c in "$venv/bin/python" "$venv/Scripts/python.exe"; do
            [[ -x "$c" ]] && py="$c"
        done
    fi
    "$py" -c "import jsbsim" 2>/dev/null ||
        "$py" -m pip install -q --only-binary :all: "jsbsim==${JSBSIM_SURUM:-1.3.3}" || {
        hata "jsbsim: paket kurulamadı"
        return
    }
    cargo build --quiet --release -p sim-runner -p replay || {
        hata "jsbsim: derleme"
        return
    }
    local ext="" port="${JSBSIM_PORT:-9002}" log=target/jsbsim.oxl
    [[ -x target/release/sim-runner.exe ]] && ext=.exe
    local cikti=target/jsbsim_otopilot.txt
    "target/release/sim-runner$ext" --external "127.0.0.1:$port" --expect-hover --log "$log" \
        >"$cikti" 2>&1 &
    local pid=$!
    # Otopilot soketi açıp hazır olduğunu yazana kadar adaptör başlatılmaz
    # (yeni derlenen .exe Windows'ta ilk açılışta geç başlayabilir).
    local i
    for i in $(seq 1 300); do
        grep -q "bekleniyor" "$cikti" 2>/dev/null && break
        sleep 0.1
    done
    "$py" sim/jsbsim/oxi_jsbsim.py --server "127.0.0.1:$port" --duration 40 >/dev/null ||
        hata "jsbsim: adaptör hata verdi"
    wait "$pid" || hata "jsbsim: hover ölçütleri tutmadı"
    grep -E "tutma|eğim|değiş|sonuç|KALDI" "$cikti"
    "target/release/replay$ext" "$log" --tol 0 | tail -1 ||
        hata "jsbsim: log replay'de birebir değil"
}

TUM_KAPILAR=(bicim lint test nostd bagimlilik lisans yasakli boyut senaryo boardlint docs jsbsim)
SECILEN=("$@")
[[ ${#SECILEN[@]} -eq 0 ]] && SECILEN=("${TUM_KAPILAR[@]}")

for k in "${SECILEN[@]}"; do
    if declare -F "kapi_$k" >/dev/null; then
        "kapi_$k"
    else
        hata "bilinmeyen kapı: $k (geçerli: ${TUM_KAPILAR[*]})"
    fi
done

if [[ ${#HATALAR[@]} -gt 0 ]]; then
    printf '\n%d kapı başarısız:\n' "${#HATALAR[@]}" >&2
    printf '  - %s\n' "${HATALAR[@]}" >&2
    exit 1
fi
printf '\nTüm kapılar geçti: %s\n' "${SECILEN[*]}"
