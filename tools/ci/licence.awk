# SPDX-License-Identifier: BSD-3-Clause
#
# Third-party licence scan of one Cargo.lock, offline (gate `licence`, DL240).
#
#     awk -v regs="DIR;DIR" -v accepted="MIT,ISC" -v pending="BSL-1.0" \
#         -f tools/ci/licence.awk path/to/Cargo.lock
#
# Every `[[package]]` that has a `source` (local path crates have none) is
# looked up in the registry's unpacked sources (`regs`: the directories
# under `$CARGO_HOME/registry/src/`), and the `license` of its manifest is
# read. Nothing is resolved for a target and nothing is downloaded, so
# every entry of the lock is covered: all targets, build and dev
# dependencies included.
#
# The licence is an SPDX expression. It passes when it holds with the
# identifiers of `accepted` alone: one arm of an OR is enough, every part
# of an AND is owed ("/" is the old spelling of OR). `pending` names
# identifiers that wait for the owner's decision: an expression that needs
# one of them is printed as such, not as accepted.
#
# One line per package, tab-separated:
#     ok | pending | bad | nolicence | unresolved   name version   expression
# Exit 2 when the lock file holds no package at all (not a lock file).

function trim(s) {
    sub(/^[ \t\r]+/, "", s)
    sub(/[ \t\r]+$/, "", s)
    return s
}

# The `license` of the [package] table of a registry manifest; "" when it
# states none, "?" when the file cannot be read.
function manifest_licence(path,    line, in_package, found, rc) {
    found = ""
    in_package = 0
    while ((rc = (getline line < path)) > 0) {
        sub(/\r$/, "", line)
        if (line ~ /^\[/) {
            in_package = (line == "[package]")
            continue
        }
        if (in_package && line ~ /^license[ \t]*=[ \t]*"/) {
            sub(/^license[ \t]*=[ \t]*"/, "", line)
            sub(/".*$/, "", line)
            found = line
            break
        }
    }
    close(path)
    if (rc < 0) {
        return "?"
    }
    return found
}

# 2: an accepted identifier, 1: one that awaits a decision, 0: neither.
function rank(id) {
    if (id in ACCEPTED) {
        return 2
    }
    if (id in PENDING) {
        return 1
    }
    return 0
}

# expr := term { OR term } ; term := factor { AND factor } ;
# factor := "(" expr ")" | id [ WITH exception ]
function parse_expr(    v, w) {
    v = parse_term()
    while (TOK[POS] == "OR") {
        POS++
        w = parse_term()
        if (w > v) {
            v = w
        }
    }
    return v
}

function parse_term(    v, w) {
    v = parse_factor()
    while (TOK[POS] == "AND") {
        POS++
        w = parse_factor()
        if (w < v) {
            v = w
        }
    }
    return v
}

function parse_factor(    v, id) {
    if (TOK[POS] == "(") {
        POS++
        v = parse_expr()
        if (TOK[POS] == ")") {
            POS++
        } else {
            BROKEN = 1
        }
        return v
    }
    if (POS > NTOK || TOK[POS] == ")" || TOK[POS] == "OR" || TOK[POS] == "AND") {
        BROKEN = 1
        return 0
    }
    id = TOK[POS++]
    if (TOK[POS] == "WITH") {
        id = id " WITH " TOK[POS + 1]
        POS += 2
    }
    return rank(id)
}

function evaluate(expr,    s, v) {
    s = expr
    gsub(/\(/, " ( ", s)
    gsub(/\)/, " ) ", s)
    gsub(/\//, " OR ", s)
    s = trim(s)
    delete TOK
    NTOK = split(s, TOK, /[ \t]+/)
    POS = 1
    BROKEN = 0
    v = parse_expr()
    if (BROKEN || POS <= NTOK) {
        return 0
    }
    return v
}

function finish_package(    i, path, lic, v, state) {
    if (name == "") {
        return
    }
    packages++
    if (source == "") {
        name = ""
        return
    }
    lic = "?"
    if (source ~ /^registry\+/) {
        for (i = 1; i <= NREG; i++) {
            path = REG[i] "/" name "-" version "/Cargo.toml"
            lic = manifest_licence(path)
            if (lic != "?") {
                break
            }
        }
    }
    if (lic == "?") {
        state = "unresolved"
        lic = (source ~ /^registry\+/) ? "not in the offline registry cache" : source
    } else if (lic == "") {
        state = "nolicence"
        lic = "no license key in its manifest"
    } else {
        v = evaluate(lic)
        state = (v == 2) ? "ok" : (v == 1) ? "pending" : "bad"
    }
    printf "%s\t%s %s\t%s\n", state, name, version, lic
    name = ""
}

BEGIN {
    n = split(accepted, a, ",")
    for (i = 1; i <= n; i++) {
        ACCEPTED[trim(a[i])] = 1
    }
    n = split(pending, a, ",")
    for (i = 1; i <= n; i++) {
        if (trim(a[i]) != "") {
            PENDING[trim(a[i])] = 1
        }
    }
    NREG = split(regs, REG, ";")
    for (i = 1; i <= NREG; i++) {
        sub(/\/+$/, "", REG[i])
    }
    name = ""
    packages = 0
}

{ sub(/\r$/, "") }

/^\[\[package\]\]/ {
    finish_package()
    name = version = source = ""
    in_package = 1
    next
}

/^\[/ {
    finish_package()
    in_package = 0
    next
}

in_package && /^name = "/ { split($0, q, "\""); name = q[2] }
in_package && /^version = "/ { split($0, q, "\""); version = q[2] }
in_package && /^source = "/ { split($0, q, "\""); source = q[2] }

END {
    finish_package()
    if (packages == 0) {
        exit 2
    }
}
