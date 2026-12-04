#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
#
# Decision-log ids at merge time (the coordinator's; decision on 2026-11-27).
#
#     bash tools/ci/dl-assign.sh [BASE]   # BASE defaults to origin/main
#     bash tools/ci/dl-assign.sh --check  # placeholders consistent (docs gate)
#     bash tools/ci/dl-assign.sh --final  # none left (docs gate, DOCS_FINAL=1)
#
# A worker writes a new decision-log row with the placeholder id `DL-new`
# (or `DL-new-<label>`, lower-case letters and digits, no hyphen, when the branch adds
# more than one row) in the row, in its index line and in every reference.
# This script gives each placeholder row, in file order, the next free id
# after the highest on BASE (or in the working tree, if higher), replaces
# the placeholder in the rows, the index lines and every file the branch
# changed against BASE, and moves the rows and index lines to their
# hundred's file and section. A placeholder right after a backtick is
# prose about the placeholder and stays. It fails when the placeholders are
# inconsistent or one is left. Run it again and it does nothing. The
# changes are left in the working tree for the merge commit.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
exec perl tools/ci/dl-assign.pl "$@"
