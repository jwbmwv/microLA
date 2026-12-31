#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

# Run clang-tidy on the translation units present in compile_commands.json.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$REPO_ROOT/build}"
if [[ "$BUILD_DIR" != /* ]]; then
    BUILD_DIR="$REPO_ROOT/$BUILD_DIR"
fi
CLANG_TIDY="${CLANG_TIDY:-clang-tidy}"
TIDY_INCLUDE_REGEX="${TIDY_INCLUDE_REGEX:-}"
TIDY_JOBS="${TIDY_JOBS:-}"

if [[ ! -f "$BUILD_DIR/compile_commands.json" ]]; then
    echo "Error: $BUILD_DIR/compile_commands.json not found."
    echo "Generate it with: cmake -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
    exit 1
fi

if ! command -v "$CLANG_TIDY" &>/dev/null; then
    echo "Error: $CLANG_TIDY not found. Install clang-tidy or set CLANG_TIDY=<path>." >&2
    exit 1
fi

FILES=()
while IFS= read -r file; do
    FILES+=("$file")
done < <(
    python3 - "$BUILD_DIR/compile_commands.json" "$REPO_ROOT" "$BUILD_DIR" "$TIDY_INCLUDE_REGEX" <<'PYTHON'
import json
from pathlib import Path
import re
import sys

database, root, build, pattern = sys.argv[1:]
sources = set()
for entry in json.loads(Path(database).read_text(encoding="utf-8")):
    path = (Path(entry["directory"]) / entry["file"]).resolve()
    if (Path(root) in path.parents and Path(build) not in path.parents
            and path.suffix in (".cpp", ".c") and re.search(pattern, str(path))):
        sources.add(str(path))
for source in sorted(sources):
    print(source)
PYTHON
)

if [[ ${#FILES[@]} -eq 0 ]]; then
    echo "No translation units from compile_commands.json matched the repository source tree."
    exit 1
fi

if [[ -z "$TIDY_JOBS" ]]; then
    if command -v nproc &>/dev/null; then
        TIDY_JOBS="$(nproc)"
    else
        TIDY_JOBS=1
    fi
fi

if ! [[ "$TIDY_JOBS" =~ ^[0-9]+$ ]] || [[ "$TIDY_JOBS" -eq 0 ]]; then
    echo "Error: TIDY_JOBS must be a positive integer." >&2
    exit 1
fi

if (( TIDY_JOBS > ${#FILES[@]} )); then
    TIDY_JOBS=${#FILES[@]}
fi

EXTRA_ARGS=("$@")
TOTAL_FILES=${#FILES[@]}
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

run_tidy_one()
{
    local index="$1"
    local file="$2"
    local log_file="$TMP_DIR/$index.log"
    local status_file="$TMP_DIR/$index.status"
    local status=0

    set +e
    {
        printf '[%d/%d] Processing file %s.\n' "$index" "$TOTAL_FILES" "$file"
        "$CLANG_TIDY" -p "$BUILD_DIR" "$file" "${EXTRA_ARGS[@]}"
    } >"$log_file" 2>&1
    status=$?
    printf '%d\n' "$status" >"$status_file"
}

echo "clang-tidy: checking ${TOTAL_FILES} files with $CLANG_TIDY (${TIDY_JOBS} job(s)) ..."

ACTIVE_PIDS=()
for index in "${!FILES[@]}"; do
    run_tidy_one "$((index + 1))" "${FILES[index]}" &
    ACTIVE_PIDS+=("$!")
    if (( ${#ACTIVE_PIDS[@]} >= TIDY_JOBS )); then
        # macOS still ships Bash 3.2, which does not support wait -n.
        wait "${ACTIVE_PIDS[0]}" || true
        ACTIVE_PIDS=("${ACTIVE_PIDS[@]:1}")
    fi
done

for pid in "${ACTIVE_PIDS[@]}"; do
    wait "$pid" || true
done

status=0
for ((index = 1; index <= TOTAL_FILES; ++index)); do
    cat "$TMP_DIR/$index.log"
    if [[ ! -f "$TMP_DIR/$index.status" ]] || [[ "$(<"$TMP_DIR/$index.status")" != "0" ]]; then
        status=1
    fi
done

if (( status != 0 )); then
    exit "$status"
fi

echo "Done."
