#!/usr/bin/env bash
# Purity gate for the :pilot module: no Android types may be imported there, and its
# build files may not apply an Android plugin. Fails (exit 1) listing offenders.
set -uo pipefail
cd "$(dirname "$0")/.."
fail=0
while IFS= read -r -d '' f; do
    if grep -nE 'import (android|androidx)\.' "$f"; then
        fail=1
    fi
done < <(find pilot/src -type f \( -name '*.kt' -o -name '*.kts' \) -print0)
while IFS= read -r -d '' g; do
    if grep -n 'com.android' "$g"; then
        fail=1
    fi
done < <(find pilot -maxdepth 2 -name 'build.gradle' -o -maxdepth 2 -name 'build.gradle.kts' -print0)
if [ "$fail" -ne 0 ]; then
    echo "PILOT_PURE_FAIL: android/androidx references found in :pilot (see offenders above)"
    exit 1
fi
echo "PILOT_PURE_OK"
