#!/bin/bash
# Build the APK with a memory ceiling so a runaway build cannot freeze the lab server (same idea as sable-messenger/tools/gradle-safe).
set -euo pipefail
cd "$(dirname "$0")"
exec 9>/tmp/dji-relay-gradle.lock; flock 9
exec systemd-run --user --scope --quiet --collect -p MemoryHigh=5G -p MemoryMax=6G -p CPUWeight=50 nice -n 10 gradle --no-daemon "$@"
