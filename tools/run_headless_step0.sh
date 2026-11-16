#!/usr/bin/env bash
# Fly the headless step-0 waypoint route against a nav1_simlink bridge.
# Usage: tools/run_headless_step0.sh --host <ip> [--port 9930] [--lead 0.3] [--out f.jsonl] [--max-min 10] [--leg-speed 1.0] [--route "..."]
# (Everything except --host has defaults inside the runner itself.)
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="build/install/pilot-runner/bin/pilot-runner"
if [ ! -x "$BIN" ]; then
    echo "[run_headless] building :pilot-runner:installDist ..."
    ./build.sh :pilot-runner:installDist
fi
if [ "$#" -lt 2 ] || [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    echo "usage: $0 --host <bridge-ip> [--port 9930] [--lead 0.3] [--out runner.fpvlog.jsonl] [--max-min 10] [--leg-speed 1.0] [--route \"n,e[,up[,spd[,TYPE]]];...\"]"
    exit 64
fi
exec "$BIN" "$@"
