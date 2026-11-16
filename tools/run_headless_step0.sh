#!/usr/bin/env bash
# Fly the headless step-0 waypoint route against a nav1_simlink bridge.
# Usage: tools/run_headless_step0.sh [--sim-host <host[:port]>] [--port 9930] [--lead 0.3] [--out f.jsonl] [--max-min 10] [--leg-speed 1.0] [--route "..."]
# Sim endpoint precedence: --sim-host > SIM_HOST env (host or host:port) > default 192.168.68.98:9930 (simvm).
# --host is accepted as a deprecated alias for --sim-host; --port overrides the port part of the value.
# (Everything except the endpoint has defaults inside the runner itself; the script is pure pass-through.)
set -euo pipefail
cd "$(dirname "$0")/.."
BIN="build/install/pilot-runner/bin/pilot-runner"
if [ ! -x "$BIN" ]; then
    echo "[run_headless] building :pilot-runner:installDist ..."
    ./build.sh :pilot-runner:installDist
fi
if [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    echo "usage: $0 [--sim-host <host[:port]>] [--port 9930] [--lead 0.3] [--out runner.fpvlog.jsonl] [--max-min 10] [--leg-speed 1.0] [--route \"n,e[,up[,spd[,TYPE]]];...\"]"
    echo "       endpoint: --sim-host > SIM_HOST env > default 192.168.68.98:9930 (simvm); --host is a deprecated alias"
    exit 64
fi
exec "$BIN" "$@"
