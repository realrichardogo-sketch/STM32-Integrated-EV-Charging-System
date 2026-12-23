#!/bin/sh
# tools/report.sh - Markdown + JSON report of one run directory (default: newest results/run_*).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$(ls -d results/run_* 2>/dev/null | tail -1)}
[ -n "$RUN" ] || { echo "no run directory"; exit 1; }
python3 -m pc.report "$RUN"
