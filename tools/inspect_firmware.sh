#!/bin/sh
# tools/inspect_firmware.sh - post-build static inspection of build/fw/p3_fw.elf (no hardware).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$ROOT/results/manual}
mkdir -p "$RUN"
rc=0
python3 tools/inspect_fw.py build/fw build/p2_baseline "$RUN/inspect.json" || rc=1
python3 tools/inspect_f103b.py results/f103b "$RUN/inspect_f103b.json" || rc=1
exit $rc
