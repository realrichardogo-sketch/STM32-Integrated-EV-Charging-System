#!/bin/sh
# tools/run_all.sh - the complete SOFTWARE-ONLY workflow:
#   build -> host tests -> SIL scenarios -> firmware inspection -> report
# It never flashes, resets, writes target memory, starts PWM or runs hardware tests.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
P3_RUN=${P3_RUN:-$ROOT/results/run_$(date +%Y%m%d_%H%M%S)}
export P3_RUN
mkdir -p "$P3_RUN"
rc=0
sh tools/build.sh || rc=1
sh tools/test_host.sh || rc=1
sh tools/test_sil.sh || rc=1
sh tools/inspect_firmware.sh || rc=1
sh tools/report.sh || rc=1
ln -sfn "$(basename "$P3_RUN")" results/latest
echo "run_all: $([ $rc = 0 ] && echo PASS || echo FAIL) - report: $P3_RUN/REPORT.md"
exit $rc
