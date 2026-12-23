#!/bin/sh
# tools/test_sil.sh - system scenarios TC01..TC10 against the lockstep SIL (SIMULATED converter).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$ROOT/results/manual}
mkdir -p "$RUN"
python3 -m pc.run_tests --target sil --sil-bin build/host/p3_sil --out "$RUN"
