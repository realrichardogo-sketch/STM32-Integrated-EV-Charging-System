#!/bin/sh
# tools/test_host.sh - host tests (no hardware): Project 3 unit + C SIL (plain and ASan/UBSan),
# Project 1 regression (unchanged suite on the Project 3 copy), Project 2 host tests, Stage 1
# tests, Python unit tests, Project 1 shared-core mirror check. Results: $P3_RUN/*.json
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$ROOT/results/manual}
mkdir -p "$RUN"
rc=0
python3 tools/ctest2json.py build/host p3 unit "$RUN/host_p3.json" --sil-pattern session || rc=1
python3 tools/ctest2json.py build/host_asan p3_asan unit "$RUN/host_p3_asan.json" --sil-pattern session || rc=1
python3 tools/ctest2json.py build/p1_regression p1 host_integration "$RUN/host_p1.json" --sil-pattern "sil" || rc=1
python3 tools/ctest2json.py build/p2_host p2 unit "$RUN/host_p2.json" || rc=1
python3 tools/ctest2json.py build/p2_stage1 p2_stage1 unit "$RUN/host_p2s1.json" --sil-pattern "closed_loop|sim" || rc=1
python3 -m pc.run_tests --target pyunit --out "$RUN" > "$RUN/pyunit_summary.txt" 2>&1 || rc=1
tail -1 "$RUN/pyunit_summary.txt"
# Project 1 regression harness must test exactly the integrated shared-core files (symlinks)
bad=0
for l in $(awk '{print $1}' docs/reference/p1/SYMLINKS.txt | sed 's#regression/gbt27930-sim-lean/##'); do
    t=$(readlink -f "tests/p1_regression/$l")
    [ "$t" = "$ROOT/firmware/p1/Project1_SharedCore/$l" ] || { echo "MIRROR MISMATCH $l"; bad=1; }
done
st=PASS; [ $bad = 0 ] || { st=FAIL; rc=1; }
python3 - "$RUN/host_mirror.json" "$st" <<'EOF'
import json, sys
json.dump({"target": "mirror", "results": [{"id": "H-MIRROR", "name": "Project 1 regression tests the integrated shared-core files (41 symlinks)",
  "category": "static", "environment": "host", "firmware": "-", "preconditions": "-", "input": "-",
  "expected": "every harness file resolves to firmware/p1/Project1_SharedCore", "observed": sys.argv[2],
  "status": sys.argv[2], "failure_reason": "", "evidence": "docs/reference/p1/SYMLINKS.txt"}]}, open(sys.argv[1], "w"), indent=1)
EOF
echo "mirror check: $st"
exit $rc
