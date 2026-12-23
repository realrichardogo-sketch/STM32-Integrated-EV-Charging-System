#!/usr/bin/env python3
"""Runs ctest in a build directory and converts the result into Project 3 result records.
Usage: ctest2json.py <build_dir> <suite_label> <category> <out.json> [--sil-pattern REGEX]"""
import json
import os
import re
import subprocess
import sys

bdir, suite, cat, out = sys.argv[1:5]
sil_pat = sys.argv[6] if len(sys.argv) > 6 and sys.argv[5] == "--sil-pattern" else None
log = os.path.join(os.path.dirname(out), f"ctest_{suite}.log")
p = subprocess.run(["ctest", "--output-on-failure", "-V"], cwd=bdir, capture_output=True, text=True)
open(log, "w").write(p.stdout + p.stderr)
rows = []
for m in re.finditer(r"\d+/\d+ Test\s+#\d+: (\S+) \.+\**\s*(Passed|Failed|Not Run|\*\*\*Failed|\*\*\*Not Run|Skipped)[^\n]*", p.stdout):
    name, st = m.group(1), m.group(2).strip("*")
    status = {"Passed": "PASS", "Failed": "FAIL", "Not Run": "SKIPPED", "Skipped": "SKIPPED"}[st]
    checks = re.findall(rf"{re.escape(name)}: (\d+) checks, (\d+) failures", p.stdout)
    c = cat
    if sil_pat and re.search(sil_pat, name):
        c = "sil"
    obs = f"{checks[0][0]} checks, {checks[0][1]} failures" if checks else st
    reason = ""
    if status == "SKIPPED":
        reason = "needs vcan0 (root) - not available in this environment" if "vcan" in name else "skipped by ctest"
    rows.append({"id": f"{suite}:{name}", "name": f"{suite} {name}", "category": c,
                 "environment": "WSL2 host (native gcc)", "firmware": "host build of the same sources",
                 "preconditions": "-", "input": "-", "expected": "test passes", "observed": obs,
                 "status": status, "failure_reason": reason if status != "PASS" else "",
                 "evidence": os.path.relpath(log)})
json.dump({"target": suite, "results": rows}, open(out, "w"), indent=1)
print(f"{suite}: {sum(r['status'] == 'PASS' for r in rows)} pass, {sum(r['status'] == 'FAIL' for r in rows)} fail, "
      f"{sum(r['status'] == 'SKIPPED' for r in rows)} skipped")
sys.exit(1 if any(r["status"] == "FAIL" for r in rows) else 0)
