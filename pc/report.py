"""Merges the JSON results of one run directory into report.json and REPORT.md.

Categories are kept apart: unit | host_integration | sil | static | hw_comm | hw_power.
A run without hardware results lists the hardware tests as NOT RUN - never PASS.
Usage: python3 -m pc.report <run_dir>
"""
from __future__ import annotations

import glob
import json
import os
import sys
import time

CATS = [("static", "Static firmware inspection / build"), ("unit", "Unit tests"),
        ("host_integration", "Host integration tests"), ("sil", "Software-in-the-loop (SIMULATED converter)"),
        ("hw_comm", "Hardware communication tests"), ("hw_power", "Physical converter tests")]

HW_PLANNED = [   # three-board bench (docs/HARDWARE_HANDOVER.md)
    ("HW3-P1", "G474 passive diagnostics (three-board bench)", "hw_comm"),
    ("HW3-P2", "Unarmed session with the F103 B tc01 vehicle (no output)", "hw_comm"),
] + [(f"HW3-{t}", f"{t} with the F103 B vehicle at 2.0 V", "hw_power")
     for t in ("TC01", "TC02", "TC03", "TC04", "TC05A", "TC05B", "TC05C", "TC06")]


def main(run: str) -> int:
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    rows, sources = [], []
    for f in sorted(glob.glob(os.path.join(run, "*.json"))):
        if os.path.basename(f) == "report.json":
            continue
        d = json.load(open(f))
        sources.append(os.path.basename(f))
        if "checks" in d:                                  # inspect.json
            for c in d["checks"]:
                rows.append({"id": c["id"], "name": c["name"], "category": "static",
                             "environment": "arm-none-eabi binutils on build/fw/p3_fw.elf", "firmware": "p3_fw.elf",
                             "preconditions": "-", "input": "-", "expected": "check holds", "observed": c["detail"],
                             "status": c["status"], "failure_reason": "" if c["status"] == "PASS" else c["detail"],
                             "evidence": os.path.relpath(f, root)})
        else:
            rows.extend(d.get("results", []))
    have = {r["id"] for r in rows}
    for tid, name, cat in HW_PLANNED:
        if tid not in have:
            rows.append({"id": tid, "name": name, "category": cat, "environment": "NUCLEO-G474RE + Buck Rev B (owner)",
                         "firmware": "p3_fw", "preconditions": "owner-operated bench", "input": "-",
                         "expected": "see docs/HARDWARE_HANDOVER.md", "observed": "-", "status": "NOT RUN",
                         "failure_reason": "no hardware run in this session (not authorized / not executed)",
                         "evidence": "-"})
    fw = {}
    p = os.path.join(root, "results", "latest_firmware.json")
    if os.path.isfile(p):
        fw = json.load(open(p))
    summ = {}
    for r in rows:
        summ.setdefault(r["category"], {}).setdefault(r["status"], 0)
        summ[r["category"]][r["status"]] += 1
    rep = {"generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "run": os.path.relpath(run, root), "firmware": fw,
           "sources": sources, "summary": summ, "results": rows}
    json.dump(rep, open(os.path.join(run, "report.json"), "w"), indent=1)

    L = ["# Project 3 test report", "",
         f"Generated {rep['generated']} - run `{rep['run']}`", "",
         "**Evidence classes are separate. A SIL result is not a hardware result; a successful build is not "
         "hardware validation. Hardware rows marked NOT RUN were not executed.**", "",
         "## Firmware", ""]
    if fw:
        L += [f"- identity: `{fw.get('id')}`", f"- ELF SHA-256 `{fw.get('elf_sha256')}`",
              f"- HEX SHA-256 `{fw.get('hex_sha256')}`", f"- BIN SHA-256 `{fw.get('bin_sha256')}` ({fw.get('bin_bytes')} B)",
              f"- toolchain: {fw.get('toolchain')}", ""]
    L += ["## Summary", "", "| Category | PASS | FAIL | SKIPPED | BLOCKED | NOT RUN |", "|---|---|---|---|---|---|"]
    for c, title in CATS:
        s = summ.get(c, {})
        L.append(f"| {title} | {s.get('PASS', 0)} | {s.get('FAIL', 0)} | {s.get('SKIPPED', 0)} | "
                 f"{s.get('BLOCKED', 0)} | {s.get('NOT RUN', 0)} |")
    for c, title in CATS:
        sel = [r for r in rows if r["category"] == c]
        if not sel:
            continue
        L += ["", f"## {title}", "", "| ID | Name | Status | Observed / reason | Evidence |", "|---|---|---|---|---|"]
        for r in sel:
            o = (r.get("failure_reason") or r.get("observed") or "").replace("|", "/").replace("\n", " ")[:220]
            L.append(f"| {r['id']} | {r['name'][:80]} | **{r['status']}** | {o} | {r.get('evidence', '')} |")
    det = [r for r in rows if r["category"] in ("sil", "hw_comm", "hw_power")]
    if det:
        L += ["", "## System test details", ""]
        for r in det:
            L += [f"### {r['id']} - {r['name']}", "",
                  f"- category: {r['category']}; environment: {r['environment']}",
                  f"- firmware: {r.get('firmware', '')}", f"- preconditions: {r.get('preconditions', '')}",
                  f"- input: {r.get('input', '')}", f"- expected: {r.get('expected', '')}",
                  f"- observed: {r.get('observed', '')}", f"- status: **{r['status']}**"
                  + (f" - {r['failure_reason']}" if r.get("failure_reason") else ""),
                  f"- timing: wall {r.get('duration_ms', '-')} ms, simulated {r.get('sim_time_ms', '-')} ms",
                  f"- evidence: {r.get('evidence', '')}"]
            if r.get("log_excerpt"):
                L += ["", "```"] + [str(x) for x in r["log_excerpt"][-8:]] + ["```"]
            L.append("")
    open(os.path.join(run, "REPORT.md"), "w").write("\n".join(L) + "\n")
    fails = sum(s.get("FAIL", 0) for s in summ.values())
    print(f"report: {os.path.relpath(os.path.join(run, 'REPORT.md'), root)} - " +
          ", ".join(f"{c}: {summ[c]}" for c in summ))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
