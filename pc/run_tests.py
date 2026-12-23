"""Project 3 PC test runner.

  python3 -m pc.run_tests --target sil --sil-bin build/host/p3_sil --out results/<run>
  python3 -m pc.run_tests --target pyunit --out results/<run>
  python3 -m pc.run_tests --target hw ...          (see pc/hw_tests.py; never run by run_all.sh)
Writes <out>/<target>.json (list of results) and per-test logs under <out>/logs/.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
import unittest


def firmware_id(root: str) -> str:
    p = os.path.join(root, "results", "latest_firmware.json")
    if os.path.isfile(p):
        with open(p) as fh:
            d = json.load(fh)
        return f"{d.get('id', '?')} sha256(elf)={d.get('elf_sha256', '?')[:16]}"
    return "p3_fw (not built)"


def run_pyunit(out: str) -> list[dict]:
    from .scenarios import Result
    suite = unittest.defaultTestLoader.discover(os.path.join(os.path.dirname(__file__), "tests"),
                                                top_level_dir=os.path.dirname(os.path.dirname(__file__)))
    res = []

    class R(unittest.TextTestResult):
        def addSuccess(self, test):
            super().addSuccess(test)
            res.append((test.id(), "PASS", ""))

        def addFailure(self, test, err):
            super().addFailure(test, err)
            res.append((test.id(), "FAIL", self._exc_info_to_string(err, test)[-400:]))

        def addError(self, test, err):
            super().addError(test, err)
            res.append((test.id(), "FAIL", self._exc_info_to_string(err, test)[-400:]))

    with open(os.path.join(out, "pyunit.log"), "w") as fh:
        unittest.TextTestRunner(stream=fh, verbosity=2, resultclass=R).run(suite)
    rows = []
    for tid, st, why in res:
        r = Result(tid.split(".")[-1], tid, "unit", "host Python 3, no hardware", "n/a (PC software)",
                   "-", "-", "unittest assertions", "assertions " + ("hold" if st == "PASS" else "failed"), st,
                   failure_reason=why, evidence=os.path.relpath(os.path.join(out, "pyunit.log")))
        rows.append(r.to_dict())
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", choices=["sil", "pyunit", "hw"], required=True)
    ap.add_argument("--sil-bin", default="build/host/p3_sil")
    ap.add_argument("--out", required=True)
    ap.add_argument("--can", default="can0")
    ap.add_argument("--serial", default=None, help="alias of --diag-port")
    ap.add_argument("--diag-port", default=None, help="G474 USART2 VCP, e.g. /dev/ttyACM0")
    ap.add_argument("--vehicle-link", choices=["f103b", "f103", "socketcan"], default="f103b",
                    help="f103b: physical F103 B vehicle (three-board bench, default); f103: PC via F103 A serial "
                         "bridge (preserved, not developed further); socketcan")
    ap.add_argument("--scenarios", default="p1,p2", help="three-board tests: p1,p2,tc01,tc02,tc03,tc04,tc05a,tc05b,tc05c,tc06")
    ap.add_argument("--bridge-port", default=None, help="F103 A bridge serial device")
    ap.add_argument("--bridge-baud", type=int, default=115200)
    ap.add_argument("--bridge-protocol", default="slcan", help="bridge codec (pc/transport/bridge_codec.py)")
    ap.add_argument("--bridge-setup", action="store_true", help="send the SLCAN open sequence C/S5/O")
    ap.add_argument("--steps", default="1,2,3")
    ap.add_argument("--allow-power", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    os.makedirs(a.out, exist_ok=True)
    t0 = time.monotonic()
    if a.target == "pyunit":
        rows = run_pyunit(a.out)
    elif a.target == "sil":
        from .scenarios import sil_scenarios
        rows = [r.to_dict() for r in sil_scenarios(a.sil_bin, os.path.join(a.out, "logs"), firmware_id(root))]
    elif a.vehicle_link == "f103b":
        from .hw_f103b import run as run_f103b
        rows = [r.to_dict() for r in run_f103b(a, firmware_id(root))]
    else:
        from .hw_tests import hw_scenarios
        rows = [r.to_dict() for r in hw_scenarios(a, os.path.join(a.out, "logs"), firmware_id(root))]
    with open(os.path.join(a.out, f"{a.target}.json"), "w") as fh:
        json.dump({"target": a.target, "wall_s": round(time.monotonic() - t0, 2), "results": rows}, fh, indent=1)
    bad = [r for r in rows if r["status"] == "FAIL"]
    for r in rows:
        print(f"{r['id']:<36} {r['status']:<8} {r['name'][:60]}")
        if r["status"] == "FAIL":
            print("    -> " + r["failure_reason"][:300])
    print(f"{a.target}: {len(rows)} results, {len(bad)} FAIL")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
