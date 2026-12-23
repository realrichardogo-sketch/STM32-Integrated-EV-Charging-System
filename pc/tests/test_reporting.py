"""Unit tests: response parsing, and that missing hardware can never be reported as PASS."""
from __future__ import annotations

import argparse
import json
import os
import tempfile
import unittest

from pc import report
from pc.diagnostics.serial_client import DiagResponse, as_int, parse_kv
from pc.hw_tests import hw_scenarios


class TestParsing(unittest.TestCase):
    def test_kv(self):
        r = DiagResponse("STATUS", ["D AD state=RUNNING faults=0x00000000 ilim_ma=500", "D CONV vout_mv=1995"],
                         "OK STATUS")
        self.assertTrue(r.ok)
        self.assertEqual(r.data("AD")["state"], "RUNNING")
        self.assertEqual(as_int(r.data("AD")["faults"]), 0)
        self.assertEqual(r.data("CONV"), {"vout_mv": "1995"})
        self.assertEqual(r.data("NONE"), {})
        self.assertEqual(parse_kv("a=1 b c=0x10"), {"a": "1", "c": "0x10"})
        self.assertFalse(DiagResponse("X", [], "ERR UNKNOWN").ok)


class TestHardwareNeverPassesWithoutHardware(unittest.TestCase):
    def _args(self, **kw):
        a = argparse.Namespace(serial=None, can="can_does_not_exist", allow_power=False, dry_run=False)
        for k, v in kw.items():
            setattr(a, k, v)
        return a

    def test_dry_run_is_not_run(self):
        with tempfile.TemporaryDirectory() as d:
            rows = hw_scenarios(self._args(dry_run=True, allow_power=True), d, "fw")
        self.assertTrue(all(r.status == "NOT RUN" for r in rows))
        self.assertEqual({r.category for r in rows}, {"hw_comm", "hw_power"})

    def test_missing_port_is_blocked(self):
        with tempfile.TemporaryDirectory() as d:
            rows = hw_scenarios(self._args(serial="/dev/does-not-exist", bridge_port="/dev/does-not-exist-2",
                                           bridge_baud=115200, bridge_protocol="slcan", bridge_setup=False,
                                           steps="1,2,3,4", allow_power=True), d, "fw")
        st = {r.id: r.status for r in rows}
        self.assertEqual({st[k] for k in ("HW-B01", "HW-P01", "HW-P02")}, {"BLOCKED"})
        self.assertEqual({st[k] for k in ("HW-W01", "HW-W02", "HW-W03", "HW-W04")}, {"BLOCKED"})
        self.assertNotIn("PASS", st.values())

    def test_unknown_bridge_protocol_is_blocked(self):
        with tempfile.TemporaryDirectory() as d:
            rows = hw_scenarios(self._args(bridge_port="/dev/null", bridge_baud=115200, bridge_protocol="f103a",
                                           bridge_setup=False, steps="1"), d, "fw")
        self.assertEqual(rows[0].status, "BLOCKED")
        self.assertIn("protocol", rows[0].failure_reason)

    def test_script_never_arms_by_itself(self):
        for f in ("hw_tests.py", "hw_f103b.py"):
            src = open(os.path.join(os.path.dirname(__file__), "..", f)).read()
            # the only ARM sent is the operator's typed line
            self.assertEqual(src.count('diag.command("ARM'), 0, f)
            self.assertIn("diag.command(line)", src, f)

    def test_three_board_dry_run_and_blocked(self):
        from pc.hw_f103b import run
        a = argparse.Namespace(dry_run=True, scenarios="p1,p2,tc01", allow_power=True, diag_port=None)
        rows = run(a, "fw")
        self.assertTrue(rows and all(r.status == "NOT RUN" for r in rows))
        a.dry_run = False
        rows = run(a, "fw")
        self.assertTrue(all(r.status == "BLOCKED" for r in rows))

    def test_report_adds_not_run_hardware_rows(self):
        with tempfile.TemporaryDirectory() as d:
            json.dump({"target": "sil", "results": [{"id": "TC01", "name": "x", "category": "sil", "status": "PASS",
                                                    "environment": "SIL"}]}, open(os.path.join(d, "sil.json"), "w"))
            report.main(d)
            rep = json.load(open(os.path.join(d, "report.json")))
        hw = [r for r in rep["results"] if r["category"].startswith("hw_")]
        self.assertTrue(hw and all(r["status"] == "NOT RUN" for r in hw))
        self.assertEqual(rep["summary"]["sil"], {"PASS": 1})


if __name__ == "__main__":
    unittest.main()
