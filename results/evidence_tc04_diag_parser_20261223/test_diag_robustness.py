"""Diagnostic response validation (pc/diagnostics/serial_client.py query / response_problems) and the
hardware workflow's handling of incomplete responses (pc/hw_f103b.py). Fixtures are the G474 lines of
results/tc04_retest_exception_diagnostics.log (truncated SYS line) and tc04_retest_recovery.log."""
import types
import unittest
from unittest import mock

from pc import hw_f103b
from pc.diagnostics.serial_client import (DIAG_LINE_MAX, DiagCommError, DiagResponse, as_int, query,
                                          response_problems)

P1 = "D P1 phase=7 step=42 stop=0 out_state=0 inhibit=1 cmd_seq=3 cmd_en=0 cmd_mv=0 cmd_ma=0 timeouts=2"
AD = ("D AD state=OFF faults=0x00000000 detail=0x00000000 ref=NONE refusals=0 armed=0 arm_mv=2000 "
      "target_mv=2000 ilim_ma=500 starts=1 stops=2 conv_cmd=3 conv_res=1 vmask=0x00000001")
CONV = ("D CONV conv=0 mode=0 run=0 vin_mv=11865 vout_mv=0 vout_meas_mv=0 iout_ma=0 duty_x1e4=0 flt=0x00000000 "
        "present=0x00000000 prim=0 stop=1 moe=0 bif=0 comp1=0 valid=1 age_ms=0 seq=9323832")
SYS_OK = ("D SYS t_ms=932385 isr_max=2538 isr_last=1670 isr_off=2000 isr_en=2538 isr_up=2028 isr_n=9323836 "
          "reset=0x04000000 wdg=1 halt=0 init_err=0x00000000 stack_free=86884 nvic_ok=1 uart_rxovf=0 uart_rxerr=0 "
          "uart_txdrop=3838 b1=0 events=60 out_en=0")
# Verbatim from the crashed re-test: 240 characters, the out_en value cut by the firmware line limit.
SYS_CUT = ("D SYS t_ms=1048876 isr_max=2538 isr_last=1670 isr_off=2000 isr_en=2538 isr_up=2028 isr_n=10488744 "
           "reset=0x04000000 wdg=1 halt=0 init_err=0x00000000 stack_free=86884 nvic_ok=1 uart_rxovf=0 uart_rxerr=0 "
           "uart_txdrop=3838 b1=0 events=84 out_en=")


def status(sys_line=SYS_OK, final="OK STATUS", drop=()):
    lines = [x for x in (P1, AD, CONV, sys_line) if x.split()[1] not in drop]
    return DiagResponse("STATUS", lines, final)


class FakeDiag:
    """Scripted G474 diagnostics: replies[cmd] is a list of responses, the last one repeats."""
    def __init__(self, replies, raise_on=()):
        self.replies, self.sent, self.raise_on = replies, [], set(raise_on)

    def command(self, cmd, timeout_ms=1000):
        self.sent.append(cmd)
        if cmd in self.raise_on:
            raise OSError("port gone")
        q = self.replies.get(cmd)
        if not q:
            return DiagResponse(cmd, [], f"OK {cmd.split()[0]}")
        return q.pop(0) if len(q) > 1 else q[0]


class TestResponseValidation(unittest.TestCase):
    F = hw_f103b.STATUS_FIELDS

    def test_fixture_is_the_hardware_line(self):
        self.assertEqual(len(SYS_CUT), DIAG_LINE_MAX)

    def test_valid_status(self):
        self.assertEqual(response_problems(status(), self.F), [])

    def test_empty_field_detected_as_truncated(self):
        p = response_problems(status(SYS_CUT), self.F)
        self.assertEqual(len(p), 1)
        self.assertIn("SYS.out_en empty", p[0])
        self.assertIn("truncated", p[0])

    def test_empty_value_never_parsed_as_zero(self):
        with self.assertRaises(ValueError):
            as_int("")

    def test_missing_field(self):
        p = response_problems(status(SYS_OK.replace(" out_en=0", "")), self.F)
        self.assertEqual(p, ["SYS.out_en missing"])

    def test_malformed_field(self):
        p = response_problems(status(SYS_OK.replace("out_en=0", "out_en=0x")), self.F)
        self.assertEqual(p, ["SYS.out_en malformed '0x'"])
        bad_ad = DiagResponse("STATUS", [P1, AD.replace("faults=0x00000000", "faults=zz"), CONV, SYS_OK], "OK STATUS")
        p = response_problems(bad_ad, self.F)
        self.assertEqual(p, ["AD.faults malformed 'zz'"])

    def test_truncated_response(self):
        # Timeout before the final line (lines lost) and a missing data line.
        self.assertEqual(response_problems(status(final="TIMEOUT"), self.F), ["final line 'TIMEOUT'"])
        self.assertEqual(response_problems(status(drop=("CONV",)), self.F), ["'D CONV' line missing"])
        self.assertEqual(response_problems(DiagResponse("STATUS", [], "ERR BUSY"), self.F), ["final line 'ERR BUSY'"])


class TestBoundedRetry(unittest.TestCase):
    def test_retry_then_valid(self):
        d = FakeDiag({"STATUS": [status(SYS_CUT), status(final="TIMEOUT"), status()]})
        r = query(d, "STATUS", hw_f103b.STATUS_FIELDS, 3)
        self.assertEqual(r.data("SYS")["out_en"], "0")
        self.assertEqual(d.sent, ["STATUS"] * 3)

    def test_retries_exhausted(self):
        d = FakeDiag({"STATUS": [status(SYS_CUT)]})
        with self.assertRaises(DiagCommError) as cm:
            query(d, "STATUS", hw_f103b.STATUS_FIELDS, 3)
        self.assertEqual(d.sent, ["STATUS"] * 3)
        self.assertIn("SYS.out_en empty", str(cm.exception))

    def test_events_count_check(self):
        lines = [f"D EV i={i} t=0 type=BOOT prev=0 next=0 arg=0" for i in range(3)]
        short = DiagResponse("EVENTS", lines[:2], "OK EVENTS n=3 total=3")
        full = DiagResponse("EVENTS", lines, "OK EVENTS n=3 total=3")
        self.assertEqual(hw_f103b._events_complete(short), ["EVENTS 2 lines, final n=3"])
        self.assertEqual(hw_f103b._events_complete(full), [])
        d = FakeDiag({"EVENTS": [short, full]})
        self.assertEqual(len(query(d, "EVENTS", {}, 3, check=hw_f103b._events_complete).lines), 3)

    def test_freeze_check(self):
        self.assertEqual(hw_f103b._freeze_complete(DiagResponse("FREEZE", [], "OK FREEZE valid=0")), [])
        cut = DiagResponse("FREEZE", ["D FREEZE crc_ok=1 trigger=3 t=272056 p1_phase="], "OK FREEZE valid=1")
        self.assertTrue(any("p1_phase empty" in p for p in hw_f103b._freeze_complete(cut)))
        self.assertTrue(hw_f103b._freeze_complete(DiagResponse("FREEZE", [], "TIMEOUT")))

    def test_monitor_valid_samples(self):
        m = hw_f103b._monitor(FakeDiag({"STATUS": [status()]}), 0.25)
        self.assertEqual(m["last"]["SYS"]["out_en"], "0")
        self.assertEqual(m["out_en_max"], 0)

    def test_monitor_truncated_raises_not_zero(self):
        with self.assertRaises(DiagCommError):
            hw_f103b._monitor(FakeDiag({"STATUS": [status(SYS_CUT)]}), 5.0)


class TestPoweredWorkflow(unittest.TestCase):
    def run_hw(self, diag, scen="tc04,tc05a"):
        answers = iter([hw_f103b.CONFIRM] + ["", "ARM 2000", ""] * 4)
        a = types.SimpleNamespace(scenarios=scen, dry_run=False, diag_port="/dev/fake", allow_power=True)
        with mock.patch("os.path.exists", return_value=True), \
             mock.patch("pc.diagnostics.serial_client.SerialDiag", return_value=diag), \
             mock.patch.object(hw_f103b, "_ask", side_effect=lambda p: next(answers)):
            return {r.id: r for r in hw_f103b.run(a, "fw")}

    def test_truncated_status_blocks_and_cleans_up(self):
        # The 2026-12-23 re-test: every STATUS has the cut SYS line -> previously ValueError.
        d = FakeDiag({"STATUS": [status(SYS_CUT)]})
        res = self.run_hw(d)
        r = res["HW3-TC04"]
        self.assertEqual(r.status, "BLOCKED")
        self.assertIn("diagnostic communication failure", r.failure_reason)
        self.assertIn("SYS.out_en empty", r.failure_reason)
        self.assertEqual(d.sent[-2:], ["STOP", "DISARM"])
        self.assertEqual(d.sent.count("STATUS"), hw_f103b.DIAG_ATTEMPTS)
        self.assertIn("cleanup STOP + DISARM answered OK", r.observed)
        self.assertEqual(res["HW3-TC05A"].status, "NOT RUN")
        self.assertIn("aborted after HW3-TC04", res["HW3-TC05A"].failure_reason)

    def test_cleanup_reaches_disarm_when_stop_fails(self):
        d = FakeDiag({"STATUS": [status(SYS_CUT)]}, raise_on=("STOP",))
        r = self.run_hw(d, "tc04")["HW3-TC04"]
        self.assertEqual(r.status, "BLOCKED")
        self.assertEqual(d.sent[-2:], ["STOP", "DISARM"])
        self.assertIn("SAFE STOP/DISARM NOT CONFIRMED", r.failure_reason)

    def test_unexpected_exception_recorded_with_cleanup(self):
        d = FakeDiag({})
        with mock.patch.object(hw_f103b, "_monitor", side_effect=KeyError("x")):
            r = self.run_hw(d, "tc04")["HW3-TC04"]
        self.assertEqual(r.status, "BLOCKED")
        self.assertIn("test aborted by KeyError", r.failure_reason)
        self.assertEqual(d.sent[-2:], ["STOP", "DISARM"])


if __name__ == "__main__":
    unittest.main()
