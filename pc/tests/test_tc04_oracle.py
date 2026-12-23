"""HW3-TC04 acceptance (pc/tc04_oracle.py). The fixture is the hardware TC04 diagnostic capture of
2026-12-23 (Demo_and_Results/06_Communication_Timeout/TC04_Diagnostic_Log.txt), reduced to the lines
the oracle reads; each negative case mutates exactly one aspect of it."""
import os
import unittest

from pc import tc04_oracle as O
from pc.diagnostics.serial_client import parse_kv

EVENTS = """\
D EV i=0 t=0 type=BOOT prev=0 next=0 arg=67108864
D EV i=8 t=15000 type=P1_PHASE prev=1 next=6 arg=0
D EV i=9 t=15000 type=COMM_TIMEOUT prev=0 next=0 arg=4039176445
D EV i=10 t=15000 type=FREEZE prev=0 next=0 arg=3
D EV i=12 t=16000 type=P1_PHASE prev=6 next=7 arg=0
D EV i=18 t=263477 type=RESTART prev=0 next=0 arg=0
D EV i=20 t=263477 type=P1_PHASE prev=7 next=1 arg=0
D EV i=23 t=266178 type=ARM prev=0 next=0 arg=2000
D EV i=27 t=268294 type=P1_PHASE prev=1 next=2 arg=0
D EV i=31 t=269057 type=OUT_CMD prev=1 next=20 arg=500
D EV i=32 t=269057 type=AD_STATE prev=0 next=1 arg=0
D EV i=34 t=269057 type=P1_PHASE prev=2 next=3 arg=0
D EV i=38 t=269057 type=AD_STATE prev=1 next=2 arg=0
D EV i=39 t=269057 type=CONV_STATE prev=0 next=1 arg=0
D EV i=41 t=269107 type=AD_STATE prev=2 next=3 arg=0
D EV i=42 t=269107 type=CONV_STATE prev=1 next=2 arg=0
D EV i=43 t=272056 type=OUT_CMD prev=0 next=0 arg=0
D EV i=44 t=272056 type=AD_STATE prev=3 next=4 arg=0
D EV i=45 t=272056 type=DISARM prev=0 next=2 arg=2000
D EV i=46 t=272056 type=P1_STEP prev=10 next=40 arg=0
D EV i=47 t=272056 type=P1_PHASE prev=3 next=6 arg=0
D EV i=48 t=272056 type=COMM_TIMEOUT prev=0 next=0 arg=4039438588
D EV i=49 t=272056 type=FREEZE prev=0 next=0 arg=3
D EV i=50 t=272056 type=AD_STATE prev=4 next=0 arg=0
D EV i=51 t=272056 type=CONV_STATE prev=2 next=0 arg=1
D EV i=52 t=273056 type=P1_STEP prev=40 next=42 arg=0
D EV i=53 t=273056 type=P1_PHASE prev=6 next=7 arg=0
D EV i=54 t=281184 type=OPER_STOP prev=0 next=2 arg=0
""".splitlines()
FREEZE = ("crc_ok=1 crc=0x4DF641DD trigger=3 count=1 t=272056 fw=0x00000100 reset=0x04000000 p1_phase=6 "
          "p1_step=40 p1_stop=0 ad_state=STOPPING ad_faults=0x00000000 ad_detail=0x00000000")
STATUS = """\
D P1 phase=7 step=42 stop=0 out_state=0 inhibit=1 cmd_en=0 timeouts=2
D AD state=OFF faults=0x00000000 detail=0x00000000 ref=NONE armed=0 arm_mv=2000
D CONV conv=0 vin_mv=11851 vout_mv=0 iout_ma=0 flt=0x00000000 present=0x00000000 moe=0 bif=0 comp1=0 valid=1
D SYS t_ms=321404 init_err=0x00000000 out_en=0
""".splitlines()
LOG = os.path.join(os.path.dirname(__file__), "..", "..", "Demo_and_Results", "06_Communication_Timeout",
                   "TC04_Diagnostic_Log.txt")


def ev(drop=(), patch=None, add=()):
    """Fixture events; drop: event indices removed; patch: {i: {field: value}}; add: extra dicts."""
    e = [x for x in O.parse_events(EVENTS) if x["i"] not in drop]
    for x in e:
        x.update((patch or {}).get(x["i"], {}))
    return sorted(e + list(add), key=lambda x: (x["t"], x["i"]))


def fz(**kw):
    d = parse_kv(FREEZE)
    d.update(kw)
    return d


def st(**kw):
    d = O.parse_status(STATUS)
    for k, v in kw.items():
        tag, key = k.split("_", 1)
        d[tag][key] = v
    return d


class TestTc04Oracle(unittest.TestCase):
    def failures(self, events=None, freeze=None, final=None):
        r = O.evaluate(ev() if events is None else events, fz() if freeze is None else freeze,
                       st() if final is None else final)
        return [w for ok, w in r if not ok]

    def assertRejected(self, needle, **kw):
        f = self.failures(**kw)
        self.assertTrue(f, "accepted, expected FAIL")
        self.assertTrue(any(needle in w for w in f), f"failures {f} lack '{needle}'")

    def test_hardware_capture_passes(self):
        self.assertEqual(self.failures(), [])

    def test_old_oracle_failed_on_the_same_capture(self):
        # The defect: the end state was compared with phase 6, which only lasts t_handle (1 s).
        self.assertNotEqual(st()["P1"]["phase"], "6")

    def test_final_phase_7_alone_is_not_enough(self):
        # Phase 7 with no timeout transition (e.g. a normal session ending in EXIT) must fail.
        self.assertRejected("3 -> 6", events=ev(drop=(46, 47, 48, 49, 52, 53)))

    def test_final_phase_must_be_exit(self):
        self.assertRejected("final P1 phase", final=st(P1_phase="6"))
        self.assertRejected("final P1 phase", final=st(P1_phase="5"))

    def test_exit_must_follow_handling_time(self):
        self.assertRejected("TIMEOUT held", events=ev(patch={52: {"t": 272100}, 53: {"t": 272100}}))
        self.assertRejected("TIMEOUT held", events=ev(patch={52: {"t": 273200}, 53: {"t": 273200}}))
        self.assertRejected("6 -> 7", events=ev(drop=(52, 53)))
        self.assertEqual(self.failures(events=ev(patch={53: {"t": 273056 + O.T_HANDLE_TOL_MS}})), [])

    def test_timeout_must_occur_while_running(self):
        self.assertRejected("adapter RUNNING", events=ev(drop=(41,)))

    def test_cem_must_report_bcl(self):
        self.assertRejected("CEM", events=ev(patch={48: {"arg": 0xF0C1F0FC}}))   # BCS timeout
        self.assertRejected("COMM_TIMEOUT", events=ev(drop=(48,)))

    def test_shutdown_at_the_timeout(self):
        self.assertRejected("output command disabled", events=ev(drop=(43,)))
        self.assertRejected("DISARM", events=ev(drop=(45,)))
        self.assertRejected("adapter OFF", events=ev(patch={50: {"t": 272056 + O.SHUTDOWN_MS + 1}}))
        self.assertRejected("converter OFF", events=ev(drop=(51,)))

    def test_no_restart_after_timeout(self):
        again = {"i": 60, "t": 274000, "type": "AD_STATE", "prev": 0, "next": 3, "arg": 0}
        self.assertRejected("no re-start", events=ev(add=(again,)))

    def test_converter_fault_rejected(self):
        f = {"i": 60, "t": 270000, "type": "CONV_FAULT", "prev": 0, "next": 3, "arg": 8}
        self.assertRejected("no converter fault", events=ev(add=(f,)))

    def test_stale_startup_freeze_rejected(self):
        # The boot-time BRM timeout freeze (t=15000) must not satisfy the TC04 freeze check.
        self.assertRejected("freeze captured at the timeout", freeze=fz(t="15000", count="2"))
        self.assertRejected("freeze trigger", freeze=fz(crc_ok="0"))
        self.assertRejected("freeze trigger", freeze={})

    def test_adapter_fault_rejected(self):
        # A P3_FLT_COMM_LOSS (1.5 s backup) or any other adapter fault means TO-14 did not act first.
        self.assertRejected("final adapter faults", final=st(AD_faults="0x00000020"))
        self.assertRejected("freeze adapter faults", freeze=fz(ad_faults="0x00000020"))

    def test_final_output_off(self):
        self.assertRejected("final out_en", final=st(SYS_out_en="1"))
        self.assertRejected("final out_en", final=st(CONV_moe="1"))
        self.assertRejected("final adapter OFF", final=st(AD_armed="1"))
        self.assertRejected("final vout", final=st(CONV_vout_mv="1995"))
        self.assertRejected("final vout", final=st(CONV_iout_ma="193"))
        self.assertRejected("converter flt", final=st(CONV_flt="0x00000008"))

    def test_session_start_required(self):
        self.assertRejected("session start", events=ev(drop=(18,)))

    @unittest.skipUnless(os.path.exists(LOG), "hardware capture not present")
    def test_saved_hardware_log(self):
        with open(LOG, encoding="ascii", errors="replace") as fh:
            r = O.evaluate_log(fh.read())
        self.assertEqual([w for ok, w in r if not ok], [])
        self.assertGreaterEqual(len(r), 20)


if __name__ == "__main__":
    unittest.main()


class _FakeDiag:
    """Replays the captured TC04 responses; records the commands (no serial port)."""
    def __init__(self, events, freeze):
        self.sent, self.events, self.freeze = [], events, freeze

    def command(self, cmd, timeout_ms=1000):
        from pc.diagnostics.serial_client import DiagResponse
        self.sent.append(cmd)
        r = DiagResponse(cmd, final=f"OK {cmd.split()[0]}")
        if cmd == "EVENTS":                  # final line format of p3_diag.c
            r.lines = list(self.events)
            r.final = f"OK EVENTS n={len(self.events)} total={len(self.events)}"
        elif cmd == "FREEZE":
            r.lines = ["D FREEZE " + self.freeze]
            r.final = "OK FREEZE valid=1"
        return r


class TestHwF103bTc04Wiring(unittest.TestCase):
    def run_tc04(self, events=EVENTS, freeze=FREEZE, final=None):
        import types
        from unittest import mock
        from pc import hw_f103b
        fake = _FakeDiag(events, freeze)
        m = {"running": True, "out_en_max": 1, "vout_max": 2015, "iout_max": 199, "states": {"RUNNING", "OFF"},
             "phases": {"3", "6", "7"}, "refs": {"NONE"}, "stop_sent": False, "steady": [(1995, 193)],
             "last": final or st()}
        answers = iter([hw_f103b.CONFIRM, "", "ARM 2000", ""])
        a = types.SimpleNamespace(scenarios="tc04", dry_run=False, diag_port="/dev/fake", allow_power=True)
        with mock.patch("os.path.exists", return_value=True), \
             mock.patch("pc.diagnostics.serial_client.SerialDiag", return_value=fake), \
             mock.patch.object(hw_f103b, "_ask", side_effect=lambda p: next(answers)), \
             mock.patch.object(hw_f103b, "_monitor", return_value=m):
            res = {r.id: r for r in hw_f103b.run(a, "fw")}
        return res["HW3-TC04"], fake

    def test_capture_passes_through_hw_workflow(self):
        r, fake = self.run_tc04()
        self.assertEqual(r.status, "PASS", r.failure_reason)
        self.assertIn("EVENTS", fake.sent)
        self.assertIn("final P1 phase 7 (7 = EXIT after TIMEOUT)", r.observed)

    def test_no_timeout_path_fails_through_hw_workflow(self):
        ev_lines = [l for l in EVENTS if "next=6" not in l]
        r, _ = self.run_tc04(events=ev_lines)
        self.assertEqual(r.status, "FAIL")
        self.assertIn("3 -> 6", r.failure_reason)

    def test_stale_freeze_fails_through_hw_workflow(self):
        r, _ = self.run_tc04(freeze=FREEZE.replace("t=272056", "t=15000"))
        self.assertEqual(r.status, "FAIL")
