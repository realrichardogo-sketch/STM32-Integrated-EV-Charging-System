"""Three-board hardware workflow: G474 p3_fw (charger + Buck) <- CAN -> F103 B p3_vehicle_<tc>
(physical vehicle node), F103 A = passive transceiver of the G474 (MCU held in reset).
The PC sends nothing on CAN; it only uses the G474 USART2 diagnostics. NOT executed here.

Per test the OPERATOR: flashes the F103 B scenario image (tools/flash_f103b.sh), holds F103 B in
reset, (armed tests only) types ARM 2000 - forwarded verbatim, the script never arms - then
releases the F103 B reset. The script then only reads STATUS / EVENTS / FREEZE (plus STOP for TC03
and STOP + DISARM at the end) and evaluates the scenario's acceptance criteria.

Tests:  HW3-P1 G474 passive diagnostics           (no power stage)
        HW3-P2 unarmed session with F103 B tc01    (converter must stay off)
        HW3-TC01..TC06 armed 2.0 V scenarios        (--allow-power + confirmations)
"""
from __future__ import annotations

import sys
import time

from . import tc04_oracle
from .diagnostics.serial_client import as_int
from .scenarios import Checker, Result

CONFIRM = "I SUPERVISE THE POWER STAGE AT 2 V"
ENV = "G474 p3_fw + F103 A (passive, reset) + F103 B p3_vehicle image; PC on G474 USART2 only"

# scenario -> (image, name, expect_running, expected end phase, expected refusal or None, uart STOP)
SCEN = {
    "tc01": ("p3_vehicle_tc01", "TC01 normal 2 V session (SOC stop)", True, "5", None, False),
    "tc02": ("p3_vehicle_tc02", "TC02 vehicle-initiated stop", True, "5", None, False),
    "tc03": ("p3_vehicle_tc03", "TC03 charger-initiated stop (UART STOP)", True, "5", None, True),
    # TC04: phase 6 (TIMEOUT) lasts only t_handle (1 s), then EXIT 7; the end state and the
    # 3 -> 6 -> 7 timeout path are checked from EVENTS / FREEZE / STATUS by pc/tc04_oracle.py.
    "tc04": ("p3_vehicle_tc04", "TC04 BCL dropout", True, None, None, False),
    "tc05a": ("p3_vehicle_tc05a", "TC05a unsupported 5 V demand", False, None, "CLAMPED", False),
    "tc05b": ("p3_vehicle_tc05b", "TC05b unsupported 200 mA demand", False, None, "CURRENT", False),
    "tc05c": ("p3_vehicle_tc05c", "TC05c unsupported CC mode", False, None, "MODE_CC", False),
    "tc06": ("p3_vehicle_tc06", "TC06 demand change 2 V -> 5 V (default profile: refused)", True, None, "CLAMPED", False),
}


def _ask(prompt: str) -> str:
    print(prompt, flush=True)
    return sys.stdin.readline().strip()


def _monitor(diag, seconds: float, stop_after_s: float | None = None) -> dict:
    """Read-only STATUS polling (100 ms). Records maxima and the states seen."""
    m = {"running": False, "out_en_max": 0, "vout_max": -10**9, "iout_max": -10**9, "states": set(),
         "phases": set(), "refs": set(), "last": {}, "stop_sent": False, "steady": []}
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        st = diag.command("STATUS", 500)
        ad, cv, p1, sysd = st.data("AD"), st.data("CONV"), st.data("P1"), st.data("SYS")
        if not ad:
            continue
        m["states"].add(ad.get("state"))
        m["refs"].add(ad.get("ref"))
        m["phases"].add(p1.get("phase"))
        m["out_en_max"] = max(m["out_en_max"], as_int(sysd.get("out_en", "0")))
        m["vout_max"] = max(m["vout_max"], as_int(cv.get("vout_mv", "0")))
        m["iout_max"] = max(m["iout_max"], as_int(cv.get("iout_ma", "0")))
        if ad.get("state") == "RUNNING":
            m["running"] = True
            m["steady"].append((as_int(cv.get("vout_mv", "0")), as_int(cv.get("iout_ma", "0"))))
        m["last"] = {"AD": ad, "CONV": cv, "P1": p1, "SYS": sysd}
        if stop_after_s is not None and m["running"] and not m["stop_sent"] and time.monotonic() - t0 >= stop_after_s:
            diag.command("STOP")
            m["stop_sent"] = True
        time.sleep(0.1)
    return m


def run(a, fw: str) -> list[Result]:
    out = []
    names = [("HW3-P1", "G474 passive diagnostics (three-board bench)", "hw_comm"),
             ("HW3-P2", "Unarmed session with the F103 B tc01 vehicle (no output)", "hw_comm")] + \
            [(f"HW3-{k.upper()}", v[1], "hw_power") for k, v in SCEN.items()]
    sel = [x.strip() for x in (a.scenarios or "p1,p2").split(",") if x.strip()]

    def mk(tid, name, cat):
        return Result(tid, name, cat, ENV, fw, "docs/HARDWARE_HANDOVER.md three-board bench", "-", "see docs",
                      t_start=time.strftime("%Y-%m-%dT%H:%M:%S"))

    if a.dry_run:
        for tid, name, cat in names:
            r = mk(tid, name, cat)
            r.status, r.failure_reason = "NOT RUN", "dry run"
            out.append(r)
        return out
    import os
    if not (a.diag_port and os.path.exists(a.diag_port)):
        for tid, name, cat in names:
            r = mk(tid, name, cat)
            r.status, r.failure_reason = "BLOCKED", f"G474 diag port not available ({a.diag_port})"
            out.append(r)
        return out
    from .diagnostics.serial_client import SerialDiag
    diag = SerialDiag(a.diag_port)
    authorized = False
    if a.allow_power and any(s in SCEN for s in sel):
        authorized = _ask(f"POWER-STAGE TESTS at 2.0 V (S5-04A envelope). Type exactly: {CONFIRM}") == CONFIRM
    for tid, name, cat in names:
        key = tid.split("-", 1)[1].lower()
        r, c, t0 = mk(tid, name, cat), Checker(), time.monotonic()
        if key not in sel:
            r.status, r.failure_reason = "NOT RUN", "not selected (--scenarios)"
            out.append(r)
            continue
        try:
            if key == "p1":
                v = diag.command("VERSION")
                s = diag.command("STATUS").data("SYS")
                n = diag.command("NVIC").data("NVIC")
                c.check(v.ok and v.data("VERSION").get("fw") == "0.1.0", f"VERSION {v.data('VERSION')}")
                c.check(s.get("init_err") == "0x00000000", f"init_err {s.get('init_err')}")
                c.check(s.get("out_en") == "0" and s.get("wdg") == "1", f"out_en {s.get('out_en')} wdg {s.get('wdg')}")
                c.check(n.get("ok") == "1", f"NVIC {n}")
            elif key == "p2":
                diag.command("DISARM")
                _ask("Flash F103 B with p3_vehicle_tc01, HOLD its RESET, then press Enter")
                diag.command("RESTART")
                _ask("RELEASE the F103 B reset now, then press Enter")
                m = _monitor(diag, 8.0)
                c.check(m["out_en_max"] == 0, "output never enabled")
                c.check("NOT_ARMED" in m["refs"], f"refusal(s) {sorted(x for x in m['refs'] if x)}")
                c.check("RUNNING" not in m["states"], "adapter never RUNNING")
                c.note(f"P1 phases seen {sorted(x for x in m['phases'] if x)}")
            else:
                img, _, exp_run, exp_phase, exp_ref, uart_stop = SCEN[key]
                if not a.allow_power:
                    r.status, r.failure_reason = "NOT RUN", "power tests need --allow-power"
                    out.append(r)
                    continue
                if not authorized:
                    r.status, r.failure_reason = "BLOCKED", "session confirmation not given"
                    out.append(r)
                    continue
                diag.command("DISARM")
                _ask(f"Flash F103 B with {img} (tools/flash_f103b.sh --scenario {key}), HOLD its RESET, press Enter")
                diag.command("RESTART")
                line = _ask("OPERATOR: type ARM 2000 to arm the converter for this test (anything else skips)")
                if line != "ARM 2000":
                    r.status, r.failure_reason = "BLOCKED", "operator did not arm"
                    out.append(r)
                    continue
                c.check(diag.command(line).ok, "operator ARM 2000 accepted")
                _ask("RELEASE the F103 B reset now, then press Enter")
                m = _monitor(diag, 12.0, stop_after_s=3.0 if uart_stop else None)
                c.check(m["vout_max"] <= 2100, f"vout max {m['vout_max']} mV <= 2100")
                c.check(m["iout_max"] <= 300, f"iout max {m['iout_max']} mA <= 300")
                c.check(m["running"] == exp_run, f"RUNNING seen {m['running']} (expected {exp_run})")
                if exp_run and m["steady"]:
                    v, i = m["steady"][-1]
                    c.check(1950 <= v <= 2050 and 160 <= i <= 215, f"steady vout {v} mV, iout {i} mA")
                if exp_phase:
                    c.check(m["last"]["P1"].get("phase") == exp_phase, f"P1 phase {m['last']['P1'].get('phase')} (want {exp_phase})")
                if exp_ref:
                    c.check(exp_ref in m["refs"], f"refusal(s) {sorted(x for x in m['refs'] if x)} (want {exp_ref})")
                if key == "tc04":
                    ev = tc04_oracle.parse_events(diag.command("EVENTS", 3000).lines)
                    f = diag.command("FREEZE").data("FREEZE")
                    for ok, what in tc04_oracle.evaluate(ev, f, m["last"]):
                        c.check(ok, what)
                c.check(m["last"]["SYS"].get("out_en") == "0", "output off at the end")
                c.check(m["last"]["AD"].get("faults") in ("0x00000000", None) or key == "tc04",
                        f"adapter faults {m['last']['AD'].get('faults')}")
        finally:
            if key not in ("p1",):
                diag.command("STOP")
                diag.command("DISARM")
        r.observed, r.failure_reason = "; ".join(c.obs), "; ".join(c.fail)
        if r.status == "NOT RUN":
            r.status = "PASS" if not c.fail else "FAIL"
        r.duration_ms = round((time.monotonic() - t0) * 1000, 1)
        out.append(r)
    return out
