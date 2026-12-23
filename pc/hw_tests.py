"""Hardware test workflow (owner-operated bench). NOT executed in the implementation session.

    PC --(bridge port)--> F103 A bridge --CAN--> G474 p3_fw;   PC --(diag port)--> G474 USART2 VCP

Steps (--steps, default 1,2,3; step 4 only with --allow-power):
  1 HW-B01  passive bridge verification: listen only (nothing is transmitted on CAN), frames from
            the charger (SA 0x56) must decode with the selected codec, no malformed records
  2 HW-P01  G474 passive diagnostics: identity, init, NVIC, watchdog, output off
  3 HW-P02  unarmed GB/T session through the bridge: the charger refuses the first BCL (NOT_ARMED)
  4 HW-W01..W04  2.0 V integrated tests on the power stage. Requires --allow-power, the typed
            session confirmation, and for EACH test the operator typing "ARM 2000" (forwarded
            verbatim). The script never arms the converter by itself; every test ends with STOP.
--dry-run lists the steps without opening any port. Vehicle link: --vehicle-link f103 (default)
or socketcan.
"""
from __future__ import annotations

import os
import sys
import time

from .diagnostics.serial_client import as_int
from .scenarios import Checker, Result
from .vehicle.protocol import Demand, VehicleParams, parse_id
from .vehicle.simulator import VehicleSimulator
from .vehicle.state_machine import Vehicle

CONFIRM = "I SUPERVISE THE POWER STAGE AT 2 V"
ARM_LINE = "ARM 2000"
MAX_RUN_MS = 10000
ENV = "NUCLEO-G474RE p3_fw, F103 A bridge (or SocketCAN), G474 USART2 VCP; Buck Rev B for step 4"

PLAN = [
    (1, "HW-B01", "Passive bridge communication verification", "hw_comm",
     "G474 running p3_fw; F103 A bridge on the bus; bridge port open; nothing transmitted",
     "listen 3 s (after RESTART on the diag port if given)",
     ">= 1 frame from SA 0x56 decoded (CHM 1826F456 expected), 0 malformed, 0 overflow"),
    (2, "HW-P01", "G474 passive diagnostics over USART2", "hw_comm", "p3_fw flashed and verified",
     "VERSION, STATUS x2, NVIC",
     "fw=0.1.0; init_err=0; nvic_ok=1 (0/4/5/6); wdg=1; out_en=0; isr_n increasing"),
    (3, "HW-P02", "Unarmed GB/T session through the bridge (no output)", "hw_comm", "steps 1-2 passed; DISARM sent",
     "RESTART; vehicle simulator session without ARM",
     "CRM/CML/CRO exchanged; BCL refused NOT_ARMED; CST; out_en stays 0; bridge 0 malformed"),
    (4, "HW-W01", "TC01 2.0 V integrated system test", "hw_power", "S5-04A envelope; operator ARM",
     "operator types ARM 2000; session; ~2 s output; vehicle stop",
     "STATUS vout 1.95-2.05 V, iout 160-215 mA; CCS 2.0 V / 0.2 A; normal end; out_en 0"),
    (4, "HW-W02", "TC03 diagnostic STOP at 2.0 V", "hw_power", "as HW-W01", "operator ARM; UART STOP while charging",
     "out_en 0 immediately; CST manual stop; no fault"),
    (4, "HW-W03", "TC04 BCL timeout at 2.0 V", "hw_power", "as HW-W01", "operator ARM; vehicle stops BCL",
     "CEM BCL ~1 s; output off; freeze frame trigger 3"),
    (4, "HW-W04", "TC02 vehicle stop at 2.0 V", "hw_power", "as HW-W01", "operator ARM; vehicle BST",
     "output off; CST vehicle stop; END"),
]


def _res(p, fw):
    _, tid, name, cat, pre, inp, exp = p
    return Result(tid, name, cat, ENV, fw, pre, inp, exp, t_start=time.strftime("%Y-%m-%dT%H:%M:%S"))


def _steps(a) -> set[int]:
    s = {int(x) for x in str(getattr(a, "steps", "1,2,3")).split(",") if x.strip()}
    return s


def _done(r: Result, c: Checker, t0: float) -> Result:
    r.observed, r.failure_reason = "; ".join(c.obs), r.failure_reason or "; ".join(c.fail)
    if r.status == "NOT RUN":
        r.status = "PASS" if not c.fail else "FAIL"
    r.duration_ms = round((time.monotonic() - t0) * 1000, 1)
    return r


def open_vehicle_link(a, logdir: str):
    if getattr(a, "vehicle_link", "f103") == "socketcan":
        if not os.path.isdir(f"/sys/class/net/{a.can}"):
            raise RuntimeError(f"CAN interface {a.can} not present")
        from .transport.socketcan import SocketCanTransport
        return SocketCanTransport(a.can)
    from .transport.bridge_codec import make_codec
    from .transport.f103_bridge import F103BridgeTransport
    codec = make_codec(a.bridge_protocol, **({"setup": True} if a.bridge_setup and a.bridge_protocol == "slcan" else {}))
    return F103BridgeTransport(a.bridge_port, a.bridge_baud, codec,
                               log_path=os.path.join(logdir, f"bridge_can_{time.strftime('%H%M%S')}.log"))


def hw_scenarios(a, logdir: str, fw: str) -> list[Result]:
    os.makedirs(logdir, exist_ok=True)
    steps = _steps(a)
    power = bool(a.allow_power) and 4 in steps
    out: list[Result] = []
    if a.dry_run:
        for p in PLAN:
            r = _res(p, fw)
            r.status = "NOT RUN"
            r.failure_reason = ("dry run: would run" if p[0] in steps and (p[0] < 4 or power)
                                else "dry run: step not selected" + ("" if p[0] < 4 else " (--steps 4 --allow-power)"))
            out.append(r)
        return out

    diag_port = getattr(a, "diag_port", None) or getattr(a, "serial", None)
    diag = None
    diag_err = ""
    if diag_port and os.path.exists(diag_port):
        try:
            from .diagnostics.serial_client import SerialDiag
            diag = SerialDiag(diag_port)
        except Exception as e:      # noqa: BLE001 - reported as BLOCKED
            diag_err = f"diag port {diag_port}: {e}"
    else:
        diag_err = f"diag port not available ({diag_port})"
    link, link_err = None, ""
    if steps & {1, 3, 4}:
        try:
            link = open_vehicle_link(a, logdir)
        except Exception as e:      # noqa: BLE001
            link_err = f"vehicle link: {e}"

    def blocked(p, why):
        r = _res(p, fw)
        r.status, r.failure_reason = "BLOCKED", why
        return r

    # 1 HW-B01 --------------------------------------------------------------------------------
    p = PLAN[0]
    if 1 in steps:
        if link is None:
            out.append(blocked(p, link_err))
        else:
            r, c, t0 = _res(p, fw), Checker(), time.monotonic()
            if diag is not None:
                diag.command("DISARM")
                diag.command("RESTART")
            frames = []
            end = link.now_ms() + 3000
            while link.now_ms() < end:
                frames += link.poll()
                link.advance(5)
            chg = [f for f in frames if parse_id(f.can_id)[3] == 0x56]
            st = getattr(link, "stats", {})
            c.check(len(chg) >= 1, f"{len(chg)} charger frames decoded ({len(frames)} total)")
            c.note("ids: " + ", ".join(sorted({f'{f.can_id:08X}' for f in chg}))[:200])
            c.check(st.get("malformed", 0) == 0, f"malformed records {st.get('malformed', 0)}")
            c.check(st.get("rx_overflow", 0) == 0, f"rx overflow {st.get('rx_overflow', 0)}")
            if not chg:
                r.failure_reason = ("no decodable charger frame: check wiring/G474 state, or the bridge protocol "
                                    "differs from the selected codec (run python3 -m pc.bridge_sniff)")
            out.append(_done(r, c, t0))
    # 2 HW-P01 --------------------------------------------------------------------------------
    p = PLAN[1]
    if 2 in steps:
        if diag is None:
            out.append(blocked(p, diag_err))
        else:
            r, c, t0 = _res(p, fw), Checker(), time.monotonic()
            v = diag.command("VERSION")
            c.check(v.ok and v.data("VERSION").get("fw") == "0.1.0", f"VERSION {v.final} {v.data('VERSION')}")
            s1 = diag.command("STATUS").data("SYS")
            time.sleep(0.2)
            s2 = diag.command("STATUS").data("SYS")
            c.check(s1.get("init_err") == "0x00000000", f"init_err {s1.get('init_err')}")
            c.check(s1.get("nvic_ok") == "1", f"nvic_ok {s1.get('nvic_ok')}")
            c.check(s1.get("wdg") == "1", f"wdg {s1.get('wdg')}")
            c.check(s1.get("out_en") == "0", f"out_en {s1.get('out_en')}")
            c.check(as_int(s2.get("isr_n", "0")) > as_int(s1.get("isr_n", "0")), "control ISR running")
            c.note(f"isr_max {s2.get('isr_max')} stack_free {s2.get('stack_free')} reset {s2.get('reset')}")
            n = diag.command("NVIC").data("NVIC")
            c.check(n == {"adc1_2": "0", "systick": "4", "fdcan1_it0": "5", "usart2": "6", "ok": "1"}, f"NVIC {n}")
            out.append(_done(r, c, t0))
    # 3 HW-P02 --------------------------------------------------------------------------------
    p = PLAN[2]
    if 3 in steps:
        if link is None or diag is None:
            out.append(blocked(p, link_err or diag_err))
        else:
            r, c, t0 = _res(p, fw), Checker(), time.monotonic()
            diag.command("DISARM")
            sim = VehicleSimulator(link, VehicleParams(), Demand(2000, 500, 1))
            diag.idle = lambda: sim.step(1)
            diag.command("RESTART")
            sim.run_until(lambda: bool(sim.v.rec.cst) or sim.v.state == Vehicle.ERROR, 15000)
            st = diag.command("STATUS")
            diag.idle = None
            c.check(bool(sim.v.rec.cml), "CML received")
            c.check(bool(sim.v.rec.cst), "CST received (session stopped)")
            c.check(st.data("AD").get("ref") == "NOT_ARMED", f"refusal {st.data('AD').get('ref')}")
            c.check(st.data("SYS").get("out_en") == "0", "output never enabled")
            if hasattr(link, "stats"):
                c.check(link.stats["malformed"] == 0, f"bridge malformed {link.stats['malformed']}")
            out.append(_done(r, c, t0))
    # 4 power -----------------------------------------------------------------------------------
    authorized = False
    if power and link is not None and diag is not None:
        print("POWER-STAGE TESTS at 2.0 V. Preconditions: docs/HARDWARE_HANDOVER.md section 5.\n"
              f"Type exactly: {CONFIRM}")
        authorized = sys.stdin.readline().strip() == CONFIRM
    for p in PLAN[3:]:
        if not power:
            r = _res(p, fw)
            r.status, r.failure_reason = "NOT RUN", "step 4 not requested (--steps ...,4 --allow-power)"
            out.append(r)
        elif link is None or diag is None:
            out.append(blocked(p, link_err or diag_err))
        elif not authorized:
            out.append(blocked(p, "session confirmation not given"))
        else:
            out.append(_power_case(p, fw, diag, link))
    return out


def _power_case(p, fw, diag, link) -> Result:
    r, c, t0 = _res(p, fw), Checker(), time.monotonic()
    tid = p[1]
    sim = VehicleSimulator(link, VehicleParams(), Demand(2000, 500, 1))
    diag.idle = lambda: sim.step(1)
    try:
        diag.command("DISARM")
        diag.command("RESTART")
        print(f"{tid}: to start, the OPERATOR types {ARM_LINE!r} (anything else skips this test):")
        line = sys.stdin.readline().strip()
        if line != ARM_LINE:
            r.status, r.failure_reason = "BLOCKED", "operator did not arm"
            return r
        c.check(diag.command(line).ok, "operator ARM 2000 accepted")
        c.check(sim.run_until(lambda: sim.v.state == Vehicle.CHARGING, 15000), "CHARGING")
        t_on = time.monotonic()
        sim.run_until(lambda: diag.command("STATUS").data("AD").get("state") == "RUNNING", 2000)
        sim.step(2000)
        st = diag.command("STATUS").data("CONV")
        c.note(f"vout {st.get('vout_mv')} mV, iout {st.get('iout_ma')} mA, duty {st.get('duty_x1e4')}")
        if tid == "HW-W01":
            c.check(1950 <= as_int(st.get("vout_mv", "0")) <= 2050, "vout window")
            c.check(160 <= as_int(st.get("iout_ma", "0")) <= 215, "iout window")
            ccs = sim.v.rec.ccs[-1][1] if sim.v.rec.ccs else {}
            c.check(ccs.get("voltage_mv") == 2000 and ccs.get("current_ma") == 200, f"CCS {ccs}")
            sim.v.request_stop()
        elif tid == "HW-W02":
            c.check(diag.command("STOP").ok, "STOP")
        elif tid == "HW-W03":
            sim.v.opts.drop_bcl = True
        else:
            sim.v.request_stop()
        sim.run_until(lambda: sim.v.state in (Vehicle.END, Vehicle.ERROR), 6000)
        c.check((time.monotonic() - t_on) * 1000 < MAX_RUN_MS + 3000, "output run time bounded")
        c.check(diag.command("STATUS").data("SYS").get("out_en") == "0", "output off at the end")
    finally:
        diag.command("STOP")                    # always end with STOP
        diag.command("DISARM")
        diag.idle = None
    return _done(r, c, t0)
