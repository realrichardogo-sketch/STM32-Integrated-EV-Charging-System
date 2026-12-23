"""System-level test scenarios TC01..TC10 for the SIL target, and the hardware scenarios.

Every result is labelled with its category; a SIL result never claims hardware behaviour.
SIL: real Project 3 charger application + Project 1 protocol + Project 2 supervisor on the
SIMULATED converter (Stage 1 averaged plant), Python vehicle simulator, virtual time.
"""
from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass, field

from .diagnostics.serial_client import SilDiag, as_int
from .transport.sil import SilTransport
from .vehicle.protocol import Demand, VehicleParams
from .vehicle.simulator import VehicleSimulator
from .vehicle.state_machine import Vehicle, VehicleOptions

BENCH_PARAMS = VehicleParams()                 # 2.0 V bench vehicle (pc/vehicle/protocol.py)
BENCH_DEMAND = Demand(2000, 500, 0x01)


@dataclass
class Result:
    id: str
    name: str
    category: str                  # unit | host_integration | sil | static | hw_comm | hw_power
    environment: str
    firmware: str
    preconditions: str
    input: str
    expected: str
    observed: str = ""
    status: str = "NOT RUN"        # PASS | FAIL | SKIPPED | BLOCKED | NOT RUN
    t_start: str = ""
    duration_ms: float = 0.0
    sim_time_ms: int = 0
    log_excerpt: list = field(default_factory=list)
    failure_reason: str = ""
    evidence: str = ""

    def to_dict(self):
        return asdict(self)


class Checker:
    def __init__(self):
        self.fail: list[str] = []
        self.obs: list[str] = []

    def check(self, cond: bool, what: str) -> bool:
        (self.obs if cond else self.fail).append(what)
        return cond

    def note(self, s: str) -> None:
        self.obs.append(s)


class SilEnv:
    def __init__(self, sil_bin: str, logdir: str, test_id: str, demand=None, params=None, opts=None,
                 sil_args=None):
        os.makedirs(logdir, exist_ok=True)
        self.log_path = os.path.join(logdir, f"{test_id}.log")
        self._fh = open(self.log_path, "w")
        self.t = SilTransport(sil_bin, sil_args or [], log=self._log)
        self.t0 = self.t.now_ms()
        self.sim = VehicleSimulator(self.t, params or VehicleParams(), demand or Demand(2000, 500, 1), opts)
        self.v: Vehicle = self.sim.v
        self.diag = SilDiag(self.sim)
        self.lines: list[str] = []

    def _log(self, s: str) -> None:
        line = f"{self.t.now_ms() if hasattr(self, 't') else 0:>8} {s}"
        self.lines.append(line)
        self._fh.write(line + "\n")

    def cmd(self, c: str, timeout_ms: int = 200):
        r = self.diag.command(c, timeout_ms)
        self._log(f"DIAG {c} -> {r.final}")
        return r

    def status(self):
        r = self.cmd("STATUS", 300)
        return {k: r.data(k) for k in ("P1", "AD", "CONV", "CAN", "SYS")}

    def close(self):
        self.t.close()
        self._fh.close()


def _finish(res: Result, c: Checker, env: SilEnv | None, t0: float) -> Result:
    res.duration_ms = round((time.monotonic() - t0) * 1000.0, 1)
    res.observed = "; ".join(c.obs)
    res.failure_reason = "; ".join(c.fail)
    res.status = "PASS" if not c.fail else "FAIL"
    if env is not None:
        res.sim_time_ms = env.t.now_ms() - env.t0      # simulated (virtual) duration
        res.evidence = os.path.relpath(env.log_path)
        res.log_excerpt = [l for l in env.lines if "DIAG" in l or "CST" in l][-12:] or env.lines[-12:]
    return res


def _start_charging(env: SilEnv, c: Checker, arm_mv: int = 2000) -> bool:
    r = env.cmd(f"ARM {arm_mv}")
    c.check(r.ok, f"ARM {arm_mv}: {r.final}")
    ok = env.sim.run_until(lambda: env.v.state == Vehicle.CHARGING, 5000)
    c.check(ok, f"vehicle reached CHARGING at t={env.t.now_ms()}")
    ok2 = env.sim.run_until(lambda: env.t.state().get("ad_state") == "RUNNING", 1000)
    c.check(ok2, "converter adapter RUNNING")
    return ok and ok2


# ---- SIL scenarios -------------------------------------------------------------------------------
def sil_scenarios(sil_bin: str, logdir: str, fw: str) -> list[Result]:
    E = "SIL host: p3_sil (real p3_app + Project 1 + Project 2 supervisor, SIMULATED converter, virtual time)"
    out = []

    def mk(tid, name, pre, inp, exp):
        return Result(tid, name, "sil", E, fw, pre, inp, exp, t_start=time.strftime("%Y-%m-%dT%H:%M:%S"))

    # TC01 ------------------------------------------------------------------------------------
    res = mk("TC01", "Normal charging session", "fresh SIL; bench profile (2.0 V only)",
             "ARM 2000; vehicle BCL 2.0 V / 0.5 A CV; 1 s charging; vehicle stop",
             "handshake + parameters complete; converter RUN; CCS 2.0 V / 0.2 A measured; "
             "STATUS vout 1.95-2.05 V, iout 160-215 mA; normal end (P1 END, output off, no fault)")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC01")
    try:
        if _start_charging(env, c):
            env.sim.step(1000)
            ccs = env.v.rec.ccs[-1][1]
            c.check(abs(ccs["voltage_mv"] - 2000) <= 100, f"CCS voltage {ccs['voltage_mv']} mV")
            c.check(ccs["current_ma"] == 200, f"CCS current {ccs['current_ma']} mA (0.1 A steps, nearest)")
            st = env.status()
            vout, iout = as_int(st["CONV"]["vout_mv"]), as_int(st["CONV"]["iout_ma"])
            c.check(1950 <= vout <= 2050, f"STATUS vout {vout} mV")
            c.check(160 <= iout <= 215, f"STATUS iout {iout} mA")
            c.check(st["CONV"].get("moe") == "1", "MOE = 1 while charging")
            env.v.request_stop()
            c.check(env.sim.run_until(lambda: env.v.state == Vehicle.END, 5000), "vehicle END (CSD received)")
            env.sim.step(50)
            st = env.status()
            c.check(st["P1"].get("phase") == "5", f"P1 phase {st['P1'].get('phase')} (5 = END)")
            c.check(st["AD"].get("state") == "OFF", f"adapter {st['AD'].get('state')}")
            c.check(st["AD"].get("faults") == "0x00000000", "no adapter fault")
            c.check(st["CONV"].get("moe") == "0", "MOE = 0 after the session")
            c.check(env.t.state()["enables"] == "1", "exactly one converter start")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC02 ------------------------------------------------------------------------------------
    res = mk("TC02", "Vehicle-initiated stop", "charging at 2.0 V (SIL)", "vehicle BST (SOC reached)",
             "output off <= 50 ms after BST; CST reason 'vehicle stop'; BSD/CSD; P1 END; no fault")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC02")
    try:
        if _start_charging(env, c):
            env.sim.step(300)
            env.v.request_stop()
            t_bst = env.t.now_ms()
            off = env.sim.run_until(lambda: env.t.state()["moe"] == "0", 200)
            dt = env.t.now_ms() - t_bst
            c.check(off and dt <= 50, f"output off {dt} ms after BST request")
            c.check(env.sim.run_until(lambda: env.v.state == Vehicle.END, 5000), "vehicle END")
            cst = env.v.rec.cst[0][1] if env.v.rec.cst else {"reason": []}
            c.check(cst["reason"] == [0, 0, 0, 1], f"CST reason {cst['reason']} (index 3 = vehicle stop)")
            st = env.status()
            c.check(st["P1"].get("phase") == "5", "P1 END")
            c.check(st["AD"].get("faults") == "0x00000000", "no adapter fault")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC03 ------------------------------------------------------------------------------------
    res = mk("TC03", "Charger-initiated stop (diagnostic STOP)", "charging at 2.0 V (SIL)", "UART STOP",
             "MOE off immediately; CST reason 'manual stop'; vehicle BST/BSD; P1 END; no fault latched")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC03")
    try:
        if _start_charging(env, c):
            env.sim.step(300)
            r = env.cmd("STOP")
            c.check(r.ok, f"STOP: {r.final}")
            c.check(env.t.state()["moe"] == "0", "MOE = 0 when STOP was answered")
            c.check(env.sim.run_until(lambda: env.v.state == Vehicle.END, 6000), "vehicle END")
            cst = env.v.rec.cst[0][1] if env.v.rec.cst else {"reason": []}
            c.check(cst["reason"] == [0, 1, 0, 0], f"CST reason {cst['reason']} (index 1 = manual stop)")
            st = env.status()
            c.check(st["P1"].get("phase") == "5", f"P1 phase {st['P1'].get('phase')}")
            c.check(st["AD"].get("faults") == "0x00000000", "no adapter fault")
            c.check(st["P1"].get("stop_req") == "1", "adapter -> Project 1 stop request (REQUEST)")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC04 ------------------------------------------------------------------------------------
    res = mk("TC04", "BCL timeout", "charging at 2.0 V (SIL)", "vehicle stops BCL (all else continues)",
             "CEM with BCL timeout 0.9-1.2 s after the last BCL; output off; P1 TIMEOUT; freeze frame "
             "(trigger 3, CRC ok); COMM_TIMEOUT event")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC04")
    try:
        if _start_charging(env, c):
            env.sim.step(300)
            env.v.opts.drop_bcl = True
            t_last = max(f.t_ms for s, f in env.sim.frames if s == "V" and f.can_id == 0x181056F4)
            got = env.sim.run_until(lambda: bool(env.v.rec.cem), 2000)
            c.check(got, "CEM received")
            if got:
                t_cem, cem = env.v.rec.cem[0]
                c.check(900 <= t_cem - t_last <= 1200, f"CEM {t_cem - t_last} ms after the last BCL")
                c.check(cem["BCL"] == 1, f"CEM BCL field {cem['BCL']} (raw {cem['raw']})")
            c.check(env.t.state()["moe"] == "0", "output off")
            st = env.status()
            c.check(st["P1"].get("phase") == "6", f"P1 phase {st['P1'].get('phase')} (6 = TIMEOUT)")
            fr = env.cmd("FREEZE")
            d = fr.data("FREEZE")
            c.check(d.get("trigger") == "3" and d.get("crc_ok") == "1", f"freeze trigger {d.get('trigger')} crc_ok {d.get('crc_ok')}")
            ev = env.cmd("EVENTS", 400)
            c.check(any("type=COMM_TIMEOUT" in l for l in ev.lines), "COMM_TIMEOUT in EVENTS")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC05 ------------------------------------------------------------------------------------
    res = mk("TC05", "Out-of-range demand", "fresh SIL per case; ARM 2000",
             "BCL 5.0 V; 2.1 V; 1.9 V; 2.0 V/0.2 A; 2.0 V CC mode; ARM 5000",
             "no converter start in any case; session stopped (CST); refusal reason as listed; ARM 5000 refused")
    t0 = time.monotonic(); c = Checker(); env = None
    cases = [(Demand(5000, 500, 1), "CLAMPED"), (Demand(2100, 500, 1), "CLAMPED"), (Demand(1900, 500, 1), None),
             (Demand(2000, 200, 1), "CURRENT"), (Demand(2000, 500, 2), "MODE_CC")]
    for i, (dem, ref) in enumerate(cases):
        env = SilEnv(sil_bin, logdir, f"TC05_{i}", demand=dem)
        try:
            env.cmd("ARM 2000")
            env.sim.step(3000)
            s = env.t.state()
            tag = f"{dem.voltage_mv} mV/{dem.current_ma} mA mode {dem.mode}"
            c.check(s["enables"] == "0", f"{tag}: no converter start")
            c.check(bool(env.v.rec.cst), f"{tag}: CST received")
            if ref:
                c.check(s["ref"] == ref, f"{tag}: refusal {s['ref']}")
            else:
                c.check(s["ref"] == "NONE", f"{tag}: rejected by Project 1 (below min voltage) before the adapter")
        finally:
            env.close()
    env = SilEnv(sil_bin, logdir, "TC05_arm")
    try:
        r = env.cmd("ARM 5000")
        c.check(not r.ok and "PARAM" in r.final, f"ARM 5000: {r.final}")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC06 ------------------------------------------------------------------------------------
    res = mk("TC06", "Demand change (SIMULATED converter only)",
             "SIL with the host-only 5 V profile (--enable-5v); default profile for the second part",
             "2.0 V -> 5.0 V -> 2.5 V; default profile: 2.0 V -> 5.0 V",
             "5 V profile: tracks 5.0 V without restart (CCS 5.0 V), 2.5 V refused -> stop; "
             "default profile: 5.0 V refused -> stop (physical transitions stay disabled)")
    t0 = time.monotonic(); c = Checker()
    p5 = VehicleParams(max_charge_voltage_mv=6000, max_charge_current_ma=800)
    env = SilEnv(sil_bin, logdir, "TC06_5v", demand=Demand(2000, 700, 1), params=p5, sil_args=["--enable-5v"])
    try:
        if _start_charging(env, c, 5000):
            env.sim.step(300)
            env.v.demand.voltage_mv = 5000
            env.sim.step(800)
            ccs = env.v.rec.ccs[-1][1]
            c.check(ccs["voltage_mv"] == 5000, f"CCS {ccs['voltage_mv']} mV after the change")
            s = env.t.state()
            c.check(s["enables"] == "1" and s["ad_state"] == "RUNNING", f"no restart (enables {s['enables']})")
            env.v.demand.voltage_mv = 2500
            env.sim.step(300)
            s = env.t.state()
            c.check(s["moe"] == "0" and s["ref"] == "VOLTAGE", f"2.5 V: output {s['moe']}, refusal {s['ref']}")
    finally:
        env.close()
    env = SilEnv(sil_bin, logdir, "TC06_default", demand=Demand(2000, 500, 1))
    try:
        if _start_charging(env, c):
            env.v.demand.voltage_mv = 5000
            env.sim.step(300)
            s = env.t.state()
            c.check(s["moe"] == "0" and s["ref"] == "CLAMPED", f"default 5 V: output {s['moe']}, refusal {s['ref']}")
            c.check(bool(env.v.rec.cst), "session stopped (CST)")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC07 ------------------------------------------------------------------------------------
    res = mk("TC07", "Hardware overcurrent propagation, CLEAR, no automatic restart", "charging (SIL)",
             "COMP1 forced high (simulated break), then released; CLEAR; new BCL",
             "output off; CST fault stop; freeze frame trigger 2; CLEAR -> OFF; converter not restarted")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC07")
    try:
        if _start_charging(env, c):
            env.t.inject("COMP1", 1)
            env.sim.step(10)
            s = env.t.state()
            c.check(s["moe"] == "0", "output off")
            c.check(as_int(s["fault"]) & (1 << 3) != 0, f"converter fault 0x{as_int(s['fault']):X} (HW_OC)")
            env.sim.step(300)
            cst = env.v.rec.cst[0][1] if env.v.rec.cst else {"reason": []}
            c.check(cst["reason"][2:3] == [1], f"CST reason {cst['reason']} (index 2 = fault stop)")
            fr = env.cmd("FREEZE").data("FREEZE")
            c.check(fr.get("trigger") in ("1", "2"), f"freeze trigger {fr.get('trigger')}")
            env.t.inject("COMP1", 0)
            r = env.cmd("CLEAR")
            c.check(r.ok, f"CLEAR: {r.final}")
            env.sim.step(20)
            s = env.t.state()
            c.check(s["ad_state"] == "OFF" and s["fault"] == "0x0", f"after CLEAR: {s['ad_state']} fault {s['fault']}")
            env.sim.step(1000)
            c.check(env.t.state()["enables"] == "1", "no automatic restart")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC08 ------------------------------------------------------------------------------------
    res = mk("TC08", "Valid session without ARM", "fresh SIL", "complete session, no ARM",
             "converter never started; refusal NOT_ARMED; CST")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC08")
    try:
        env.sim.step(3000)
        s = env.t.state()
        c.check(s["enables"] == "0", "no converter start")
        c.check(s["ref"] == "NOT_ARMED", f"refusal {s['ref']}")
        c.check(bool(env.v.rec.cst), "CST received")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC09 ------------------------------------------------------------------------------------
    res = mk("TC09", "CAN bus-off while charging", "charging (SIL)", "fake HAL bus-off",
             "output off within 5 ms; adapter fault BUS_OFF (0x40)")
    t0 = time.monotonic(); c = Checker(); env = SilEnv(sil_bin, logdir, "TC09")
    try:
        if _start_charging(env, c):
            env.t.inject("BUSOFF", 1)
            env.sim.step(5)
            s = env.t.state()
            c.check(s["moe"] == "0", "output off")
            c.check(as_int(s["ad_faults"]) & 0x40 != 0, f"adapter faults {s['ad_faults']}")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))

    # TC10 ------------------------------------------------------------------------------------
    res = mk("TC10", "Control-ISR stall and invalid measurement while charging", "charging (SIL)",
             "simulated ISR stop; separately measurement status error",
             "output off; adapter fault ISR_STALL / MEAS_STALE; session stopped")
    t0 = time.monotonic(); c = Checker()
    env = SilEnv(sil_bin, logdir, "TC10_stall")
    try:
        if _start_charging(env, c):
            env.t.inject("STALL", 1)
            env.sim.step(30)
            s = env.t.state()
            c.check(s["moe"] == "0", "stall: output off")
            c.check(as_int(s["ad_faults"]) & 0x18 != 0, f"stall: adapter faults {s['ad_faults']}")
    finally:
        env.close()
    env = SilEnv(sil_bin, logdir, "TC10_meas")
    try:
        if _start_charging(env, c):
            env.t.inject("MEASBAD", 1)
            env.sim.step(10)
            s = env.t.state()
            c.check(s["moe"] == "0", "invalid measurement: output off")
            env.sim.step(300)
            c.check(bool(env.v.rec.cst), "session stopped (CST)")
    finally:
        env.close()
    out.append(_finish(res, c, env, t0))
    return out
