"""HW3-TC04 (BCL dropout) acceptance on the three-board bench, evaluated from the G474 diagnostics.

Project 1 behaviour (SharedCore gbt_charger_sm.c / gbt_node.c, unchanged): in CHARGING (phase 3) the
expiry of TO-14 (no valid BCL for 1 s) enters step C-TO (phase 6, TIMEOUT, sending CEM); after
t_handle_ms = 1000 ms (p3_app.c) the node leaves for EXIT (phase 7) and stays there. The hardware
monitor reads STATUS seconds after the dropout, so the END state is phase 7; the timeout itself is
proven from the event log (3 -> 6 -> 7 with the 1000 ms handling time), the COMM_TIMEOUT CEM payload
and the freeze frame captured at the transition. Pure functions: usable live and on saved logs.
"""
from __future__ import annotations

from .diagnostics.serial_client import as_int, parse_kv
from .vehicle.protocol import dec_cem

T_HANDLE_MS = 1000      # Project 1 C-TO handling time (p3_app.c cfg.t_handle_ms)
T_HANDLE_TOL_MS = 50    # main-loop granularity allowance (pass period ~1 ms)
SHUTDOWN_MS = 20        # output disable / DISARM / converter OFF after the TIMEOUT transition
VOUT_OFF_MV = 100       # final output: measurement noise allowance
IOUT_OFF_MA = 20


def parse_events(lines) -> list[dict]:
    """'D EV i=.. t=.. type=.. prev=.. next=.. arg=..' lines -> dicts (other lines ignored)."""
    out = []
    for ln in lines:
        p = ln.split()
        if len(p) >= 3 and p[0] == "D" and p[1] == "EV":
            kv = parse_kv(" ".join(p[2:]))
            out.append({"i": as_int(kv.get("i", "0")), "t": as_int(kv.get("t", "0")),
                        "type": kv.get("type", ""), "prev": as_int(kv.get("prev", "0")),
                        "next": as_int(kv.get("next", "0")), "arg": as_int(kv.get("arg", "0"))})
    return out


def parse_status(lines) -> dict:
    """'D <TAG> k=v ...' lines -> {TAG: {k: v}} (first line per tag)."""
    out = {}
    for ln in lines:
        p = ln.split()
        if len(p) >= 2 and p[0] == "D" and p[1] not in out:
            out[p[1]] = parse_kv(" ".join(p[2:]))
    return out


def evaluate(events: list[dict], freeze: dict, final: dict) -> list[tuple[bool, str]]:
    """Checks of the TC04 timeout path. events: parse_events() of EVENTS; freeze: 'D FREEZE' k=v;
    final: parse_status() of the last STATUS (P1, AD, CONV, SYS). Returns (ok, description)."""
    r: list[tuple[bool, str]] = []

    def chk(cond, what):
        r.append((bool(cond), what))
        return bool(cond)

    # Session = events after the last RESTART (the test RESTARTs P1 before the F103 B release).
    rs = [k for k, e in enumerate(events) if e["type"] == "RESTART" and e["next"] == 0]
    if not chk(rs, "session start (accepted RESTART) in EVENTS"):
        return r
    ses = events[rs[-1] + 1:]

    def find(pred, after=-1):
        return next((e for e in ses if e["t"] >= after and pred(e)), None)

    chk(find(lambda e: e["type"] == "ARM"), "ARM in the session")
    run = find(lambda e: e["type"] == "AD_STATE" and e["next"] == 3)
    if not chk(run, "adapter RUNNING in the session"):
        return r
    to = [e for e in ses if e["type"] == "P1_PHASE" and e["prev"] == 3 and e["next"] == 6]
    if not chk(len(to) == 1 and to[0]["t"] >= run["t"], f"P1 phase 3 -> 6 (TIMEOUT) once after RUNNING ({len(to)} seen)"):
        return r
    t_to = to[0]["t"]
    ct = find(lambda e: e["type"] == "COMM_TIMEOUT" and e["t"] == t_to)
    if chk(ct, f"COMM_TIMEOUT at the transition (t={t_to})"):
        cem = dec_cem(ct["arg"].to_bytes(4, "little"))
        chk(cem["BCL"] == 1 and all(v == 0 for k, v in cem.items() if k not in ("BCL", "raw")),
            f"CEM: BCL timeout only (raw {cem['raw']})")

    def at_to(pred, what):
        e = find(lambda x: pred(x) and x["t"] <= t_to + SHUTDOWN_MS, after=t_to)
        chk(e, f"{what} within {SHUTDOWN_MS} ms of the timeout")

    at_to(lambda e: e["type"] == "OUT_CMD" and e["prev"] == 0 and e["next"] == 0, "output command disabled")
    at_to(lambda e: e["type"] == "DISARM", "DISARM")
    at_to(lambda e: e["type"] == "AD_STATE" and e["next"] == 0, "adapter OFF")
    at_to(lambda e: e["type"] == "CONV_STATE" and e["next"] == 0, "converter OFF")

    ex = find(lambda e: e["type"] == "P1_PHASE" and e["prev"] == 6 and e["next"] == 7, after=t_to)
    if chk(ex, "P1 phase 6 -> 7 (EXIT) after the timeout"):
        dt = ex["t"] - t_to
        chk(T_HANDLE_MS <= dt <= T_HANDLE_MS + T_HANDLE_TOL_MS,
            f"TIMEOUT held {dt} ms (t_handle {T_HANDLE_MS} ms)")
    late = [e for e in ses if e["t"] >= t_to and (
        (e["type"] == "P1_PHASE" and e["next"] not in (6, 7)) or
        (e["type"] == "AD_STATE" and e["next"] in (1, 2, 3)) or
        (e["type"] == "CONV_STATE" and e["next"] not in (0,)) or
        e["type"] in ("CONV_FAULT", "ARM"))]
    chk(not late, f"no re-start / fault after the timeout ({[(e['t'], e['type'], e['next']) for e in late]})")
    chk(not any(e["type"] == "CONV_FAULT" for e in ses), "no converter fault in the session")

    chk(freeze.get("crc_ok") == "1" and freeze.get("trigger") == "3",
        f"freeze trigger {freeze.get('trigger')} crc_ok {freeze.get('crc_ok')}")
    chk(as_int(freeze.get("t", "-1")) == t_to and freeze.get("p1_phase") == "6",
        f"freeze captured at the timeout (t={freeze.get('t')}, p1_phase {freeze.get('p1_phase')})")
    chk(freeze.get("ad_faults") == "0x00000000", f"freeze adapter faults {freeze.get('ad_faults')}")

    p1, ad, cv, sy = (final.get(k, {}) for k in ("P1", "AD", "CONV", "SYS"))
    chk(p1.get("phase") == "7", f"final P1 phase {p1.get('phase')} (7 = EXIT after TIMEOUT)")
    chk(sy.get("out_en") == "0" and cv.get("moe") == "0", f"final out_en {sy.get('out_en')} moe {cv.get('moe')}")
    chk(ad.get("state") == "OFF" and ad.get("armed") == "0", f"final adapter {ad.get('state')} armed {ad.get('armed')}")
    chk(ad.get("faults") == "0x00000000" and cv.get("flt") == "0x00000000",
        f"final adapter faults {ad.get('faults')} converter flt {cv.get('flt')}")
    v, i = as_int(cv.get("vout_mv", "99999")), as_int(cv.get("iout_ma", "99999"))
    chk(abs(v) <= VOUT_OFF_MV and abs(i) <= IOUT_OFF_MA, f"final vout {v} mV, iout {i} mA")
    return r


def evaluate_log(text: str) -> list[tuple[bool, str]]:
    """Offline evaluation of a saved diagnostic log with '========== STATUS ==========' /
    EVENTS / FREEZE sections (the first STATUS section is the final state). No hardware access."""
    sec, cur = {}, None                     # first section of each name only
    for ln in text.splitlines():
        s = ln.strip()
        if s.startswith("==========") and s.endswith("=========="):
            name = s.strip("= ").upper()
            cur = None if name in sec else sec.setdefault(name, [])
        elif cur is not None:
            cur.append(s)
    ev = parse_events(sec.get("EVENTS", []))
    fz = parse_status(sec.get("FREEZE", [])).get("FREEZE", {})
    return evaluate(ev, fz, parse_status(sec.get("STATUS", [])))


if __name__ == "__main__":
    import sys
    res = evaluate_log(open(sys.argv[1], encoding="ascii", errors="replace").read())
    for ok, what in res:
        print(("PASS " if ok else "FAIL ") + what)
    print("OFFLINE EVALUATION (saved log, no hardware run): " + ("PASS" if all(ok for ok, _ in res) else "FAIL"))
    sys.exit(0 if all(ok for ok, _ in res) else 1)
