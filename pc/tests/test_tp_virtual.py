"""Unit tests: vehicle TP sender on the in-memory bus against a minimal Python TP receiver."""
from __future__ import annotations

import unittest

from pc.transport.base import Frame
from pc.transport.virtual import VirtualBus
from pc.vehicle import protocol as P
from pc.vehicle.tp import TpSender


class Receiver:
    """Charger-side TP receiver stub: CTS for `grant` packets at a time, EOM at the end."""

    def __init__(self, end, grant=255, hold_first=False):
        self.end, self.grant, self.hold_first = end, grant, hold_first
        self.buf, self.size, self.pkts, self.done = {}, 0, 0, None

    def cm(self, data):
        self.end.send(Frame(P.make_id("TP_CM", P.CHARGER_SA, P.VEHICLE_SA), data))

    def handle(self):
        for f in self.end.poll():
            name = P.msg_name(f.can_id)
            if name == "TP_CM" and f.data[0] == P.TP_RTS:
                self.size, self.pkts, self.pgn = int.from_bytes(f.data[1:3], "little"), f.data[3], f.data[5:8]
                if self.hold_first:
                    self.hold_first = False
                    self.cm(bytes([P.TP_CTS, 0, 0xFF, 0xFF, 0xFF]) + self.pgn)
                    self.cm(bytes([P.TP_CTS, min(self.grant, self.pkts), 1, 0xFF, 0xFF]) + self.pgn)
                else:
                    self.cm(bytes([P.TP_CTS, min(self.grant, self.pkts), 1, 0xFF, 0xFF]) + self.pgn)
            elif name == "TP_DT":
                self.buf[f.data[0]] = f.data[1:]
                n = len(self.buf)
                if n == self.pkts:
                    self.done = b"".join(self.buf[i] for i in range(1, n + 1))[:self.size]
                    self.cm(bytes([P.TP_EOM]) + self.size.to_bytes(2, "little") + bytes([self.pkts, 0xFF]) + self.pgn)
                elif n % self.grant == 0:
                    self.cm(bytes([P.TP_CTS, min(self.grant, self.pkts - n), n + 1, 0xFF, 0xFF]) + self.pgn)


def run(payload, grant=255, hold_first=False, drop_cts=False):
    bus = VirtualBus()
    veh, chg = bus.endpoint(), bus.endpoint()
    rx = Receiver(chg, grant, hold_first)
    tp = TpSender(lambda cid, d: veh.send(Frame(cid, d)))
    tp.start("BRM", payload, bus.t)
    for _ in range(3000):
        bus.t += 1
        if not drop_cts:
            rx.handle()
        else:
            chg.poll()
        for f in veh.poll():
            if P.msg_name(f.can_id) == "TP_CM":
                tp.on_cm(f.data, bus.t)
        tp.tick(bus.t)
        if not tp.busy:
            break
    return tp, rx, bus


class TestTp(unittest.TestCase):
    def test_brm_49_bytes(self):
        payload = bytes(range(49))
        tp, rx, bus = run(payload)
        self.assertEqual(rx.done, payload)
        self.assertEqual(tp.completed, ["BRM"])
        dts = [t for t, s, f in bus.log if P.msg_name(f.can_id) == "TP_DT"]
        self.assertTrue(all(b - a >= 10 for a, b in zip(dts, dts[1:])), "DT pacing >= 10 ms")

    def test_partial_grants_and_hold(self):
        payload = bytes(range(1, 30))
        tp, rx, _ = run(payload, grant=2, hold_first=True)
        self.assertEqual(rx.done, payload)
        self.assertEqual(tp.completed, ["BRM"])

    def test_no_cts_aborts_after_t3(self):
        tp, _, bus = run(bytes(20), drop_cts=True)
        self.assertEqual(tp.aborted, ["BRM"])
        aborts = [f for t, s, f in bus.log if P.msg_name(f.can_id) == "TP_CM" and f.data[0] == P.TP_ABORT]
        self.assertEqual(len(aborts), 1)
        self.assertGreater(bus.t, 1250)


if __name__ == "__main__":
    unittest.main()
