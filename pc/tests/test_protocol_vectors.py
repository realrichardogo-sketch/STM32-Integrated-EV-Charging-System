"""Unit tests: Python vehicle message layer against frames RECORDED from the Project 1 SIL
(tests/reference/p1/trace_post.txt, scenario 'normal order 0': Project 1 vehicle defaults).
These are recorded test vectors of the Project 1 implementation, not of a certified charger."""
from __future__ import annotations

import os
import unittest

from pc.vehicle import protocol as P

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TRACE = os.path.join(ROOT, "tests", "reference", "p1", "trace_post.txt")


def load_trace(section: str = "normal order 0") -> list[tuple[int, int, int, bytes]]:
    out, on = [], False
    with open(TRACE) as fh:
        for line in fh:
            if line.startswith("==="):
                on = section in line
                continue
            if not on or line.startswith("END"):
                continue
            p = line.split()
            if len(p) >= 4 and p[1] in ("0", "1"):
                dlc = int(p[3])
                out.append((int(p[0]), int(p[1]), int(p[2], 16), bytes(int(b, 16) for b in p[4:4 + dlc])))
    return out


# Project 1 SIL vehicle defaults, as visible in the trace
REF_PARAMS = P.VehicleParams(max_charge_voltage_mv=420000, battery_type=0x03, rated_capacity_mah=150000,
                             rated_voltage_mv=350000, max_cell_voltage_mv=3650, max_charge_current_ma=200000,
                             nominal_energy_wh=60000, max_cell_temp_c=55, soc_permille=500,
                             present_voltage_mv=350000)


class TestVectors(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tr = load_trace()
        cls.first = {}
        for t, sender, cid, data in cls.tr:
            key = (sender, cid, data[0] if P.msg_name(cid) in ("TP_CM",) else None)
            cls.first.setdefault(key, data)

    def frame(self, sender, name, sa, da, ctrl=None):
        return self.first[(sender, P.make_id(name, sa, da), ctrl)]

    def test_identifiers(self):
        self.assertEqual(P.make_id("BHM"), 0x182756F4)
        self.assertEqual(P.make_id("CHM", P.CHARGER_SA, P.VEHICLE_SA), 0x1826F456)
        self.assertEqual(P.make_id("BRO"), 0x100956F4)
        self.assertEqual(P.make_id("BCL"), 0x181056F4)
        self.assertEqual(P.make_id("TP_CM"), 0x1CEC56F4)
        self.assertEqual(P.make_id("TP_DT"), 0x1CEB56F4)
        self.assertEqual(P.make_id("CCS", P.CHARGER_SA, P.VEHICLE_SA), 0x1812F456)
        self.assertEqual(P.make_id("BST"), 0x101956F4)
        self.assertEqual(P.make_id("BSD"), 0x181C56F4)
        names = {P.msg_name(cid) for _, _, cid, _ in self.tr}
        self.assertNotIn(None, names, "every recorded identifier is known")

    def test_vehicle_encoders_match_trace(self):
        self.assertEqual(P.enc_bhm(REF_PARAMS), self.frame(1, "BHM", 0xF4, 0x56))
        self.assertEqual(P.enc_bro(False), self.tr[[i for i, x in enumerate(self.tr) if x[2] == 0x100956F4][0]][3])
        bcl = self.frame(1, "BCL", 0xF4, 0x56)
        self.assertEqual(P.enc_bcl(P.Demand(400000, 100000, 0x02)), bcl)
        self.assertEqual(P.enc_bsm(), self.frame(1, "BSM", 0xF4, 0x56))
        self.assertEqual(P.enc_bst(0), self.frame(1, "BST", 0xF4, 0x56))
        self.assertEqual(P.enc_bsd(52, 3650, 3650, 20, 25), self.frame(1, "BSD", 0xF4, 0x56))

    def test_tp_payloads_match_trace(self):
        dts = [d for _, s, cid, d in self.tr if s == 1 and cid == 0x1CEB56F4]
        rts = [d for _, s, cid, d in self.tr if s == 1 and cid == 0x1CEC56F4 and d[0] == P.TP_RTS]
        brm = P.enc_brm(REF_PARAMS)
        self.assertEqual(len(brm), 49)
        self.assertEqual(P.enc_tp_rts(49, 7, 0x0200), rts[0])
        for k in range(7):
            self.assertEqual(P.enc_tp_dt(k + 1, brm[k * 7:(k + 1) * 7]), dts[k])
        bcp = P.enc_bcp(REF_PARAMS)
        self.assertEqual(P.enc_tp_rts(13, 2, 0x0600), rts[1])
        self.assertEqual(P.enc_tp_dt(1, bcp[0:7]), dts[7])
        self.assertEqual(P.enc_tp_dt(2, bcp[7:14]), dts[8])
        bcs = P.enc_bcs(400000, 100000, 3650, 50, 0)
        self.assertEqual(P.enc_tp_rts(9, 2, 0x1100), rts[2])
        self.assertEqual(P.enc_tp_dt(1, bcs[0:7]), dts[9])
        self.assertEqual(P.enc_tp_dt(2, bcs[7:14]), dts[10])

    def test_charger_decoders(self):
        cml = P.dec_cml(self.frame(0, "CML", 0x56, 0xF4))
        self.assertEqual(cml, {"max_voltage_mv": 750000, "min_voltage_mv": 200000,
                               "max_current_ma": 250000, "min_current_ma": 1000})
        crm = [d for _, s, cid, d in self.tr if cid == 0x1801F456]
        self.assertEqual(P.dec_crm(crm[0])["result"], 0x00)
        self.assertEqual(P.dec_crm(crm[-1])["result"], 0xAA)
        self.assertEqual(P.dec_crm(crm[0])["charger_number"], 0x01020304)
        ccs = P.dec_ccs(self.frame(0, "CCS", 0x56, 0xF4))
        self.assertEqual((ccs["voltage_mv"], ccs["current_ma"], ccs["permit"]), (400000, 100000, 1))
        cst = P.dec_stop(self.frame(0, "CST", 0x56, 0xF4))
        self.assertEqual(cst["reason"], [0, 0, 0, 1])          # stop because the vehicle stopped
        csd = P.dec_csd(self.frame(0, "CSD", 0x56, 0xF4))
        self.assertEqual(csd["charger_number"], 0x01020304)

    def test_charger_initiated_stop_vectors(self):
        tr = load_trace("charger-initiated stop")
        cst = next(d for _, s, cid, d in tr if cid == 0x101AF456)
        bst = next(d for _, s, cid, d in tr if cid == 0x101956F4)
        self.assertEqual(P.dec_stop(cst)["reason"], [0, 1, 0, 0])   # manual stop
        self.assertEqual(P.enc_bst(3), bst)                         # answer to CST

    def test_scaling(self):
        self.assertEqual(P.i_raw(0), 4000)
        self.assertEqual(P.i_raw(500), 3995)
        self.assertEqual(P.i_raw(191), 3999)                         # vehicle side truncates
        self.assertEqual(P.i_ma(3998), 200)
        self.assertEqual(P.v_raw(2000), 20)
        self.assertEqual(P.dec_cem(bytes([0xFC, 0xF0, 0xF4, 0xF0]))["BCL"], 1)


if __name__ == "__main__":
    unittest.main()
