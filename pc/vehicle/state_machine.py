"""Vehicle (EVCC) state machine of the PC simulator - independent Python implementation.

Sequence (as exercised with the Project 1 charger and visible in the recorded reference trace):
  CHM -> BHM (250 ms) | CRM 00 -> BRM (TP) | CRM AA -> BCP (TP) | CML -> BRO 00, then BRO AA
  (250 ms) | CRO AA -> charging: BCL 50 ms, BCS (TP) 250 ms, BSM 250 ms, CCS recorded |
  stop: BST 10 ms until CST | BSD 250 ms until CSD -> END.  CEM from the charger -> ERROR.
Behaviour without a verified reference is marked UNVERIFIED in docs/ARCHITECTURE.md
(e.g. BEM generation and vehicle-side CCS timeouts are not implemented).
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .protocol import (Demand, VehicleParams, dec_ccs, dec_cem, dec_cml, dec_cro, dec_crm, dec_csd,
                       dec_stop, enc_bcl, enc_bcp, enc_bcs, enc_bhm, enc_bro, enc_brm, enc_bsd, enc_bsm,
                       enc_bst, make_id, msg_name, parse_id, VEHICLE_SA)
from .tp import TpSender

PERIOD = {"BHM": 250, "BRO": 250, "BCL": 50, "BCS": 250, "BSM": 250, "BST": 10, "BSD": 250}


@dataclass
class VehicleOptions:
    drop_bcl: bool = False                # stop sending BCL (charger BCL timeout test)
    bro_ready_delay_ms: int = 250


@dataclass
class VehicleRecord:
    ccs: list = field(default_factory=list)          # (t, decoded)
    cst: list = field(default_factory=list)
    csd: list = field(default_factory=list)
    cem: list = field(default_factory=list)
    crm: list = field(default_factory=list)
    cml: list = field(default_factory=list)
    cro: list = field(default_factory=list)
    sent: dict = field(default_factory=dict)         # name -> count
    states: list = field(default_factory=list)       # (t, state)


class Vehicle:
    WAIT_CHM, HANDSHAKE, RECOGNITION, PARAMETER, CHARGING, STOPPING, STATS, END, ERROR = (
        "WAIT_CHM", "HANDSHAKE", "RECOGNITION", "PARAMETER", "CHARGING", "STOPPING", "STATS", "END", "ERROR")

    def __init__(self, send_raw, params: VehicleParams | None = None, demand: Demand | None = None,
                 opts: VehicleOptions | None = None):
        self._send_raw = send_raw
        self.p = params or VehicleParams()
        self.demand = demand or Demand()
        self.opts = opts or VehicleOptions()
        self.rec = VehicleRecord()
        self.tp = TpSender(self._send)
        self.state = self.WAIT_CHM
        self.now = 0
        self._due: dict[str, int] = {}
        self._brm_started = self._bcp_started = False
        self._bro_ready_at = None
        self._stop_requested = False
        self._cst_seen = False
        self._bst_reason = 0

    # ---- helpers --------------------------------------------------------------------------
    def _send(self, can_id: int, data: bytes) -> None:
        name = msg_name(can_id) or "?"
        self.rec.sent[name] = self.rec.sent.get(name, 0) + 1
        self._send_raw(can_id, data)

    def _set(self, st: str) -> None:
        if st != self.state:
            self.state = st
            self.rec.states.append((self.now, st))

    def _periodic(self, name: str, data: bytes, now: int) -> None:
        if now >= self._due.get(name, now):
            self._send(make_id(name), data)
            self._due[name] = now + PERIOD[name]

    # ---- inputs ---------------------------------------------------------------------------
    def request_stop(self) -> None:
        self._stop_requested = True

    def on_frame(self, can_id: int, data: bytes, now: int) -> None:
        self.now = now
        _, pgn, da, sa = parse_id(can_id)
        if da != VEHICLE_SA:
            return
        name = msg_name(can_id)
        if name == "TP_CM":
            self.tp.on_cm(data, now)
        elif name == "CHM" and self.state == self.WAIT_CHM:
            self._set(self.HANDSHAKE)
        elif name == "CRM":
            r = dec_crm(data)
            self.rec.crm.append((now, r))
            if r["result"] == 0x00 and self.state == self.HANDSHAKE:
                self._set(self.RECOGNITION)
            elif r["result"] == 0xAA and self.state == self.RECOGNITION:
                self._set(self.PARAMETER)
        elif name == "CML":
            self.rec.cml.append((now, dec_cml(data)))
            if self.state == self.PARAMETER and self._bro_ready_at is None and "BCP" in self.tp.completed:
                self._bro_ready_at = now + self.opts.bro_ready_delay_ms
        elif name == "CRO":
            r = dec_cro(data)
            self.rec.cro.append((now, r))
            if r["ready"] and self.state == self.PARAMETER and self._bro_ready_at is not None and now >= self._bro_ready_at:
                self._set(self.CHARGING)
                self._due = {}
        elif name == "CCS":
            self.rec.ccs.append((now, dec_ccs(data)))
        elif name == "CST":
            self.rec.cst.append((now, dec_stop(data)))
            if self.state in (self.CHARGING, self.PARAMETER):
                self._bst_reason = 3                 # answer to a charger-initiated stop
                self._set(self.STOPPING)
                self._due = {}
            self._cst_seen = True
        elif name == "CSD":
            self.rec.csd.append((now, dec_csd(data)))
            if self.state in (self.STATS, self.STOPPING):
                self._set(self.END)
        elif name == "CEM":
            self.rec.cem.append((now, dec_cem(data)))
            self._set(self.ERROR)

    def tick(self, now: int) -> None:
        self.now = now
        self.tp.tick(now)
        st = self.state
        if st == self.HANDSHAKE:
            self._periodic("BHM", enc_bhm(self.p), now)
        elif st == self.RECOGNITION:
            if not self._brm_started and not self.tp.busy:
                self.tp.start("BRM", enc_brm(self.p), now)
                self._brm_started = True
        elif st == self.PARAMETER:
            if not self._bcp_started and not self.tp.busy and "BRM" in self.tp.completed:
                self.tp.start("BCP", enc_bcp(self.p), now)
                self._bcp_started = True
            if self._bro_ready_at is not None:
                self._periodic("BRO", enc_bro(now >= self._bro_ready_at), now)
        elif st == self.CHARGING:
            if self._stop_requested:
                self._set(self.STOPPING)
                self._due = {}
                self._bst_reason = 0                 # vehicle stop: required SOC reached
                self._periodic("BST", enc_bst(self._bst_reason), now)
                return
            if not self.opts.drop_bcl:
                self._periodic("BCL", enc_bcl(self.demand), now)
            if now >= self._due.get("BCS", now) and not self.tp.busy:
                ccs = self.rec.ccs[-1][1] if self.rec.ccs else {"voltage_mv": 0, "current_ma": 0}
                self.tp.start("BCS", enc_bcs(ccs["voltage_mv"], ccs["current_ma"], self.p.max_cell_voltage_mv,
                                             self.p.soc_permille // 10), now)
                self._due["BCS"] = now + PERIOD["BCS"]
            self._periodic("BSM", enc_bsm(), now)
        elif st == self.STOPPING:
            sent_before = self.rec.sent.get("BST", 0)
            self._periodic("BST", enc_bst(self._bst_reason), now)
            if self._cst_seen and self.rec.sent.get("BST", 0) > sent_before:
                self._set(self.STATS)                # BST sent after the CST: statistics phase
                self._due = {}
        elif st == self.STATS:
            self._periodic("BSD", enc_bsd(self.p.soc_permille // 10, self.p.max_cell_voltage_mv,
                                          self.p.max_cell_voltage_mv, 20, 25), now)
