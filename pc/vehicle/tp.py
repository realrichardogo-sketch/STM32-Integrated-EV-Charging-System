"""J1939-style connection-mode transport (TP.CM RTS/CTS/EOM, TP.DT) - vehicle as SENDER.

Used for BRM (49 B), BCP (13 B) and BCS (9 B). DT pacing 10 ms (as the recorded Project 1
trace). Timeout waiting for CTS / EOM: 1250 ms (J1939 T3), then the session is aborted.
"""
from __future__ import annotations

from .protocol import (CHARGER_SA, PGN, TP_ABORT, TP_CTS, TP_EOM, VEHICLE_SA, enc_tp_abort,
                       enc_tp_dt, enc_tp_rts, make_id)

DT_PERIOD_MS = 10
T3_MS = 1250


class TpSender:
    IDLE, WAIT_CTS, SENDING, WAIT_EOM = range(4)

    def __init__(self, send):
        self.send = send                     # send(can_id, data)
        self.state = self.IDLE
        self.name = ""
        self.pgn = 0
        self.payload = b""
        self.packets = 0
        self.next_seq = 1
        self.last_seq = 0
        self.t_wait = 0
        self.t_dt = -10**9
        self.completed: list[str] = []
        self.aborted: list[str] = []

    @property
    def busy(self) -> bool:
        return self.state != self.IDLE

    def start(self, name: str, payload: bytes, now: int) -> None:
        assert not self.busy, "one TP session at a time"
        self.name = name
        self.pgn = PGN[name][0]
        self.payload = payload
        self.packets = (len(payload) + 6) // 7
        self.send(make_id("TP_CM"), enc_tp_rts(len(payload), self.packets, self.pgn))
        self.state = self.WAIT_CTS
        self.t_wait = now

    def on_cm(self, data: bytes, now: int) -> None:
        if not self.busy or int.from_bytes(data[5:8], "little") != self.pgn:
            return
        ctrl = data[0]
        if ctrl == TP_CTS and self.state in (self.WAIT_CTS, self.WAIT_EOM, self.SENDING):
            n, nxt = data[1], data[2]
            if n == 0:                       # hold
                self.state = self.WAIT_CTS
                self.t_wait = now
                return
            self.next_seq = nxt
            self.last_seq = min(self.packets, nxt + n - 1)
            self.state = self.SENDING
        elif ctrl == TP_EOM and self.state in (self.WAIT_EOM, self.SENDING):
            self.completed.append(self.name)
            self.state = self.IDLE
        elif ctrl == TP_ABORT:
            self.aborted.append(self.name)
            self.state = self.IDLE

    def tick(self, now: int) -> None:
        if self.state == self.SENDING and now - self.t_dt >= DT_PERIOD_MS:
            s = self.next_seq
            self.send(make_id("TP_DT"), enc_tp_dt(s, self.payload[(s - 1) * 7:s * 7]))
            self.t_dt = now
            self.next_seq += 1
            if self.next_seq > self.last_seq:
                self.state = self.WAIT_EOM if self.last_seq >= self.packets else self.WAIT_CTS
                self.t_wait = now
        elif self.state in (self.WAIT_CTS, self.WAIT_EOM) and now - self.t_wait > T3_MS:
            self.send(make_id("TP_CM"), enc_tp_abort(3, self.pgn))
            self.aborted.append(self.name)
            self.state = self.IDLE


__all__ = ["TpSender", "CHARGER_SA", "VEHICLE_SA"]
