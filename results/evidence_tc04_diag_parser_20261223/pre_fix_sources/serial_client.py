"""Diagnostic interface clients (line protocol of firmware/integration/p3_diag.c).

Response = data lines "D <TAG> k=v ..." + one final "OK <CMD> ..." / "ERR ...".
  SilDiag     the 'U' channel of the SIL process; time advances through the vehicle simulator
              so the vehicle keeps running while waiting (SIMULATION)
  SerialDiag  ST-LINK V3 virtual COM port, 115200 8N1 (pyserial) (HARDWARE)
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field


@dataclass
class DiagResponse:
    command: str
    lines: list[str] = field(default_factory=list)
    final: str = ""

    @property
    def ok(self) -> bool:
        return self.final.startswith("OK")

    def data(self, tag: str) -> dict:
        """key=value pairs of the first 'D <tag>' line ({} if absent)."""
        for ln in self.lines:
            p = ln.split()
            if len(p) >= 2 and p[0] == "D" and p[1] == tag:
                return parse_kv(" ".join(p[2:]))
        return {}

    def final_kv(self) -> dict:
        return parse_kv(" ".join(self.final.split()[2:]))


def parse_kv(s: str) -> dict:
    out = {}
    for tok in s.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def as_int(v: str) -> int:
    return int(v, 16) if v.startswith("0x") else int(v)


class _Base:
    def _collect(self, cmd: str, getline, timeout_ms: int) -> DiagResponse:
        r = DiagResponse(cmd)
        word = cmd.split()[0] if cmd.split() else ""
        while True:
            ln = getline(timeout_ms)
            if ln is None:
                r.final = "TIMEOUT"
                return r
            if ln.startswith("D "):
                r.lines.append(ln)
            elif ln.startswith("OK") or ln.startswith("ERR"):
                if word and (word in ln or ln.startswith("ERR")):
                    r.final = ln
                    return r
                r.lines.append(ln)       # a deferred line of an earlier command (e.g. OK STOP)


class SilDiag(_Base):
    def __init__(self, sim):
        self.sim = sim                    # VehicleSimulator on a SilTransport
        self.t = sim.t

    def command(self, cmd: str, timeout_ms: int = 200) -> DiagResponse:
        self.t.uart_send(cmd)

        def getline(tmo):
            for _ in range(tmo):
                if self.t.uart:
                    return self.t.uart.popleft()
                self.sim.step(1)
            return self.t.uart.popleft() if self.t.uart else None
        return self._collect(cmd, getline, timeout_ms)


class SerialDiag(_Base):
    def __init__(self, port: str, baud: int = 115200, idle=None):
        import serial                     # pyserial (system package or the project venv)
        self.s = serial.Serial(port, baud, timeout=0)
        self.s.reset_input_buffer()
        self.idle = idle                  # called while waiting (keeps the vehicle simulator running)

    def command(self, cmd: str, timeout_ms: int = 1000) -> DiagResponse:
        self.s.write((cmd + "\r\n").encode("ascii"))

        def getline(tmo):
            end = time.monotonic() + tmo / 1000.0
            buf = b""
            while time.monotonic() < end:
                c = self.s.read(1)
                if not c:
                    if self.idle is not None:
                        self.idle()       # e.g. VehicleSimulator.step(1): BCL keeps flowing
                    else:
                        time.sleep(0.001)
                    continue
                if c == b"\n":
                    return buf.decode("ascii", "replace").strip()
                buf += c
            return None
        return self._collect(cmd, getline, timeout_ms)

    def close(self):
        self.s.close()
