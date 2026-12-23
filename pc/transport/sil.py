"""Lockstep SIL transport: drives tests/sil/p3_sil (real Project 3 charger application, Project 1
fake HAL, SIMULATED converter) through stdin / stdout. Virtual time advances only in advance().
Also carries the diagnostic interface (lines prefixed 'U') and fault injection.
"""
from __future__ import annotations

import os
import subprocess
from collections import deque

from .base import Frame, Transport, TransportInfo


class SilError(RuntimeError):
    pass


class SilTransport(Transport):
    def __init__(self, binary: str, args: list[str] | None = None, log=None):
        if not os.path.isfile(binary):
            raise SilError(f"SIL binary not found: {binary} (run tools/build.sh)")
        self._p = subprocess.Popen([binary] + (args or []), stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, text=True, bufsize=1)
        self._rx: deque[Frame] = deque()
        self.uart: deque[str] = deque()
        self._t = 0
        self._log = log
        ready = self._read_until("OK READY")
        self._t = int(ready[-1].split("t=")[1].split()[0])
        self.info = TransportInfo("sil", False, {"binary": binary, "args": args or []})

    # -- low level ---------------------------------------------------------------------------
    def _cmd(self, line: str, done: str) -> list[str]:
        assert self._p.stdin is not None
        self._p.stdin.write(line + "\n")
        self._p.stdin.flush()
        return self._read_until(done)

    def _read_until(self, done: str) -> list[str]:
        assert self._p.stdout is not None
        out = []
        while True:
            line = self._p.stdout.readline()
            if line == "":
                raise SilError(f"SIL process ended (waiting for {done!r})")
            line = line.rstrip("\n")
            if line.startswith("TX "):
                p = line.split()
                self._rx.append(Frame(int(p[2], 16), bytes(int(b, 16) for b in p[4:4 + int(p[3])]), int(p[1])))
                if self._log:
                    self._log(f"C->V {self._rx[-1]}")
                continue
            if line.startswith("U "):
                self.uart.append(line[2:])
                if self._log:
                    self._log(f"UART {line[2:]}")
                continue
            out.append(line)
            if line.startswith("ERR"):
                raise SilError(f"SIL error {line!r} for {done!r}")
            if line.startswith(done):
                return out

    # -- Transport -----------------------------------------------------------------------------
    def send(self, frame: Frame) -> None:
        data = frame.data.ljust(8, b"\x00")
        if self._log:
            self._log(f"V->C {Frame(frame.can_id, frame.data, self._t)}")
        self._cmd(f"RX {frame.can_id:08X} {frame.dlc} " + " ".join(f"{b:02X}" for b in data), "OK RX")

    def poll(self) -> list[Frame]:
        out = list(self._rx)
        self._rx.clear()
        return out

    def now_ms(self) -> int:
        return self._t

    def advance(self, ms: int) -> None:
        r = self._cmd(f"STEP {ms}", "OK STEP")
        self._t = int(r[-1].split("t=")[1])

    def close(self) -> None:
        try:
            self._cmd("QUIT", "OK QUIT")
        except (SilError, BrokenPipeError):
            pass
        self._p.wait(timeout=5)

    # -- SIL extras ----------------------------------------------------------------------------
    def uart_send(self, line: str) -> None:
        self._cmd(f"U {line}", "OK U")

    def inject(self, name: str, value: int) -> None:
        self._cmd(f"INJ {name} {value}", "OK INJ")

    def state(self) -> dict:
        r = self._cmd("GET", "OK GET")
        s = next(x for x in r if x.startswith("S "))
        return dict(kv.split("=", 1) for kv in s[2:].split())
