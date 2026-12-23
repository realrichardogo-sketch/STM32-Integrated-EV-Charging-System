"""Vehicle simulator: runs the vehicle state machine on any Transport and records a frame log."""
from __future__ import annotations

from ..transport.base import Frame, Transport
from .protocol import Demand, VehicleParams
from .state_machine import Vehicle, VehicleOptions


class VehicleSimulator:
    def __init__(self, transport: Transport, params: VehicleParams | None = None,
                 demand: Demand | None = None, opts: VehicleOptions | None = None, log=None):
        self.t = transport
        self.log = log
        self.frames: list[tuple[str, Frame]] = []
        self.v = Vehicle(self._send, params, demand, opts)

    def _send(self, can_id: int, data: bytes) -> None:
        f = Frame(can_id, data, self.t.now_ms())
        self.frames.append(("V", f))
        self.t.send(f)

    def step(self, ms: int = 1) -> None:
        """Advance ms milliseconds in 1 ms steps: receive, react, transmit."""
        for _ in range(ms):
            self.t.advance(1)
            now = self.t.now_ms()
            for f in self.t.poll():
                self.frames.append(("C", f))
                self.v.on_frame(f.can_id, f.data, now)
            self.v.tick(now)

    def run_until(self, pred, timeout_ms: int) -> bool:
        for _ in range(timeout_ms):
            if pred():
                return True
            self.step(1)
        return pred()
