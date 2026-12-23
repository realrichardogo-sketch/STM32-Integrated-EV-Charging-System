"""In-memory CAN bus with a manual virtual clock (pure-Python tests). SIMULATION ONLY."""
from __future__ import annotations

from collections import deque

from .base import Frame, Transport, TransportInfo


class VirtualBus:
    def __init__(self):
        self.t = 0
        self.ends: list["VirtualEnd"] = []
        self.log: list[tuple[int, int, Frame]] = []   # (t, sender index, frame)

    def endpoint(self) -> "VirtualEnd":
        e = VirtualEnd(self, len(self.ends))
        self.ends.append(e)
        return e

    def deliver(self, sender: int, f: Frame) -> None:
        f = Frame(f.can_id, f.data, self.t)
        self.log.append((self.t, sender, f))
        for e in self.ends:
            if e.index != sender:
                e.inbox.append(f)


class VirtualEnd(Transport):
    def __init__(self, bus: VirtualBus, index: int):
        self.bus = bus
        self.index = index
        self.inbox: deque[Frame] = deque()
        self.info = TransportInfo("virtual", False, {"endpoint": index})

    def send(self, frame: Frame) -> None:
        self.bus.deliver(self.index, frame)

    def poll(self) -> list[Frame]:
        out = list(self.inbox)
        self.inbox.clear()
        return out

    def now_ms(self) -> int:
        return self.bus.t

    def advance(self, ms: int) -> None:
        self.bus.t += ms
