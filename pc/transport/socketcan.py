"""Linux SocketCAN transport (Python standard library only; no python-can).

HARDWARE transport for a future USB-CAN adapter exposed as a SocketCAN interface (e.g. can0,
configured by the owner: `sudo ip link set can0 up type can bitrate 250000`). The adapter model
is not yet confirmed; nothing in this project has used this transport on a physical bus.
"""
from __future__ import annotations

import socket
import struct
import time

from .base import Frame, Transport, TransportInfo

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
_FMT = "=IB3x8s"


class SocketCanTransport(Transport):
    def __init__(self, ifname: str = "can0"):
        if not hasattr(socket, "AF_CAN"):
            raise OSError("this Python has no AF_CAN support")
        self.s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.bind((ifname,))
        self.s.setblocking(False)
        self._t0 = time.monotonic()
        self.info = TransportInfo("socketcan", True, {"ifname": ifname})

    def send(self, frame: Frame) -> None:
        if frame.dlc > 8:
            raise ValueError("classical CAN: DLC <= 8")
        self.s.send(struct.pack(_FMT, (frame.can_id & CAN_EFF_MASK) | CAN_EFF_FLAG, frame.dlc,
                                frame.data.ljust(8, b"\x00")))

    def poll(self) -> list[Frame]:
        out = []
        while True:
            try:
                raw = self.s.recv(16)
            except BlockingIOError:
                return out
            can_id, dlc, data = struct.unpack(_FMT, raw)
            if can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG) or not can_id & CAN_EFF_FLAG:
                continue                      # 29-bit data frames only (GB/T 27930)
            out.append(Frame(can_id & CAN_EFF_MASK, data[:dlc], self.now_ms()))

    def now_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000)

    def advance(self, ms: int) -> None:
        time.sleep(ms / 1000.0)

    def close(self) -> None:
        self.s.close()
