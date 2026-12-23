"""F103 A UART-to-CAN bridge transport (HARDWARE; never used in the implementation session).

    PC --USB serial--> F103 A bridge --CAN 250 kbit/s--> G474 (Project 3 firmware)

Protocol-independent mechanics; the serial framing is a BridgeCodec (pc/transport/bridge_codec.py).
Features: configurable device / baud / codec, bounded receive buffer (overflow counted, newest
frames dropped), receive timeouts, malformed-record detection and counting, connection-failure
reporting (BridgeConnectionError), timestamped CAN log (candump -L style, one line per frame,
direction marked), optional silence watchdog.
`serial_obj`, `clock_ms` and `sleep_ms` can be injected (tests: mock serial and virtual time).
"""
from __future__ import annotations

import time
from collections import deque

from .base import Frame, Transport, TransportInfo
from .bridge_codec import BridgeCodec, make_codec


class BridgeConnectionError(RuntimeError):
    pass


class F103BridgeTransport(Transport):
    def __init__(self, port: str | None = None, baud: int = 115200, codec: BridgeCodec | str = "slcan",
                 rx_limit: int = 2048, log_path: str | None = None, serial_obj=None,
                 clock_ms=None, sleep_ms=None, write_timeout_s: float = 0.2):
        self.codec = make_codec(codec) if isinstance(codec, str) else codec
        self.rx: deque[Frame] = deque()
        self.rx_limit = rx_limit
        self.stats = {"rx_frames": 0, "tx_frames": 0, "rx_bytes": 0, "tx_bytes": 0, "malformed": 0,
                      "ignored": 0, "acks": 0, "nacks": 0, "rx_overflow": 0}
        self.malformed: deque = deque(maxlen=32)
        self._t0 = time.monotonic()
        self._clock = clock_ms or (lambda: int((time.monotonic() - self._t0) * 1000))
        self._sleep = sleep_ms or (lambda ms: time.sleep(ms / 1000.0))
        self._last_rx_ms = None
        self._log = open(log_path, "w") if log_path else None
        if serial_obj is not None:
            self.ser = serial_obj
        else:
            if port is None:
                raise BridgeConnectionError("no bridge serial device given (--bridge-port)")
            try:
                import serial  # pyserial
                self.ser = serial.Serial(port, baud, timeout=0, write_timeout=write_timeout_s)
            except Exception as e:  # serial.SerialException, FileNotFoundError, PermissionError
                raise BridgeConnectionError(f"cannot open bridge port {port}: {e}") from e
        for cmd in self.codec.open_sequence():
            self._write(cmd)
        self.info = TransportInfo("f103_bridge", True, {"port": port, "baud": baud, "codec": self.codec.name,
                                                        "codec_verified_for_f103a": self.codec.verified_for_f103a})

    # -- io ----------------------------------------------------------------------------------
    def _write(self, b: bytes) -> None:
        try:
            n = self.ser.write(b)
        except Exception as e:
            raise BridgeConnectionError(f"bridge write failed: {e}") from e
        if n is not None and n != len(b):
            raise BridgeConnectionError(f"bridge short write {n}/{len(b)}")
        self.stats["tx_bytes"] += len(b)

    def _logf(self, d: str, f: Frame) -> None:
        if self._log:
            self._log.write(f"({f.t_ms / 1000.0:012.3f}) {d} {f.can_id:08X}#{f.data.hex().upper()}\n")

    def pump(self) -> int:
        """Read everything available now; returns the number of new frames."""
        try:
            n = getattr(self.ser, "in_waiting", 0)
            chunk = self.ser.read(n if n else 1)
        except Exception as e:
            raise BridgeConnectionError(f"bridge read failed: {e}") from e
        if not chunk:
            return 0
        self.stats["rx_bytes"] += len(chunk)
        now = self._clock()
        new = 0
        for d in self.codec.feed(chunk):
            if d.kind == "frame":
                f = Frame(d.can_id, d.data, now)
                self._last_rx_ms = now
                self.stats["rx_frames"] += 1
                self._logf("RX", f)
                if len(self.rx) >= self.rx_limit:
                    self.stats["rx_overflow"] += 1
                    continue
                self.rx.append(f)
                new += 1
            elif d.kind == "malformed":
                self.stats["malformed"] += 1
                self.malformed.append((now, d.raw, d.reason))
            elif d.kind == "ignored":
                self.stats["ignored"] += 1
            elif d.kind == "ack":
                self.stats["acks"] += 1
            elif d.kind == "nack":
                self.stats["nacks"] += 1
        return new

    # -- Transport -------------------------------------------------------------------------------
    def send(self, frame: Frame) -> None:
        self._write(self.codec.encode(frame.can_id, frame.data))
        self.stats["tx_frames"] += 1
        self._logf("TX", Frame(frame.can_id, frame.data, self._clock()))

    def poll(self) -> list[Frame]:
        self.pump()
        out = list(self.rx)
        self.rx.clear()
        return out

    def now_ms(self) -> int:
        return self._clock()

    def advance(self, ms: int) -> None:
        self._sleep(ms)
        self.pump()

    def recv(self, timeout_ms: int) -> Frame | None:
        """First frame within timeout_ms, else None (receive timeout)."""
        end = self._clock() + timeout_ms
        while True:
            if self.rx or self.pump():
                return self.rx.popleft()
            if self._clock() >= end:
                return None
            self._sleep(1)

    def silent_for_ms(self) -> int | None:
        return None if self._last_rx_ms is None else self._clock() - self._last_rx_ms

    def close(self) -> None:
        try:
            self.ser.close()
        finally:
            if self._log:
                self._log.close()
