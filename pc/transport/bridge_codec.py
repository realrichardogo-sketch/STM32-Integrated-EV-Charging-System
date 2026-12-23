"""Serial framing codecs for a UART-to-CAN bridge (F103 A).

STATUS: the F103 A bridge firmware and its serial protocol were NOT found in any file reachable
from the Project 3 workspace (all local Project 1 records describe F103 A as a passive transceiver
carrier held in reset; its firmware is presumably on the Windows drive, which is not readable
here). No protocol is invented. Available codecs:

  slcan   the existing, publicly documented Lawicel / SLCAN ASCII protocol (used by many
          UART-CAN bridges): 'T' + 8 hex identifier + DLC digit + 2*DLC hex data + CR.
          verified_for_f103a = False until a capture of the F103 A traffic confirms it.
  f103a   placeholder that refuses to run: fill in BridgeCodec subclass once the owner supplies
          the F103 A protocol (docs/F103A_BRIDGE.md section 4).

A codec turns CAN frames into bytes (encode) and a byte stream into frames (feed), reporting
malformed input instead of guessing.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


class BridgeProtocolUnknown(RuntimeError):
    pass


@dataclass
class Decoded:
    kind: str            # "frame" | "ack" | "nack" | "malformed" | "ignored"
    can_id: int = 0
    data: bytes = b""
    raw: bytes = b""
    reason: str = ""


class BridgeCodec(ABC):
    name = "?"
    verified_for_f103a = False
    reference = ""

    @abstractmethod
    def encode(self, can_id: int, data: bytes) -> bytes:
        """Bytes to write for one extended (29-bit) classical CAN frame."""

    @abstractmethod
    def feed(self, chunk: bytes) -> list[Decoded]:
        """Consume received bytes (any fragmentation); return every complete item."""

    def open_sequence(self) -> list[bytes]:
        """Commands sent after opening the port (may be empty)."""
        return []


class SlcanCodec(BridgeCodec):
    """Lawicel CAN232/CANUSB ASCII protocol (SLCAN). Only what GB/T 27930 needs is accepted:
    data frames with 29-bit identifiers ('T'). Standard ('t') and remote ('r', 'R') frames are
    reported as ignored; anything else not matching the grammar is malformed."""
    name = "slcan"
    verified_for_f103a = False
    reference = "Lawicel CANUSB / CAN232 ASCII command set (SLCAN), as implemented by Linux slcan"
    MAX_LINE = 64

    def __init__(self, setup: bool = False, bitrate_code: str = "S5"):
        self._buf = bytearray()
        self._overlong = False
        self.setup = setup                  # send "C", "S5" (250 kbit/s), "O" on open
        self.bitrate_code = bitrate_code

    def open_sequence(self) -> list[bytes]:
        return [b"C\r", self.bitrate_code.encode() + b"\r", b"O\r"] if self.setup else []

    def encode(self, can_id: int, data: bytes) -> bytes:
        if not 0 <= can_id <= 0x1FFFFFFF:
            raise ValueError("29-bit identifier required")
        if len(data) > 8:
            raise ValueError("classical CAN: DLC <= 8")
        return b"T%08X%d%s\r" % (can_id, len(data), data.hex().upper().encode())

    def _line(self, ln: bytes) -> Decoded:
        if not ln:
            return Decoded("ack", raw=ln)                                  # bare CR = OK
        c = ln[:1]
        if c in (b"z", b"Z") and len(ln) == 1:
            return Decoded("ack", raw=ln)                                  # transmit acknowledged
        if c == b"T":
            body = ln[1:]
            try:
                if len(body) < 9:
                    raise ValueError("short")
                can_id = int(body[:8], 16)
                dlc = int(body[8:9], 16)
                if dlc > 8 or can_id > 0x1FFFFFFF:
                    raise ValueError("range")
                hexdata = body[9:9 + 2 * dlc]
                rest = body[9 + 2 * dlc:]
                if len(hexdata) != 2 * dlc or (rest and not (len(rest) == 4 and all(
                        ch in b"0123456789abcdefABCDEF" for ch in rest))):    # optional 16-bit timestamp
                    raise ValueError("length")
                return Decoded("frame", can_id, bytes.fromhex(hexdata.decode()), ln)
            except ValueError as e:
                return Decoded("malformed", raw=ln, reason=f"bad T frame ({e})")
        if c in (b"t", b"r", b"R"):
            return Decoded("ignored", raw=ln, reason="standard or remote frame")
        return Decoded("malformed", raw=ln, reason="unknown record")

    def feed(self, chunk: bytes) -> list[Decoded]:
        out = []
        for b in chunk:
            if b == 0x07:                                                  # BEL = error / NACK
                out.append(Decoded("nack", raw=bytes(self._buf)))
                self._buf.clear()
                self._overlong = False
            elif b == 0x0D:
                if self._overlong:
                    out.append(Decoded("malformed", raw=bytes(self._buf[:16]), reason="overlong record"))
                else:
                    out.append(self._line(bytes(self._buf)))
                self._buf.clear()
                self._overlong = False
            elif b == 0x0A:
                continue                                                   # tolerate CR LF
            elif len(self._buf) >= self.MAX_LINE:
                self._overlong = True
            else:
                self._buf.append(b)
        return out


class F103aCodec(BridgeCodec):
    name = "f103a"

    def __init__(self, *a, **k):
        raise BridgeProtocolUnknown(
            "The F103 A bridge protocol is not available in the Project 3 workspace. Supply the "
            "F103 A firmware source or protocol description (docs/F103A_BRIDGE.md section 4), or run "
            "`python3 -m pc.bridge_sniff` on the bench and select a matching codec.")

    def encode(self, can_id, data):  # pragma: no cover
        raise BridgeProtocolUnknown("unknown")

    def feed(self, chunk):  # pragma: no cover
        raise BridgeProtocolUnknown("unknown")


CODECS = {"slcan": SlcanCodec, "f103a": F103aCodec}


def make_codec(name: str, **kw) -> BridgeCodec:
    if name not in CODECS:
        raise BridgeProtocolUnknown(f"unknown bridge protocol {name!r}; known: {sorted(CODECS)}")
    return CODECS[name](**kw)
