"""Passive, READ-ONLY capture of the F103 A bridge serial stream (owner action on the bench).

Writes nothing to the port. Records raw bytes (hex + ASCII) for --seconds and reports how each
known codec decodes them. With the G474 running Project 3 firmware the bus carries CHM
(id 1826F456, data 01 01 00) every 250 ms, so a matching codec must decode that frame.
    python3 -m pc.bridge_sniff --port /dev/ttyUSB0 --baud 115200 --seconds 3 --out results/bridge_capture.bin
"""
from __future__ import annotations

import argparse
import sys
import time

from .transport.bridge_codec import CODECS, BridgeProtocolUnknown

CHM_ID = 0x1826F456


def analyse(raw: bytes) -> dict:
    rep = {}
    for name, cls in CODECS.items():
        try:
            c = cls()
        except BridgeProtocolUnknown:
            continue
        items = c.feed(raw)
        frames = [d for d in items if d.kind == "frame"]
        rep[name] = {"frames": len(frames), "malformed": sum(d.kind == "malformed" for d in items),
                     "chm_seen": any(d.can_id == CHM_ID and d.data[:3] == b"\x01\x01\x00" for d in frames)}
    return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--out", default="bridge_capture.bin")
    a = ap.parse_args(argv)
    import serial
    s = serial.Serial(a.port, a.baud, timeout=0.05)
    raw = bytearray()
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        raw += s.read(4096)
    s.close()
    open(a.out, "wb").write(raw)
    print(f"{len(raw)} bytes captured -> {a.out}")
    print(raw[:256].hex(" "))
    print(repr(bytes(raw[:256])))
    for k, v in analyse(bytes(raw)).items():
        print(f"codec {k}: {v}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
