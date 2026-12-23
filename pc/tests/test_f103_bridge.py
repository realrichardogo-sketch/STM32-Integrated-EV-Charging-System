"""Unit + integration tests of the F103 A bridge transport with a MOCKED serial port.

Codec under test: SLCAN (public Lawicel ASCII protocol). It is NOT confirmed to be the F103 A
protocol (docs/F103A_BRIDGE.md); these tests verify the transport mechanics and the SLCAN codec.
The end-to-end test routes a full Python-vehicle session through the bridge transport and a mock
bridge into the real Project 3 charger application (SIL, simulated converter).
"""
from __future__ import annotations

import os
import unittest
from collections import deque

from pc.bridge_sniff import analyse
from pc.tests.test_protocol_vectors import load_trace
from pc.transport.base import Frame
from pc.transport.bridge_codec import BridgeProtocolUnknown, SlcanCodec, make_codec
from pc.transport.f103_bridge import BridgeConnectionError, F103BridgeTransport

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SIL = os.path.join(ROOT, "build", "host", "p3_sil")


class MockSerial:
    """pyserial-like object: rx = bytes the PC will read (chunks as queued), tx = bytes written."""

    def __init__(self, fail_write=False, fail_read=False):
        self.rx_chunks: deque[bytes] = deque()
        self.tx = bytearray()
        self.fail_write, self.fail_read = fail_write, fail_read
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx_chunks[0]) if self.rx_chunks else 0

    def read(self, n):
        if self.fail_read:
            raise OSError("device disconnected")
        return self.rx_chunks.popleft() if self.rx_chunks else b""

    def write(self, b):
        if self.fail_write:
            raise OSError("write timeout")
        self.tx += b
        return len(b)

    def close(self):
        self.closed = True


class Clock:
    def __init__(self):
        self.t = 0

    def ms(self):
        return self.t

    def sleep(self, ms):
        self.t += ms


def mk(ser=None, **kw):
    ser = ser or MockSerial()
    clk = Clock()
    return F103BridgeTransport(serial_obj=ser, clock_ms=clk.ms, sleep_ms=clk.sleep, **kw), ser, clk


class TestSlcanCodec(unittest.TestCase):
    def test_encode_reference_examples(self):
        c = SlcanCodec()
        # Lawicel examples: extended id 12ABCDEF, DLC 2, data A1 A2 -> "T12ABCDEF2A1A2\r"
        self.assertEqual(c.encode(0x12ABCDEF, b"\xA1\xA2"), b"T12ABCDEF2A1A2\r")
        self.assertEqual(c.encode(0x1826F456, b"\x01\x01\x00"), b"T1826F4563010100\r")
        self.assertEqual(c.encode(0x00000001, b""), b"T000000010\r")

    def test_extended_ids_and_all_lengths(self):
        c = SlcanCodec()
        for can_id in (0x0, 0x1, 0x1CEC56F4, 0x1FFFFFFF):
            for n in range(9):
                data = bytes(range(0xF0, 0xF0 + n))
                d = c.feed(c.encode(can_id, data))
                self.assertEqual(len(d), 1)
                self.assertEqual((d[0].kind, d[0].can_id, d[0].data), ("frame", can_id, data))
        with self.assertRaises(ValueError):
            c.encode(0x20000000, b"")
        with self.assertRaises(ValueError):
            c.encode(1, bytes(9))

    def test_fragmented_and_multiple(self):
        c = SlcanCodec()
        stream = c.encode(0x181056F4, b"\x14\x00\x9B\x0F\x01") + c.encode(0x1812F456, bytes(7)) + b"z\r"
        got = []
        for i in range(len(stream)):                       # one byte at a time
            got += c.feed(stream[i:i + 1])
        self.assertEqual([d.kind for d in got], ["frame", "frame", "ack"])
        got = c.feed(stream * 3)                           # many in one read
        self.assertEqual(sum(d.kind == "frame" for d in got), 6)

    def test_malformed(self):
        c = SlcanCodec()
        cases = [b"T1826F45G3010100\r", b"T1826F4569\r", b"T1826F456301\r", b"T1826F4563010100FF\r",
                 b"X123\r", b"T123\r", b"T" + b"0" * 80 + b"\r"]
        for raw in cases:
            d = c.feed(raw)
            self.assertEqual([x.kind for x in d], ["malformed"], raw)
        self.assertEqual(c.feed(b"t1238112233445566778\r")[0].kind, "ignored")   # standard id
        self.assertEqual(c.feed(b"\x07")[0].kind, "nack")
        # valid frame with the optional 16-bit timestamp, CR LF tolerated
        d = c.feed(b"T1826F4563010100ABCD\r\n")
        self.assertEqual((d[0].kind, d[0].data), ("frame", b"\x01\x01\x00"))
        # recovery after garbage
        d = c.feed(b"garbage\rT000000010\r")
        self.assertEqual([x.kind for x in d], ["malformed", "frame"])

    def test_project1_recorded_frames_roundtrip(self):
        c = SlcanCodec()
        frames = [(cid, data) for _, _, cid, data in load_trace()]
        self.assertGreater(len(frames), 200)
        out = c.feed(b"".join(c.encode(cid, data) for cid, data in frames))
        self.assertEqual([(d.can_id, d.data) for d in out], frames)

    def test_unknown_protocol_refused(self):
        with self.assertRaises(BridgeProtocolUnknown):
            make_codec("f103a")
        with self.assertRaises(BridgeProtocolUnknown):
            make_codec("nonsense")

    def test_sniff_analysis(self):
        raw = SlcanCodec().encode(0x1826F456, b"\x01\x01\x00") * 3 + b"junk\r"
        r = analyse(raw)
        self.assertEqual(r["slcan"], {"frames": 3, "malformed": 1, "chm_seen": True})
        self.assertFalse(analyse(bytes(range(256)))["slcan"]["chm_seen"])


class TestTransport(unittest.TestCase):
    def test_send_and_receive(self):
        t, ser, clk = mk(log_path=None)
        t.send(Frame(0x182756F4, b"\x19\x00"))
        self.assertEqual(bytes(ser.tx), b"T182756F421900\r")
        ser.rx_chunks += [b"T1826F4563", b"010100\rT1801F4568", b"00040302", b"01FFFFFF\r"]
        clk.t = 42
        got = []
        for _ in range(4):
            got += t.poll()
        self.assertEqual([(f.can_id, f.data) for f in got],
                         [(0x1826F456, b"\x01\x01\x00"), (0x1801F456, bytes.fromhex("0004030201FFFFFF"))])
        self.assertTrue(all(f.t_ms == 42 for f in got))
        self.assertEqual(t.stats["rx_frames"], 2)
        self.assertEqual(t.stats["tx_frames"], 1)

    def test_bounded_buffer(self):
        t, ser, _ = mk(rx_limit=5)
        ser.rx_chunks.append(SlcanCodec().encode(0x1826F456, b"\x01") * 12)
        t.pump()
        self.assertEqual(len(t.rx), 5)
        self.assertEqual(t.stats["rx_overflow"], 7)

    def test_malformed_counted(self):
        t, ser, _ = mk()
        ser.rx_chunks.append(b"T1826F45\rT1826F4563010100\rQQ\r")
        f = t.poll()
        self.assertEqual(len(f), 1)
        self.assertEqual(t.stats["malformed"], 2)
        self.assertEqual(len(t.malformed), 2)

    def test_receive_timeout(self):
        t, _, clk = mk()
        self.assertIsNone(t.recv(50))
        self.assertGreaterEqual(clk.t, 50)
        self.assertIsNone(t.silent_for_ms())

    def test_connection_failures(self):
        with self.assertRaises(BridgeConnectionError):
            F103BridgeTransport(port=None)
        with self.assertRaises(BridgeConnectionError):
            F103BridgeTransport(port="/dev/does-not-exist-p3")
        t, ser, _ = mk(MockSerial(fail_write=True))
        with self.assertRaises(BridgeConnectionError):
            t.send(Frame(0x1, b""))
        t, ser, _ = mk(MockSerial(fail_read=True))
        with self.assertRaises(BridgeConnectionError):
            t.poll()

    def test_open_sequence_and_log(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "can.log")
            t, ser, clk = mk(codec=SlcanCodec(setup=True), log_path=p)
            self.assertEqual(bytes(ser.tx), b"C\rS5\rO\r")
            clk.t = 1500
            t.send(Frame(0x181056F4, b"\x14\x00"))
            ser.rx_chunks.append(b"T1812F4567140000000000FD\r")
            t.poll()
            t.close()
            with open(p) as fh:
                lines = fh.read().splitlines()
        self.assertEqual(lines[0], "(00000001.500) TX 181056F4#1400")
        self.assertEqual(lines[1], "(00000001.500) RX 1812F456#140000000000FD")


class MockBridge:
    """Stands in for F103 A: SLCAN on the serial side, the SIL charger on the CAN side."""

    def __init__(self, sil):
        self.sil = sil
        self.codec = SlcanCodec()
        self.ser = MockSerial()
        self.forwarded = 0

    def step(self, ms):
        for d in self.codec.feed(bytes(self.ser.tx)):
            if d.kind == "frame":
                self.sil.send(Frame(d.can_id, d.data))
                self.forwarded += 1
        self.ser.tx.clear()
        self.sil.advance(ms)
        for f in self.sil.poll():
            self.ser.rx_chunks.append(self.codec.encode(f.can_id, f.data))


@unittest.skipUnless(os.path.isfile(SIL), "build/host/p3_sil not built (tools/build.sh)")
class TestBridgeEndToEndSil(unittest.TestCase):
    def test_vehicle_session_through_bridge(self):
        from pc.diagnostics.serial_client import SilDiag
        from pc.transport.sil import SilTransport
        from pc.vehicle.protocol import Demand, VehicleParams
        from pc.vehicle.simulator import VehicleSimulator
        from pc.vehicle.state_machine import Vehicle
        sil = SilTransport(SIL)
        try:
            br = MockBridge(sil)
            t = F103BridgeTransport(serial_obj=br.ser, clock_ms=sil.now_ms, sleep_ms=br.step)
            sim = VehicleSimulator(t, VehicleParams(), Demand(2000, 500, 1))
            diag_sim = VehicleSimulator(sil, VehicleParams(), Demand(2000, 500, 1))   # diag path only
            diag = SilDiag(diag_sim)
            diag_sim.step = sim.step                       # time advances through the bridge path
            self.assertTrue(diag.command("ARM 2000").ok)
            self.assertTrue(sim.run_until(lambda: sim.v.state == Vehicle.CHARGING, 5000))
            sim.step(800)
            self.assertEqual(sil.state()["ad_state"], "RUNNING")
            ccs = sim.v.rec.ccs[-1][1]
            self.assertEqual((ccs["voltage_mv"], ccs["current_ma"]), (2000, 200))
            sim.v.request_stop()
            self.assertTrue(sim.run_until(lambda: sim.v.state == Vehicle.END, 5000))
            self.assertEqual(sil.state()["moe"], "0")
            self.assertEqual(t.stats["malformed"], 0)
            self.assertGreater(t.stats["rx_frames"], 30)
            self.assertGreater(br.forwarded, 30)
        finally:
            sil.close()


if __name__ == "__main__":
    unittest.main()
