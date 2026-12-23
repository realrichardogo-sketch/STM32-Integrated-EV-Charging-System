# F103 A bridge integration (vehicle link PC <-> CAN)

**STATUS 2026-12-22: not developed further (owner decision).** The project uses the original
three-board bench with F103 A as a passive transceiver (MCU in reset) and F103 B as the vehicle
(docs/F103B_VEHICLE.md). The transport, codec, tests and tools below are kept for future use.

## 1 Findings (TASK 1)

| Question | Finding | Label |
|---|---|---|
| F103 A bridge firmware source | **Not found** in `~/projects` or `~/project_backups`. Every F103 project there (`Project1_F103B_Receiver_CubeMX`, STEP 06.3 sender, `f103_oneshot_trigger`) uses only HSE, SWD and bxCAN PB8/PB9; no USART code exists for any F103. All Project 1 records describe F103 A as a passive transceiver carrier with its MCU held in reset (SW2). The firmware is presumably on the Windows drive (`/mnt/d`, not readable from the sandbox) | VERIFIED (search) / UNKNOWN (bridge) |
| PC interface, baud, framing, CRC/ack, error handling | not determinable from any accessible file | UNKNOWN |
| Existing Python bridge utilities | none (the only Python serial code is Project 3's) | VERIFIED |
| Verified bridge protocol examples | none available | UNKNOWN |

The owner reports a physically verified bidirectional bridge. Its protocol must be supplied or
captured (section 4); **no protocol was invented**. The transport is protocol-independent; the only
codec implemented is the existing public Lawicel/SLCAN ASCII protocol, marked
`verified_for_f103a = False`. Step 1 of the hardware workflow decides whether it matches.

## 2 Software

| File | Content |
|---|---|
| `pc/transport/f103_bridge.py` | `F103BridgeTransport`: pyserial port (device, baud configurable), codec plug-in, bounded RX buffer (default 2048 frames, overflow counted), `recv(timeout)`, malformed records counted and kept (last 32), `BridgeConnectionError` on open/read/write failure, timestamped CAN log `(sss.mmm) RX|TX ID#DATA`, statistics |
| `pc/transport/bridge_codec.py` | `BridgeCodec` interface; `SlcanCodec` ('T' + 8 hex id + DLC + data + CR; z/Z/CR acks, BEL nack, optional timestamp, 't'/'r' ignored, overlong / bad hex / bad length -> malformed); `F103aCodec` placeholder that refuses to run |
| `pc/bridge_sniff.py` | READ-ONLY capture of the bridge stream + decode analysis per codec (writes nothing) |
| `pc/hw_tests.py`, `tools/test_hardware.sh` | vehicle link selectable (`--vehicle-link f103|socketcan`), separate `--bridge-port` and `--diag-port`, 4-step workflow |
| `pc/tests/test_f103_bridge.py` | 14 tests (below) |

Adding the real protocol: subclass `BridgeCodec` (`encode`, `feed`, optional `open_sequence`) in
`bridge_codec.py`, register it in `CODECS`, add the owner's captured byte streams as test vectors,
set `verified_for_f103a = True` only after HW-B01 passes with it.

## 3 Tests (mocked serial port, executed)

SLCAN examples (`T12ABCDEF2A1A2\r` etc.); 29-bit ids 0 .. 0x1FFFFFFF; DLC 0-8 round trip; DLC 9 /
id > 29 bit rejected; byte-by-byte fragmentation; many frames per read; 7 malformed patterns +
recovery; ignored standard frames; NACK; bounded buffer overflow; receive timeout; open / read /
write failures; open sequence and log format; all 233 frames of the Project 1 recorded session
(trace_post normal0) encoded and decoded identically; sniff analysis; **end to end**: Python
vehicle -> F103BridgeTransport -> mock serial -> mock bridge -> real Project 3 charger (SIL,
simulated converter): handshake, ARM, 2.0 V charging, CCS 2.0 V / 0.2 A, vehicle stop, END, output off.

## 4 Owner input needed to close the protocol question

Either (a) the F103 A bridge project (source or `.ioc` + `main.c`, from the Windows drive), or
(b) a capture on the bench with the G474 running p3_fw (CHM `1826F456 01 01 00` every 250 ms):
```sh
python3 -m pc.bridge_sniff --port /dev/ttyUSB0 --baud 115200 --seconds 3 --out results/bridge_capture.bin
```
plus one PC -> CAN example (the bytes the existing tool sends for a known frame). If the capture
decodes as SLCAN (`codec slcan: ... chm_seen: True`), HW-B01 can run with `--bridge-protocol slcan`.

## 5 Wiring (see HARDWARE_HANDOVER.md section 1 for the full table)

**Conflict in the recorded STEP 07 topology:** the G474 PA12 (TX) / PA11 (RX) drive the TXD / RXD of
the PD1050S on the F103 A board, nets shared with the F103 A MCU PB9 / PB8. If F103 A now runs a
bridge on its bxCAN, two push-pull outputs (G474 PA12 and F103 A PB9) drive one TXD net. The G474
must have its own transceiver; the bridge must own the F103 A transceiver. How the owner's
verified bridge set-up was wired is not recorded and must be confirmed before power-up.
