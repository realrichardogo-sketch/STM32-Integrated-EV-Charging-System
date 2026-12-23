"""GB/T 27930 (System A, classical CAN 29-bit, J1939-style) message layer of the vehicle simulator.

Independent Python implementation of the message subset used by the Project 1 charger. Field
layouts follow the GB/T 27930 message tables as implemented in this subset; they are CHECKED
against frames recorded from the Project 1 SIL (tests/reference/p1/trace_post.txt) by
pc/tests/test_protocol_vectors.py, not against the charger C code. Clause numbers of the
standard are deliberately not cited here (not verified in this project).

Scaling: voltage 0.1 V/bit; current 0.1 A/bit with -400 A offset (raw 4000 = 0 A, a charging
current is a negative physical value, so raw = 4000 - magnitude); temperature 1 degC/bit, -50.
"""
from __future__ import annotations

from dataclasses import dataclass

CHARGER_SA = 0x56
VEHICLE_SA = 0xF4

# PGN (PDU1, PS = destination) and default priority
PGN = {
    "CHM": (0x2600, 6), "BHM": (0x2700, 6), "CRM": (0x0100, 6), "BRM": (0x0200, 7),
    "BCP": (0x0600, 7), "CML": (0x0800, 6), "BRO": (0x0900, 4), "CRO": (0x0A00, 4),
    "BCL": (0x1000, 6), "BCS": (0x1100, 7), "CCS": (0x1200, 6), "BSM": (0x1300, 6),
    "BST": (0x1900, 4), "CST": (0x1A00, 4), "BSD": (0x1C00, 6), "CSD": (0x1D00, 6),
    "BEM": (0x1E00, 2), "CEM": (0x1F00, 2),
    "TP_CM": (0xEC00, 7), "TP_DT": (0xEB00, 7),
}
PGN_NAME = {v[0]: k for k, v in PGN.items()}

TP_RTS, TP_CTS, TP_EOM, TP_ABORT = 0x10, 0x11, 0x13, 0xFF
CURRENT_RAW_0A = 4000


def make_id(name: str, sa: int = VEHICLE_SA, da: int = CHARGER_SA, prio: int | None = None) -> int:
    pgn, p = PGN[name]
    p = p if prio is None else prio
    return (p << 26) | (((pgn >> 8) & 0xFF) << 16) | (da << 8) | sa


def parse_id(can_id: int) -> tuple[int, int, int, int]:
    """-> (priority, pgn, da, sa) for PDU1 identifiers."""
    return (can_id >> 26) & 0x7, ((can_id >> 16) & 0xFF) << 8, (can_id >> 8) & 0xFF, can_id & 0xFF


def msg_name(can_id: int) -> str | None:
    _, pgn, da, sa = parse_id(can_id)
    return PGN_NAME.get(pgn)


def u16(v: int) -> bytes:
    return int(v & 0xFFFF).to_bytes(2, "little")


def v_raw(mv: int) -> int:
    return max(0, min(0xFFFF, mv // 100))


def i_raw(ma: int) -> int:
    """Current magnitude (mA, >= 0) -> raw. 0.1 A steps, truncated as the vehicle side."""
    return max(0, CURRENT_RAW_0A - min(CURRENT_RAW_0A, ma // 100))


def i_ma(raw: int) -> int:
    return (CURRENT_RAW_0A - raw) * 100


# ---- Vehicle parameters -------------------------------------------------------------------------
@dataclass
class VehicleParams:
    max_charge_voltage_mv: int = 2500      # BHM / BCP
    battery_type: int = 0x03
    rated_capacity_mah: int = 1000
    rated_voltage_mv: int = 2000
    max_cell_voltage_mv: int = 2500
    max_charge_current_ma: int = 500
    nominal_energy_wh: int = 100
    max_cell_temp_c: int = 50
    soc_permille: int = 500
    present_voltage_mv: int = 2000


@dataclass
class Demand:
    voltage_mv: int = 2000
    current_ma: int = 500
    mode: int = 0x01                      # 0x01 CV, 0x02 CC


# ---- Encoders (vehicle -> charger) -------------------------------------------------------------
def enc_bhm(p: VehicleParams) -> bytes:
    return u16(v_raw(p.max_charge_voltage_mv))


def enc_brm(p: VehicleParams) -> bytes:
    """49 bytes: version 1.1.0, type, capacity 0.1 Ah, rated voltage 0.1 V, optional fields absent (0xFF)."""
    b = bytes([0x01, 0x01, 0x00, p.battery_type]) + u16(p.rated_capacity_mah // 100) + u16(v_raw(p.rated_voltage_mv))
    return b + b"\xFF" * (49 - len(b))


def enc_bcp(p: VehicleParams) -> bytes:
    return (u16(p.max_cell_voltage_mv // 10) + u16(i_raw(p.max_charge_current_ma)) +
            u16(p.nominal_energy_wh // 100) + u16(v_raw(p.max_charge_voltage_mv)) +
            bytes([max(0, min(255, p.max_cell_temp_c + 50))]) + u16(p.soc_permille) +
            u16(v_raw(p.present_voltage_mv)))


def enc_bro(ready: bool) -> bytes:
    return bytes([0xAA if ready else 0x00])


def enc_bcl(d: Demand) -> bytes:
    return u16(v_raw(d.voltage_mv)) + u16(i_raw(d.current_ma)) + bytes([d.mode])


def enc_bcs(voltage_mv: int, current_ma: int, max_cell_mv: int, soc_pct: int, remaining_min: int = 0) -> bytes:
    cell = (max_cell_mv // 10) & 0x0FFF               # group number 0 in bits 13-16
    return u16(v_raw(voltage_mv)) + u16(i_raw(current_ma)) + u16(cell) + bytes([soc_pct]) + u16(remaining_min)


def enc_bsm(max_temp_c: int = 25, min_temp_c: int = 20, permit: bool = True) -> bytes:
    """Status pairs all 00 (normal); charge permit (last pair) 01 at byte 7 bits 5-6; bits 7-8 reserved = 1."""
    b7 = 0xC0 | ((0x01 if permit else 0x00) << 4)
    return bytes([0x00, max_temp_c + 50, 0x00, min_temp_c + 50, 0x01, 0x00, b7])


def enc_bst(reason_index: int = 0) -> bytes:
    """Byte 1: four 2-bit stop-reason pairs, the selected one = 01 (index 0 = bits 1-2: required SOC
    reached, as the reference trace; index 3 = bits 7-8: answer to a charger stop (CST), as the
    reference trace); bytes 2-3 fault pairs 00; byte 4 error pairs 00, reserved bits 7-8 = 1."""
    return bytes([0x01 << (2 * reason_index), 0x00, 0x00, 0xC0])


def enc_bsd(soc_pct: int, min_cell_mv: int, max_cell_mv: int, min_temp_c: int, max_temp_c: int) -> bytes:
    return bytes([soc_pct]) + u16(min_cell_mv // 10) + u16(max_cell_mv // 10) + bytes([min_temp_c + 50, max_temp_c + 50])


def enc_tp_rts(size: int, packets: int, pgn: int) -> bytes:
    return bytes([TP_RTS]) + u16(size) + bytes([packets, 0xFF]) + pgn.to_bytes(3, "little")


def enc_tp_dt(seq: int, chunk: bytes) -> bytes:
    return bytes([seq]) + chunk.ljust(7, b"\xFF")


def enc_tp_abort(reason: int, pgn: int) -> bytes:
    return bytes([TP_ABORT, reason, 0xFF, 0xFF, 0xFF]) + pgn.to_bytes(3, "little")


# ---- Decoders (charger -> vehicle) -------------------------------------------------------------
def dec_crm(d: bytes) -> dict:
    return {"result": d[0], "charger_number": int.from_bytes(d[1:5], "little")}


def dec_cml(d: bytes) -> dict:
    return {"max_voltage_mv": int.from_bytes(d[0:2], "little") * 100,
            "min_voltage_mv": int.from_bytes(d[2:4], "little") * 100,
            "max_current_ma": i_ma(int.from_bytes(d[4:6], "little")),
            "min_current_ma": i_ma(int.from_bytes(d[6:8], "little"))}


def dec_cro(d: bytes) -> dict:
    return {"ready": d[0] == 0xAA, "raw": d[0]}


def dec_ccs(d: bytes) -> dict:
    raw_i = int.from_bytes(d[2:4], "little")
    return {"voltage_mv": int.from_bytes(d[0:2], "little") * 100, "current_raw": raw_i,
            "current_ma": i_ma(raw_i), "charge_time_min": int.from_bytes(d[4:6], "little"),
            "permit": d[6] & 0x03}


def dec_stop(d: bytes) -> dict:
    """CST / BST: four 2-bit reason codes in byte 1 (index 0 = bits 1-2)."""
    return {"reason": [(d[0] >> (2 * i)) & 3 for i in range(4)], "fault": d[1:3].hex(),
            "error": [(d[3] >> (2 * i)) & 3 for i in range(3)], "raw": d.hex()}


def dec_csd(d: bytes) -> dict:
    return {"charge_time_min": int.from_bytes(d[0:2], "little"),
            "energy_raw": int.from_bytes(d[2:4], "little"),
            "charger_number": int.from_bytes(d[4:8], "little")}


CEM_FIELDS = {"BRM": (0, 0), "BCP": (1, 0), "BRO": (1, 2), "BCS": (2, 0), "BCL": (2, 2),
              "BST": (2, 4), "BSD": (3, 0), "BSM": (3, 2)}   # (byte index, bit shift)
"""CEM 2-bit timeout codes (01 = timeout). Positions as used by the Project 1 subset
(SharedCore gbt_codec_ext.c k_cem_pos); NOT independently verified against the standard text."""


def dec_cem(d: bytes) -> dict:
    out = {k: (d[b] >> s) & 3 for k, (b, s) in CEM_FIELDS.items()}
    out["raw"] = d.hex()
    return out
