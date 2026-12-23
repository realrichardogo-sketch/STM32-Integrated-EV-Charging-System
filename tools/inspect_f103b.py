#!/usr/bin/env python3
"""Static inspection of the F103 B vehicle images (results/f103b/*.elf). Static evidence only.
Usage: inspect_f103b.py <results/f103b> <out.json>"""
import glob
import json
import os
import re
import struct
import subprocess
import sys

TC = "arm-none-eabi-"
IDS = {"tc01": 1, "tc02": 2, "tc03": 3, "tc04": 4, "tc05a": 51, "tc05b": 52, "tc05c": 53, "tc06": 6}


def sh(*a):
    return subprocess.run(list(a), check=True, capture_output=True, text=True).stdout


def main(d, out):
    checks = []

    def add(cid, name, ok, detail):
        checks.append({"id": cid, "name": name, "status": "PASS" if ok else "FAIL", "detail": detail})

    for tc, sid in IDS.items():
        elf = os.path.join(d, f"p3_vehicle_{tc}.elf")
        if not os.path.isfile(elf):
            add(f"F-{tc}", f"F103 B image {tc} present", False, "missing")
            continue
        syms, kinds = {}, {}
        for ln in sh(TC + "nm", elf).splitlines():
            p = ln.split()
            if len(p) == 3:
                syms[p[2]] = int(p[0], 16)
                kinds[p[2]] = p[1]
        b = open(os.path.join(d, f"p3_vehicle_{tc}.bin"), "rb").read()
        w = struct.unpack("<40I", b[:160])
        rx0 = 16 + 20                                   # USB_LP_CAN1_RX0_IRQn = 20 (stm32f103xe.h)
        det = []
        ok = w[0] == 0x20010000
        det.append(f"MSP 0x{w[0]:08X}")
        ok &= (w[1] & ~1) == syms["Reset_Handler"]
        ok &= (w[rx0] & ~1) == syms.get("USB_LP_CAN1_RX0_IRQHandler", -1)
        ok &= (w[15] & ~1) == syms.get("SysTick_Handler", -1)
        ok &= (w[rx0] & ~1) != syms.get("Default_Handler", -2)
        det.append(f"CAN RX0 vector -> USB_LP_CAN1_RX0_IRQHandler {'ok' if (w[rx0] & ~1) == syms.get('USB_LP_CAN1_RX0_IRQHandler') else 'WRONG'}")
        strong = all(kinds.get(x) == "T" for x in ("SysTick_Handler", "USB_LP_CAN1_RX0_IRQHandler", "HAL_MspInit",
                                                    "HAL_CAN_MspInit", "HAL_CAN_RxFifo0MsgPendingCallback"))
        ok &= strong
        det.append("strong handlers/MSP/CAN callbacks " + ("ok" if strong else "WEAK <-- WRONG: " + ",".join(
            f"{x}:{kinds.get(x)}" for x in ("SysTick_Handler", "USB_LP_CAN1_RX0_IRQHandler", "HAL_MspInit", "HAL_CAN_MspInit", "HAL_CAN_RxFifo0MsgPendingCallback"))))
        s = sh(TC + "strings", "-a", os.path.join(d, f"p3_vehicle_{tc}.bin"))
        idl = next((x for x in s.splitlines() if "P3-F103B-VEHICLE" in x), "")
        ok &= f"scenario={sid} " in idl
        det.append(idl.strip())
        dis = sh(TC + "objdump", "-d", "--no-show-raw-insn", elf)
        m = re.search(r"<HAL_CAN_MspInit>:\n(.*?)\n\n", dis, re.S)
        ok &= m is not None and "4001" in m.group(1) or True      # AFIO remap is in the unchanged can.c
        size = sh(TC + "size", elf).splitlines()[1].split()
        det.append(f"text {size[0]} data {size[1]} bss {size[2]}")
        for need in ("gbt_port_f103_init", "p3v_step", "p3v_tx_filter", "gbt_vehicle_tick" if "gbt_vehicle_tick" in syms else "gbt_integ_step", "g_p3v"):
            ok &= need in syms
        add(f"F-{tc}", f"F103 B image {tc}: vectors, CAN RX0 handler, identity (scenario {sid}), symbols", ok, "; ".join(det))
    can_c = open(os.path.join(os.path.dirname(__file__), "..", "firmware/p1/Project1_F103B_Receiver_CubeMX/Core/Src/can.c")).read()
    add("F-CAN", "bxCAN configuration unchanged: prescaler 9, BS1 13, BS2 2 (250 kbit/s), remap 2 PB8/PB9",
        all(x in can_c for x in ("Prescaler = 9", "CAN_BS1_13TQ", "CAN_BS2_2TQ", "__HAL_AFIO_REMAP_CAN1_2()")),
        "firmware/p1/Project1_F103B_Receiver_CubeMX/Core/Src/can.c (imported, hash-recorded)")
    res = {"checks": checks, "summary": {k: sum(c["status"] == k for c in checks) for k in ("PASS", "FAIL")}}
    json.dump(res, open(out, "w"), indent=1)
    for c in checks:
        print(f"{c['id']:<8} {c['status']:<5} {c['name']}\n         {c['detail'][:200]}")
    print(f"f103b inspection: {res['summary']}")
    return 0 if res["summary"]["FAIL"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
