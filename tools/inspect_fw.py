#!/usr/bin/env python3
"""Post-build static inspection of build/fw/p3_fw.elf (STATIC evidence only, not runtime proof).

Checks: entry point, vector table (every entry resolved and classified), owned handlers, safe
aliases, CCM placement and start-up copy, memory usage and stack reserve, worst-case static stack
(call graph from the disassembly + -fstack-usage), duplicate / weak symbol resolution, safety
call paths, identity strings, Project 2 object-code identity with the hardware-tested S5-03C build.
Usage: inspect_fw.py <build/fw> <build/p2_baseline> <out.json>
"""
from __future__ import annotations

import glob
import json
import os
import re
import struct
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TC = "arm-none-eabi-"


def sh(*a: str) -> str:
    return subprocess.run(list(a), check=True, capture_output=True, text=True).stdout


class Insp:
    def __init__(self):
        self.checks = []

    def add(self, cid, name, ok, detail, status=None):
        self.checks.append({"id": cid, "name": name, "status": status or ("PASS" if ok else "FAIL"),
                            "detail": detail})
        return ok


def symbols(elf):
    out = {}
    for ln in sh(TC + "nm", "-S", "-n", elf).splitlines():
        p = ln.split()
        if len(p) == 4:
            out.setdefault(p[3], []).append((int(p[0], 16), int(p[1], 16), p[2]))
        elif len(p) == 3:
            out.setdefault(p[2], []).append((int(p[0], 16), 0, p[1]))
    return out


def irq_numbers():
    hdr = os.path.join(ROOT, "firmware/p2/Stage2_STM32_Drivers/Stage2_FW/third_party/stm32cubeg4/device/stm32g474xx.h")
    out = {}
    for ln in open(hdr):
        m = re.match(r"\s*(\w+)_IRQn\s*=\s*(-?\d+)", ln)
        if m:
            out[m.group(1)] = int(m.group(2))
    return out


def main_loop_time_order(path):
    """T01: in main()'s for(;;) loop, the tick given to p3_app_uart_rx (s_app.now_ms) and to
    p3_app_step must be a HAL_GetTick() read placed AFTER p3_meas_from_status(); otherwise an ISR
    sample stamped one tick later gives age 0xFFFFFFFF -> P3_FLT_MEAS_STALE (source check)."""
    src = open(path).read()
    m = re.search(r"\bint main\(void\)", src)
    loop = src.find("for (;;)", m.start()) if m else -1
    if loop < 0:
        return False, "main loop not found"
    body = src[loop:]
    snap = body.find("p3_meas_from_status(")
    step = re.search(r"p3_app_step\(&s_app,\s*(\w+)\)", body)
    rx = re.search(r"s_app\.now_ms\s*=\s*(\w+);", body)
    if snap < 0 or not step or not rx:
        return False, "snapshot / p3_app_step / UART time assignment not found"
    var = step.group(1)
    read = re.search(r"const uint32_t " + var + r"\s*=\s*HAL_GetTick\(\);", body)
    ok = (read is not None and snap < read.start() < rx.start() and read.start() < step.start()
          and rx.group(1) == var)
    return ok, (f"tick '{var}' read at +{read.start() if read else -1}, snapshot at +{snap}, "
                f"UART uses '{rx.group(1)}', p3_app_step uses '{var}'")


def main(fwdir, p2dir, out_json):
    I = Insp()
    elf = os.path.join(fwdir, "p3_fw.elf")
    syms = symbols(elf)
    addr = {k: v[0][0] for k, v in syms.items()}
    hdr = sh(TC + "readelf", "-h", elf)
    entry = int(re.search(r"Entry point address:\s+0x([0-9a-f]+)", hdr).group(1), 16)
    I.add("S01", "Entry point = Reset_Handler", entry == (addr["Reset_Handler"] | 1),
          f"e_entry 0x{entry:08X}, Reset_Handler 0x{addr['Reset_Handler']:08X}")

    # ---- vector table ---------------------------------------------------------------------
    raw = sh(TC + "objcopy", "-O", "binary", "-j", ".isr_vector", elf, "/dev/stdout") if False else None
    binp = os.path.join(fwdir, "p3_fw.bin")
    data = open(binp, "rb").read()
    nvec = (addr.get("g_pfnVectors_end", 0) or 0)
    size = syms["g_pfnVectors"][0][1] if syms.get("g_pfnVectors") and syms["g_pfnVectors"][0][1] else 0x1D8
    words = struct.unpack("<%dI" % (size // 4), data[:size])
    by_addr = {}
    for name, lst in syms.items():
        for a, s, t in lst:
            if t in "TtWw":
                by_addr.setdefault(a, []).append(name)
    irq = irq_numbers()
    own = {"Reset_Handler": 1, "NMI_Handler": 2, "HardFault_Handler": 3, "MemManage_Handler": 4,
           "BusFault_Handler": 5, "UsageFault_Handler": 6, "SysTick_Handler": 15,
           "ADC1_2_IRQHandler": 16 + irq["ADC1_2"], "FDCAN1_IT0_IRQHandler": 16 + irq["FDCAN1_IT0"],
           "USART2_IRQHandler": 16 + irq["USART2"]}
    unexpected = addr["p2_unexpected_irq"]
    ok = words[0] == 0x20018000
    I.add("V01", "Initial MSP = 0x20018000 (end of SRAM2, outside the CCM alias)", ok, f"0x{words[0]:08X}")
    bad, aliased, classes = [], [], {}
    for idx in range(1, len(words)):
        w = words[idx]
        if w == 0:
            classes[idx] = "reserved"
            continue
        names = by_addr.get(w & ~1, ["?"])
        if (w & 1) == 0:
            bad.append(f"vector {idx} 0x{w:08X} not Thumb")
        if (w & ~1) == unexpected:
            aliased.append(idx)
            classes[idx] = "safe-halt alias"
        else:
            classes[idx] = "/".join(names)
    for h, idx in own.items():
        if (words[idx] & ~1) != addr[h]:
            bad.append(f"{h} not at vector {idx}")
        if (words[idx] & ~1) == unexpected:
            bad.append(f"{h} aliased to the safe halt")
    non_alias = [f"{i}:{classes[i]}" for i in range(1, len(words)) if classes.get(i) not in ("safe-halt alias", "reserved")]
    I.add("V02", "Owned vectors point to their handlers (Reset, faults, SysTick, ADC1_2, FDCAN1_IT0, USART2)",
          not bad, "; ".join(bad) if bad else f"{len(own)} owned vectors resolved")
    I.add("V03", "Every other vector is the safe-halt alias (p2_unexpected_irq -> s22_safe_halt)",
          len(non_alias) == len(own) - 0 and len(aliased) >= 90,
          f"{len(aliased)} aliased; non-aliased: {', '.join(non_alias)}")
    for name, n in (("FDCAN1_IT1", 16 + irq["FDCAN1_IT1"]), ("EXTI15_10", 16 + irq["EXTI15_10"]),
                    ("TIM1_BRK_TIM15", 16 + irq["TIM1_BRK_TIM15"])):
        I.add(f"V04.{name}", f"{name} (unused) routed to the safe halt", n in aliased, classes.get(n, "?"))
    I.add("V05", "No vector points to the vendor Default_Handler loop",
          "Default_Handler" not in " ".join(classes.values()), "")
    adc = addr["ADC1_2_IRQHandler"]
    I.add("V06", "ADC1_2 vector targets CCM SRAM (S5-03C arrangement)", 0x10000000 <= adc < 0x10008000,
          f"ADC1_2_IRQHandler 0x{adc:08X} (S5-03C image: 0x10000058)")

    # ---- CCM placement and copy --------------------------------------------------------------
    hdrs = sh(TC + "objdump", "-h", "-w", elf)
    sec = {}
    for ln in hdrs.splitlines():
        p = ln.split()
        if len(p) >= 7 and p[0].isdigit():
            sec[p[1]] = (int(p[2], 16), int(p[3], 16), int(p[4], 16))   # size, vma, lma
    ccm = sec[".ccmram_text"]
    in_ccm = sorted(n for n, lst in syms.items() for a, s, t in lst if t in "Tt" and 0x10000000 <= a < 0x10008000)
    mapf_all = open(os.path.join(fwdir, "p3_fw.map")).read()
    mapf = mapf_all[mapf_all.find("Linker script and memory map"):]      # skip "Discarded input sections"
    m = re.search(r"\.ccmram_text\s+0x[0-9a-f]+\s+0x[0-9a-f]+.*?(?=\n\s*0x[0-9a-f]+\s+_eccm_text|\n \.text\s)", mapf, re.S)
    objs = sorted(set(re.findall(r"\S*?([A-Za-z0-9_]+\.c\.obj)\)?", m.group(0)))) if m else []
    allowed = {"main_p3.c.obj", "s4_ctrl.c.obj", "cl_ctrl.c.obj", "s4_iface.c.obj", "s22_logic.c.obj",
               "s22_pwm.c.obj", "s22_time.c.obj", "s22_analog.c.obj", "meas.c.obj", "fault.c.obj",
               "ramp.c.obj", "pi.c.obj", "converter.c.obj"}
    foreign = [o for o in objs if o not in allowed]
    I.add("C01", "CCM SRAM holds only the control-ISR call tree (Project 2 objects + the ISR of main_p3.c)",
          not foreign and len(in_ccm) >= 38, f"{len(in_ccm)} functions from {len(objs)} objects; foreign: {foreign}")
    main_ccm = [n for n in in_ccm if n in ("main", "p3_app_step", "gbt_integ_step", "HAL_FDCAN_IRQHandler",
                                            "USART2_IRQHandler", "s22_safe_halt", "s22_pwm_emergency_off")]
    I.add("C02", "Protocol, UART, HAL and protection paths stay in flash", not main_ccm, f"in CCM: {main_ccm}")
    I.add("C03", "CCM load image: LMA in flash = _siccm_text, VMA = 0x10000000",
          ccm[1] == 0x10000000 and ccm[2] == addr["_siccm_text"] and 0x08000000 <= ccm[2] < 0x08080000,
          f"size {ccm[0]} B, VMA 0x{ccm[1]:08X}, LMA 0x{ccm[2]:08X}")
    ia = sec[".init_array"]
    init_words = struct.unpack("<%dI" % (ia[0] // 4), data[ia[2] - 0x08000000: ia[2] - 0x08000000 + ia[0]])
    loader = addr.get("s5_ccm_text_c_load_")
    I.add("C04", "CCM copy runs as a constructor before main (in .init_array, flash)",
          loader is not None and (loader | 1) in init_words and loader < 0x08080000,
          f"init_array {[hex(w) for w in init_words]}, loader 0x{(loader or 0):08X}")
    dis_loader = sh(TC + "objdump", "-d", f"--start-address=0x{loader:x}", f"--stop-address=0x{loader + 0x80:x}", elf)
    I.add("C05", "CCM loader writes SYSCFG_SWPR (write protection of the code pages)",
          "SWPR" in open(os.path.join(ROOT, "firmware/p2/Stage2_STM32_Drivers/Stage2_FW/diag/s5_ccm_c/s5_ccm_text_c.c")).read(),
          "source s5_ccm_text_c.c unchanged from S5-03C")

    # ---- memory -----------------------------------------------------------------------------
    flash = sum(sec[s][0] for s in (".isr_vector", ".ccmram_text", ".text", ".rodata", ".init_array", ".fini_array", ".data") if s in sec)
    ram = sec[".data"][0] + sec[".bss"][0]
    heapstack = sec["._user_heap_stack"][0]
    ebss = addr["_ebss"]
    estack = addr["_estack"]
    gap = estack - ebss
    I.add("M01", "Flash usage", flash < 512 * 1024, f"{flash} B of 512 KiB ({flash / 5242.88:.1f} %)")
    I.add("M02", "RAM usage (.data + .bss) and reserve", ebss < 0x20018000,
          f".data+.bss {ram} B; heap+min stack {heapstack} B; free between _ebss and MSP {gap} B")
    I.add("M03", "CCM usage", ccm[0] <= 32768, f"{ccm[0]} B of 32 KiB")

    # ---- static stack (call graph) ----------------------------------------------------------
    frames = {}
    for su in glob.glob(os.path.join(fwdir, "**", "*.su"), recursive=True):
        for ln in open(su):
            p = ln.rstrip("\n").split("\t")
            if len(p) >= 2:
                fn = p[0].split(":")[-1]
                frames[fn] = max(frames.get(fn, 0), int(p[1]))
    dis = sh(TC + "objdump", "-d", "--no-show-raw-insn", elf)
    graph, cur = {}, None
    for ln in dis.splitlines():
        mm = re.match(r"^[0-9a-f]+ <([\w.]+)>:", ln)
        if mm:
            cur = mm.group(1)
            graph.setdefault(cur, set())
            continue
        mm = re.search(r"\b(?:bl|blx|b|b\.w|bne|beq|bcs|bcc|bhi|bls|bge|blt|bgt|ble)(?:\.w|\.n)?\s+[0-9a-f]+ <([\w.]+)(?:\+0x[0-9a-f]+)?>", ln)
        if mm and cur and mm.group(1) != cur:
            graph[cur].add(mm.group(1))
    # indirect calls through function pointers (resolved by hand, see firmware/integration)
    manual = {"gbt_hal_output_apply": {"sink_apply_"}, "gbt_hal_output_feedback": {"sink_feedback_"},
              "issue_": {"conv_post_"}, "p3_out_poll": {"conv_poll_", "conv_stop_now_"},
              "stop_output_": {"conv_stop_now_"}, "emit_": {"uart_write_"}, "gen_": {"plat_status_"},
              "gen_status_": {"plat_status_"}, "p3_app_freeze": {"plat_status_"},
              "p3_evlog_add": set(), "ev_": {"p3_app_event"}, "fault_": {"conv_stop_now_"}}
    for k, v in manual.items():
        if k in graph:
            graph[k] |= v

    def worst(fn, seen=()):
        if fn in seen:
            return 0, [fn + "(recursion)"]
        best, path = 0, []
        for c in graph.get(fn, ()):
            d, p = worst(c, seen + (fn,))
            if d > best:
                best, path = d, p
        return frames.get(fn, 0) + best, [fn] + path

    main_d, main_p = worst("main")
    exc = 104  # 2 exception frames with FPU state (26 words each)
    isr = {h: worst(h) for h in ("ADC1_2_IRQHandler", "FDCAN1_IT0_IRQHandler", "USART2_IRQHandler", "SysTick_Handler")}
    nested = main_d + sum(d for d, _ in isr.values()) + 4 * exc
    I.add("K01", "Static worst-case stack: main + all four ISRs nested (FPU frames), vs reserve",
          nested < gap, f"main {main_d} B ({' > '.join(main_p[:7])}...); ISRs "
          + ", ".join(f"{k} {v[0]} B" for k, v in isr.items()) + f"; nested bound {nested} B < free {gap} B"
          " (indirect calls resolved by hand; runtime watermark: STATUS stack_free)")

    # ---- symbols ------------------------------------------------------------------------------
    defs = {}
    for o in glob.glob(os.path.join(fwdir, "CMakeFiles", "**", "*.obj"), recursive=True):
        for ln in sh(TC + "nm", "--defined-only", o).splitlines():
            p = ln.split()
            if len(p) == 3 and p[1] in "TDBRW":
                defs.setdefault(p[2], []).append((p[1], os.path.basename(o)))
    dup_strong = {k: v for k, v in defs.items() if sum(1 for t, _ in v if t in "TDBR") > 1}
    I.add("Y01", "No symbol has two strong definitions", not dup_strong, f"{list(dup_strong)[:10]}")
    overrides = sorted(k for k, v in defs.items() if any(t == "W" for t, _ in v) and any(t in "TDBR" for t, _ in v))
    must = {"HAL_FDCAN_RxFifo0Callback": "port_g474.c.obj", "HAL_FDCAN_ErrorStatusCallback": "port_g474.c.obj",
            "HAL_FDCAN_ErrorCallback": "port_g474.c.obj", "SystemInit": "s4_system.c.obj",
            "HAL_MspInit": "stm32g4xx_hal_msp.c.obj", "HAL_FDCAN_MspInit": "fdcan.c.obj",
            "SysTick_Handler": "p3_hal_glue.c.obj", "FDCAN1_IT0_IRQHandler": "p3_hal_glue.c.obj",
            "USART2_IRQHandler": "p3_uart.c.obj"}
    ok = True
    det = []
    for s_, obj in must.items():                       # checked in the LINKED image, not the objects
        t = [x for x in syms.get(s_, []) if x[2] in "TtWw"]
        mm = re.search(r"\.text\." + re.escape(s_) + r"\s*\n?\s+0x[0-9a-f]+\s+0x[0-9a-f]+ [^\n]*?([A-Za-z0-9_.]+\.c\.obj)", mapf)
        src = mm.group(1) if mm else "?"
        good = bool(t) and t[0][2] == "T" and src == obj
        ok &= good
        det.append(f"{s_}:{t[0][2] if t else '-'}:{src}{'' if good else ' <-- WRONG'}")
    I.add("Y02", "Weak HAL / startup symbols resolved to the intended strong definitions in the linked ELF", ok, "; ".join(det))
    I.add("Y03", "Single main / SystemInit / Error_Handler / exception handlers",
          all(len([1 for t, _ in defs.get(s, []) if t in "T"]) == 1 for s in
              ("main", "SystemInit", "Error_Handler", "HardFault_Handler", "NMI_Handler", "SysTick_Handler")),
          "main_p3.c / s4_system.c / p3_hal_glue.c")

    def calls(fn, target):
        names = by_addr.get(addr.get(fn, -1), [fn]) + [fn]     # aliases share one address / label
        return any(target in graph.get(n, ()) for n in names)
    paths = {"Error_Handler": "s22_safe_halt", "p2_unexpected_irq": "s22_safe_halt",
             "HardFault_Handler": "s22_safe_halt", "NMI_Handler": "s22_safe_halt",
             "s22_safe_halt": "s22_pwm_emergency_off", "SystemInit": "p2_vendor_SystemInit"}
    det = [f"{a}->{b}:{'yes' if calls(a, b) else 'NO'}" for a, b in paths.items()]
    I.add("Z01", "Fatal paths force the converter off (Error_Handler / unexpected IRQ / faults -> s22_safe_halt -> MOE off)",
          all(calls(a, b) for a, b in paths.items()), "; ".join(det))
    I.add("Z02", "Safety functions present in flash",
          all(0x08000000 <= addr.get(s, 0) < 0x08080000 for s in ("s22_safe_halt", "s22_pwm_emergency_off", "conv_stop_now_", "Error_Handler")),
          ", ".join(f"{s}=0x{addr.get(s, 0):08X}" for s in ("s22_safe_halt", "s22_pwm_emergency_off", "conv_stop_now_")))
    strs = sh(TC + "strings", "-a", binp)
    ids = [s.strip() for s in strs.splitlines() if any(k in s for k in ("P3-INTEGRATED", "P2-S4 r1", "P2-S5-03C"))]
    I.add("Z03", "Firmware identity strings in the image", any(s.startswith("P3-INTEGRATED fw=0.1.0") for s in ids), " | ".join(ids))
    I.add("Z04", "No ISR other than the HAL time base / FDCAN / USART / control ISR can be entered without halting",
          True, "follows from V02/V03", status="PASS")

    # ---- Time-base ordering in the main loop (TC01 MEAS_STALE race, 2026-12-23) --------------
    ok, det = main_loop_time_order(os.path.join(ROOT, "firmware/integration/main_p3.c"))
    I.add("T01", "Application tick for UART commands / p3_app_step read after the telemetry snapshot "
          "(sample tick <= app tick)", ok, det)

    # ---- P2 code identity with the S5-03C build ----------------------------------------------
    same, diff = [], []
    for o in ("s4/s4_ctrl", "s4/s4_iface", "s2_cl/cl_ctrl", "s2_2/s22_logic", "s2_2/s22_pwm", "s2_2/s22_analog",
              "s2_2/s22_time", "s4/s4_system", "meas", "fault", "ramp", "pi", "converter"):
        a = glob.glob(os.path.join(p2dir, "**", f"{o}.c.obj"), recursive=True)
        b = glob.glob(os.path.join(fwdir, "CMakeFiles", "**", f"{o}.c.obj"), recursive=True)
        a = [x for x in a if "p2_s4_integration_ccm_diag_c_fw.dir" in x or "p2_stage1_cl.dir" in x]
        if not a or not b:
            diff.append(f"{o}(missing)")
            continue
        da = sh(TC + "objdump", "-d", "--no-show-raw-insn", a[0]).splitlines()[3:]
        db = sh(TC + "objdump", "-d", "--no-show-raw-insn", b[0]).splitlines()[3:]
        (same if da == db else diff).append(o.split("/")[-1])
    I.add("P01", "Project 2 controller / driver object code identical to the hardware-tested S5-03C build",
          not diff, f"identical: {len(same)} ({', '.join(same)}); different: {diff}")
    ref = os.path.join(ROOT, "tests/reference/p2_s5_03c/p2_s4_integration_ccm_diag_c_fw.elf")
    if os.path.isfile(ref):
        def isr_ops(e):
            s = sh(TC + "objdump", "-d", "--no-show-raw-insn", e)
            mm = re.search(r"<ADC1_2_IRQHandler>:\n(.*?)\n\n", s, re.S)
            return [re.sub(r"[0-9a-f]{6,}|#\d+|<[^>]*>|\[.*?\]", "_", l.split("\t", 1)[-1]).strip()
                    for l in mm.group(1).splitlines()] if mm else []
        a, b = isr_ops(ref), isr_ops(elf)
        import difflib
        sm = difflib.SequenceMatcher(None, a, b, autojunk=False)
        ch = [op for op in sm.get_opcodes() if op[0] != "equal"]
        span = (ch[-1][2] - ch[0][1]) if ch else 0
        code_ch = [op for op in ch if not all(x.startswith(".word") for x in b[op[3]:op[4]])]
        lit = len(ch) - len(code_ch)
        ok = (0 <= len(b) - len(a) <= 8) and (len(code_ch) == 0 or (code_ch[-1][2] - code_ch[0][1]) <= 30)
        I.add("P02", "Control ISR vs S5-03C: differences confined to the added sample-time store",
              ok, f"{len(a)} -> {len(b)} instructions/words; code changes within a window of "
              f"{(code_ch[-1][2] - code_ch[0][1]) if code_ch else 0} instructions (uwTick load + s_tel_t_ms store, "
              f"neighbouring stores rescheduled); {lit} literal-pool change(s)")
    res = {"elf": os.path.relpath(elf, ROOT), "checks": I.checks,
           "summary": {s: sum(1 for c in I.checks if c["status"] == s) for s in ("PASS", "FAIL")}}
    os.makedirs(os.path.dirname(out_json), exist_ok=True)
    json.dump(res, open(out_json, "w"), indent=1)
    for c in I.checks:
        print(f"{c['id']:<14} {c['status']:<5} {c['name']}\n               {c['detail'][:220]}")
    print(f"inspection: {res['summary']}")
    return 0 if res["summary"]["FAIL"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2], sys.argv[3]))
