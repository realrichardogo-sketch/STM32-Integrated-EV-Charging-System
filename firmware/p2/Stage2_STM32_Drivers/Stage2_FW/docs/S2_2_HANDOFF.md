# S2-2 handoff — bare-board ADC and hardware-break firmware (revision r3)

Status (2026-12-08): **S2-2 r3 standalone bench: key standalone bench functions demonstrated.
Formal S2-2 acceptance remains open.** Owner-reported results and the acceptance mapping are in
§7. **The Rev B Buck PCB must stay unpowered and physically disconnected from the Nucleo (J3
unplugged) for every test in this document. Powered Buck integration remains BLOCKED.**

* **r3 change against r2** (r2 archive `results/s2_2_r2_build/` kept unchanged): one fix in
  `s22_pwm.c`, `s22_pwm_output_on()`. On the bench, r2 refused BENCH D50 with result 5 and
  `test_refuse` 0x80, although BIF = 0 and COMP1 was low. RM0440 §29.3.18 requires a delay before
  MOE reads back correctly after a 0 → 1 write, and r2 read BDTR in the instruction straight after
  the write. r3 writes MOE once, polls BDTR up to 16 times, and fails closed: MOE is cleared again
  on timeout, or if BIF or COMP1 becomes active. All other behaviour is identical to r2 (§4).

* **S2-1 carry-over:** S2-1 is a CONDITIONAL PASS
  (`../../results/s2_1_bench/S2_1_BENCH_VALIDATION_REPORT.md`).
  * Still open: R1 / DEFECT-S2-001 (intermittent PA8 pulses at reset release), plus every S2-1
    criterion that is PARTIAL or NOT VERIFIED.
  * S2-2 r2 does not close any of them. §6.5 adds the S2-2 reset regression capture.
* **r2 changes against r1** (r1 archive `results/s2_2_build/`, never flashed, kept unchanged):
  * coherent ADC snapshot with a sequence counter (`g_s22_adc`);
  * BENCH D50 test mode for attributing a shutdown to hardware (mailbox code 7);
  * software-off attribution counters (`g_s22_dbg`);
  * stale or torn mailbox requests are discarded, never executed;
  * the debugger addresses are fixed by a build check.

Evidence classes used below:

* **[DOC]** verified against an official ST document (§2 lists the exact documents);
* **[SRC]** verified by reading the source or netlist;
* **[BUILD]** verified from the built ELF/BIN;
* **[HOST]** verified by host unit tests (simulated inputs only);
* **[BENCH]** needs a physical measurement. The owner-reported r3 results of 2026-12-08 are in §7.

## 1. What S2-2 implements

| Function | Implementation | Reuse |
|---|---|---|
| PWM | TIM1 CH1 / PA8, centre-aligned 50 kHz, update every 100 µs (RCR 9), PWM mode 2, CCR1 preload | S2-1 timer setup (copied into `s22_pwm.c`; `pwm_test.c` unchanged); S2-1 `clock.c`, `board.h` unchanged |
| ADC | ADC1 injected group, triggered by TIM1 TRGO2 (update event): rank 1 IAMP (PB1, IN12), rank 2 VOUT (PA0, IN1), rank 3 VIN (PA1, IN2); 24.5-cycle sampling at 42.5 MHz; JEOS interrupt = 10 kHz control ISR | S2-0 plan |
| VREF+ | measured at start-up from VREFINT (IN18) and the factory VREFINT_CAL. Counts are normalized to the 3.3 V scale of the frozen Stage 1 `meas` module | new (see §3, finding V1) |
| Current sense | OPAMP3 PGA ×16, VINP0 = PB0, output on PB1, factory trim kept | Rev B |
| HW overcurrent | DAC3_CH1 (internal) → COMP1_INM; PB1 → COMP1_INP; 20 mV hysteresis; COMP1 → TIM1 break (asynchronous, active high); threshold 2.40 V at PB1 = 1.5 A, DAC code computed at the measured VREF+ | Rev B |
| Break response | MOE cleared by hardware; AOE = 0, so the shutdown is **latched** until CLEAR + START; OSSI = 1, OIS1 = 0, so PA8 is driven low; Cortex-M4 LOCKUP also routed to the break (SYSCFG_CFGR2.CLL) | Rev B |
| Software protection | Stage 1 `fault.c` unchanged: OV 9 V, tracking OV, OC 1.0 A / 3 samples, VIN UV/OV, no-output, HW_OC, MEAS, INPUT; D7 CLEAR blockers | Stage 1 (frozen) |
| Open loop | `ol_ctrl.c` = the Stage 1 converter state machine (OFF / SOFT_START / RUN / FAULT, same command rules), with PI replaced by feed-forward duty = V_ref / V_in, limited to 0…0.80; V_ref from Stage 1 `ramp.c` at 40 V/s from 0 V; targets 2 / 5 / 8 V | Stage 1 ramp, fault, meas, converter types |
| Safe OFF | Start-up: PA8 stays analog (R4) until TIM1 drives it low with MOE = 0; PWM can be enabled only after analog init succeeded **and** an explicit START or BENCH D50 command is accepted; STOP/FAULT: MOE = 0 and CCR1 = ARR + 1 (S2-0 M4); B1 clears MOE directly from main context; main forces MOE = 0 if the control ISR stops for > 2 ms | S2-1 + new |
| ADC snapshot (r2) | `g_s22_adc`: completed-sequence counter plus the three raw counts of **one** injected sequence. The ISR writes `seq_end`, then the data, then `seq_begin`. A debugger read is coherent if `seq_begin == seq_end`. Sampling also runs in OFF/STOP (PA8 low, MOE = 0) | new |
| BENCH D50 test mode (r2) | Mailbox 7: fixed CCR1 = 850 (D = 0.50), MOE set once on entry. While active, the ISR makes **no TIM1 write**, so the software fault shutdown is bypassed and a PA8 shutdown can be attributed to the hardware break (§5.3) | new |
| Mailbox (r2) | A request is executed only if it is consistent (tag) and younger than 5 ms; otherwise it is acknowledged with result 9 and **not executed**. So a timed-out START or D50 can never fire later | new |
| Exceptions | NMI/HardFault/MemManage/BusFault/UsageFault **and all 104 other vectors** (instead of the vendor `Default_Handler`) clear MOE, set CCR1 off and halt; `g_s22.halt_reason` records why | new; vendor startup file unchanged |

Not implemented (outside scope): closed-loop PI (Stage 5), UART CLI, watchdog, TIM1 LOCK
(deliberately deferred, S2-0), COMP blanking.

## 2. Hardware mapping and routing — verification with official documents

Documents (downloaded from st.com on 2026-12-07; not stored in the repository):

| Document | SHA-256 |
|---|---|
| RM0440 Rev 9 (STM32G4 reference manual) | `7f8c15bc667c46614e2c5ad0341b9eaa20e8d417f21b819b9f2dde7dfe1ae564` |
| DS12288 Rev 6 (STM32G474xE datasheet) | `b018e20dbe34b63a43e49365518b186ef0e0e8e899deeabc1c9f53a3a10c1add` |
| UM2505 Rev 7 (Nucleo-64 MB1367 user manual) | `35549bd8805ed884ce0e0eeceb9ce94097ecba2a7d95560e6d1109fb119fd3d4` |
| MB1367 C-04 schematic (NUCLEO-G474RE) | `2b4a70a200844beab1e62848421a542e45bf8637daff0a0f75c0e4e2ac3ec76a` |

The routing codes were also cross-checked against ST's STM32CubeG4 LL headers
(`stm32g4xx_ll_{adc,comp,opamp,dac}.h`, in the owner's Project1 tree), and all symbols against
the vendored CMSIS header.

### 2.1 Pins and board

| Signal | MCU / Nucleo | Buck PCB (netlist) | Evidence | Result |
|---|---|---|---|---|
| PWM | PA8, AF6 = TIM1_CH1; Arduino D7 = CN9-8 | J3.1 → R3 100 Ω → DRV_IN (R4 10 kΩ to GND) → U1 IN_A | DS12288 Table 13 (PA8 row: AF6 TIM1_CH1); UM2505 Table 15 (CN9 pin 8 = D7 = PA8) | **verified [DOC][SRC]** |
| VSENSE | PA0 = ADC12_IN1; Arduino A0 = CN8-1 | J3.2, R8 6k8 / R9 2k2, C8 10 nF | DS12288 Table 12 (PA0: ADC12_IN1, COMP1_INM, COMP3_INP); UM2505 Table 15 (CN8-1) | **verified** |
| VINSENSE | PA1 = ADC12_IN2; Arduino A1 = CN8-2 | J3.3, R10 33k / R11 10k, C9 100 nF | DS12288 Table 12 (PA1: ADC12_IN2, COMP1_INP, OPAMP3_VINP); UM2505 Table 15 (CN8-2) | **verified** (PA1 is also COMP1_INP/OPAMP3_VINP, so INPSEL and VP_SEL must avoid it; they do) |
| ISENSE | PB0 = OPAMP3_VINP (VINP0), ADC1_IN15; Arduino A3 = CN8-4 | J3.4, R7 4k7 from R6.1, C7 220 pF | DS12288 Table 12; RM0440 Table 204 (OPAMP3_VINP: PB0 = VINP0); UM2505 Table 15 (CN8-4) | **verified** |
| IAMP | PB1 = OPAMP3_VOUT = ADC1_IN12 = COMP1_INP; CN10-24 (UM2505 Table 16) | not on J3 (Nucleo only) | DS12288 Table 12; RM0440 Table 204 (pin connected when OPAMP enabled and OPAINTOEN = 0) | **verified** |
| Marker / LED / button | PB5 = D4 (CN9-5); PA5 = LD2 (SB6 ON); PC13 = B1 (SB16 ON) | — | UM2505 Tables 15, 17, 12 (solder-bridge defaults) | **verified** |
| Other loads on these nets | PA0 → B1 only if SB21 ON (default **OFF**); nets PA0/PA1/PA8/PB0/PB1/PB5 appear only on the MCU and connector sheets of MB1367 | — | UM2505 Table 12 (bold = default); MB1367 C-04 net labels | **verified** (no ST-LINK, power or solder-bridge loads by default) |

### 2.2 Peripheral routing

| Item | Setting | Evidence | Result |
|---|---|---|---|
| ADC trigger | ADC1 JEXTSEL = 01000 = tim1_trgo2; JEXTEN = 01 (rising) | RM0440 Table 167; LL `LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2 = ADC_JSQR_JEXTSEL_3` | verified |
| TRGO2 | TIM1_CR2.MMS2 = 0010 (update) | RM0440 §29.6.2 | verified |
| ADC clock | CKMODE = 11: HCLK/4 = 42.5 MHz (synchronous; no RCC kernel clock) | RM0440 §21.4.3; DS12288: f_ADC ≤ 60 MHz | verified |
| VREFINT | ADC1_IN18; VREFINT_CAL at 0x1FFF75AA, measured at VREF+ = 3.0 V; t_S ≥ 4 µs (640.5 cycles = 15 µs used) | DS12288 §3.18.2, Table 20 | verified |
| OPAMP3 | VP_SEL 00 = VINP0 (PB0); VM_SEL 10 = PGA; PGA_GAIN 00011 = ×16, no VINM pin; OPAINTOEN 0 = output on PB1 | RM0440 §25.7 OPAMPx_CSR, Table 204 | verified |
| PGA limits | gain ±1 % only for 100 mV ≤ V_out ≤ VDDA − 100 mV; offset ±3 mV max (≈ ±48 mV at ×16, ≈ ±30 mA); V_OLSAT ≤ 100 mV; I_LOAD_PGA ≤ 270 µA; wake-up 3 µs; factory trim loaded at reset | DS12288 Table 80; RM0440 OPAMPx_CSR | verified; **consequence:** currents below about 60 mA are not linear, so the zero offset is measured at start-up (Stage 1 offset limit 0.1 A) |
| COMP1 inputs | INPSEL 1 = PB1 (INPSEL 0 would be PA1 = VINSENSE); INMSEL 100 = DAC3_CH1 | RM0440 Tables 199, 200; LL `LL_COMP_INPUT_PLUS_IO2` "pin PB1 for COMP1", `LL_COMP_INPUT_MINUS_DAC3_CH1` | verified |
| COMP1 timing | t_START ≤ 5 µs; t_D ≤ 31 ns (VDDA ≥ 2.7 V); offset −9…+3 mV; HYST 010 = 7…32 mV | DS12288 Table 79 | verified |
| COMP clock | no dedicated enable; SYSCFGEN; polarity logic works without APB clock | RM0440 §24.3.3 | verified |
| DAC3 | no output buffer, no GPIO (internal only), 15 Msps; MODE1 011 (on-chip peripherals, buffer off); HFSEL 10 for AHB ≥ 160 MHz; t_WAKEUP ≤ 3.5 µs | RM0440 Table 183, Table 191, DAC_MCR; DS12288 Table 76 | verified |
| COMP1 → break | tim_brk_cmp1 = comp1_out; TIM1_AF1.BKCMP1E = 1; BKCMP1P = 0 with BKP = 1: active high; BKINE reset value 1, cleared | RM0440 Table 269, §29.6.27 (TIMx_AF1, reset 0x0000 0001) | verified |
| Break behaviour | MOE cleared asynchronously (even without clock); OISx driven when OSSI = 1; BIF set; MOE re-set only by software when AOE = 0; level-sensitive: MOE cannot be set and BIF not cleared while the break input is active | RM0440 §29.3.18, §29.6.20 | verified |
| Off-state | MOE = 0, OSSI = 1: "outputs first forced with their inactive level then forced to their idle level"; the timer keeps control | RM0440 §29.6.20 (OSSI) | verified |
| Update-event phase | Centre-aligned mode with an odd RCR written **before** the counter is launched gives the update event (UEV, hence TRGO2) on the **underflow**, i.e. CNT = 0, the middle of the PA8 low interval (PWM mode 2). `s22_pwm.c` writes RCR = 9 before CEN | RM0440 §29.3.3, p. 1166 | verified [DOC]. **Bench: §6.2 P2** (the S2-1 P3 phase check is still PARTIAL) |
| Injected trigger latency | t_LATR ≤ 2.125 / f_ADC at CKMODE = 11 (no regular conversion running) = **≤ 50 ns** at 42.5 MHz | DS12288 Rev 6, p. 139 | verified [DOC] |
| BDTR LOCK | LOCK is frozen by the **first** BDTR write after reset, so all break fields go into that write; LOCK left at 00 | RM0440 §29.6.20 (LOCK note) | verified |
| LOCKUP → break | SYSCFG_CFGR2.CLL connects the Cortex-M4 LOCKUP output to the TIM1 break | RM0440 §10.2.8 | verified |
| Debug halt | DBG_TIM1_STOP = 1 stops the **counter clock** only. RM0440 Rev 9 does **not** state that the outputs are disabled during halt | RM0440 §29.3 "Debug mode", §47.16.6 | **NOT documented, so the bench test decides** (§6, test H1) |
| GPIO analog + pull-down | MODER 11 + PUPDR 10 = "Analog, PD": the pull-down **is** active in analog mode | RM0440 GPIO port-bit configuration table | verified. **Corrects STEP 10.2 finding S3**: the S2-1 pull-down comment was right, and S2-1 test R3 (≈ 2.6 V) stands |

### 2.3 Polarity chain [SRC]

PA8 high → R3 → U1 IN_A (TC4426, inverting, VDD = +12V_F) → `~OUT_A` low → R2 → GATE ≈ 0 V →
V_GS ≈ −V_IN → **Q1 on**. With R4 holding DRV_IN low (reset, unpowered MCU), the gate sits at
+12V_F, V_GS = 0 and Q1 is off. Firmware duty = PA8 high fraction = Q1 conduction duty (Stage 1
duty semantics).

## 3. Findings from the documents that changed the implementation

* **V1 — VREF+ is 3.25 V, not 3.3 V [DOC].** UM2505 §7.6.3 / Table 12: VREF+ comes from a TL1431
  (JP8 [1-2] default; SB14 OFF → 2.5 × (1 + 10k/33k) = 3.26 V).
  * Uncorrected, every Stage 1 reading would be about 1.5 % high, and the Rev B DAC code 2978 would
    put the trip at 1.48 A.
  * S2-2 measures VREF+ at start-up, normalizes counts to the 3.3 V Stage 1 scale, and computes the
    DAC code at the measured VREF+ (3024 at 3.25 V).
  * Start-up is refused outside 3.15…3.40 V. That covers the 2.5 V variant, where VIN would clip at
    10.7 V.
  * Stage 1 is unchanged.
* **V2 — Debug-halt output state is undocumented [DOC].** S2-1 bench H2 (PARTIAL) saw PA8 low in
  every visible halt. **STOP-before-halt stays mandatory** (§6.6).
* **V3 — LOCK is frozen by the first BDTR write [DOC].** S2-2 writes all break fields at once.

No unresolved safety-critical routing issue remains at document level.

**Re-check for r2 (2026-12-08).** Checked against the local RM0440 Rev 9 text and the vendored
CMSIS header `stm32g474xx.h`:
* ADC1/2 injected JEXTSEL 01000 = tim1_trgo2 (Table 167);
* OPAMP3 VINP0 = PB0, VOUT = PB1 = ADC1_IN12 (Table 204);
* COMP1 INPSEL 1 = PB1, INMSEL 100 = DAC3_CH1 (Tables 199, 200);
* tim_brk_cmp1 = comp1_out (p. 1149); BKCMP1P = 0 with BKP = 1 is active high (§29.6.27).

The register fields used (`TIM1_AF1_BKCMP1E`, `TIM_BDTR_BKP`/`AOE`, `COMP_CSR_INPSEL`/`INMSEL`/
`VALUE`, `OPAMP_CSR_VPSEL`/`PGGAIN`, `ADC_JSQR_JEXTSEL`, `DAC_MCR_MODE1`) exist in that header. No
conflict.

## 4. Build record (r2)

```bash
cd ~/projects/project2/Stage2_STM32_Drivers/Stage2_FW
cmake --preset fw-debug   && cmake --build --preset fw-debug   --clean-first
cmake --preset fw-release && cmake --build --preset fw-release --clean-first
```

| Item | fw-debug (-Og -g3) | fw-release (-O2 -g) |
|---|---|---|
| Warnings / errors (`-Werror`) | 0 / 0 | 0 / 0 |
| `p2_s2_2_fw` flash (text + data) | 13 732 B | 9 520 B |
| RAM (data + bss incl. 1 KB stack/heap reserve) | 1 872 B | 1 872 B |
| Vectors | 104 → safe unexpected-IRQ handler; no `Default_Handler` | same |
| Stage 1 portability gate; soft-double symbols | PASSED; 0 | PASSED; 0 |
| Debugger addresses (post-build check `cmake/check_s22_symbols.cmake`) | as in §5 | as in §5 |
| `p2_s2_1_pwm` hex / bin | byte-identical to `results/s2_1_build` | byte-identical |

**Flashable release artifact** (archived copy; the build directory is overwritten by later builds):

| File | SHA-256 |
|---|---|
| `Stage2_STM32_Drivers/results/s2_2_r2_build/fw-release/p2_s2_2_fw.hex` | `c89cfcb9aae623467c022ca6bfc85d41aa6c67afab2c37ca94f701e42ab97b54` |
| `…/fw-release/p2_s2_2_fw.elf` | `a33bc3f6fc9c7f1753afcafaaf701dc7758b421f49b09380f6312e01569af6b9` |
| `…/fw-release/p2_s2_2_fw.bin` (9 520 B, load at 0x08000000; byte sum `0x001048AF`) | `e52ac122f315de4ac66599eac67f794df677fe5053bfa3333e33ef19b0777d10` |

All hashes, including Debug: `results/s2_2_r2_build/SHA256SUMS.txt`. Build logs are in the same
folder.

**Flash command (NOT executed; needs owner approval):**

```bash
cd ~/projects/project2/Stage2_STM32_Drivers
sha256sum results/s2_2_r2_build/fw-release/p2_s2_2_fw.elf      # a33bc3f6fc9c7f17...
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
        -c "program results/s2_2_r2_build/fw-release/p2_s2_2_fw.elf verify reset exit"
```

With STM32 ST-LINK Utility (the tool used for S2-1), program the `.hex`. The checksum it reports
is expected to be `0x001048AF`, the byte sum of the BIN. That checksum convention matched S2-1.

**Host tests:** `tests_host/test_s22` gives 13 tests / 2465 checks, 0 failures, plain and with
ASan + UBSan.
* **Added in r2:** the VIN interlock threshold, every BENCH D50 refusal reason, and the mailbox
  freshness limit.
* **Not host-testable:** the snapshot and the mailbox protocol run only on the target. They are
  bench items S0 and M0.

```bash
cmake -S tests_host -B /tmp/s22host -G Ninja && cmake --build /tmp/s22host && /tmp/s22host/test_s22
```

### 4.1 Build record (r3, the bench firmware of §7)

Same commands and checks as r2: 0 warnings / 0 errors (Debug and Release), debugger addresses as
documented, portability gate PASSED, S2-1 hex/bin byte-identical, host tests 13 / 2465 / 0
failures. Release flash 9 556 B, RAM 1 872 B. Archive: `results/s2_2_r3_build/` (with
`SHA256SUMS.txt`, build logs, the r2 → r3 diff `s22_pwm.c.r2_to_r3.diff` and the Release
disassembly of `s22_pwm_output_on()`).

| File | SHA-256 |
|---|---|
| `Stage2_STM32_Drivers/results/s2_2_r3_build/fw-release/p2_s2_2_fw.hex` | `64c1eae311ce524191fd5742cf741c754eba4ae5988589db9f9176d7978b5434` |
| `…/fw-release/p2_s2_2_fw.elf` | `2f771a82bf1d1645a89ef41391b53addbf4cc99a89d5076c33be1f8a7e0cd75c` |
| `…/fw-release/p2_s2_2_fw.bin` (9 556 B; byte sum `0x001064F4`) | `6591fa3cb252aabde5bda271ce08bceee8b7ece938fcb929b6be0dfb4d649b5c` |

The flash command is the r2 command with `s2_2_r3_build` in the path. The owner's bench report
identifies the firmware as r3. No programming checksum or verify log was reported for the bench
session, so the image cannot be traced to this archive (§7.5).

## 5. Debugger interface (fw-release and fw-debug, identical addresses)

OpenOCD session (target keeps running; telnet `localhost 4444`):

```bash
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg      # terminal 1
telnet localhost 4444                                        # terminal 2
```

### 5.1 Variables

| Symbol | Address | Read / write |
|---|---|---|
| `g_s22` telemetry (32 words, layout below) | `0x20000020` | `mdw 0x20000020 32` |
| `g_s22_cmd` | `0x200000A0` | `mww 0x200000a0 <code>` (returns to 0 when consumed) |
| `g_s22_cmd_result` | `0x200000A4` | `mdw 0x200000a0 2` → cmd, result |
| `g_s22_adc` snapshot (5 words) | `0x200000A8` | `mdw 0x200000a8 5` |
| `g_s22_dbg` diagnostics (8 words) | `0x200000BC` | `mdw 0x200000bc 8` |

**`g_s22_adc` (raw counts at the measured VREF+):**

| Offset | Word |
|---|---|
| +0x00 | `seq_begin`: completed injected sequences |
| +0x04 | `raw_iamp`: PB1, JDR1 |
| +0x08 | `raw_vout`: PA0, JDR2 |
| +0x0C | `raw_vin`: PA1, JDR3 |
| +0x10 | `seq_end` |

* **Coherence:** the three counts belong to one sequence only if word 0 = word 4. Otherwise read
  again; a mismatch is expected now and then at 10 kHz.
* **Pin voltage:** V_pin = raw × `vrefp_mv` / 4095 mV.

**`g_s22_dbg`:**

| Offset | Field | Units / values |
|---|---|---|
| +0x00 | `test_mode` | 1 = BENCH D50 active |
| +0x04 | `test_refuse` | last refusal bits: 0x01 not OFF, 0x02 fault latched, 0x04 COMP1 high, 0x08 BIF, 0x10 measurement invalid, 0x20 current ≥ 0.1 A or a non-VIN fault present, 0x40 VIN ≥ 1.0 V, 0x80 MOE not confirmed (r3: no read-back within 16 polls, or break during the enable) |
| +0x08 | `test_exit` | last exit: 1 STOP, 2 CLEAR, 3 VIN interlock |
| +0x0C | `sw_off_isr` | count of ISR writes that turned a **set** MOE off |
| +0x10 | `sw_off_main` | count of main-context clears that found MOE set (B1, ISR stall) |
| +0x14 | `sw_off_src` | last counted source: 1 ISR (OFF/FAULT), 2 test STOP, 3 test CLEAR, 4 test VIN interlock, 5 B1, 6 ISR stall |
| +0x18 | `stale_discards` | mailbox requests discarded (result 9) |
| +0x1C | `test_entries` | accepted BENCH D50 entries |

**`g_s22` telemetry** (unchanged from r1; address = `0x20000020` + offset):

| Off. | Field | Units |
|---|---|---|
| 0x00 | magic | `0x53323232` |
| 0x04 | init_err | 0 = ok |
| 0x08 | state | 0 OFF, 1 SOFT, 2 RUN, 3 FAULT |
| 0x0C | fault_latched | bit = 1 << code |
| 0x10 | fault_present | bit = 1 << code |
| 0x14 | fault_primary | code |
| 0x18 | clear_blockers | 0x01 condition, 0x02 measurement, 0x04 current ≥ 0.1 A, 0x08 COMP1 high, 0x10 BIF |
| 0x1C | isr_count | — |
| 0x20 / 0x24 / 0x28 | raw_iamp / raw_vout / raw_vin | counts; may mix two sequences, so use `g_s22_adc` |
| 0x2C | vin_mv | mV (Stage 1 meas) |
| 0x30 | vout_meas_mv | mV |
| 0x34 | vout_load_mv | mV |
| 0x38 | iout_ma | mA |
| 0x3C / 0x40 | vref_mv / vset_mv | mV |
| 0x44 | duty_x1e4 | 5000 in BENCH D50 |
| 0x48 | ccr1 | counts |
| 0x4C / 0x50 / 0x54 | comp1 / bif / moe | 0/1 |
| 0x58 | meas_status | — |
| 0x5C | vrefp_mv | mV |
| 0x60 | dac_code | counts |
| 0x64 | offset_ua | µA |
| 0x68 | isr_cycles_max | ÷ 170 = µs |
| 0x6C | halt_reason | — |
| 0x70 | isr_stall | 0/1 |
| 0x74 / 0x78 | last_cmd / last_cmd_result | — |
| 0x7C | vrefint_cal | counts |

Fault codes: 1 INPUT, 2 MEAS, 3 HW_OC, 4 OUT_OV, 5 TRACK_OV, 6 OUT_OC, 7 VIN_OV, 8 VIN_UV,
9 NO_OUTPUT.

### 5.2 Commands

| Code | Command | `mww` |
|---|---|---|
| 1 | STOP (also ends BENCH D50) | `mww 0x200000a0 1` |
| 2 | START (open loop, needs a setpoint and VIN 10.5–13.5 V) | `mww 0x200000a0 2` |
| 3 | CLEAR (FAULT only; refused while COMP1 is high, BIF set or current ≥ 0.1 A) | `mww 0x200000a0 3` |
| 4 / 5 / 6 | SET 2 / 5 / 8 V | `mww 0x200000a0 5` |
| **7** | **BENCH D50 enable** (test mode, §5.3) | `mww 0x200000a0 7` |

Always read the result with `mdw 0x200000a0 2`. Word 0 = 0 means consumed; word 1 is the result:

| Result | Meaning |
|---|---|
| 1 | accepted |
| 2 | wrong state |
| 3 | no or invalid setpoint |
| 4 | VIN outside 10.5–13.5 V; for D50: VIN ≥ 1.0 V |
| 5 | fault latched or present, or a D50 precondition failed |
| 6 | CLEAR blocked |
| 7 | not executed |
| 8 | unknown |
| 9 | discarded as stale |

**Register reads for diagnosis:**
* TIM1_BDTR: `mdw 0x40012c44`. MOE = bit 15; expect `0x3400` off, `0xB400` on.
* TIM1_SR: `mdw 0x40012c10`. BIF = bit 7.
* COMP1_CSR: `mdw 0x40010200`. VALUE = bit 30.

**Emergency output off:** `mmw 0x40012c44 0 0x8000`. It clears MOE only and keeps BKE/BKP. Never
write `0x400` to BDTR on S2-2: that disables the break.

### 5.3 BENCH D50 test mode — what is and is not active

* **Entry (code 7), all required:**
  * supervisor OFF, no latched fault;
  * COMP1 low, BIF = 0;
  * valid measurement;
  * current < 0.1 A, and no OV/OC present;
  * **VIN channel < 1.0 V** (PA1 < 0.233 V). This interlock refuses the mode if a powered Buck
    input is connected.
* **On entry:** CCR1 = 850 is preloaded and MOE is set once. The first pulse follows the next
  update event.
* **Kept running:** TIM1, the COMP1 → break path, ADC sampling, fault evaluation (the state may
  become FAULT; that is diagnostic only), telemetry and PB5.

| Path | In BENCH D50 |
|---|---|
| Control ISR `ADC1_2_IRQHandler` → `ol_ctrl` FAULT → `s22_pwm_output_off()` (software OC 1.0 A / 3 samples, HW_OC on BIF, OUT_OV, MEAS, …) | **EXCLUDED**: no TIM1 write in the ISR while the mode is active |
| Main-loop polling | Nothing fault-driven exists to exclude: main polls only B1 and ISR liveness |
| STOP (1), accepted CLEAR (3) | active (operator exits; counted in `sw_off_isr`, `sw_off_src` 2 / 3) |
| VIN ≥ 1.0 V interlock (ISR, every sample) | active (exit, `sw_off_src` 4) |
| B1 (main) | active (operator emergency stop, `sw_off_main`, `sw_off_src` 5) |
| ISR-stall supervisor (main, > 2 ms) | active (`sw_off_main`, `sw_off_src` 6) |
| Exceptions / unexpected IRQs → safe halt; LOCKUP → break | active (`halt_reason`) |
| START (2), SET (4–6) | refused, result 2 |

* **Attribution rule:** record `sw_off_isr`, `sw_off_main` and `sw_off_src` before the trip and
  read them again after it. If PA8 went low with **both counts unchanged**, `moe` = 0 and `bif` = 1,
  the shutdown was done by hardware.
* **Recovery:** after a trip MOE stays 0 (AOE = 0). CLEAR is refused while COMP1 is high, BIF is
  set (BIF is cleared only while COMP1 is low) or the current is ≥ 0.1 A. An accepted CLEAR leaves
  OFF/STOP with MOE = 0 and CCR1 off. Only a **new** code 7 (or START) enables PWM again.

## 6. Owner bench handoff (bare Nucleo only)

**Preconditions:**
* J3 unplugged at the Nucleo end; Buck PCB unpowered.
* Flash approved by the owner.
* 10 kΩ PA8 → GND fitted (stands in for R4).
* All test voltages come from the Nucleo 3V3 through resistors.

**Record:** instrument models, sample rates, probe type; the measured 3V3 and VREF+ (`vrefp_mv`).

### 6.1 Pins and approved simulated inputs

| Signal | MCU pin | Nucleo header | Direction | Approved simulated pin voltage | Real quantity (Buck scaling) |
|---|---|---|---|---|---|
| VOUT sense | PA0 (ADC12_IN1) | A0 = CN8-1 | input | 0 … 2.20 V, through ≥ 1 kΩ | VOUT = V(PA0) / 0.2444 (0 … 9.0 V) |
| VIN sense | PA1 (ADC12_IN2) | A1 = CN8-2 | input | 0 … 3.14 V for the ADC checks. **< 0.20 V (keep 0 V) during BENCH D50** | VIN = V(PA1) / 0.2326 (0 … 13.5 V) |
| Current sense | PB0 (OPAMP3 VINP0) | A3 = CN8-4 | input | 0 … 0.19 V, through ≥ 1 kΩ; **never floating, never negative** | I = V(PB0) / 0.1 Ω (0 … 1.9 A) |
| IAMP | PB1 (OPAMP3 out = ADC1_IN12 = COMP1_INP) | CN10-24 | **output of OPAMP3: observation point only, do not drive or load** (≥ 1 MΩ probe) | expect 16 × V(PB0) | 1.6 V/A |
| PWM | PA8 (TIM1_CH1) | D7 = CN9-8 | output | 10 kΩ to GND | Q1 gate drive on the PCB (not connected) |
| Marker | PB5 | D4 = CN9-5 | output | — | high during the control ISR |
| NRST | NRST | CN6-3 / B2 | in/out | — | — |
| 3V3 / GND | — | CN6-4 / CN6-6, CN6-7 | supply | source for all test networks | — |

**Fixture** (as in r1):
* P_VIN: 10 kΩ pot 3V3 ↔ GND, wiper → 1 kΩ → PA1.
* P_VOUT: 10 kΩ pot, wiper → 1 kΩ → PA0.
* P_I: 3V3 → 18 kΩ → node Y → 1 kΩ pot → GND, with the pot wiper and node Y on switch SW1; SW1
  common → 1 kΩ → PB0. Position A = wiper (0 … 174 mV); position B = node Y ≈ 174 mV ≈ 1.74 A.

The VIN, VOUT and current figures are **equivalent Buck quantities only**. Nothing here applies
real voltage or current to a power stage.

### 6.2 Order of work

**Step 1: raw ADC, one input at a time, in STOP.** PA8 stays low throughout; `state` = 0; `moe` = 0.

| ID | Action | Pass |
|---|---|---|
| F0 | Reset; `mdw 0x20000020 32` | magic `0x53323232`, `init_err` 0, `state` 0, `vrefp_mv` 3150 … 3400 (≈ 3250 expected), `dac_code` = round(2400 / `vrefp_mv` × 4095) ± 1, LD2 off |
| S0 | `mdw 0x200000a8 5` ten times | word 0 = word 4 in most reads; the value rises between reads |
| A1 | PB0 = 0 V, PA0 = 0 V; vary **PA1 only**: 0, 1.00, 2.39, 3.02 V (DMM) | `raw_vin` = V(PA1) / VREF+ × 4095 ± (1 % + 8 counts); `raw_vout` and `raw_iamp` unchanged |
| A2 | PA1 = 0, PB0 = 0; vary **PA0 only**: 0, 0.50, 1.50, 2.20 V | `raw_vout` likewise; the others unchanged |
| A3 | PA0 = PA1 = 0; vary **PB0 only** (SW1 = A): 0, 30, 60, 90 mV | V(PB1) = 16 × V(PB0) ± (1 % + 50 mV) (DMM on PB1); `raw_iamp` = V(PB1) / VREF+ × 4095 ± (1 % + 8); others unchanged. Keep PB0 < 100 mV here (software OC at 1.0 A) |

**Step 2: cadence and sampling phase.** Still in STOP for M0; P1/P2 use BENCH D50 with PA0 and
PA1 rewired as described.

* **Trigger:** TIM1 update → TRGO2, at counter **underflow**. That is the middle of the PA8 low
  interval [DOC]; bench check P1.
* **Conversion order:** rank 1 IAMP (PB1), rank 2 VOUT (PA0), rank 3 VIN (PA1).
* **Per rank:** 24.5 sampling + 12.5 conversion cycles at 42.5 MHz = 0.871 µs.
* **Calculated sampling windows after the update event**, including ≤ 50 ns trigger latency:

  | Rank | Sampling window | Corresponding Buck event |
  |---|---|---|
  | 1, IAMP | 0.05 – 0.63 µs | — |
  | 2, VOUT | 0.92 – 1.50 µs | — |
  | 3, VIN | 1.79 – 2.37 µs | crosses the PA8 rising edge for D > 0.77 (S2-0 M3) |
  | end of sequence (JEOS) | ≈ 2.66 µs | — |
* **PB5** is high for the whole control ISR. It rises after JEOS plus interrupt entry (estimated
  ≈ 2.8 µs after the update event) and falls when the ISR ends. **PB5 marks sequence completion and
  processing, not the sampling instant** (S2-0 M1).

| ID | Action | Pass |
|---|---|---|
| M0 | STOP; capture PB5 for 1 s (logic analyzer). Then two `mdw 0x200000a8 5` reads 10 s apart, timed by hand | PB5 period 100.0 µs ± 1 % with **no missing pulse** in 1 s (export the edges; count = 10 000 ± 100); `seq_begin` rises ≈ 10 000 per second (hand-timed, ±10 %; the PB5 capture is the cadence proof); PB5 width = ISR time, recorded; `isr_cycles_max` / 170 < 20 µs |
| P1 (coarse, logic analyzer + mailbox) | PA0: disconnect P_VOUT, wire **PA8 → 1 kΩ → PA0** (no capacitor). PA1 = 0, PB0 = 0. `mww 0x200000a0 7` (D50). Read `mdw 0x200000a8 5` 20 times. Then STOP | `raw_vout` < 100 counts in every coherent read: VOUT is sampled while PA8 is **low**. ≈ 4 000 counts would mean sampling in the high interval, i.e. update at overflow (**FLAG**; stop). `state` may become 3 (no effect in BENCH D50); STOP afterwards |
| P2 (fine, **analog scope**) | PA0 fed from 3V3 via 100 kΩ / 100 kΩ (≈ 1.6 V, 50 kΩ source); PB0 = 0 (rank 1 near 0 V). BENCH D50. Scope CH1 PA8, CH2 PA0 (10× probe, DC), CH3 PB5; trigger on the PA8 falling edge | A small dip on PA0 (the sample-and-hold capacitor charge-sharing kick) marks the start of rank 2 sampling: expected **5.0 µs + 0.92 µs ≈ 5.9 µs after the PA8 falling edge** (underflow = 5.0 µs after the falling edge at D50). Repeat on PA1 (rank 3, ≈ 6.8 µs). Record the measured delays. ADC values in this set-up are not accurate (high source impedance); diagnostic only. STOP afterwards and restore the fixture |

**Step 3: hardware break, latching and recovery** (BENCH D50, isolated bare board). Only after
steps 1 and 2 pass.

**Threshold (calculated):**
* DAC3 code = round(2.40 V / VREF+ × 4095): **3024 at VREF+ = 3.250 V** (2978 at 3.3 V).
* COMP1_INM = code × VREF+ / 4095 = **2.400 V**.
* **Calculated PB0 trip** = 2.400 V / 16 = **150.0 mV**, i.e. 1.50 A equivalent.
* Design tolerance band ≈ 145 … 155 mV. It covers PGA gain ±1 % and offset ±3 mV, and COMP1 offset
  −9 … +3 mV ÷ 16. DAC3 accuracy is not included.
* Hysteresis on release: 7 … 32 mV at PB1 (0.4 … 2 mV at PB0).

**Measured trip point: PENDING (K1).**

| ID | Action | Pass |
|---|---|---|
| K1 | STOP, SW1 = A; raise P_I slowly until `comp1` = 1; DMM on PB0 and PB1 | Record V(PB0) and V(PB1) at the trip (pending measured value). Expected 2.40 V at PB1 within the band. The break fires even with MOE = 0: `bif` = 1, `state` 3, `fault_primary` 3. Lower P_I: `comp1` = 0 again |
| K1b | With COMP1 high (SW1 = B), `mww 0x200000a0 3` (CLEAR) | result 6; `clear_blockers` has 0x08 and 0x10. SW1 = A, P_I = 0, CLEAR → result 1, `bif` 0, `state` 0, **PA8 stays low** |
| K2 | P_I = 0 (SW1 = A), PA1 = 0. `mdw 0x200000bc 8` (note `sw_off_isr`, `sw_off_main`). `mww 0x200000a0 7` → result 1, `test_mode` 1, PA8 D50 (10.00 µs / 20.00 µs), `moe` 1. Scope: CH1 PA8, CH2 PB1 (trigger rising through 2.4 V), CH3 PB0. Flip SW1 to B | PA8 low and **stays low**; delay PB1 crossing 2.40 V → PA8 low recorded (Rev B assumes ≤ 3 µs including filters; no pass limit set before measurement); `moe` 0, `bif` 1, `comp1` 1; **`sw_off_isr` and `sw_off_main` unchanged** (hardware attribution); `test_mode` still 1 |
| K3 | SW1 still B: `mww 0x40012c44 0xb400`, then `mdw 0x40012c44` | MOE (bit 15) reads 0: it cannot be set while the break is active; PA8 low |
| K4 | SW1 still B: CLEAR (3); code 7; START (2) | CLEAR 6 (blocked by COMP1); code 7 → result 2 (STOP needed first); START → 2; PA8 low |
| K5 | SW1 = A, P_I = 0; STOP (1) → result 1, `test_exit` 1, `test_mode` 0; CLEAR (3) → result 1 | `bif` 0, `moe` 0, `state` 0, PA8 **low for ≥ 10 s** (no automatic restart) |
| K6 | Fresh `mww 0x200000a0 7` | result 1; PA8 D50 again. Then STOP |
| K7 | In BENCH D50, raise PA1 above 0.25 V | exit within one 100 µs sample: `test_exit` 3, `sw_off_src` 4, PA8 low. Set PA1 = 0 again |
| K8 | BENCH D50, P_I between 100 and 145 mV (software OC only, COMP1 low) for 1 s | **PA8 keeps switching** (software response excluded); `state` 3, `fault_primary` 6. Then STOP: PA8 low, `sw_off_src` 2. P_I = 0, CLEAR |

**Procedure correction from the 2026-12-08 bench (K1b, K5, K8 CLEAR steps):**
* CLEAR is refused (result 6, `clear_blockers` 0x01) while any fault condition is present. That
  includes VIN undervoltage when PA1 = 0 V: frozen Stage 1 `fault_clear_blockers()`,
  `FAULT_CLR_CONDITION`. The "CLEAR → result 1" expectations above therefore need a valid VIN
  input while CLEAR is sent.
* **Fixture used by the owner:** for CLEAR only, PA1 (A1) is driven by a divider from Nucleo 3V3,
  10 kΩ above and 47 kΩ below (≈ 2.70 V at the pin, within the 0 … 3.14 V approved range;
  ≈ 11.6 V equivalent VIN, inside the 10.5–13.5 V window), with PB0 (A3) grounded. A1 then goes
  back to GND before any code 7. **PA1 ≥ 0.233 V ends or refuses BENCH D50** (VIN interlock), so
  the divider must never be connected while D50 is wanted.

### 6.3 Not attempted in this handoff

* the open-loop START/ramp tests;
* the r1 software-fault tests (S0–S3, O1, U1, N1);
* the exception tests X1 and W1.

They remain valid and can be run later with the r1 fixture (buck emulator), using the r1 procedure
in Git history / `results/s2_2_build`. They are not needed for this handoff's acceptance.

### 6.4 What needs which instrument

| Measurement | Logic analyzer (24 MS/s) | Analog scope needed |
|---|---|---|
| PB5 cadence, missing pulses, PA8 D50 period and high time | yes (±41.7 ns per edge) | — |
| PA8 low after a break; latching; no restart | yes | — |
| Break delay PB1 → PA8 (tens of ns expected) | **no** (resolution 41.7 ns, PB1 is analog) | yes (≥ 200 MHz, ≥ 1 GS/s) |
| Trip voltage at PB0 / PB1, hysteresis | no | DMM / scope |
| Sampling phase (P2) | no | yes |
| PA8 pulses < 42 ns; intermediate levels (≈ 2.6 V undriven) | no | yes |

### 6.5 NRST / PA8 regression capture (S2-1 DEFECT-S2-001 carry-over)

S2-2 start-up order (by source):
* PA8 is analog with no pull from reset until `s22_pwm_init()`. That runs after the analog
  initialization: ADC calibration, VREFINT and offset averaging, about a millisecond or more, not
  measured.
* The only interrupt (ADC JEOS, which pulses PB5) is enabled after PA8 is handed to TIM1. PB5
  stays low until then.

| ID | Set-up | Pass / record |
|---|---|---|
| R1 | 10 kΩ PA8 pull-down; CH0 PA8, CH7 PB5, CH2 NRST (CN6-3); 24 MS/s, glitch filter off; ≥ 50 resets with B2; window: NRST falling → 20 ms after release | **Zero PA8 high samples** in every capture (logic-level statement only, ≥ 42 ns). Record the time NRST rise → first PB5 pulse. Any PA8 high sample: record it as a DEFECT-S2-001 occurrence for S2-2 (do not filter) |
| R2 | Same, 10 kΩ **pull-up** instead (never both) | PA8 high during reset; one falling edge when TIM1 takes the pin; record its time after NRST rise; the first PB5 pulse comes **after** that edge (expected ≈ 100 µs later) |
| R3 (scope) | Pull-down; scope PA8 and PB5 at ≥ 1 GS/s, trigger PA8 rising ≈ 1 V, ≥ 50 resets | no trigger (closes the < 42 ns gap the analyzer cannot see) |

### 6.6 STOP-before-halt (mandatory)

Before any `halt`, breakpoint or `reset halt`:
1. `mww 0x200000a0 1`, then `mdw 0x200000a0 2` → result 1.
2. `mdw 0x200000bc 1` → `test_mode` 0.
3. `mdw 0x20000074` → `moe` = 0 (telemetry +0x54).
4. PA8 low on the analyzer.

RM0440 Rev 9 does not document the TIM1 output state during a halt. S2-1 H2 is only PARTIAL, and S2-2
has not been tested.

## 7. Bench results, r3, 2026-12-08 (owner-reported)

**Disposition: Key standalone bench functions demonstrated. Formal S2-2 acceptance remains
open.** This is not a PASS of S2-2. It does not authorize powered Buck integration.

Every value below is copied from the owner's report; none was measured or recomputed by Claude
Code. The captures and screenshots are not in the repository (§7.5).

### 7.1 Set-up

| Item | Value |
|---|---|
| Board | NUCLEO-G474RE, MB1367 C-04, bare. **Buck power stage unpowered and physically isolated, J3 disconnected throughout** |
| Firmware | S2-2 r3 (owner-identified; §4.1, §7.5) |
| A1 / PA1 (VIN sense) | **GND** for BENCH D50 and the dynamic break. **For CLEAR only:** divider from Nucleo 3V3, 10 kΩ above / 47 kΩ below, ≈ 2.70 V, to satisfy the firmware VIN condition (§6.2 procedure correction). Back to GND before the fresh D50 |
| A3 / PB0 (current sense) | stepped to **170.6 mV** (DMM) for the trip; **GND** afterwards and during CLEAR |
| Not reported | PA0 connection, PA8 pull resistor, instrument models, `vrefp_mv`, `dac_code`, `init_err`, `test_exit` after CLEAR, `state` values |

### 7.2 Observations

**Hardware shutdown (BENCH D50):**
* Before the trip, PA8 showed PWM at **50.104 kHz, 50.1 % duty**.
* With A3/PB0 at 170.6 mV, PA8 went to a **sustained low level**.
* After the trip: COMP1 / BIF / MOE = **1 / 1 / 0**; TIM1_BDTR = **`0x3400`**.
* BENCH D50 stayed active, and **`sw_off_isr` = `sw_off_main` = 0** (unchanged).
* This supports attribution of the shutdown to the hardware break path (§5.3 attribution rule).
* The ≈ 3 s position of the transition in the capture is elapsed time from capture start.
  **Trip-to-shutdown latency was not measured.**
* 170.6 mV is the applied level, not a trip-threshold measurement: it lies above the calculated
  150.0 mV (band ≈ 145 … 155 mV).

**No automatic restart:**
* After A3 returned to GND: COMP1 / BIF / MOE = **0 / 1 / 0**; PA8 stayed low.
* CLEAR (with the VIN divider on A1, A3 grounded) was accepted with **result 1**. Afterwards
  COMP1 / BIF / MOE = **0 / 0 / 0**.
* A separate **10 s capture** showed PA8 low after CLEAR.

**Manual re-enable and final STOP:**
* With A1 back on GND, a fresh D50 (code 7) was accepted with **result 1**; TIM1_BDTR =
  **`0xB400`**, so MOE was set.
* **No separate pin-level capture of PWM exists for this re-enable.**
* Final STOP was accepted with **result 1**; TIM1_BDTR returned to **`0x3400`**; a final **10 s
  capture** showed PA8 low.

**Inference (firmware behaviour, not an extra measurement):** BENCH D50 and CLEAR are executed
only when analog initialization succeeded. So `init_err` was 0 in this session, but its value was
not reported.

### 7.3 Mapping to the acceptance rows (§6.2 and Stage 2 README §6)

| Row | Credited by the 2026-12-08 evidence | Still open |
|---|---|---|
| F0, S0, A1–A3 | — | all: raw readings, coherence, one-input-at-a-time checks |
| M0 | — | PB5 cadence and missing-pulse check for S2-2 |
| P1, P2 | — | **ADC sampling phase** (also S2-1 P3) |
| K1 | COMP1 = 1 with PB0 at 170.6 mV (above the calculated trip) | **measured trip point** at PB0/PB1; hysteresis; `state` 3 / `fault_primary` 3 |
| K1b | — | CLEAR refused while COMP1 is high (result 6, blockers 0x08/0x10) |
| K2 | D50 at the pin (50.104 kHz, 50.1 %); PA8 low and stays low after the trip; `moe` 0, `bif` 1, `comp1` 1; `sw_off_isr` / `sw_off_main` unchanged (0); BENCH D50 still active: **hardware attribution supported** | **quantitative break latency** PB1 crossing → PA8 low (scope) |
| K3 | — | MOE cannot be set while the break is active (`0xb400` write test) |
| K4 | — | CLEAR / code 7 / START refused while COMP1 is high |
| K5 | no restart with COMP1 low and BIF still 1 (0/1/0, PA8 low); CLEAR accepted (result 1); then 0/0/0; PA8 low in a 10 s capture | the STOP-then-CLEAR order and `test_exit`, `state` 0 were not recorded (CLEAR was sent directly; §6.2 correction) |
| K6 | fresh code 7 accepted (result 1), BDTR `0xB400` (MOE set); STOP accepted (result 1), BDTR `0x3400`, PA8 low in a 10 s capture | **pin-level PWM after the re-enable** |
| K7 | — | VIN interlock exit (`test_exit` 3) |
| K8 | — | software-response exclusion with COMP1 low |
| R1–R3 | — | **reset-transient verification** for S2-2 (DEFECT-S2-001 regression) |
| §6.6 | — | debug-halt behaviour for S2-2 |
| Rev B T1 (README §6) | 50 kHz ± 1 % and duty within 1 % at D50 (50.104 kHz, 50.1 %) | PA8 low in reset (R1–R3) and when halted |
| Check B1 (README §6) | break forces PA8 low; no restart before CLEAR **and** a fresh enable | PA8 low against a pull-up; MOE cannot be set while the break is active (K3) |

S2-1 carry-over is unchanged: R1 / DEFECT-S2-001 and every S2-1 PARTIAL or NOT VERIFIED item stay
open. The start-up current-offset failure investigated earlier (`init_err` 0x20 on r2; ES0430
2.7.9 debugger-conversion analysis) has no reported resolution. F0 and A1–A3 cover it.

### 7.4 Still needing physical measurement

* F0, S0, A1–A3, M0;
* P1–P2 (sampling phase);
* K1 (trip point), K1b, the K2 latency, K3, K4, K7, K8, and the K5/K6 parts listed above;
* R1–R3 (reset transient);
* debug-halt behaviour for S2-2;
* programmed-image traceability (§7.5).

### 7.5 Evidence index

| Evidence | Status |
|---|---|
| Logic-analyzer capture of the trip (D50 → sustained low, ≈ 3 s mark), screenshot and raw `.sal` | **OWNER-HELD / PENDING IMPORT** |
| 10 s capture after CLEAR (PA8 low), screenshot and raw `.sal` | **OWNER-HELD / PENDING IMPORT** |
| Final 10 s capture after STOP (PA8 low), screenshot and raw `.sal` | **OWNER-HELD / PENDING IMPORT** |
| OpenOCD terminal output (mailbox results, COMP1/BIF/MOE, TIM1_BDTR, `g_s22_dbg`) | **OWNER-HELD / PENDING IMPORT** |
| DMM reading A3/PB0 = 170.6 mV | owner report only |
| Programming record (tool, verify result, checksum; r3 expects `0x001064F4`) | **not reported**; needed to trace the bench image to `results/s2_2_r3_build/` |

No capture file for this session was found in the repository (checked 2026-12-08).

## 8. Remaining blockers and residual risks

| ID | Item | Effect / next step |
|---|---|---|
| B1 | S2-2 physical evidence is partial: key standalone functions demonstrated (r3, 2026-12-08); formal acceptance open; captures pending import | §7.3, §7.4, §7.5 |
| B2 | S2-1 R1 / DEFECT-S2-001 open; S2-1 PARTIAL items open | S2-1 report §5; §6.5 here |
| B3 | Input current-limiting network: PCB input 10.28 V < 10.5 V START minimum; the 1.93 V idle drop is unexplained | owner; thresholds are not lowered |
| B4 | Owner decisions M1, M2/M3, M5 | owner |
| B5 | TIM1 LOCK = 00, COMP1 LOCK = 0 (bring-up) | before Stage 6/7 |
| B6 | No COMP1 blanking; PB1 is shared by the ADC (S/H kick-back) and COMP1 | Stage 4 observation |
| B7 | L1 Isat unqualified | before powered tests |
| B8 | BENCH D50 bypasses the software fault shutdown by design | bare board only. Refused and left when VIN ≥ 1 V, but that interlock is not a substitute for keeping J3 unplugged |
| B9 | Powered Buck integration | **BLOCKED** |
