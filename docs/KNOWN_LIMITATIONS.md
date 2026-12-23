# Known limitations and open risks

> **Status 2026-12-23 - hardware phase complete. This section supersedes the items marked below;
> the original 2026-12-22 text is kept unchanged after it.**
>
> * Superseded: items 1, 3 and 5 ("p3_fw has not run on hardware", HW-P02 pending). The integrated
>   image ran on the three-board bench: HW3-P1 / HW3-P2 PASS, TC01 PASS (3 runs), TC02 PASS, TC04
>   FAIL (see `Results_And_Demo/TEST_SUMMARY.md`). Item 4 (`isr_max`): re-measured on hardware,
>   maximum observed 2574 cycles (limit 3060).
> * Superseded: item 17's diagnosis ("faulty laboratory power supply"). HW_OC latches recurred at
>   power-up and at idle after the supply change and after the J3.5 ground repair
>   (`results/tc01_hwoc_after_gnd_fix.log`, `results/tc04_retest_startup.log`). **Physical root
>   cause unresolved.** Protections unchanged: the latch refuses ARM and needs an operator CLEAR.
> * Superseded: item 16 - the project is being prepared for a public Git repository.
> * New: **TC04 overall hardware FAIL** - final retest steady voltage 2075 mV against 1950-2050 mV
>   (single last-RUNNING sample; threshold not relaxed). Timeout, shutdown and diagnostic checks
>   passed online.
> * New: **diagnostic line truncation** - firmware response lines are capped at 240 characters
>   (`P3_DIAG_OUT_MAX`); after about 1000 s uptime the `D SYS` line loses `out_en`. The PC client
>   detects it and reports BLOCKED; the firmware limit is not changed.
> * New: only TC01, TC02 and TC04 were powered on hardware; TC03, TC05 and TC06 are SIL-only.

## Evidence

1. **p3_fw has not run on hardware.** Not flashed, not measured. All results are build, static,
   unit, host-integration and SIL evidence.
2. **SIL uses a simulated converter**: the frozen Stage 1 averaged plant with ideal measurements and
   an emulation of the `main_p3.c` ISR glue. ADC noise, offsets, timing jitter, the real TIM1 /
   COMP1 behaviour and the HAL/FDCAN hardware are not exercised. The firmware-only start-up code
   (`main()`, NVIC checks, UART driver, FDCAN port on silicon) is covered only by review and static
   inspection; one start-up defect (NVIC check before the ADC interrupt was configured) was found
   by review and fixed - more such defects can only be found on hardware.
3. **Project 1 hardware evidence does not transfer**: it was ARMCC V5.06u7 at -O0 (Windows-only
   AXF). Project 3 compiles the same P1 sources with GCC 10.3 at -O2. HW-P02 must re-establish the
   CAN behaviour on silicon.
4. **Project 2 changes in the integrated image**, each untested on the power stage: clock source HSE
   24 MHz (Project 1 tree) instead of HSI16 (same 170 MHz SYSCLK); `HAL_Init` / `HAL_MspInit` (also
   disables the UCPD dead-battery pull-downs, PB4/PB6, unused by P2); three additional interrupts
   below the control ISR; one extra store in the control ISR (+7 instructions); the foreground loop
   now runs the protocol stack. The P2 controller and driver object code is identical to S5-03C,
   but `isr_max` must be re-measured (limit 3060 cycles).
5. Owner-reported (not archived) source evidence: P1 FI-04 10/10, P2 S5-03C bench, P2 S5-05 2 V run.

## Functional scope

6. Voltage control only; current is a constraint (requests below the 300 mA envelope at 2 V are
   refused; measured current above the request for 20 ms stops the output). No constant-current
   regulation; CC-mode BCL requests are refused.
7. Only 2.0 V is enabled. 5 V is a compile-time option, not hardware-approved; 8 V cannot be built.
8. Bench profile far outside GB/T 27930 ranges; Project 1 PROVISIONAL parameters unchanged; no
   compliance or certification claim. The Python vehicle was checked against Project 1 recordings
   and the Project 1 charger, i.e. the same reading of the standard (interoperability unknown).
   Unimplemented in the vehicle: BEM, vehicle-side timeouts, CTS time sync.
9. CCS resolution 0.1 A (nearest-step rounding, error -50..+49 mA); telemetry current reads about
   10 mA low (P2 D-2). `charge_time_min` and CSD energy remain 0 (Project 1 behaviour).
10. Freeze frame and event log are RAM only. Flash persistence: record format and CRC are
    host-tested; no flash region, erase/program path or power-cycle evidence (PENDING).
11. A run is capped at 60 s per START (S5-04A step plan); longer runs need a documented decision.

## Interfaces and tooling

12. Selected vehicle link: the physical F103 B vehicle (three-board STEP 07 bench, docs/F103B_VEHICLE.md);
    scenario selection by reflashing (no UART on F103 B). The F103 A serial-bridge transport
    (`pc/transport/f103_bridge.py`) is preserved but not developed further: **The F103 A bridge protocol is
    not available in the workspace**; the transport is protocol-independent and only the public
    SLCAN codec exists, unverified for F103 A (docs/F103A_BRIDGE.md). The G474 transceiver wiring
    with an active F103 A bridge (TXD contention in the recorded topology) must be confirmed.
    SocketCAN remains as an alternative and was never used on a bus; WSL USB pass-through not verified.
13. The P1 two-process vcan SIL (`linux_sil_vcan`) is skipped: it needs root to create vcan0.
14. Static stack analysis resolves function-pointer calls by a hand-written table; the runtime
    watermark (`STATUS stack_free`) needs hardware.
15. `scripts/` is reserved by the implementation sandbox: the real scripts are in `tools/`,
    `scripts/*.sh` are one-line wrappers.
16. Project 3 is not under version control (not requested); the Project 1 release source and the
    Project 2 S2-2..S5 work remain uncommitted in their original locations.

## Unresolved hardware risks (inherited, not masked)

17. Intermittent HW_OC (TIM1 BIF) at 12 V power-up (P2 S5-05 4.2): OPERATOR-REPORTED diagnosis
    2026-12-22 - caused by a faulty laboratory power supply (no measurement data in the workspace).
    Protections unchanged; the firmware reports a latched HW_OC, refuses ARM and never clears it
    automatically.
18. DEFECT-S2-001 (narrow PA8 pulses at reset release) open; L1 Isat unqualified; long-duration
    and thermal behaviour not demonstrated.

## Added 2026-12-22 (F103 B work)

19. Weak-symbol linking defect found by the new image inspection and fixed in both firmwares:
    `HAL_MspInit` (G474) and the F103 B IRQ handlers / `HAL_MspInit` were not linked from static
    libraries. The G474 image hash changed (`p3_fw.elf` 367321b0...); P2 controller code is still
    identical to S5-03C (inspection P01).
20. Project 2 received an external commit `2467096` (2026-12-22 12:17, "release: record Project 2
    functional acceptance") outside this session; the Project 3 P2 copy predates it (baseline still
    reproduces the archived S5-03C image byte-identically).
