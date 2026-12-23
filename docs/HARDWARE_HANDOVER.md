# Hardware handover - three-board bench (owner-operated)

> **Historical document (written 2026-12-22, before the hardware runs).** Superseded statements:
> "Nothing below has been executed" and section 7 - the procedure was executed on 2026-12-23
> (results in `results/hw_20261223_*`, summary in `Results_And_Demo/TEST_SUMMARY.md`); the **tc04**
> pass row - TC04 ends in EXIT (phase 7) after 1 s in TIMEOUT (6) and is judged by
> `pc/tc04_oracle.py`; section 5 - the supply diagnosis did not hold, HW_OC root cause unresolved
> (`docs/KNOWN_LIMITATIONS.md`). Verified wiring with sources: `docs/BENCH_TOPOLOGY.md`.

Nothing below has been executed; no Project 3 image has run on hardware. Every step needs the
owner's authorization. Power steps stay inside the Project 2 S5-04A envelope (2.0 V only, VIN 12 V,
10.1 ohm, supply limit 0.10 A, attended). The scripts never arm the converter: the operator types
`ARM 2000`. Default profile: 2.0 V.

Architecture (STEP 07 topology, `docs/reference/p1/HARDWARE_TOPOLOGY.md`): G474 = charger + Buck
controller; F103 A = passive CAN transceiver carrier, MCU held in reset; F103 B = physical vehicle
(p3_vehicle_<tc>); PC = G474 USART2 diagnostics, flashing, reports. The F103 A serial-bridge
transport (`pc/transport/f103_bridge.py`) is kept for future use and not used here.

## 1 Wiring (original STEP 07 arrangement)

| # | From | To | Note |
|---|---|---|---|
| W1 | G474 PA12 FDCAN1_TX (Morpho CN10 pin 12) | F103 A board PD1050S **TXD** | wire |
| W2 | G474 PA11 FDCAN1_RX (Morpho CN10 pin 14) | F103 A board PD1050S **RXD** | wire; verify Morpho pins on the board (UM2505) |
| W3 | F103 A NRST | GND for the whole run (SW2 held / jumper) | MCU in reset = GPIOs floating; it must not drive TXD/RXD; reset is not isolation (back-powering through PB8/PB9 not quantified) |
| W4 | F103 A PD1050S supply | 5 V (in STEP 06.3 supplied from the G474 side); carrier rails on | owner-reported |
| W5 | F103 B PB9 CAN_TX / PB8 CAN_RX (remap 2) | F103 B on-board PD1050S TXD / RXD | on the board |
| W6 | F103 A CANH / CANL | F103 B CANH / CANL | CANH-CANH, CANL-CANL, twisted pair |
| W7 | termination | 120 ohm at each end (about 60 ohm CANH-CANL, unpowered) | measure unpowered |
| W8 | GND | G474, F103 A, F103 B common | |
| W9 | PD1050S pin 8 (S) on both boards | GND (normal mode) | owner check (HARDWARE_TOPOLOGY section 2) |
| W10 | Buck J3 (PA8 PWM, PA0 VSENSE, PA1 VINSENSE, PB0 ISENSE, GND) | G474 | power tests only; disconnected for flashing and passive tests |

## 2 USB connections and identification

| USB device | Function | Linux |
|---|---|---|
| NUCLEO-G474RE ST-LINK V3 (0483:374E) | G474 SWD + USART2 VCP (diagnostics) | `/dev/ttyACM0` |
| F103 B probe on CN1 (0483:3752 in the STEP 07 records) | F103 B SWD flashing | - |

```powershell
usbipd list ; usbipd bind --busid <id> ; usbipd attach --wsl --busid <id>   # Windows, both probes
```
```sh
lsusb -v -d 0483: 2>/dev/null | grep -E "idProduct|iProduct|iSerial"   # both ST-LINK serials
ls -l /dev/serial/by-id/                                                 # G474 VCP stable path
cp tools/boards.local.example tools/boards.local   # lines:  G474 <serial>   F103B <serial>
```

## 3 Build and flash (Buck supply OFF / J3 disconnected)

```sh
sh tools/run_all.sh                                          # "run_all: PASS"
cat results/firmware/SHA256SUMS.txt results/f103b/SHA256SUMS.txt
sh tools/flash.sh --stlink <G474>                            # dry run
P3_FLASH_AUTHORIZED=yes sh tools/flash.sh --stlink <G474> --execute --run
sh tools/flash_f103b.sh --stlink <F103B> --scenario tc01     # dry run
P3_FLASH_AUTHORIZED=yes sh tools/flash_f103b.sh --stlink <F103B> --scenario tc01 --execute --run
```

## 4 Test workflow (dry run without --execute)

`D=/dev/serial/by-id/<G474 VCP>`. For each vehicle test the script asks the operator to (1) flash
the scenario image and HOLD the F103 B reset, (2) armed tests only: type `ARM 2000`, (3) release the
F103 B reset; it then only reads STATUS (100 ms) and ends with STOP + DISARM.

| Step | Command | Pass criteria |
|---|---|---|
| G474 passive | `sh tools/test_hardware.sh --diag-port $D --scenarios p1 --execute` | fw=0.1.0; init_err 0; out_en 0; wdg 1; NVIC ok (0/4/5/6) |
| Unarmed session | `... --scenarios p2 --execute` (F103 B tc01) | refusal NOT_ARMED; adapter never RUNNING; out_en 0 throughout |
| Both passive | `sh tools/test_hardware.sh --diag-port $D --execute` | both PASS |
| Authorized 2 V | `sh tools/test_hardware.sh --diag-port $D --allow-power --scenarios tc01 --execute`, type `I SUPERVISE THE POWER STAGE AT 2 V` and `ARM 2000` | below |

| Scenario (`--scenarios`) | Pass |
|---|---|
| tc01 | RUNNING; steady vout 1950-2050 mV, iout 160-215 mA; P1 phase 5 (END); out_en 0 at the end; no adapter fault |
| tc02 | as tc01 (vehicle BST after 2 s) |
| tc03 | RUNNING, script sends STOP after 3 s; END; no fault |
| tc04 | RUNNING, then P1 phase 6 (TIMEOUT); FREEZE trigger 3 crc_ok 1; out_en 0 **(superseded: see note at top)** |
| tc05a / tc05b / tc05c | never RUNNING; refusal CLAMPED / CURRENT / MODE_CC; out_en 0 |
| tc06 | RUNNING at 2 V, then refusal CLAMPED and out_en 0; vout never > 2100 mV |
| all | vout max <= 2100 mV, iout max <= 300 mA; DMM 2.00 +- 0.05 V while running; supply never in CC; `STATUS isr_max` <= 3060 |

Recommended order: p1, p2, tc05a/b/c (no output expected), tc01, tc02, tc03, tc04, tc06. Abort
(B1 on the Nucleo or STOP) on DMM > 2.10 V, iout > 300 mA, supply in CC, smell/heat, any unexpected
fault. After each test the G474 needs no reset (`RESTART` is sent); the F103 B is reset by the operator.

## 5 Power-up HW_OC (superseded diagnosis: see note at top)

Operator-reported diagnosis (2026-12-22): the intermittent 12 V power-up HW_OC events were caused by
a faulty laboratory power supply. Recorded as OPERATOR-REPORTED (no measurement data in the
workspace). All overcurrent protections are unchanged (COMP1 -> TIM1 break 1.5 A, software OUT_OC
1.0 A, the adapter current-limit stop); a latched HW_OC is still reported, refuses ARM and is never
cleared automatically. Use a known-good, current-limited supply; if HW_OC appears again at
power-up, stop and record it.

## 6 Evidence to return

`results/hw_<stamp>/` (hw.json, REPORT.md), serial transcript, OpenOCD output of both flashes,
DMM / supply readings, optional `g_p3v` read-out and logic-analyser captures.

## 7 Remaining blockers

No Project 3 image (G474 or F103 B) has run on hardware; GCC builds of code previously validated
with ARMCC; WSL USB pass-through (usbipd) not verified; Morpho pin numbers and PD1050S pin 8 to be
checked on the boards.
