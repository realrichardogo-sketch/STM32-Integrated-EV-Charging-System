# Bench topology - verified architecture and wiring

This is the engineering reference for the Project 3 bench. It replaces the AI-generated
illustrations that were withdrawn from publication on 2026-12-23 because of wrong pin labels and
signal directions (originals kept privately, not published). Each row names its source; connector
pin numbers that are not recorded in the project are deliberately **not** given.

**Scope: a low-voltage firmware test bench, not an EV charger.** A buck converter regulates 2.0 V
into a 10.1 ohm resistor from a 12 V laboratory supply. There is no battery, no isolation, no high
voltage, and no conformance or safety certification.

## 1 Firmware architecture (one STM32G474RE image)

```mermaid
flowchart LR
    PC["PC (Python)<br/>test runner, operator"] <-->|"USART2 via ST-LINK VCP<br/>115200 8N1"| DIAG
    subgraph G474["STM32G474RE - p3_fw (single image)"]
        direction LR
        P1["Project 1<br/>GB/T 27930 charger node<br/>(session, timeouts, CEM)"]
        subgraph P3["Project 3 integration"]
            AD["Output adapter output_p2.c<br/>command validation, ARM gate,<br/>measurement freshness, fault -> DISARM / STOP"]
            DIAG["Diagnostics p3_diag.c<br/>STATUS FAULT EVENTS FREEZE ARM STOP CLEAR"]
            LOG["Event ring + CRC freeze frame<br/>p3_evlog.c"]
        end
        P2["Project 2<br/>supervisor + PI voltage loop<br/>10 kHz ADC ISR (CCM RAM)"]
        P1 -->|"output command<br/>(2.0 V, 500 mA limit)"| AD
        AD -->|"stop request"| P1
        AD -->|"START / STOP"| P2
        P2 -->|"measurements, faults"| AD
        AD --> LOG
        P1 --> LOG
        DIAG --- AD
    end
    P1 <-->|"FDCAN1 250 kbit/s"| CAN(("CAN bus"))
    P2 -->|"PA8 PWM"| BUCK["Buck PCB"]
    BUCK -->|"VSENSE, VINSENSE, ISENSE"| P2
```

* **Project 1** (unchanged source): GB/T 27930 charger state machine and transport; it decides
  *what* output is requested and enforces protocol timeouts (e.g. TO-14: no BCL for 1 s).
* **Project 2** (unchanged object code for controller and drivers): closed-loop buck control and
  protections (COMP1 vs DAC3 hardware trip at 1.5 A -> TIM1 break; software OUT_OC 1.0 A; VIN_UV).
* **Project 3** (new): the adapter between them, operator `ARM 2000` authorization (the converter
  never starts without it), the 2.0 V-only allowlist (BENCH profile; 5 V / 8 V disabled), measurement
  freshness (20 ms), diagnostics, event log, freeze frame, and the PC test framework.
* The **500 mA** in the command is the current *limit* requested by the vehicle (BCL), not the
  output current. The measured output current was about 180-211 mA (2.0 V / 10.1 ohm).

## 2 Hardware topology

```mermaid
flowchart LR
    subgraph NUC["NUCLEO-G474RE (charger + buck controller)"]
        PA12["PA12 FDCAN1_TX"]
        PA11["PA11 FDCAN1_RX"]
        PA8["PA8 TIM1_CH1 PWM"]
        ADC["PA0 VSENSE / PA1 VINSENSE / PB0 ISENSE"]
    end
    subgraph FA["F103-A board (MCU held in reset)"]
        TXD["PD1050S TXD<br/>(net shared with F103-A PB9)"]
        RXD["PD1050S RXD<br/>(net shared with F103-A PB8)"]
        XA["PD1050S CANH / CANL"]
    end
    subgraph FB["F103-B board (vehicle emulator)"]
        XB["on-board PD1050S<br/>PB9 TX / PB8 RX"]
    end
    subgraph BK["Buck PCB Rev B"]
        J31["J3.1 PWM in"]
        J3S["J3.2 VSENSE / J3.3 VINSENSE / J3.4 ISENSE"]
        OUT["2.0 V output"]
    end
    PA12 --> TXD
    RXD --> PA11
    XA <-->|"CANH-CANH, CANL-CANL<br/>120 ohm at each end"| XB
    PA8 --> J31
    J3S --> ADC
    SUP["12 V lab supply<br/>current-limited"] --> BK
    OUT --> LOAD["10.1 ohm / 25 W resistor"]
    DMM["DMM"] -.- OUT
```

### CAN link

| Signal | From | To | Source |
|---|---|---|---|
| CAN TX | G474 **PA12** FDCAN1_TX (AF9) | F103-A PD1050S **TXD** - the net also wired to F103-A **PB9** (CAN_TX) | P1 `docs/reference/p1/HARDWARE_TOPOLOGY.md` s.1; `HARDWARE_HANDOVER.md` W1 |
| CAN RX | F103-A PD1050S **RXD** - the net also wired to F103-A **PB8** (CAN_RX) | G474 **PA11** FDCAN1_RX (AF9) | same; W2 |
| F103-A MCU | NRST held low for the whole run | - | HARDWARE_TOPOLOGY s.3; W3. All its GPIOs are inputs, so the G474 is the only driver of TXD (no contention); reset is not isolation |
| Bus | F103-A CANH/CANL to F103-B CANH/CANL, twisted pair | - | W6 |
| Termination | 120 ohm at each end; about 60 ohm CANH-CANL measured unpowered | - | W7 (owner measurement) |
| F103-B | PB9 CAN_TX / PB8 CAN_RX (AFIO remap 2) to its on-board PD1050S | - | `firmware/p1/Project1_F103B_Receiver_CubeMX/Core/Src/can.c`; W5 |
| Ground | G474, F103-A, F103-B common | - | W8 |
| Bit rate | 250 kbit/s, classic CAN, 29-bit identifiers | - | `docs/RESOURCE_MAP.md` |

### Buck J3 interface (five wires)

| J3 | Signal | Direction | G474 pin (Nucleo Arduino label) | Source |
|---|---|---|---|---|
| J3.1 | PWM gate command (via R3 to the TC4426 driver) | **G474 -> Buck** | PA8 TIM1_CH1 (D7) | P2 `S2_2_HANDOFF.md:75` |
| J3.2 | VSENSE, output-voltage divider | Buck -> G474 | PA0 ADC12_IN1 (A0) | `S2_2_HANDOFF.md:76` |
| J3.3 | VINSENSE, input-voltage divider | Buck -> G474 | PA1 ADC12_IN2 (A1) | `S2_2_HANDOFF.md:77` |
| J3.4 | ISENSE, shunt signal | Buck -> G474 | PB0 OPAMP3 input (A3) | `S2_2_HANDOFF.md:78` |
| J3.5 | GND | - | GND | five-wire J3 (P2 `PROJECT_STATUS.md`); J3.5 ground repaired on 2026-12-23 (owner record) |

PB1 (OPAMP3 output, x16) feeds ADC1 and COMP1 on the Nucleo only; it is not a J3 wire.

### Power and load

| Item | Value | Note |
|---|---|---|
| Input | 12 V laboratory supply, current-limited | S5-04A envelope; HW_OC events at power-up remain unexplained (see limitations) |
| Output | 2.0 V CV, BENCH profile only | 5 V and 8 V are compiled out |
| Load | 10.1 ohm / 25 W resistor | about 0.2 A at 2.0 V; **not a battery** |
| Protection | COMP1 1.5 A hardware trip -> TIM1 break; OUT_OC 1.0 A; test limits vout <= 2100 mV, iout <= 300 mA | unchanged Project 2 thresholds |
| Independent check | DMM on the output during powered tests | |

### Photograph

[`Results_And_Demo/03_Bench_Photo.jpg`](../Results_And_Demo/03_Bench_Photo.jpg) shows the
white NUCLEO-G474RE with its jumper wires, the two blue STM32F103 development boards with their
green screw terminals and the CAN / signal wiring between them, USB and debug ribbon cables, and
the laptop. The Buck PCB, load resistor, supply and DMM
are not in this photograph.

## Sources

* Project 1: [`docs/reference/p1/HARDWARE_TOPOLOGY.md`](reference/p1/HARDWARE_TOPOLOGY.md) (CAN nets, F103-A reset rule)
* Project 2: [`firmware/p2/Stage2_STM32_Drivers/Stage2_FW/docs/S2_2_HANDOFF.md`](../firmware/p2/Stage2_STM32_Drivers/Stage2_FW/docs/S2_2_HANDOFF.md) lines 75-79 (J3 signals, verified against DS12288 / UM2505 / RM0440)
* Project 3: [`HARDWARE_HANDOVER.md`](HARDWARE_HANDOVER.md) section 1 (W1-W10), [`RESOURCE_MAP.md`](RESOURCE_MAP.md)
