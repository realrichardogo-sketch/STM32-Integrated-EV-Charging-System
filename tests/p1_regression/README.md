# GB/T 27930-2023 System A — Dual-Node CAN Simulator (Project 1)

A two-node CAN simulator for a **Lean subset** of GB/T 27930-2023 System A
(conductive DC charging communication). One protocol implementation in portable C99 runs as
the charger (SECC) and as the vehicle (EVCC), on Linux for software-in-the-loop testing and,
in the integration stage now under way, on two STM32 MCUs.

The subset is defined by [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md) (release-scope
authority). This is **not** a claim of complete GB/T 27930 conformance.

| Role | Platform | CAN |
|---|---|---|
| Charger (SECC), source address 0x56 | STM32G474RE (NUCLEO-G474RE) | FDCAN1, PA12 TX / PA11 RX |
| Vehicle (EVCC), source address 0xF4 | STM32F103ZET6 board ("F103B") | bxCAN1, PB9 TX / PB8 RX (remap 2) |
| Both roles, SIL | Linux | in-memory fake bus, or SocketCAN (`vcan0`) |

CAN 2.0B, 29-bit identifiers, 250 kbit/s.

## Architecture

```
Application / integration   app/        gbt_integration (the only HAL caller), Linux node mains,
                                        simulated output backend, battery model
Protocol core (pure C99)    protocol/   identifiers, codecs, J1939 transport (RTS/CTS/DT/EOM/Abort),
                            common/     charger and vehicle state machines, safety, timeouts
HAL contract                hal/hal.h   ND-1 API: CAN send/receive, ms clock, output sink, status
Platform ports              ports/      linux/ (SocketCAN), common/ (gbt_spsc ISR->main queue),
                                        stm32/g474, stm32/f103 (planned)
```

The protocol core never includes `hal.h`, allocates memory or blocks. Every output-command
change is applied through a single path before any CAN frame is sent.
Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (frozen v1.0).

## Verification status

**Software (verified):**

- STEP 07-B: unit tests, deterministic two-node SIL (11 scenarios, including stops,
  BCL/CCS timeouts, out-of-range current, missing TP_DT, T-3c minimum-voltage boundary,
  T-5 RX overflow) and a two-process SocketCAN SIL on `vcan0` (4/4 scenarios passed on the
  Owner's host). Final STEP 07-B CTest on the Owner's host: 18/18 passed.
- STEP 07-C1.1: shared ISR-safe SPSC receive queue with unit and preemption stress tests.
- Strict C99 build with zero warnings; architecture purity checks; compile-only checks for
  Cortex-M3/M4F with arm-none-eabi-gcc.

**Hardware (not yet verified for this protocol stack):** the protocol core has not run on
either MCU. No Keil ARMCC build of it has been performed, so ARMCC compatibility is not
claimed. The STM32 adapters (STEP 07-C1.2 / C1.3) are not implemented. Earlier STM32 CAN
bring-up work is historical ([firmware/README.md](firmware/README.md)).

Results and evidence: [docs/STEP07_TEST_RESULTS.md](docs/STEP07_TEST_RESULTS.md),
[docs/STEP07C1_IMPLEMENTATION_REPORT.md](docs/STEP07C1_IMPLEMENTATION_REPORT.md),
`docs/evidence/`.

## Build and test (Linux host)

Requires gcc (C99), CMake ≥ 3.16 and Ninja. Optional: `arm-none-eabi-gcc` (Cortex-M
compile checks), `can-utils` and a `vcan0` interface (two-process SocketCAN test).

```sh
cmake -S . -B build/host -G Ninja -DCMAKE_C_COMPILER=gcc -DBUILD_TESTING=ON
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

All targets compile with `-std=c99 -pedantic-errors -Wall -Wextra -Werror -Wconversion`.
`linux_sil_vcan` reports **Skipped** (not passed) when `vcan0` is absent. To enable it
(root required once):

```sh
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
```

Executables `gbt_charger_node` and `gbt_vehicle_node` can also be run by hand on `vcan0`
(see [tools/run_linux_sil.sh](tools/run_linux_sil.sh)).

Use a new build directory under `build/`; do not delete `build/` wholesale — it also holds
historical STEP 04 evidence (see [docs/INDEX.md](docs/INDEX.md)).

## Current milestone

STEP 07-B (protocol core + Linux SIL) is complete. STEP 07-C (STM32 integration) is in
progress: C1.1 (shared SPSC queue) is conditionally complete; the official Windows
CubeMX/Keil projects have not yet been re-inspected; next is C1.2, the G474 FDCAN adapter.
Current status: [docs/STEP07_IMPLEMENTATION_STATUS.md](docs/STEP07_IMPLEMENTATION_STATUS.md).

## Open and provisional parameters

Several protocol details are implemented as **PROVISIONAL** decisions pending Owner
confirmation, for example bit numbering inside bit fields (K-3), J1939 transport timing
values (K-4), stop-reason contents (S-1, S-11) and the failed-output TX policy (ND-6, OPEN).
They are listed with their code location and covering test in
[docs/PROVISIONAL_PARAMETERS.md](docs/PROVISIONAL_PARAMETERS.md).

## Documentation

Start at [docs/INDEX.md](docs/INDEX.md).
