# Third-party notices

This repository redistributes unmodified third-party components that the firmware build needs.
They stay under their original licences; the licence files are kept in place next to the code.
The licence for the project's own code (Project 1, Project 2 and Project 3 sources) has not been
chosen yet; until a `LICENSE` file is added, no licence is granted for that code.

| Component | Location in this repository | Licence | Licence file |
|---|---|---|---|
| STM32G4xx HAL driver (STMicroelectronics, HAL 1.2.4) | `firmware/p1/Project1_G474/Drivers/STM32G4xx_HAL_Driver/` | BSD-3-Clause | `.../STM32G4xx_HAL_Driver/LICENSE.txt` |
| CMSIS device headers STM32G4xx (STMicroelectronics) | `firmware/p1/Project1_G474/Drivers/CMSIS/Device/ST/STM32G4xx/` | Apache-2.0 | `.../STM32G4xx/LICENSE.txt` |
| STM32F1xx HAL driver (STMicroelectronics) | `firmware/p1/Project1_F103B_Receiver_CubeMX/Drivers/STM32F1xx_HAL_Driver/` | BSD-3-Clause | `.../STM32F1xx_HAL_Driver/LICENSE.txt` |
| CMSIS device headers STM32F1xx (STMicroelectronics) | `firmware/p1/Project1_F103B_Receiver_CubeMX/Drivers/CMSIS/Device/ST/STM32F1xx/` | Apache-2.0 | `.../STM32F1xx/LICENSE.txt` |
| CMSIS-Core headers (Arm) | `firmware/p1/Project1_F103B_Receiver_CubeMX/Drivers/CMSIS/Include/` | Apache-2.0 (SPDX headers in each file) | per-file headers |
| STM32CubeG4 1.6.3 subset: CMSIS-Core, device headers, startup, linker script | `firmware/p2/Stage2_STM32_Drivers/Stage2_FW/third_party/stm32cubeg4/` | Apache-2.0 | `cmsis_core/LICENSE.txt`, `device/LICENSE.md`; hashes in `VENDOR_SHA256SUMS.txt` |
| STM32CubeMX-generated initialisation code (ST copyright headers) | `firmware/p1/Project1_G474/Core/`, `firmware/p1/Project1_F103B_Receiver_CubeMX/Core/`; derived files `firmware/integration/cube/fdcan.h`, `firmware/integration/cube/stm32g4xx_hal_conf.h` (linker script `firmware/integration/p3_ccm.ld` is derived from the Project 2 / STM32CubeG4 script) | ST terms stated in each file header (licence terms in the LICENSE file of the package, otherwise provided AS-IS) | per-file headers |

The imported trees are recorded file by file in `docs/SOURCE_SHA256SUMS.txt` and
`docs/SOURCE_SHA256SUMS_F103B.txt`; `sha256sum -c` on both verifies that they are unmodified.

Standards: GB/T 27930 is cited for identification only. The implementation follows the project
author's reading of the standard; no copy of the standard is included.
