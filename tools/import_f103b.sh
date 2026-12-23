#!/bin/sh
# tools/import_f103b.sh - copy the STEP 07 FI-04 F103 B (vehicle) CubeMX project into Project 3
# (read-only access to the original; verifies its manifest first; refuses to overwrite).
set -eu
P3=$(cd "$(dirname "$0")/.." && pwd)
P1=${P1_ROOT:-$HOME/projects/step07_fi04_working/STEP07_C2.4_DUAL_NODE_TP_TEST_20261118_172749}
S=$P1/source/Project1_F103B_Receiver_CubeMX
D=$P3/firmware/p1/Project1_F103B_Receiver_CubeMX
[ ! -e "$D" ] || { echo "refusing to overwrite $D"; exit 1; }
(cd "$P1" && sha256sum -c --quiet FI04_POST_CHANGE_SHA256SUMS.txt) || { echo "P1 manifest FAILED"; exit 1; }
mkdir -p "$D/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/gcc" "$D/Drivers/CMSIS/Include"
cp -rp "$S/Core" "$D/"
find "$D/Core" -name .claude -prune -exec rm -rf {} +
cp -rp "$S/Drivers/STM32F1xx_HAL_Driver" "$D/Drivers/"
cp -rp "$S/Drivers/CMSIS/Device/ST/STM32F1xx/Include" "$D/Drivers/CMSIS/Device/ST/STM32F1xx/"
cp -p "$S/Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt" "$D/Drivers/CMSIS/Device/ST/STM32F1xx/" 2>/dev/null || true
cp -p "$S/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/gcc/startup_stm32f103xe.s" \
      "$D/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/gcc/"
cp -rp "$S/Drivers/CMSIS/Include/." "$D/Drivers/CMSIS/Include/"
cp -p "$S/Project1_F103.ioc" "$S/MDK-ARM/Project1_F103.uvprojx" "$D/"
cp -p "$P1/regression/gbt27930-sim-lean/firmware/stm32/f103-bxcan/STM32F103ZE_FLASH.ld" "$D/STM32F103ZE_FLASH.ld"
diff -r -x .claude "$S/Core" "$D/Core"
diff -r "$S/Drivers/STM32F1xx_HAL_Driver" "$D/Drivers/STM32F1xx_HAL_Driver"
(cd "$P3" && find firmware/p1/Project1_F103B_Receiver_CubeMX -type f | sort | xargs sha256sum) > "$P3/docs/SOURCE_SHA256SUMS_F103B.txt"
echo "F103 B imported: $(wc -l < "$P3/docs/SOURCE_SHA256SUMS_F103B.txt") files"
