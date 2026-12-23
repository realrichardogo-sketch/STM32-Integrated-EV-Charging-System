#!/bin/sh
# tools/import_baseline.sh - Phase A: copy the authoritative Project 1 / Project 2 sources into
# Project 3 (read-only access to the originals; nothing in the original trees is written).
#
#   P1: STEP 07 FI-04 release source (not a Git repository), manifest FI04_POST_CHANGE_SHA256SUMS.txt
#   P2: ~/projects/project2 working tree (HEAD 4cc59eb + untracked S2-2 .. S5 work), baseline image
#       p2_s4_integration_ccm_diag_c_fw (S5-03C)
#
# Re-running is safe only on an empty firmware/p1 firmware/p2: it refuses to overwrite.
set -eu
P3=$(cd "$(dirname "$0")/.." && pwd)
P1=${P1_ROOT:-$HOME/projects/step07_fi04_working/STEP07_C2.4_DUAL_NODE_TP_TEST_20261118_172749}
P2=${P2_ROOT:-$HOME/projects/project2}

for d in "$P3/firmware/p1" "$P3/firmware/p2" "$P3/tests/p1_regression"; do
    [ ! -e "$d" ] || { echo "refusing to overwrite $d"; exit 1; }
done

echo "== verify P1 manifest"
(cd "$P1" && sha256sum -c --quiet FI04_POST_CHANGE_SHA256SUMS.txt) || { echo "P1 manifest FAILED"; exit 1; }
echo "P1 manifest OK ($(wc -l < "$P1/FI04_POST_CHANGE_SHA256SUMS.txt") entries)"
echo "== verify P2 S5-03C archive"
(cd "$P2/Stage2_STM32_Drivers/results/s5_03c_ccm_diag_build" && sha256sum -c --quiet SHA256SUMS.txt) \
    || { echo "P2 archive FAILED"; exit 1; }
echo "P2 S5-03C archive OK"

cpdir() { # src dst : copy a tree without IDE / tool caches and build outputs
    mkdir -p "$2"
    (cd "$1" && find . -type f ! -path '*/.claude/*' ! -path './build/*' ! -path '*/build/*' \
        ! -name '*.uvguix.*' ! -name '*.o' ! -name '*.d' ! -name '*.crf' -print) |
    while read -r f; do
        mkdir -p "$2/$(dirname "$f")"; cp -p "$1/$f" "$2/$f"
    done
}

echo "== copy P1"
cpdir "$P1/source/Project1_SharedCore" "$P3/firmware/p1/Project1_SharedCore"
mkdir -p "$P3/firmware/p1/Project1_G474"
cpdir "$P1/source/Project1_G474/Core" "$P3/firmware/p1/Project1_G474/Core"
cpdir "$P1/source/Project1_G474/Drivers/STM32G4xx_HAL_Driver" "$P3/firmware/p1/Project1_G474/Drivers/STM32G4xx_HAL_Driver"
cpdir "$P1/source/Project1_G474/Drivers/CMSIS/Device/ST/STM32G4xx" "$P3/firmware/p1/Project1_G474/Drivers/CMSIS/Device/ST/STM32G4xx"
cp -p "$P1/source/Project1_G474/Project1_G474.ioc" "$P3/firmware/p1/Project1_G474/"
cp -p "$P1/source/Project1_G474/MDK-ARM/Project1_G474.uvprojx" "$P3/firmware/p1/Project1_G474/"
echo "== copy P1 regression harness"
mkdir -p "$P3/tests/p1_regression"
(cd "$P1/regression/gbt27930-sim-lean" && find . -type f ! -path '*/.claude/*' ! -path './build/*' \
    ! -path './node_modules/*' ! -path './app/g474_keil_b2/*' ! -path './app/f103_keil_c21/*' -size +0 -print) |
while read -r f; do mkdir -p "$P3/tests/p1_regression/$(dirname "$f")"; cp -p "$P1/regression/gbt27930-sim-lean/$f" "$P3/tests/p1_regression/$f"; done
mkdir -p "$P3/tests/reference/p1"
cp -p "$P1/scripts/trace_equiv.c" "$P1/evidence/fi04/trace_post.txt" "$P1/evidence/fi04/post_ctest.log" \
      "$P1/evidence/fi04/post_test_sil_session.stdout" "$P3/tests/reference/p1/"
mkdir -p "$P3/docs/reference/p1"
for f in HARDWARE_TOPOLOGY.md WATCH_VARIABLES.md FI04_TEST_REPORT.md FI04_HARDWARE_TEST_PROCEDURE.md \
         ACCEPTANCE_CRITERIA.md TP_SESSION_FLOW.md SYMLINKS.txt; do cp -p "$P1/$f" "$P3/docs/reference/p1/"; done

echo "== copy P2"
cpdir "$P2/Stage2_STM32_Drivers/Stage2_FW" "$P3/firmware/p2/Stage2_STM32_Drivers/Stage2_FW"
cpdir "$P2/Stage1_SW_Simulation/Stage1_SW" "$P3/firmware/p2/Stage1_SW_Simulation/Stage1_SW"
rm -rf "$P3/firmware/p2/Stage1_SW_Simulation/Stage1_SW/results"
mkdir -p "$P3/tests/reference/p2_s5_03c"
cp -p "$P2/Stage2_STM32_Drivers/results/s5_03c_ccm_diag_build/"* "$P3/tests/reference/p2_s5_03c/"
mkdir -p "$P3/docs/reference/p2"
cp -p "$P2/Stage4_Open_Loop/Stage4_Integration/openocd/"*.tcl "$P3/docs/reference/p2/"
for f in Stage4_Open_Loop/Stage4_Integration/STAGE4_OPENOCD_INTERFACE.md Stage5_Closed_Loop/S5_03C_BENCH_REPORT.md \
         Stage5_Closed_Loop/S5_04A_READINESS.md Stage5_Closed_Loop/S5_05_PHYSICAL_2V_REPORT.md PROJECT_STATUS.md; do
    cp -p "$P2/$f" "$P3/docs/reference/p2/"
done

echo "== verify copies are byte-identical to the originals"
diff -r -x .claude "$P1/source/Project1_SharedCore" "$P3/firmware/p1/Project1_SharedCore"
diff -r -x .claude "$P1/source/Project1_G474/Core" "$P3/firmware/p1/Project1_G474/Core"
diff -r -x .claude -x build "$P2/Stage2_STM32_Drivers/Stage2_FW" "$P3/firmware/p2/Stage2_STM32_Drivers/Stage2_FW"
echo "copies identical"
