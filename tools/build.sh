#!/bin/sh
# tools/build.sh - build everything (software only; never touches hardware).
#   1 integrated firmware build/fw/p3_fw.elf (+ hex, bin, map, disassembly, symbols, sizes, SHA-256)
#   2 Project 2 S5-03C baseline from the Project 3 copy, compared with the archived hashes
#   3 host builds: Project 3 tests + SIL (plain and ASan/UBSan), Project 1 regression,
#     Project 2 host tests, Project 2 Stage 1 tests
# Output: results/firmware/, $P3_RUN/build.json
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$ROOT/results/manual}
mkdir -p "$RUN" build results/firmware
TC=$ROOT/firmware/p2/Stage2_STM32_Drivers/Stage2_FW/cmake/arm-none-eabi-stm32g474.cmake
P2FW=$ROOT/firmware/p2/Stage2_STM32_Drivers/Stage2_FW
log() { echo "== $*"; }
st_fw=FAIL; st_base=FAIL; st_host=FAIL

log "firmware (arm-none-eabi-gcc $(arm-none-eabi-gcc -dumpversion), RelWithDebInfo)"
rm -rf build/fw build/f103b
cmake -S firmware -B build/fw -G Ninja -DCMAKE_TOOLCHAIN_FILE="$TC" -DCMAKE_BUILD_TYPE=RelWithDebInfo > build/fw_configure.log 2>&1
if cmake --build build/fw --clean-first > build/fw_build.log 2>&1; then st_fw=PASS; fi
grep -E "Memory region|CCMSRAM:|RAM:|ROM:|S5-03" build/fw_build.log || true
fw_warn=$(grep -c "warning:" build/fw_build.log || true)
fw_err=$(grep -c "error:" build/fw_build.log || true)
echo "firmware build: $st_fw, $fw_err errors, $fw_warn warnings"

if [ "$st_fw" = PASS ]; then
    O=results/firmware
    for e in elf hex bin map; do cp "build/fw/p3_fw.$e" "$O/"; done
    arm-none-eabi-objdump -d -S build/fw/p3_fw.elf > "$O/p3_fw.dis"
    arm-none-eabi-nm -S -n build/fw/p3_fw.elf > "$O/p3_fw.symbols.txt"
    arm-none-eabi-size -A build/fw/p3_fw.elf > "$O/p3_fw.size.txt"
    arm-none-eabi-readelf -S -l build/fw/p3_fw.elf > "$O/p3_fw.sections.txt"
    cp build/fw_build.log "$O/build.log"
    (cd "$O" && sha256sum p3_fw.elf p3_fw.hex p3_fw.bin p3_fw.map > SHA256SUMS.txt)
    python3 - "$O" <<'EOF'
import json, os, subprocess, sys
o = sys.argv[1]
h = dict(reversed(l.split()) for l in open(os.path.join(o, "SHA256SUMS.txt")))
s = subprocess.run(["arm-none-eabi-strings", "-a", os.path.join(o, "p3_fw.bin")], capture_output=True, text=True).stdout
ident = next((x.strip() for x in s.splitlines() if "P3-INTEGRATED" in x), "?")
d = {"id": ident, "elf_sha256": h["p3_fw.elf"], "hex_sha256": h["p3_fw.hex"], "bin_sha256": h["p3_fw.bin"],
     "map_sha256": h["p3_fw.map"], "bin_bytes": os.path.getsize(os.path.join(o, "p3_fw.bin")),
     "toolchain": subprocess.run(["arm-none-eabi-gcc", "--version"], capture_output=True, text=True).stdout.splitlines()[0]}
json.dump(d, open(os.path.join(os.path.dirname(o), "latest_firmware.json"), "w"), indent=1)
print(json.dumps(d, indent=1))
EOF
fi

log "F103 B vehicle firmware (8 scenario images, arm-none-eabi-gcc, Cortex-M3)"
st_f1=FAIL
cmake -S firmware/f103b -B build/f103b -G Ninja -DCMAKE_TOOLCHAIN_FILE="$ROOT/firmware/f103b/cmake/arm-none-eabi-stm32f103.cmake" \
      -DCMAKE_BUILD_TYPE=Release > build/f103b_configure.log 2>&1
if cmake --build build/f103b --clean-first > build/f103b_build.log 2>&1; then
    st_f1=PASS
    mkdir -p results/f103b
    for e in build/f103b/p3_vehicle_*.elf; do b=${e%.elf}; cp "$e" "$b.hex" "$b.bin" "$b.map" results/f103b/; done
    (cd results/f103b && sha256sum p3_vehicle_*.elf p3_vehicle_*.hex p3_vehicle_*.bin > SHA256SUMS.txt)
fi
f1_warn=$(grep -c "warning:" build/f103b_build.log || true)
echo "F103 B build: $st_f1, $f1_warn warnings, $(ls results/f103b/*.elf 2>/dev/null | wc -l) images"

log "Project 2 S5-03C baseline reproduced from the Project 3 copy"
cmake -S "$P2FW/diag/s5_ccm_c" -B build/p2_baseline -G Ninja -DCMAKE_TOOLCHAIN_FILE="$TC" \
      -DCMAKE_BUILD_TYPE=RelWithDebInfo -DP2_S4_ENABLE_OL=ON -DP2_S4_ENABLE_CL=ON -DP2_S4_ENABLE_8V=ON > build/p2_baseline_configure.log 2>&1
if cmake --build build/p2_baseline > build/p2_baseline_build.log 2>&1; then
    a=$(sha256sum build/p2_baseline/p2_s4_integration_ccm_diag_c_fw.hex | cut -c1-64)
    b=$(sha256sum build/p2_baseline/p2_s4_integration_ccm_diag_c_fw.bin | cut -c1-64)
    if grep -q "$a  p2_s4_integration_ccm_diag_c_fw.hex" tests/reference/p2_s5_03c/SHA256SUMS.txt &&
       grep -q "$b  p2_s4_integration_ccm_diag_c_fw.bin" tests/reference/p2_s5_03c/SHA256SUMS.txt; then
        st_base=PASS
    fi
    echo "baseline HEX $a / BIN $b: $st_base (archived f32d4d41... / 4c447b73...)"
fi

log "host builds"
ok=1
cmake -S tests -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Debug > build/host_configure.log 2>&1 && cmake --build build/host > build/host_build.log 2>&1 || ok=0
cmake -S tests -B build/host_asan -G Ninja -DCMAKE_BUILD_TYPE=Debug -DP3_SANITIZE=ON > /dev/null 2>&1 && cmake --build build/host_asan > build/host_asan_build.log 2>&1 || ok=0
cmake -S tests/p1_regression -B build/p1_regression -DCMAKE_BUILD_TYPE=Debug > /dev/null 2>&1 && cmake --build build/p1_regression -j8 > build/p1_regression_build.log 2>&1 || ok=0
cmake -S "$P2FW/tests_host" -B build/p2_host -G Ninja > /dev/null 2>&1 && cmake --build build/p2_host > build/p2_host_build.log 2>&1 || ok=0
cmake -S firmware/p2/Stage1_SW_Simulation/Stage1_SW -B build/p2_stage1 -G Ninja -DCMAKE_BUILD_TYPE=Release > /dev/null 2>&1 && cmake --build build/p2_stage1 > build/p2_stage1_build.log 2>&1 || ok=0
[ $ok = 1 ] && st_host=PASS
host_warn=$(cat build/host_build.log build/host_asan_build.log build/p1_regression_build.log build/p2_host_build.log build/p2_stage1_build.log | grep -c "warning:" || true)
echo "host builds: $st_host, $host_warn warnings"

python3 - "$RUN/build.json" "$st_fw" "$fw_err" "$fw_warn" "$st_base" "$st_host" "$host_warn" "$st_f1" "$f1_warn" <<'EOF'
import json, sys
out, fw, fe, fwn, base, host, hw, f1, f1w = sys.argv[1:]
R = lambda i, n, s, o, ev: {"id": i, "name": n, "category": "static", "environment": "WSL2 host, GNU toolchains",
    "firmware": "p3_fw", "preconditions": "-", "input": "-", "expected": "build succeeds, 0 errors",
    "observed": o, "status": s, "evidence": ev, "failure_reason": "" if s == "PASS" else o}
rows = [R("B01", "Integrated firmware build (arm-none-eabi-gcc, -Werror on P1/P2/P3 code)", fw,
          f"{fe} errors, {fwn} warnings", "build/fw_build.log"),
        R("B02", "Project 2 S5-03C image reproduced byte-identically from the Project 3 copy", base,
          "HEX/BIN SHA-256 equal to the archived hardware-tested image" if base == "PASS" else "mismatch",
          "build/p2_baseline_build.log"),
        R("B03", "Host builds (P3 tests + SIL, ASan/UBSan, P1 regression, P2 host, Stage 1)", host,
          f"{hw} warnings", "build/host_build.log"),
        R("B04", "F103 B vehicle firmware, 8 scenario images (arm-none-eabi-gcc, -Werror on P3/P1 code)", f1,
          f"{f1w} warnings", "build/f103b_build.log")]
json.dump({"target": "build", "results": rows}, open(out, "w"), indent=1)
EOF
[ "$st_fw" = PASS ] && [ "$st_base" = PASS ] && [ "$st_host" = PASS ] && [ "$st_f1" = PASS ]
