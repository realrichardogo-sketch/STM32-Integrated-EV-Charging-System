#!/bin/sh
# tools/flash_f103b.sh - program a Project 3 F103 B vehicle image (OWNER ACTION).
#   sh tools/flash_f103b.sh --stlink <SERIAL> --scenario tc01|tc02|tc03|tc04|tc05a|tc05b|tc05c|tc06 [--run] [--execute]
# Default DRY RUN. --execute requires: "F103B <SERIAL>" in tools/boards.local, a serial different
# from the G474 entry, P3_FLASH_AUTHORIZED=yes and the typed confirmation "FLASH F103B <SERIAL>".
# Checks: image SHA-256 against results/f103b/SHA256SUMS.txt, identity string with the scenario,
# then in OpenOCD DEV_ID 0x414 and 512 KiB flash before anything is erased.
# Never targets F103 A (its MCU stays in reset) or the G474.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SN=""; TC=""; RUNFLAG=0; EXEC=0
while [ $# -gt 0 ]; do
    case "$1" in
        --stlink) SN="$2"; shift 2;;
        --scenario) TC="$2"; shift 2;;
        --run) RUNFLAG=1; shift;;
        --execute) EXEC=1; shift;;
        *) echo "unknown option $1"; exit 2;;
    esac
done
fail() { echo "flash_f103b.sh: $*" >&2; exit 1; }
[ -n "$SN" ] || fail "--stlink <serial> required (lsusb -v -d 0483: | grep -E 'idProduct|iSerial')"
case "$TC" in tc01|tc02|tc03|tc04|tc05a|tc05b|tc05c|tc06) ;; *) fail "--scenario tc01..tc06 / tc05a|b|c required";; esac
ELF=$ROOT/results/f103b/p3_vehicle_$TC.elf
[ -f "$ELF" ] || fail "image not found: $ELF (run tools/build.sh)"
want=$(grep " p3_vehicle_$TC.elf\$" "$ROOT/results/f103b/SHA256SUMS.txt" | cut -c1-64)
have=$(sha256sum "$ELF" | cut -c1-64)
[ "$want" = "$have" ] || fail "SHA-256 mismatch ($have vs manifest $want)"
case "$TC" in tc05a) ID=51;; tc05b) ID=52;; tc05c) ID=53;; *) ID=$(echo "$TC" | sed 's/tc0*//');; esac
arm-none-eabi-objcopy -O binary "$ELF" /dev/stdout | arm-none-eabi-strings -a | grep -q "P3-F103B-VEHICLE fw=.* scenario=$ID " \
    || fail "identity string with scenario=$ID not found"
echo "image: $ELF"
echo "  sha256 $have (matches manifest)"
echo "  id     $(arm-none-eabi-objcopy -O binary "$ELF" /dev/stdout | arm-none-eabi-strings -a | grep P3-F103B)"
ver=$(openocd --version 2>&1 | head -1 | sed -n 's/.*Debugger \([0-9.]*\).*/\1/p')
case "$ver" in 0.11*|0.10*) SEL="hla_serial $SN";; *) SEL="adapter serial $SN";; esac
CMD="openocd -f interface/stlink.cfg -c \"$SEL\" -f target/stm32f1x.cfg -f $ROOT/tools/openocd/p3_flash_f103.tcl -c \"p3_flash_f103 $ELF $RUNFLAG\""
echo "OpenOCD $ver command:"; echo "  $CMD"
[ $EXEC = 1 ] || { echo "DRY RUN - nothing was opened."; exit 0; }
B=$ROOT/tools/boards.local
[ -f "$B" ] || fail "tools/boards.local missing"
grep -q "^F103B $SN\$" "$B" || fail "serial $SN is not registered as F103B in tools/boards.local"
grep -q "^G474 $SN\$" "$B" && fail "serial $SN is registered as the G474"
[ "${P3_FLASH_AUTHORIZED:-}" = yes ] || fail "set P3_FLASH_AUTHORIZED=yes"
printf 'Type "FLASH F103B %s" to continue: ' "$SN"; read -r ans
[ "$ans" = "FLASH F103B $SN" ] || fail "confirmation not given"
eval "$CMD"
