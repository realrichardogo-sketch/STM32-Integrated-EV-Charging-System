#!/bin/sh
# tools/flash.sh - program p3_fw.elf into the NUCLEO-G474RE with OpenOCD (OWNER ACTION).
#
#   sh tools/flash.sh --stlink <SERIAL> [--elf results/firmware/p3_fw.elf] [--run] [--execute]
#
# Default is a DRY RUN: all checks, then the exact OpenOCD command is printed, nothing is opened.
# --execute additionally requires: the serial listed in tools/boards.local as the G474 board,
# P3_FLASH_AUTHORIZED=yes and the typed confirmation "FLASH <SERIAL>". Before programming the
# script checks the ELF SHA-256 against results/firmware/SHA256SUMS.txt and the identity string;
# OpenOCD then checks DEV_ID 0x469 and the 512 KiB flash before it erases anything (p3_flash.tcl).
# Preconditions (docs/HARDWARE_HANDOVER.md): Buck input supply OFF or J3 disconnected.
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
ELF=$ROOT/results/firmware/p3_fw.elf
SN=""; RUNFLAG=0; EXEC=0
while [ $# -gt 0 ]; do
    case "$1" in
        --stlink) SN="$2"; shift 2;;
        --elf) ELF="$2"; shift 2;;
        --run) RUNFLAG=1; shift;;
        --execute) EXEC=1; shift;;
        *) echo "unknown option $1"; exit 2;;
    esac
done
fail() { echo "flash.sh: $*" >&2; exit 1; }
[ -n "$SN" ] || fail "--stlink <serial> is required (list probes: lsusb -v -d 0483: | grep iSerial)"
[ -f "$ELF" ] || fail "ELF not found: $ELF (run tools/build.sh)"
SUMS=$(dirname "$ELF")/SHA256SUMS.txt
[ -f "$SUMS" ] || fail "no SHA256SUMS.txt next to the ELF"
want=$(grep " p3_fw.elf\$" "$SUMS" | cut -c1-64)
have=$(sha256sum "$ELF" | cut -c1-64)
[ "$want" = "$have" ] || fail "ELF SHA-256 $have does not match the manifest $want"
arm-none-eabi-objcopy -O binary "$ELF" /dev/stdout 2>/dev/null | arm-none-eabi-strings -a | grep -q "P3-INTEGRATED fw=" \
    || fail "identity string P3-INTEGRATED not found in the image"
echo "image: $ELF"
echo "  sha256 $have (matches manifest)"
echo "  id     $(arm-none-eabi-objcopy -O binary "$ELF" /dev/stdout | arm-none-eabi-strings -a | grep 'P3-INTEGRATED')"
ver=$(openocd --version 2>&1 | head -1 | sed -n 's/.*Debugger \([0-9.]*\).*/\1/p')
case "$ver" in 0.11*|0.10*) SEL="hla_serial $SN";; *) SEL="adapter serial $SN";; esac
CMD="openocd -f interface/stlink.cfg -c \"$SEL\" -f target/stm32g4x.cfg -f $ROOT/tools/openocd/p3_flash.tcl -c \"p3_flash $ELF $RUNFLAG\""
echo "OpenOCD $ver command:"
echo "  $CMD"
if [ $EXEC = 0 ]; then
    echo "DRY RUN - nothing was opened. Add --execute to program (owner only)."
    exit 0
fi
BOARDS=$ROOT/tools/boards.local
[ -f "$BOARDS" ] || fail "tools/boards.local missing (copy tools/boards.local.example, enter the G474 ST-LINK serial)"
grep -q "^G474 $SN\$" "$BOARDS" || fail "serial $SN is not the G474 board in tools/boards.local"
[ "${P3_FLASH_AUTHORIZED:-}" = yes ] || fail "set P3_FLASH_AUTHORIZED=yes to confirm the owner's authorization"
printf 'Buck supply OFF / J3 disconnected? Type "FLASH %s" to continue: ' "$SN"
read -r answer
[ "$answer" = "FLASH $SN" ] || fail "confirmation not given"
eval "$CMD"
