#!/bin/sh
# tools/test_hardware.sh - hardware workflow (OWNER ACTION). Default: DRY RUN (nothing is opened).
#
#   sh tools/test_hardware.sh --diag-port /dev/ttyACM0 --bridge-port /dev/ttyUSB0 \
#        [--bridge-baud 115200] [--bridge-protocol slcan] [--bridge-setup] \
#        [--steps 1,2,3] [--allow-power --steps 1,2,3,4] [--vehicle-link socketcan --can can0] [--execute]
#
# Default vehicle link: f103b = the three-board bench (physical F103 B vehicle; PC uses only the
#   G474 diag port):  sh tools/test_hardware.sh --diag-port $D [--scenarios p1,p2] [--allow-power --scenarios tc01,...] --execute
# --vehicle-link f103 (F103 A serial bridge, preserved) or socketcan use the steps below.
# Steps: 1 passive bridge verification, 2 G474 passive diagnostics, 3 unarmed session,
#        4 authorized 2.0 V tests (needs --allow-power, the typed session confirmation, and the
#          operator typing "ARM 2000" for each test; the script never arms by itself).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
RUN=${P3_RUN:-$ROOT/results/hw_$(date +%Y%m%d_%H%M%S)}
ARGS=""; EXEC=0
while [ $# -gt 0 ]; do
    case "$1" in
        --serial|--diag-port) ARGS="$ARGS --diag-port $2"; shift 2;;
        --bridge-port|--bridge-baud|--bridge-protocol|--steps|--vehicle-link|--can|--scenarios) ARGS="$ARGS $1 $2"; shift 2;;
        --bridge-setup|--allow-power) ARGS="$ARGS $1"; shift;;
        --execute) EXEC=1; shift;;
        *) echo "unknown option $1"; exit 2;;
    esac
done
[ $EXEC = 1 ] || ARGS="$ARGS --dry-run"
# shellcheck disable=SC2086
python3 -m pc.run_tests --target hw --out "$RUN" $ARGS
P3_RUN=$RUN python3 -m pc.report "$RUN"
