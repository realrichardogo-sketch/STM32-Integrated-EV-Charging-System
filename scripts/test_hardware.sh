#!/bin/sh
# scripts/test_hardware.sh -> tools/test_hardware.sh (OWNER ACTION; dry run unless --execute)
exec sh "$(dirname "$0")/../tools/test_hardware.sh" "$@"
