#!/bin/sh
# scripts/inspect_firmware.sh -> tools/inspect_firmware.sh (see scripts/README.md)
exec sh "$(dirname "$0")/../tools/inspect_firmware.sh" "$@"
