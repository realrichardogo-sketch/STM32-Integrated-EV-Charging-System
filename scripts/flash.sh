#!/bin/sh
# scripts/flash.sh -> tools/flash.sh (OWNER ACTION; dry run unless --execute; see scripts/README.md)
exec sh "$(dirname "$0")/../tools/flash.sh" "$@"
