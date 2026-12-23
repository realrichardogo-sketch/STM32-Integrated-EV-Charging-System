#!/bin/sh
# scripts/run_all.sh -> tools/run_all.sh (software only: no flashing, no hardware; see scripts/README.md)
exec sh "$(dirname "$0")/../tools/run_all.sh" "$@"
