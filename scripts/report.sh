#!/bin/sh
# scripts/report.sh -> tools/report.sh (see scripts/README.md)
exec sh "$(dirname "$0")/../tools/report.sh" "$@"
