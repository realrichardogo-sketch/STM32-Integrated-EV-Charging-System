#!/bin/sh
# scripts/test_host.sh -> tools/test_host.sh (see scripts/README.md)
exec sh "$(dirname "$0")/../tools/test_host.sh" "$@"
