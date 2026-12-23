#!/bin/sh
# scripts/build.sh -> tools/build.sh (see scripts/README.md)
exec sh "$(dirname "$0")/../tools/build.sh" "$@"
