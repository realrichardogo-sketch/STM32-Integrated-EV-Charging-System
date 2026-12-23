#!/bin/sh
# scripts/test_sil.sh -> tools/test_sil.sh (see scripts/README.md)
exec sh "$(dirname "$0")/../tools/test_sil.sh" "$@"
