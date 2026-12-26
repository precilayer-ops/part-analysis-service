#!/bin/sh
# Checks the reference parts against their baseline (see check_reference.py),
# in the service image built from this checkout.
#
#   tools/check_reference.sh <part dir> <ref dir> [--accept]
#
# <ref dir> holds list.txt (the part file names, one per line) and
# baseline.json. Without --accept it exits 1 if any part's records changed.
set -e
[ $# -ge 2 ] || { echo "usage: $0 <part dir> <ref dir> [--accept]" >&2; exit 2; }
repo=$(cd "$(dirname "$0")/.." && pwd)
host() { if command -v cygpath >/dev/null; then cygpath -m "$1"; else (cd "$1" && pwd); fi; }
parts=$(host "$1"); ref=$(host "$2"); shift 2
docker build -q -t featrec-check "$(host "$repo")" >/dev/null
MSYS_NO_PATHCONV=1 docker run --rm --network none \
  -v "$(host "$repo")/tools:/app/tools:ro" -v "$parts:/parts:ro" -v "$ref:/ref" \
  featrec-check python tools/check_reference.py /parts /ref "$@"
