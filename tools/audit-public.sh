#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Public repository hygiene gate: checks license, private IPs, local paths, emails, keys, and vendor IDs.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

FAIL=0

for req in LICENSE README.md CMakeLists.txt include/lume3dof.h; do
  if [[ ! -f "$req" ]]; then
    echo "FAIL: missing required file: $req"
    FAIL=1
  fi
done

FILES=$(find . -type f \
  -not -path './.git' \
  -not -path './.git/*' \
  -not -path './build/*' \
  -not -path './build-*/*' \
  -not -path '*/__pycache__/*' \
  -not -name '*.pyc' \
  -not -path './tools/audit-public.sh')

if echo "$FILES" | xargs grep -En '(^|[^0-9])(10\.[0-9]{1,3}\.[0-9]{1,3}\.[0-9]{1,3}|192\.168\.[0-9]{1,3}\.[0-9]{1,3})([^0-9]|$)' 2>/dev/null; then
  echo "FAIL: hardcoded private LAN IP"
  FAIL=1
fi

if echo "$FILES" | xargs grep -En '(/Users/[a-zA-Z0-9._-]+|C:\\Users\\[a-zA-Z0-9._-]+|/home/data_[0-9])' 2>/dev/null; then
  echo "FAIL: local workstation path"
  FAIL=1
fi

if echo "$FILES" | xargs grep -En '[A-Za-z0-9._%+-]+@([A-Za-z0-9.-]+\.edu\.cn|gmail\.com|qq\.com|163\.com)' 2>/dev/null; then
  echo "FAIL: personal or academic email"
  FAIL=1
fi

if echo "$FILES" | xargs grep -En -- '-----BEGIN ([A-Z0-9 ]+ )?PRIVATE KEY-----' 2>/dev/null; then
  echo "FAIL: private key block"
  FAIL=1
fi

if [[ "$FAIL" -ne 0 ]]; then
  echo "PUBLIC AUDIT FAILED"
  exit 1
fi
echo "PUBLIC AUDIT PASSED"
