#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
out=${1:?Usage: bash verify.sh ABSOLUTE_BUILD_DIR [BROAD_DATA_DIR]}
[[ "$out" = /* ]] || { echo "Use an absolute build directory outside the source tree." >&2; exit 2; }
cmake -S "$root" -B "$out" -DCMAKE_BUILD_TYPE=Release
cmake --build "$out" --parallel 2
ctest --test-dir "$out" --output-on-failure
"$out/lume3dof_selftest"
"$out/lume3dof_basic_example"
case "$(uname -s)" in
  Darwin) lib="$out/liblume3dof.dylib" ;;
  *) lib="$out/liblume3dof.so" ;;
esac
if [ -n "${2:-}" ]; then
  PYTHONDONTWRITEBYTECODE=1 python3 "$root/tests/benchmark.py" "$lib" "$2" \
    --json "$out/broad-result.json" --board-reference "$out/broad-board.lume3dof"
fi
