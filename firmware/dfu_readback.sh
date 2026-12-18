#!/bin/bash
# SPDX-License-Identifier: MIT
# Run on chimeta-nuc only after the glasses enumerate as 0483:df11.
# Read-only: lists DFU targets and attempts to upload internal flash to a file.
# It does not erase, download, or leave DFU mode.
set -u
OUT="${1:-/tmp/aoc-aca5251-fw-$(date +%Y%m%d-%H%M%S).bin}"
if ! lsusb -d 0483:df11 >/dev/null 2>&1; then
  echo "No 0483:df11 device present" >&2
  exit 2
fi
echo "== DFU targets =="
sudo -n dfu-util -l
echo "== readback -> $OUT =="
# This ACA5251 reports 256 * 2 KiB = 512 KiB at 0x08000000.
sudo -n dfu-util -d 0483:df11 -a 0 -s 0x08000000:0x80000 -U "$OUT"
rc=$?
echo "dfu-util exit=$rc"
if [ -s "$OUT" ]; then
  ls -l "$OUT"
  sha256sum "$OUT"
fi
exit "$rc"
