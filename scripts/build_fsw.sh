#!/usr/bin/env bash
# Build the F Prime flight software and compile stored command sequences.
# Runs inside the toolchain image (make fsw).
set -euo pipefail
export PATH=/opt/fprime-venv/bin:$PATH
cd "$(dirname "$0")/../fsw"
if [ ! -d build-fprime-automatic-native ]; then
  fprime-util generate
fi
fprime-util build -j8
DICT=build-artifacts/Linux/Flight/dict/FlightTopologyDictionary.json
mkdir -p build-artifacts/seq
for f in seq/*.seq; do
  fprime-seqgen --dictionary "$DICT" -t 3 "$f" "build-artifacts/seq/$(basename "$f" .seq).bin"
done
