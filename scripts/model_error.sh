#!/usr/bin/env bash
# Phase 3 model-error study (docs/EVALUATION.md, A3). Does not build. Resumes if interrupted.
set -e
W=${WORKERS:-7}
sha256sum fsw/build-artifacts/Linux/Flight/bin/Flight
for L in 1 3; do
  python -m fdirsim.eval.runner --base-seed 5000 --n-seeds 15 --model-error $L --label "err${L}_baseline" --workers "$W"
  python -m fdirsim.eval.runner --base-seed 5000 --n-seeds 15 --model-error $L --label "err${L}_fdir" --fdir --workers "$W"
done
