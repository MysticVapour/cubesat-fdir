#!/usr/bin/env bash
# Held-out evaluation (docs/EVALUATION.md, A2): both arms once on base seed 5000, then the operator sensitivity runs.
# Does not build: flies whatever flight binary is in fsw/build-artifacts.
set -e
W=${WORKERS:-7}
sha256sum fsw/build-artifacts/Linux/Flight/bin/Flight
python -m fdirsim.eval.runner --base-seed 5000 --label heldout_baseline --workers "$W"
python -m fdirsim.eval.runner --base-seed 5000 --label heldout_fdir --fdir --workers "$W"
python -m fdirsim.eval.runner --base-seed 5000 --label heldout_baseline_recom --recommission --only obc_reset --workers "$W"
python -m fdirsim.eval.runner --base-seed 5000 --label heldout_fdir_recom --fdir --recommission --only obc_reset --workers "$W"
sha256sum fsw/build-artifacts/Linux/Flight/bin/Flight
