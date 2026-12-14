#!/usr/bin/env bash
# Campaigns after erratum E1 (docs/EVALUATION.md, A4). Does not build. Resumes if interrupted.
# usage: campaign_v2.sh dev | heldout | study
set -e
W=${WORKERS:-7}
sha256sum fsw/build-artifacts/Linux/Flight/bin/Flight
fly() { # label seed n level
  python -m fdirsim.eval.runner --base-seed "$2" --n-seeds "$3" --model-error "$4" --label "$1_baseline" --workers "$W"
  python -m fdirsim.eval.runner --base-seed "$2" --n-seeds "$3" --model-error "$4" --label "$1_fdir" --fdir --workers "$W"
}
case "$1" in
  dev) fly v2dev 1000 15 1 ;;
  heldout) fly v2 9000 30 1
    python -m fdirsim.eval.runner --base-seed 9000 --model-error 1 --label v2_baseline_recom --recommission --only obc_reset --workers "$W"
    python -m fdirsim.eval.runner --base-seed 9000 --model-error 1 --label v2_fdir_recom --fdir --recommission --only obc_reset --workers "$W" ;;
  study) fly v2err0 9000 15 0; fly v2err3 9000 15 3 ;;
esac
sha256sum fsw/build-artifacts/Linux/Flight/bin/Flight
