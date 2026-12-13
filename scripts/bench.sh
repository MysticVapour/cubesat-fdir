#!/usr/bin/env bash
# build, then run the FDIR development bench with the given arguments
set -e
bash scripts/build_fsw.sh > /tmp/build.log 2>&1 || { grep -n "error" /tmp/build.log | head -20; exit 1; }
python scripts/fdir_bench.py "$@"
