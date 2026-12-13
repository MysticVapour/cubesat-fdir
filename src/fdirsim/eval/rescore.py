"""Re-apply detection / isolation / recovery scoring to stored runs (no simulation).

python -m fdirsim.eval.rescore phase1_baseline [--campaign phase1] [--base-seed 1000]
Uses the compact artifacts kept per run, so recovery times have 10 s resolution.
"""
import argparse
import json

import numpy as np
import pandas as pd

from fdirsim.eval.campaign import build_campaign
from fdirsim.eval.metrics import OPS_MODES, score_declarations, score_detection, score_recovery
from fdirsim.eval.runner import assemble
from fdirsim.scenario.schema import REPO_ROOT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_set")
    ap.add_argument("--campaign", default="phase1")
    ap.add_argument("--base-seed", type=int, default=1000)
    a = ap.parse_args()
    root = REPO_ROOT / "runs" / a.run_set
    for p in sorted(root.glob("*/metrics.json")):
        d, m = p.parent, json.loads(p.read_text())
        ev = pd.read_parquet(d / "fsw_events.parquet")
        fl = pd.read_parquet(d / "faults.parquet") if (d / "faults.parquet").exists() else pd.DataFrame()
        tr = pd.read_parquet(d / "truth_10s.parquet")
        ops = np.array([x in OPS_MODES for x in tr["egse.modeMgr.Mode"].ffill()])
        m.update(score_detection(ev, fl, m["onset_t"]))
        m.update(score_declarations(ev, fl))
        m.update(score_recovery(tr.t.values, ops, tr.nadir_err_deg.values, m["onset_t"]))
        p.write_text(json.dumps(m, indent=1, default=float))
    df = assemble(build_campaign(a.campaign, base_seed=a.base_seed), root)
    df.to_parquet(REPO_ROOT / "results" / a.run_set / "runs.parquet")
    print(f"rescored {len(df)} runs")


if __name__ == "__main__":
    main()
