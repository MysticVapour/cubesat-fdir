"""Parallel, resumable Monte Carlo runner.

python -m fdirsim.eval.runner --campaign phase1 --label baseline [--n-seeds 30] [--workers 10] [--limit N]

Per run: closed-loop simulation -> score_run() -> runs/<campaign>_<label>/<run_id>/metrics.json,
plus compact artifacts (10 s truth timeline, events, faults, contacts, operator log) for the
Phase 3 replay UI. Full-rate files and the OBC working directory are deleted to save disk.
All metrics are then assembled into results/<campaign>_<label>/runs.parquet, with science time
lost computed against each run's no-fault twin.
"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import pandas as pd

from fdirsim.eval.campaign import build_campaign
from fdirsim.scenario.schema import REPO_ROOT, deep_merge

EGSE = ["modeMgr.Mode", "limitMon.Trips", "adcs.PointErrDeg", "eps.SocEstimate", "recorder.SciLostBytes",
        "fdir.FaultMask", "fdir.WheelExcluded", "fdir.VirtualGyro", "fdir.Excursion", "fdir.ResumesLeft"]


def _run_one(args):
    run, out_root = args
    from fdirsim.comms.link import GroundSegment
    from fdirsim.eval.metrics import score_run
    from fdirsim.faults.injector import FaultInjector
    from fdirsim.run import Simulation
    from fdirsim.scenario.schema import Scenario
    from fdirsim.seeds import SeedTree
    d = Path(out_root) / run.run_id
    if (d / "metrics.json").exists():
        return run.run_id, json.loads((d / "metrics.json").read_text()), "cached"
    t0 = time.time()
    try:
        if d.exists():
            shutil.rmtree(d)
        sc = Scenario.model_validate(run.scenario)
        sim = Simulation(sc, d, comms=GroundSegment(sc, SeedTree(sc.seed)), faults=FaultInjector(sc), egse_channels=EGSE)
        sim.run()
        meta = {"run_id": run.run_id, "seed": run.seed, "contact": run.contact, "category": run.category,
                "fault_types": ",".join(run.fault_types), "twin_id": run.twin_id}
        m = score_run(d, meta)
        m["run_wall_s"] = time.time() - t0
        (d / "metrics.json").write_text(json.dumps(m, indent=1, default=float))
        (d / "scenario.json").write_text(json.dumps(run.scenario, indent=1))
        # compact artifacts
        tr = pd.read_parquet(d / "truth.parquet")
        tr.iloc[::10].reset_index(drop=True).to_parquet(d / "truth_10s.parquet")
        (d / "truth.parquet").unlink()
        lk = pd.read_parquet(d / "link.parquet")
        lk.iloc[::10].reset_index(drop=True).to_parquet(d / "link_10s.parquet")
        (d / "link.parquet").unlink()
        shutil.rmtree(d / "obc", ignore_errors=True)
        return run.run_id, m, "ok"
    except Exception:
        (d).mkdir(parents=True, exist_ok=True)
        (d / "error.txt").write_text(traceback.format_exc())
        return run.run_id, None, "error"


def assemble(runs, out_root: Path) -> pd.DataFrame:
    rows = []
    for r in runs:
        p = out_root / r.run_id / "metrics.json"
        if p.exists():
            rows.append(json.loads(p.read_text()))
    df = pd.DataFrame(rows)
    if len(df):
        sci = df.set_index("run_id").science_s
        df["twin_science_s"] = df.twin_id.map(sci)
        df["science_lost_s"] = df.twin_science_s - df.science_s
        df["science_lost_frac"] = df.science_lost_s / df.twin_science_s
    return df


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--campaign", default="phase1")
    ap.add_argument("--label", default="baseline")
    ap.add_argument("--n-seeds", type=int, default=30)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--limit", type=int, default=None, help="only the first N runs (pilot)")
    ap.add_argument("--base-seed", type=int, default=1000, help="1000 = development set, 5000 = held-out set")
    ap.add_argument("--fdir", action="store_true", help="fly with the Phase 2 FDIR enabled")
    ap.add_argument("--model-error", type=float, default=0.0, help="true vehicle vs on-board model (sim/model_error.py)")
    ap.add_argument("--recommission", action="store_true", help="sensitivity: operator re-commissions after reboots")
    ap.add_argument("--only", default=None, help="regex on 'run_id fault_types' (development subsets)")
    a = ap.parse_args()
    runs = build_campaign(a.campaign, n_seeds=a.n_seeds, base_seed=a.base_seed)
    for r in runs:
        if a.model_error:
            r.scenario["model_error"] = a.model_error
        if a.fdir:
            r.scenario["fdir"] = True
        if a.recommission:
            r.scenario["ground_overrides"] = deep_merge(r.scenario["ground_overrides"],
                                                        {"operator": {"recommission_after_reboot": True}})
    if a.only:
        runs = [r for r in runs if re.search(a.only, f"{r.run_id} {','.join(r.fault_types)}")]
    if a.limit:
        runs = runs[: a.limit]
    out_root = REPO_ROOT / "runs" / f"{a.campaign}_{a.label}"
    res_dir = REPO_ROOT / "results" / f"{a.campaign}_{a.label}"
    out_root.mkdir(parents=True, exist_ok=True)
    res_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    # one run per worker process (frees Basilisk/pandas memory); retry if a worker dies (e.g. OOM kill)
    for attempt in range(3):
        todo = [r for r in runs if not (out_root / r.run_id / "metrics.json").exists()]
        if not todo:
            break
        done = 0
        try:
            with ProcessPoolExecutor(max_workers=a.workers, max_tasks_per_child=1) as ex:
                futs = [ex.submit(_run_one, (r, str(out_root))) for r in todo]
                for f in as_completed(futs):
                    rid, m, status = f.result()
                    done += 1
                    extra = "" if m is None else f"lost={m['lost']} det={m['detected']} resets={m['resets']}"
                    print(f"[{done}/{len(todo)} {time.time() - t0:7.0f}s] {status:6s} {rid} {extra}", flush=True)
        except Exception as e:   # BrokenProcessPool: resume with what is left
            print(f"pool failure on attempt {attempt}: {e!r}; resuming", flush=True)
    df = assemble(runs, out_root)
    df.to_parquet(res_dir / "runs.parquet")
    errs = [r.run_id for r in runs if (out_root / r.run_id / "error.txt").exists()]
    (res_dir / "manifest.json").write_text(json.dumps({"campaign": a.campaign, "label": a.label, "n_runs": len(runs),
                                                      "n_scored": int(len(df)), "errors": errs,
                                                      "wall_s": time.time() - t0}, indent=1))
    print(f"scored {len(df)}/{len(runs)}; errors: {errs}")


if __name__ == "__main__":
    main()
