"""Development bench: short single-fault runs with the FDIR on (or off), one line per case.

python scripts/fdir_bench.py [--off] [--hours 3] [--only regex] [--workers 6]
Development tool only: seeds here belong to neither the development nor the held-out campaign.
"""
import argparse
import re
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

H = 3600.0
CASES = {
    "none": [],
    "st_frozen": [{"type": "st_frozen", "onset_s": 4000, "duration_s": 3000}],
    "st_outage": [{"type": "st_outage", "onset_s": 4000, "duration_s": 12000}],
    "st_blind": [{"type": "st_blind", "onset_s": 4000, "duration_s": 3000}],
    "gyro_dropout": [{"type": "gyro_dropout", "onset_s": 4000, "duration_s": 1800}],
    "gyro_dead": [{"type": "gyro_dropout", "onset_s": 4000}],
    "gyro_late": [{"type": "gyro_dropout", "onset_s": 12000, "duration_s": 5400}],
    "gyro_stuck": [{"type": "gyro_stuck", "onset_s": 4000, "duration_s": 1800}],
    "gyro_jump_small": [{"type": "gyro_bias_jump", "onset_s": 4000, "severity": 300.0, "params": {"axis": [0.6, 0, 0.8]}}],
    "gyro_jump_big": [{"type": "gyro_bias_jump", "onset_s": 4000, "severity": 3000.0, "params": {"axis": [0, 1, 0]}}],
    "rw_failed": [{"type": "rw_failed", "target": "rw2", "onset_s": 4000}],
    "rw_stuck": [{"type": "rw_stuck", "target": "rw3", "onset_s": 4000}],
    "rw_friction": [{"type": "rw_friction", "target": "rw1", "onset_s": 4000, "severity": 20.0}],
    "mag_offset": [{"type": "mag_fault", "onset_s": 4000, "severity": 5.0}],
    "mag_stuck": [{"type": "mag_fault", "onset_s": 4000, "params": {"mode": "stuck", "counts": [1200, -800, 400]}}],
    "css_fail2": [{"type": "css_fail", "target": "css2", "onset_s": 4000}],
    "css_fail5": [{"type": "css_fail", "target": "css5", "onset_s": 4000}],
    "heater_off": [{"type": "heater_stuck_off", "onset_s": 4000}],
    "heater_on": [{"type": "heater_stuck_on", "onset_s": 4000}],
    "solar_half": [{"type": "solar_degrade", "target": "all", "onset_s": 4000, "severity": 0.5}],
    "wing": [{"type": "solar_deploy_fail", "target": "wing1", "onset_s": 4000}],
    "obc_reset": [{"type": "obc_reset", "onset_s": 4000}],
    "rw_friction_low": [{"type": "rw_friction", "target": "rw1", "onset_s": 4000, "severity": 8.0}],
    "rw_two": [{"type": "rw_friction", "target": "rw1", "onset_s": 4000, "severity": 30.0},
               {"type": "rw_failed", "target": "rw3", "onset_s": 5500}],
    "cap_wing": [{"type": "solar_deploy_fail", "target": "wing1", "onset_s": 4000},
                 {"type": "battery_capacity_loss", "onset_s": 12000, "severity": 0.45}],
    "cap_only": [{"type": "battery_capacity_loss", "onset_s": 4000, "severity": 0.45}],
    "seu_gain": [{"type": "seu", "onset_s": 4000, "params": {"region": 0, "byte": 3, "bit": 5}}],
    "seu_limit": [{"type": "seu", "onset_s": 4000, "params": {"region": 2, "byte": 11, "bit": 4}}],
    "gyro_and_st": [{"type": "gyro_dropout", "onset_s": 4000, "duration_s": 1800},
                    {"type": "st_outage", "onset_s": 4100, "duration_s": 1500}],
}


def run(a):
    name, hours, fdir, seed, level, fric = a
    import numpy as np
    import pandas as pd

    from fdirsim.comms.link import GroundSegment
    from fdirsim.faults.injector import FaultInjector
    from fdirsim.run import Simulation
    from fdirsim.scenario.schema import Scenario, load_yaml
    from fdirsim.seeds import SeedTree
    fl = [dict(f, id=f"f{i}") for i, f in enumerate(CASES[name])]
    sc = Scenario.model_validate(dict(load_yaml("scenarios/nominal_1day.yaml"), name=name, seed=seed, fdir=fdir, model_error=level,
                                      spacecraft_overrides={"adcs": {"rw": {"coulomb_active": fric}}},
                                      duration_s=hours * H, faults=fl))
    d = Path("runs/bench") / f"{name}_{'on' if fdir else 'off'}_{seed}_{level:g}_{int(fric)}"
    shutil.rmtree(d, ignore_errors=True)          # fresh non-volatile storage
    sim = Simulation(sc, d, comms=GroundSegment(sc, SeedTree(seed)), faults=FaultInjector(sc))
    s, df = sim.run()
    ev = pd.read_parquet(d / "fsw_events.parquet")
    keep = ev[ev.name.str.contains("fdir|limitMon|ModeChange|EstimateInit") & ~ev.name.str.contains("SafeSequenceDone")]
    a = df[df.t >= 4000]
    ops = a["egse.modeMgr.Mode"].isin(["NOMINAL", "DOWNLINK"])
    out = [f"## {name} seed {seed} err {level:g} coulomb {fric}: ops {ops.mean():.0%}  nadir err in ops p50/p99/max "
           f"{np.percentile(a.nadir_err_deg[ops], [50, 99, 100]).round(2) if ops.any() else '-'}  "
           f"rate max {a.rate_deg_s.max():.2f}  rpm max {a[[f'rw{i}_rpm' for i in range(4)]].abs().max().max():.0f}  resets {len(s['resets'])}  cpu_max {s['cpu_tick_max_us']:.0f}us"]
    for _, e in keep[(keep.t > 1400) | keep.name.str.contains('fdir')].head(14).iterrows():
        if "reason 4" in e.text or "reason 5" in e.text:
            continue
        out.append(f"   {e.t:8.1f} {e['name'].split('.')[-1]:20s} {e.text}")
    return "\n".join(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--off", action="store_true")
    ap.add_argument("--hours", type=float, default=3.0)
    ap.add_argument("--only", default=".")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--seeds", type=int, nargs="+", default=[77])
    ap.add_argument("--no-coulomb", dest="coulomb", action="store_false", help="wheels without dry friction, as flown before erratum E1")
    ap.add_argument("--model-error", type=float, default=0.0)
    a = ap.parse_args()
    todo = [(n, a.hours, not a.off, s, a.model_error, a.coulomb) for s in a.seeds for n in CASES if re.search(a.only, n)]
    with ProcessPoolExecutor(a.workers, max_tasks_per_child=1) as ex:
        for r in ex.map(run, todo):
            print(r, flush=True)
