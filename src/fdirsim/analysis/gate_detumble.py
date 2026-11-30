"""Realism gate (c): detumble time from a realistic initial tumble.

Closed loop (F Prime FSW B-dot on magnetorquers) from |w0| = 10 deg/s about a
random axis, N seeds. Reported: time until truth |w| < 0.5 deg/s, time of the
FSW DETUMBLE -> SAFE transition, and two references:
  * analytic lower bound t_min = |H0| / tau_max, tau_max = m_max*sqrt(3)*|B|_mean
    (all available magnetic torque perfectly opposing H -- unattainable);
  * Avanzini & Giulietti (JGCD 35(4), 2012, doi:10.2514/1.53074) gain criterion
    k* = 2 n (1 + sin xi_m) J_min for quasi-minimum-time magnetic detumbling,
    compared against the gain flown here.
"""
from __future__ import annotations

import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_yaml
from fdirsim.sim.world import MU_EARTH, R_EARTH, mass_properties

OUT = REPO_ROOT / "docs" / "gate" / "c_detumble"


def one(seed: int):
    from fdirsim.run import Simulation
    base = load_yaml("scenarios/detumble_10dps.yaml")
    base["seed"] = seed
    sc = Scenario.model_validate(base)
    sim = Simulation(sc, Path(f"/tmp/gate_c/s{seed}"), egse_channels=["modeMgr.Mode", "adcs.RateNormDeg"])
    summ, df = sim.run(5 * 3600)
    below = df.index[df.rate_deg_s < 0.5]
    t_truth = None
    for i in below:   # first time it stays below 0.5 deg/s for 60 s
        w = df[(df.t >= df.t[i]) & (df.t < df.t[i] + 60)]
        if (w.rate_deg_s < 0.5).all():
            t_truth = float(df.t[i])
            break
    safe = df[df.get("egse.modeMgr.Mode") == "SAFE"]
    return {"seed": seed, "t_below_0p5_s": t_truth, "t_safe_s": float(safe.t.iloc[0]) if len(safe) else None,
            "b_mean_T": None, "resets": summ["resets"], "rate": df.rate_deg_s.tolist()[::10], "t": df.t.tolist()[::10]}


def run(seeds=range(1, 11)):
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=5) as ex:
        res = list(ex.map(one, seeds))
    craft = load_yaml("configs/spacecraft/6u_baseline.yaml")
    m, I, _ = mass_properties(craft)
    jmin = float(np.linalg.eigvalsh(I).min())
    a = R_EARTH + 550e3
    n = math.sqrt(MU_EARTH / a**3)
    # geomagnetic inclination of a 97.6 deg orbit w.r.t. the ~80.7 deg N dipole axis: ~ 97.6 - 9.3
    xi_m = math.radians(97.6 - 9.3)
    k_ag = 2 * n * (1 + math.sin(xi_m)) * jmin                     # N m s (B-cross form: mu = k w x B / |B|^2-scaled)
    w0 = math.radians(10.0)
    b_mean = 3.3e-5                                                  # T, orbit-average at 550 km (WMM, from World runs)
    tau_max = 0.2 * math.sqrt(3) * b_mean
    h0 = float(np.linalg.eigvalsh(I).mean()) * w0
    t_min = h0 / tau_max
    times = [r["t_below_0p5_s"] for r in res if r["t_below_0p5_s"] is not None]
    out = {"n": len(res), "detumbled": len(times), "t_below_0p5_s": [r["t_below_0p5_s"] for r in res],
           "t_safe_s": [r["t_safe_s"] for r in res],
           "median_min": float(np.median(times) / 60) if times else None,
           "min_min": float(min(times) / 60) if times else None, "max_min": float(max(times) / 60) if times else None,
           "analytic_lower_bound_min": t_min / 60, "orbit_period_min": 2 * math.pi / n / 60,
           "avanzini_giulietti_k_star_Nms": k_ag, "J_min": jmin, "resets": [r["resets"] for r in res]}
    (OUT / "result.json").write_text(json.dumps(out, indent=1))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 3.6))
    for r in res:
        ax.semilogy(np.array(r["t"]) / 60, r["rate"], lw=.8)
    ax.axhline(0.5, ls="--", c="k", lw=.8)
    ax.axvline(t_min / 60, ls=":", c="r", lw=.8, label="analytic lower bound")
    ax.set_xlabel("minutes"); ax.set_ylabel("|w| true [deg/s]"); ax.legend(); ax.grid(alpha=.3)
    ax.set_title(f"B-dot detumble from 10 deg/s, {len(res)} seeds")
    fig.tight_layout(); fig.savefig(OUT / "detumble.png", dpi=120)
    return out


if __name__ == "__main__":
    print(json.dumps(run(), indent=1))
