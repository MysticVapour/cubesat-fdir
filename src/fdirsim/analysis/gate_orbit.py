"""Realism gate (a): Basilisk orbit vs an independent propagator (Skyfield/SGP4).

Reference: public TLE of a real SSO CubeSat (configs/tle/). Both propagations
start from the same state at the TLE epoch:
  * SGP4 (via Skyfield): the analytic model the TLE was fitted for.
  * Basilisk: numerical, GGM03S 8x8 + Sun/Moon + NRLMSISE-00 drag + SRP,
    drag ballistic coefficient set from the TLE B*.
Compared: nodal period, eclipse entry/exit times (Skyfield side uses an
independent conical-shadow calculation on DE430), ground-station AOS/LOS
times over 72 h for all configured stations.

Neither side is "truth": SGP4 has km-level error itself. The tolerance is
chosen accordingly (see PHASE0_PLAN.md).
"""
from __future__ import annotations

import json
import math
from datetime import timedelta
from pathlib import Path

import numpy as np
from skyfield.api import load_file, wgs84

from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_yaml
from fdirsim.seeds import SeedTree
from fdirsim.sim.tle import TS, ballistic_coeff_from_bstar, read_tle, tle_epoch
from fdirsim.sim.world import NS, World
from Basilisk.utilities.supportDataTools.dataFetcher import fetch_support_data

TLE = "configs/tle/m2_pathfinder_45727.tle"
HOURS = 72
DT = 1.0          # s, sampling of both trajectories
TOL = {"period_frac": 1e-3, "eclipse_s": 30.0, "pass_s": 30.0}
R_SUN, R_EARTH_ECL = 696_000e3, 6378.137e3


def crossings(t, y, level=0.0):
    """Times where y crosses `level` (linear interpolation); sign: +1 rising, -1 falling."""
    s = np.sign(y - level)
    idx = np.where(np.diff(s) != 0)[0]
    out = []
    for i in idx:
        y0, y1 = y[i] - level, y[i + 1] - level
        out.append((t[i] + (t[i + 1] - t[i]) * (-y0) / (y1 - y0), int(np.sign(y1 - y0))))
    return out


def nodal_periods(t, r):
    asc = [tc for tc, d in crossings(t, r[:, 2]) if d > 0]
    return np.diff(asc)


def shadow_fraction_conical(r_sat, r_sun):
    """Fraction of solar disc visible (1 = full sun), spherical Earth, linear penumbra blend."""
    d_sun = r_sun - r_sat
    ds, de = np.linalg.norm(d_sun, axis=1), np.linalg.norm(r_sat, axis=1)
    a_s = np.arcsin(R_SUN / ds)                       # apparent radius of Sun
    a_e = np.arcsin(R_EARTH_ECL / de)                 # apparent radius of Earth
    cosang = np.einsum("ij,ij->i", d_sun, -r_sat) / (ds * de)
    sep = np.arccos(np.clip(cosang, -1, 1))
    frac = np.clip((sep - (a_e - a_s)) / (2 * a_s), 0, 1)
    return frac


def match(a, b):
    """Pair each event in a with the nearest in b; returns diffs (a - b) in seconds."""
    b = np.array(b)
    return [float(x - b[np.argmin(np.abs(b - x))]) for x in a] if len(b) else []


def run(out_dir: Path = REPO_ROOT / "docs" / "gate" / "a_orbit", hours=HOURS, drag_scale=1.0):
    out_dir.mkdir(parents=True, exist_ok=True)
    epoch = tle_epoch(TLE).replace(microsecond=0) + timedelta(seconds=1)
    ground = load_yaml("configs/ground/leo_network.yaml")
    sc = Scenario.model_validate({
        "name": "gate_a", "seed": 0, "epoch_utc": epoch.isoformat().replace("+00:00", "Z"),
        "duration_s": hours * 3600, "orbit": {"kind": "tle", "tle_file": TLE},
        "rates": {"dyn_hz": 5.0, "fsw_hz": 1.0}})
    craft = load_yaml(sc.spacecraft_file)
    B = ballistic_coeff_from_bstar(TLE) * drag_scale
    w = World(sc, craft, ground, SeedTree(0), drag_override_b=B)
    rec = w.scObject.scStateOutMsg.recorder(int(DT * NS))
    erec = w.eclipse.eclipseOutMsgs[0].recorder(int(DT * NS))
    arec = [gl.accessOutMsgs[0].recorder(NS) for gl in w.stations]
    for m in [rec, erec, *arec]:
        w.sim.AddModelToTask("dyn" if m in (rec, erec) else "env1hz", m)
    w.init()
    w.step_to(int(hours * 3600 * NS))

    t_b = rec.times() * 1e-9
    r_b = np.array(rec.r_BN_N)
    shadow_b = np.array(erec.shadowFactor)

    # ---------------- Skyfield / SGP4 side
    sat = read_tle(TLE)
    ts = TS.from_datetime(epoch) + t_b / 86400.0
    gsat = sat.at(ts)
    r_s = gsat.position.m.T
    eph = load_file(str(fetch_support_data("supportData/EphemerisData/de430.bsp")))
    r_sun = (eph["sun"].at(ts).position.m - eph["earth"].at(ts).position.m).T
    shadow_s = shadow_fraction_conical(r_s, r_sun)

    # ---------------- metrics
    err = np.linalg.norm(r_b - r_s, axis=1)
    vhat = np.gradient(r_s, axis=0)
    vhat /= np.linalg.norm(vhat, axis=1)[:, None]
    along = np.einsum("ij,ij->i", r_b - r_s, vhat)
    p_b, p_s = nodal_periods(t_b, r_b), nodal_periods(t_b, r_s)
    period_frac = abs(p_b.mean() - p_s.mean()) / p_s.mean()

    ecl_b = [tc for tc, _ in crossings(t_b, shadow_b, 0.5)]
    ecl_s = [tc for tc, _ in crossings(t_b, shadow_s, 0.5)]
    ecl_diff = match(ecl_b, ecl_s)
    # eclipse fraction over the run
    ef_b, ef_s = float(np.mean(shadow_b < 0.5)), float(np.mean(shadow_s < 0.5))

    pass_rows = []
    for st, ar in zip(ground["stations"], arec):
        tb = ar.times() * 1e-9
        el_b = np.degrees(np.array(ar.elevation))
        ev_b = crossings(tb, el_b, st["mask_deg"])
        topo = wgs84.latlon(st["lat_deg"], st["lon_deg"], elevation_m=st["alt_m"])
        t0, t1 = TS.from_datetime(epoch), TS.from_datetime(epoch) + hours / 24
        tt, kind = sat.find_events(topo, t0, t1, altitude_degrees=st["mask_deg"])
        ev_s = [((x - t0) * 86400.0, +1 if k == 0 else -1) for x, k in zip(tt, kind) if k in (0, 2)]
        aos_d = match([t for t, d in ev_b if d > 0], [t for t, d in ev_s if d > 0])
        los_d = match([t for t, d in ev_b if d < 0], [t for t, d in ev_s if d < 0])
        durs = []
        rising = None
        for t, d in ev_b:
            if d > 0:
                rising = t
            elif rising is not None:
                durs.append(t - rising)
                rising = None
        aos_times = sorted(t for t, d in ev_b if d > 0)
        gaps = np.diff(aos_times) if len(aos_times) > 1 else np.array([])
        pass_rows.append({"station": st["name"], "n_pass_bsk": len(aos_d), "n_pass_sgp4": sum(1 for _, d in ev_s if d > 0),
                          "aos_err_s": aos_d, "los_err_s": los_d,
                          "pass_dur_min": [round(x / 60, 2) for x in durs],
                          "max_gap_h": float(gaps.max() / 3600) if len(gaps) else None})
    all_pass = [abs(x) for r in pass_rows for x in r["aos_err_s"] + r["los_err_s"]]

    res = {
        "tle": TLE, "epoch_utc": epoch.isoformat(), "hours": hours, "drag_B_m2_kg": B,
        "nodal_period_bsk_s": float(p_b.mean()), "nodal_period_sgp4_s": float(p_s.mean()),
        "period_frac_diff": float(period_frac),
        "pos_err_km": {"max": float(err.max() / 1e3), "final": float(err[-1] / 1e3),
                       "along_final": float(along[-1] / 1e3)},
        "eclipse_fraction": {"bsk": ef_b, "skyfield": ef_s},
        "eclipse_events": {"n_bsk": len(ecl_b), "n_sky": len(ecl_s),
                           "max_abs_err_s": float(max(map(abs, ecl_diff))) if ecl_diff else None},
        "passes": pass_rows,
        "pass_max_abs_err_s": float(max(all_pass)) if all_pass else None,
        "tolerance": TOL,
    }
    res["pass"] = bool(period_frac < TOL["period_frac"]
                       and res["eclipse_events"]["max_abs_err_s"] is not None
                       and res["eclipse_events"]["max_abs_err_s"] < TOL["eclipse_s"]
                       and len(ecl_b) == len(ecl_s)
                       and res["pass_max_abs_err_s"] is not None and res["pass_max_abs_err_s"] < TOL["pass_s"]
                       and all(r["n_pass_bsk"] == r["n_pass_sgp4"] for r in pass_rows))
    (out_dir / f"result_drag{drag_scale:g}.json").write_text(json.dumps(res, indent=1))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
    ax[0].plot(t_b / 3600, err / 1e3, label="|r_bsk - r_sgp4|")
    ax[0].plot(t_b / 3600, along / 1e3, label="along-track")
    ax[0].set_xlabel("hours since TLE epoch"); ax[0].set_ylabel("km"); ax[0].legend(); ax[0].grid(alpha=.3)
    ax[0].set_title("Basilisk vs SGP4 position difference")
    ax[1].hist([x for r in pass_rows for x in r["aos_err_s"] + r["los_err_s"]], bins=30, label="AOS/LOS")
    ax[1].hist(ecl_diff, bins=30, alpha=.6, label="eclipse in/out")
    ax[1].set_xlabel("event time difference, Basilisk - Skyfield [s]"); ax[1].legend(); ax[1].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out_dir / f"orbit_compare_drag{drag_scale:g}.png", dpi=120)
    return res


if __name__ == "__main__":
    import sys
    for s in (map(float, sys.argv[1:]) if len(sys.argv) > 1 else [1.0]):
        r = run(drag_scale=s)
        print(json.dumps({k: v for k, v in r.items() if k != "passes"}, indent=1))
        for p in r["passes"]:
            print(p["station"], p["n_pass_bsk"], p["n_pass_sgp4"], "max|aos|",
                  max(map(abs, p["aos_err_s"]), default=None), "max|los|", max(map(abs, p["los_err_s"]), default=None),
                  "dur min", min(p["pass_dur_min"], default=None), max(p["pass_dur_min"], default=None),
                  "max gap h", p["max_gap_h"])
