"""Realism gate (d), (e), (g): closed-loop runs (FSW + ground) and their analysis.

(d1) wheel saturation / desaturation: constant 2e-6 N m disturbance about body y
     (orbit normal in nadir pointing -> secular momentum build-up). With momentum
     dumping disabled by ground command the wheels must saturate at the predicted
     time and attitude control must degrade; with dumping on |H| must stay bounded.
(d2) star tracker outage (30 min) in NOMINAL: attitude-knowledge error vs the
     envelope predicted from the gyro-bias estimation error at outage start.
(e)  telemetry/science volume per pass vs downlink capacity, nominal and overload.
(g)  determinism: same seed -> bit-identical outputs (truth, FSW EGSE, ground,
     link, contacts); different seed -> different outputs.
"""
from __future__ import annotations

import hashlib
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_yaml

OUT = REPO_ROOT / "docs" / "gate"
RUNS = Path("/tmp/gate_runs")
EGSE = ["modeMgr.Mode", "adcs.QBN", "adcs.BiasEstDegHr", "adcs.AttUncertDeg", "adcs.AttValid", "adcs.StStatus",
        "adcs.PointErrDeg", "adcs.HWheelsmNms", "adcs.Dumping", "adcs.WheelRpmMax", "limitMon.Trips",
        "recorder.SciBytes", "recorder.SciLostBytes", "recorder.SciDownBytes", "recorder.HkBytes",
        "recorder.HkOverwrittenBytes", "recorder.LinkUp", "eps.SocEstimate", "simHub.ClockAdjUs"]


G_FAULTS = [  # determinism must hold with random faults, intermittency and comms faults active
    {"id": "gb", "type": "gyro_bias_jump", "onset_s": {"dist": "uniform", "low": 3000, "high": 6000},
     "severity": {"dist": "lognormal", "median": 50.0, "sigma": 0.5}, "params": {"axis": [0, 0, 1]}},
    {"id": "stb", "type": "st_blind", "onset_s": 4000, "intermittent": {"on_s": 30, "off_s": 200}, "duration_s": 2000},
    {"id": "rp", "type": "bad_uplink", "onset_s": 100, "params": {"kind": "replay"}},
]


def _scn(name, **over):
    base = load_yaml("scenarios/nominal_1day.yaml")
    if over.get("faults", ()) is None:
        over["faults"] = G_FAULTS
    base.update(name=name, **over)
    return base


SCENARIOS = {
    "d_wheels_nodump": _scn("d_wheels_nodump", duration_s=5 * 3600,
                            spacecraft_overrides={"adcs": {"disturbance_torque_nm": [0.0, 2.0e-6, 0.0]}},
                            ground_commands=[{"t": 0, "cmd": "Flight.adcs.SET_GAIN", "args": [5, 0.0],
                                              "why": "test: disable momentum dumping"}]),
    "d_wheels_dump": _scn("d_wheels_dump", duration_s=5 * 3600,
                          spacecraft_overrides={"adcs": {"disturbance_torque_nm": [0.0, 2.0e-6, 0.0]}}),
    "d_st_outage": _scn("d_st_outage", duration_s=4 * 3600,
                        faults=[{"id": "st_out", "type": "st_outage", "onset_s": 9000, "duration_s": 1800}]),
    "e_nominal": _scn("e_nominal", duration_s=86400),
    "e_overload": _scn("e_overload", duration_s=86400,
                       spacecraft_overrides={"comms": {"payload_rate_bps": 2.0e+5}}),
    "g_a": _scn("g_det", duration_s=3 * 3600, faults=None),
    "g_b": _scn("g_det", duration_s=3 * 3600, faults=None),
    "g_c": _scn("g_det", duration_s=3 * 3600, seed=8, faults=None),
}


def run_one(key):
    from fdirsim.comms.link import GroundSegment
    from fdirsim.faults.injector import FaultInjector
    from fdirsim.run import Simulation
    from fdirsim.seeds import SeedTree
    sc = Scenario.model_validate(SCENARIOS[key])
    out = RUNS / key
    sim = Simulation(sc, out, comms=GroundSegment(sc, SeedTree(sc.seed)), faults=FaultInjector(sc), egse_channels=EGSE)
    summ, _ = sim.run()
    return key, summ


def _file_hash(p: Path):
    if not p.exists():
        return None
    df = pd.read_parquet(p)
    return hashlib.sha256(pd.util.hash_pandas_object(df, index=True).values.tobytes()).hexdigest()


# --------------------------------------------------------------------------- analysis
def mrp2dcm(s):
    s = np.asarray(s)
    s2 = s @ s
    S = np.array([[0, -s[2], s[1]], [s[2], 0, -s[0]], [-s[1], s[0], 0]])
    return np.eye(3) + (8 * S @ S - 4 * (1 - s2) * S) / (1 + s2) ** 2


def q2dcm(q):   # scalar-last, same convention as the FSW (passive [BN])
    x, y, z, w = q
    return np.array([[w*w+x*x-y*y-z*z, 2*(x*y+w*z), 2*(x*z-w*y)],
                     [2*(x*y-w*z), w*w-x*x+y*y-z*z, 2*(y*z+w*x)],
                     [2*(x*z+w*y), 2*(y*z-w*x), w*w-x*x-y*y+z*z]])


def knowledge_err_deg(df):
    out = []
    for _, r in df.iterrows():
        q = [r.get(f"egse.adcs.QBN[{i}]") for i in range(4)]
        if any(pd.isna(v) for v in q):
            out.append(np.nan)
            continue
        Ct = mrp2dcm([r[f"sigma_tm{i}"] for i in range(3)])
        E = q2dcm(q) @ Ct.T
        out.append(math.degrees(math.acos(np.clip((np.trace(E) - 1) / 2, -1, 1))))
    return np.array(out)


def analyse_d1():
    res = {}
    for key in ("d_wheels_nodump", "d_wheels_dump"):
        df = pd.read_parquet(RUNS / key / "truth.parquet")
        rpm = df[[f"rw{i}_rpm" for i in range(4)]].abs().max(axis=1)
        nom = df[df["egse.modeMgr.Mode"].isin(["NOMINAL", "DOWNLINK"])]
        t_nom = float(nom.t.iloc[0]) if len(nom) else None
        sat = df[(rpm > 5950) & (df.t > (t_nom or 0))]
        ev = pd.read_parquet(RUNS / key / "fsw_events.parquet")
        trips = ev[ev.name.str.endswith("LimitViolation")][["t", "text"]].values.tolist()
        safe = ev[ev.text.str.contains("-> SAFE")].t.tolist()
        # momentum growth rate while wheels are unsaturated in NOMINAL (orbit-normal axis)
        win = df[(df.t > (t_nom or 0) + 600) & (rpm < 5000) & df["egse.modeMgr.Mode"].isin(["NOMINAL", "DOWNLINK"])]
        slope = float(np.polyfit(win.t, win.h_wheel_mNms, 1)[0] * 1e-3) if len(win) > 100 else None
        res[key] = {"t_nominal_s": t_nom, "t_first_saturation_s": float(sat.t.iloc[0]) if len(sat) else None,
                    "max_rpm": float(rpm.max()), "max_h_mNms": float(df.h_wheel_mNms.max()),
                    "h_mNms_p95_after_nominal": float(np.percentile(df[df.t > (t_nom or 0)].h_wheel_mNms, 95)),
                    "dH_dt_Nms_per_s": slope, "limit_trips": trips[:5], "safe_entries_t": safe,
                    "max_nadir_err_deg_after_sat": float(df[df.t > (float(sat.t.iloc[0]) if len(sat) else 1e12)].nadir_err_deg.max())
                    if len(sat) else None,
                    "dumping_fraction": float(df["egse.adcs.Dumping"].fillna(False).astype(bool).mean())}
    h_cap = 15.0e-3   # RWP015 per-wheel momentum; pyramid projection onto body y = 4 wheels * 1/sqrt(3)
    res["predicted_time_to_saturate_s"] = (h_cap * 4 / math.sqrt(3)) / 2.0e-6
    res["predicted_dH_dt_Nms_per_s"] = 2.0e-6
    return res


def analyse_d2(craft):
    df = pd.read_parquet(RUNS / "d_st_outage" / "truth.parquet")
    err = knowledge_err_deg(df)
    df["know_err_deg"] = err
    t0, t1 = 9000.0, 10800.0
    pre = df[(df.t > t0 - 600) & (df.t < t0)]
    at0 = df[df.t <= t0].iloc[-1]
    b_est = np.array([at0[f"egse.adcs.BiasEstDegHr[{i}]"] for i in range(3)])
    b_true = np.array([at0[f"gyro_bias{i}_degh"] for i in range(3)])
    b_err = float(np.linalg.norm(b_est - b_true))
    g = craft["adcs"]["gyro"]
    out = df[(df.t >= t0) & (df.t <= t1)].copy()
    dt = out.t.values - t0
    arw = g["arw_deg_rt_hr"] / 60.0                       # deg/sqrt(s)
    rrw = g["bias_walk_deg_hr_rt_hr"] / 3600 / 60          # deg/s/sqrt(s)
    e0 = float(np.nanmean(pre.know_err_deg))
    # 3-sigma envelope: initial error + bias error * t + 3 ARW sqrt(t) + 3 RRW t^1.5/sqrt(3)
    env = e0 + b_err / 3600 * dt + 3 * arw * np.sqrt(dt) + 3 * rrw * dt**1.5 / math.sqrt(3)
    lin = e0 + b_err / 3600 * dt
    after = df[(df.t > t1 + 120) & (df.t < t1 + 1200)]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    w = df[(df.t > t0 - 900) & (df.t < t1 + 1200)]
    ax.plot((w.t - t0) / 60, w.know_err_deg, label="knowledge error (FSW estimate vs truth)")
    ax.plot(dt / 60, env, "r--", label="3-sigma envelope from bias error + ARW + RRW")
    ax.plot(dt / 60, lin, "k:", label="bias-error drift only")
    ax.axvspan(0, 30, color="0.9", label="star tracker off")
    ax.set_xlabel("minutes from outage start"); ax.set_ylabel("deg"); ax.legend(fontsize=7); ax.grid(alpha=.3)
    fig.tight_layout(); (OUT / "d_actuators_sensors").mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / "d_actuators_sensors" / "st_outage.png", dpi=120)
    inside = float(np.mean(out.know_err_deg.values <= env + 1e-9))
    return {"knowledge_err_before_deg_mean": e0, "bias_est_err_at_outage_degh": b_err,
            "knowledge_err_end_of_outage_deg": float(out.know_err_deg.iloc[-1]),
            "predicted_linear_drift_end_deg": float(lin[-1]), "envelope_end_deg": float(env[-1]),
            "fraction_inside_envelope": inside,
            "knowledge_err_after_reacq_deg_mean": float(np.nanmean(after.know_err_deg)),
            "att_uncert_reported_end_deg": float(out["egse.adcs.AttUncertDeg"].iloc[-1]),
            "true_pointing_err_end_deg": float(out.nadir_err_deg.iloc[-1])}


def analyse_e(key, craft_payload_bps):
    d = RUNS / key
    df = pd.read_parquet(d / "truth.parquet")
    link = pd.read_parquet(d / "link.parquet")
    c = pd.read_parquet(d / "contacts.parquet")
    gstats = json.loads((d / "ground_stats.json").read_text())
    cap_bits = float((link.rate * (link.lock & link.tx)).sum() * 1.0)       # 1 Hz log, bits
    last = df.iloc[-1]
    imaging_s = float((df.sw_payload & (df.shadow > 0.5)).sum())
    gen = craft_payload_bps / 8 * imaging_s
    booked = c[c.booked]
    return {"payload_rate_bps": craft_payload_bps, "imaging_s": imaging_s, "science_generated_MB": gen / 1e6,
            "downlink_capacity_MB": cap_bits / 8 / 1e6, "passes_booked": int(len(booked)),
            "passes_with_link": int((booked.link_s > 0).sum()), "weather_lost": int(booked.weather_out.sum()),
            "taken_by_others": int((~c.available).sum()), "lost_conflict": int(c.note.str.contains("conflict").sum()),
            "mean_pass_min": float(booked[booked.link_s > 0].link_s.mean() / 60),
            "max_gap_h": float(np.diff(booked[booked.link_s > 0].aos).max() / 3600) if (booked.link_s > 0).sum() > 1 else None,
            "sci_recorded_end_MB": float(last.get("egse.recorder.SciBytes", np.nan)) / 1e6,
            "sci_lost_MB": float(last.get("egse.recorder.SciLostBytes", np.nan)) / 1e6,
            "sci_downlinked_fsw_MB": float(last.get("egse.recorder.SciDownBytes", np.nan)) / 1e6,
            "sci_received_ground_MB": gstats["sci_bytes"] / 1e6,
            "hk_overwritten_MB": float(last.get("egse.recorder.HkOverwrittenBytes", np.nan)) / 1e6,
            "frames_ok": gstats["frames_ok"], "frames_bad_crc": gstats["frames_bad_crc"],
            "frames_lost_inferred": gstats["frames_lost_mc"]}


def analyse_g():
    files = ["truth.parquet", "fsw_events.parquet", "link.parquet", "contacts.parquet", "ground_events.parquet",
             "uplink.parquet", "operator.parquet"]
    h = {k: {f: _file_hash(RUNS / k / f) for f in files} for k in ("g_a", "g_b", "g_c")}
    same = all(h["g_a"][f] == h["g_b"][f] for f in files)
    diff = h["g_a"]["truth.parquet"] != h["g_c"]["truth.parquet"]
    return {"hashes": h, "same_seed_identical": same, "different_seed_differs": diff}


def main(keys):
    resets = {}
    with ProcessPoolExecutor(max_workers=4) as ex:
        for k, s in ex.map(run_one, keys):
            print("done", k, s["resets"], flush=True)
            resets[k] = s["resets"]
    (OUT / "run_resets.json").write_text(json.dumps(resets, indent=1))
    craft = load_yaml("configs/spacecraft/6u_baseline.yaml")
    res = {}
    if "d_wheels_nodump" in keys:
        res["d1_wheels"] = analyse_d1()
    if "d_st_outage" in keys:
        res["d2_st_outage"] = analyse_d2(craft)
    if "e_nominal" in keys:
        res["e_recorder"] = {"nominal": analyse_e("e_nominal", craft["comms"]["payload_rate_bps"]),
                             "overload": analyse_e("e_overload", 2.0e5)}
    if "g_a" in keys:
        res["g_determinism"] = analyse_g()
    for k, v in res.items():
        d = OUT / {"d1_wheels": "d_actuators_sensors", "d2_st_outage": "d_actuators_sensors",
                   "e_recorder": "e_recorder", "g_determinism": "g_determinism"}[k]
        d.mkdir(parents=True, exist_ok=True)
        (d / f"{k}.json").write_text(json.dumps(v, indent=1, default=float))
    print(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main(sys.argv[1:] or list(SCENARIOS))
