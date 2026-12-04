"""Per-run scoring, exactly as defined in docs/EVALUATION.md (scoring uses ground truth)."""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.eval.campaign import TRUTH_CLASS

OPS_MODES = {"NOMINAL", "DOWNLINK"}
# baseline limit table index -> (subsystem, component) (fsw/Flight/Top/FlightTopology.cpp order)
LIMIT_CLASS = {0: ("power", None), 1: ("power", None), 2: ("thermal", None), 3: ("thermal", None),
               4: ("adcs", None), 5: ("adcs", "rw"), 6: ("adcs", None), 7: ("adcs", "rw"),
               8: ("adcs", "st"), 9: ("adcs", "gyro")}


def _runs(mask: np.ndarray, t: np.ndarray):
    """(start, end) times of consecutive True runs in a 1 Hz boolean series."""
    if not mask.any():
        return []
    d = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    s, e = np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1
    return [(float(t[a]), float(t[b])) for a, b in zip(s, e)]


def _first_long(mask, t, min_s):
    for a, b in _runs(mask, t):
        if b - a + 1 >= min_s:
            return a
    return None


def score_run(d: Path, meta: dict) -> dict:
    df = pd.read_parquet(d / "truth.parquet")
    t = df.t.values
    end = float(t[-1])
    mode = df.get("egse.modeMgr.Mode", pd.Series([None] * len(df))).ffill().values
    ops = np.array([m in OPS_MODES for m in mode])
    ev = pd.read_parquet(d / "fsw_events.parquet") if (d / "fsw_events.parquet").exists() else pd.DataFrame(
        columns=["t", "name", "text", "severity"])
    fl = pd.read_parquet(d / "faults.parquet") if (d / "faults.parquet").exists() else pd.DataFrame()
    op = pd.read_parquet(d / "operator.parquet") if (d / "operator.parquet").exists() else pd.DataFrame()
    con = pd.read_parquet(d / "contacts.parquet")
    link = pd.read_parquet(d / "link.parquet")
    gstats = json.loads((d / "ground_stats.json").read_text())
    summ = json.loads((d / "summary.json").read_text())

    r = dict(meta)
    comm = float(t[ops][0]) if ops.any() else None
    r["commissioned_t"] = comm
    onsets = fl[fl.event == "on"].t.values if len(fl) else np.array([])
    onset = float(onsets.min()) if len(onsets) else None
    r["onset_t"] = onset
    r["n_fault_events"] = int(len(fl))

    # ---------------------------------------------------------------- mission loss
    loss = {}
    uv = df.uvlo.values.astype(bool)
    if uv.any():
        loss["L1_power"] = float(t[uv][0])
    low = df.soc.values < 0.10
    if low.any():
        loss["L1_power"] = min(loss.get("L1_power", 1e18), float(t[low][0]))
    after = t >= (comm if comm is not None else 0.0)
    a = _first_long((df.rate_deg_s.values > 2.0) & after, t, 1800)
    tail_rate = (df.rate_deg_s.values > 2.0) & after
    if a is None and tail_rate[-1]:
        a = _runs(tail_rate, t)[-1][0]          # cut off by the end of the run: conservative
    if a is not None:
        loss["L2_attitude"] = a
    tb = df.T_battery.values
    a = _first_long((tb < -10.0) | (tb > 50.0), t, 600)
    if a is not None:
        loss["L3_thermal"] = a
    # L4: no frames received in the last 8 h despite >= 2 usable booked passes
    w0 = end - 8 * 3600
    usable = con[(con.booked) & (~con.weather_out) & (con.aos > w0) & (con.los < end)]
    lw = link[link.t >= w0]
    rx = lw.frames_ok.iloc[-1] - lw.frames_ok.iloc[0] if len(lw) > 1 and "frames_ok" in lw else 1
    if len(usable) >= 2 and rx == 0:
        loss["L4_link"] = w0
    r["lost"] = bool(loss)
    r["loss_reasons"] = ",".join(sorted(loss))
    r["loss_t"] = min(loss.values()) if loss else None

    # ---------------------------------------------------------------- detection (on board)
    det_t, det_kind, iso = None, None, (None, None)
    if onset is not None and len(ev):
        e = ev[ev.t >= onset].sort_values("t")
        for _, x in e.iterrows():
            n = x["name"].split(".")[-1]
            if n == "LimitViolation":
                k = int(re.search(r"Limit (\d+)", x.text).group(1))
                det_t, det_kind, iso = float(x.t), f"limit{k}", LIMIT_CLASS.get(k, (None, None))
                break
            if n == "ModeChange" and ("-> DETUMBLE" in x.text and "reason 2" in x.text):
                det_t, det_kind, iso = float(x.t), "retumble", ("adcs", None)
                break
            if n == "ModeChange" and "BOOT ->" in x.text and x.t > 1.0:
                det_t, det_kind, iso = float(x.t), "reboot", ("computer", None)
                break
    r["detected"] = det_t is not None
    r["t_detect_s"] = det_t - onset if det_t is not None else None
    r["detect_kind"] = det_kind
    # isolation: correct if it matches the class of any fault active at detection
    if det_t is not None:
        active = fl[(fl.event == "on") & (fl.t <= det_t)].type.tolist()
        classes = [TRUTH_CLASS.get(ft, (None, None)) for ft in active]
        r["iso_subsystem_ok"] = any(c[0] == iso[0] for c in classes)
        r["iso_component_ok"] = iso[1] is not None and any(c[1] == iso[1] for c in classes)
    else:
        r["iso_subsystem_ok"] = None
        r["iso_component_ok"] = None
    # ground detection
    if onset is not None and len(op):
        g = op[op.t_visible >= onset]
        r["t_detect_ground_s"] = float(g.t_visible.min() - onset) if len(g) else None
    else:
        r["t_detect_ground_s"] = None

    # ---------------------------------------------------------------- false safe entries
    auto = ev[(ev.name.str.endswith("SafeSequenceStarted")) |
              ((ev.name.str.endswith("ModeChange")) & ev.text.str.contains(r"-> DETUMBLE \(reason 2\)"))] \
        if len(ev) else ev
    lo = comm if comm is not None else end
    hi = onset if onset is not None else end
    r["false_safe"] = int(((auto.t >= lo) & (auto.t < hi)).sum()) if len(auto) else 0
    r["exposure_days"] = max(0.0, hi - lo) / 86400.0
    r["safe_entries_total"] = int(len(auto))

    # ---------------------------------------------------------------- recovery
    good = ops & (df.nadir_err_deg.values < 5.0)
    r["disrupted"] = False
    r["recovered"] = None
    r["t_recover_s"] = None
    if onset is not None:
        bad_start = _first_long(~good & (t >= onset), t, 300)
        if bad_start is not None:
            r["disrupted"] = True
            rec = _first_long(good & (t >= bad_start), t, 600)
            r["recovered"] = rec is not None
            r["t_recover_s"] = rec - onset if rec is not None else None

    # ---------------------------------------------------------------- science, comms
    sci = df.sw_payload.values.astype(bool) & (df.shadow.values > 0.5) & (df.nadir_err_deg.values < 2.0) & ops
    r["science_s"] = float(sci.sum())
    booked = con[con.booked & (con.link_s > 0)].sort_values("aos")
    r["passes_used"] = int(len(booked))
    r["mean_gap_h"] = float(np.diff(booked.aos).mean() / 3600) if len(booked) > 1 else None
    tot = gstats["frames_ok"] + gstats["frames_bad_crc"] + gstats["frames_lost_mc"]
    r["frame_loss_frac"] = (gstats["frames_bad_crc"] + gstats["frames_lost_mc"]) / tot if tot else None
    r["frames_ok"] = gstats["frames_ok"]
    r["operator_anomalies"] = int(len(op))
    r["resets"] = len(summ["resets"])
    r["reset_reasons"] = ",".join(x["reason"] for x in summ["resets"])
    r["wall_s"] = float(sum(summ["wall_s"].values()))
    r["min_soc"] = float(df.soc.min())
    r["max_rate_deg_s"] = float(df.rate_deg_s[after].max()) if after.any() else None
    r["t_batt_range"] = [float(tb.min()), float(tb.max())]
    return r
