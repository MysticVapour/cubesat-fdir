"""Per-run scoring, exactly as defined in docs/EVALUATION.md (scoring uses ground truth)."""
from __future__ import annotations

import json
import re
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.eval.campaign import TRUTH_CLASS

OPS_MODES = {"NOMINAL", "DOWNLINK"}
# baseline limit table index -> (subsystem, component) (fsw/Flight/Top/FlightTopology.cpp order).
# "adcs" alone = the limit cannot tell sensor from actuator: never a correct isolation (docs/EVALUATION.md).
LIMIT_CLASS = {0: ("power", None), 1: ("power", None), 2: ("thermal", None), 3: ("thermal", None),
               4: ("adcs", None), 5: ("adcs-actuator", "rw"), 6: ("adcs", None), 7: ("adcs-actuator", "rw"),
               8: ("adcs-sensor", "st"), 9: ("adcs-sensor", "gyro")}
# on-board FDIR declaration (Sim.FdirFault) -> class
DECLARED_CLASS = {"REACTION_WHEEL": ("adcs-actuator", "rw"), "GYRO": ("adcs-sensor", "gyro"),
                  "STAR_TRACKER": ("adcs-sensor", "st"), "MAGNETOMETER": ("adcs-sensor", "mag"),
                  "SUN_SENSOR": ("adcs-sensor", "css"), "SOLAR_ARRAY": ("power", "solar"),
                  "BATTERY": ("power", "battery"), "HEATER": ("thermal", "heater"),
                  "TRANSMITTER": ("comms", "tx"), "COMPUTER_RESET": ("computer", "obc"),
                  "MEMORY": ("computer", "memory")}


def _declared(text):
    m = re.search(r"Fault declared: (\w+)", text)
    return m.group(1) if m else None


def score_detection(ev, fl, onset):
    """First on-board reaction at/after onset, and whether its attribution matches a fault active by then."""
    r = {"detected": False, "t_detect_s": None, "detect_kind": None, "iso_subsystem_ok": None,
         "iso_component_ok": None, "iso_adcs_lumped_ok": None}
    if onset is None or not len(ev):
        return r
    det_t = iso = kind = None
    for _, x in ev[ev.t >= onset].sort_values("t", kind="stable").iterrows():
        n = x["name"].split(".")[-1]
        if n == "FaultDeclared":
            c = _declared(x.text)
            det_t, kind, iso = float(x.t), f"fdir:{c}", DECLARED_CLASS[c]
        elif n == "LimitViolation":
            k = int(re.search(r"Limit (\d+)", x.text).group(1))
            det_t, kind, iso = float(x.t), f"limit{k}", LIMIT_CLASS.get(k, (None, None))
        elif n == "ModeChange" and "-> DETUMBLE" in x.text and "reason 2" in x.text:
            det_t, kind, iso = float(x.t), "retumble", ("adcs", None)
        elif n == "ModeChange" and "BOOT ->" in x.text and x.t > 1.0:
            det_t, kind, iso = float(x.t), "reboot", ("computer", None)
        if det_t is not None:
            break
    if det_t is None:
        return r
    classes = [TRUTH_CLASS.get(f, (None, None)) for f in fl[(fl.event == "on") & (fl.t <= det_t)].type]
    r.update(detected=True, t_detect_s=det_t - onset, detect_kind=kind,
             iso_subsystem_ok=any(c[0] == iso[0] for c in classes),
             iso_component_ok=iso[1] is not None and any(c[1] == iso[1] for c in classes),
             iso_adcs_lumped_ok=any(c[0].split("-")[0] == iso[0].split("-")[0] for c in classes))
    return r


def score_declarations(ev, fl):
    """Every FDIR declaration in the run: right component (of any fault injected so far) or false alarm."""
    good = bad = 0
    which = []
    if len(ev):
        for _, x in ev[ev.name.str.endswith("FaultDeclared")].iterrows():
            c = DECLARED_CLASS[_declared(x.text)]
            on = fl[(fl.event == "on") & (fl.t <= x.t)].type.tolist() if len(fl) else []
            if any(TRUTH_CLASS.get(f, (None, None)) == c for f in on):
                good += 1
            else:
                bad += 1
                which.append(c[1])
    return {"declared_true": good, "declared_false": bad, "declared_false_kinds": ",".join(sorted(set(which)))}


def score_recovery(t, ops, nadir, onset):
    """Outage: >= 5 min outside (ops mode and nadir < 5 deg). Recovery: first >= 10 min in ops with nadir < 2 deg."""
    r = {"disrupted": False, "recovered": None, "t_recover_s": None}
    if onset is None:
        return r
    dt = float(np.median(np.diff(t)))
    bad = _first_long(~(ops & (nadir < 5.0)) & (t >= onset), t, 300, dt)
    if bad is not None:
        rec = _first_long(ops & (nadir < 2.0) & (t >= bad), t, 600, dt)
        r = {"disrupted": True, "recovered": rec is not None, "t_recover_s": rec - onset if rec is not None else None}
    return r


def _runs(mask: np.ndarray, t: np.ndarray):
    """(start, end) times of consecutive True runs in a 1 Hz boolean series."""
    if not mask.any():
        return []
    d = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    s, e = np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1
    return [(float(t[a]), float(t[b])) for a, b in zip(s, e)]


def _first_long(mask, t, min_s, dt=1.0):
    for a, b in _runs(mask, t):
        if b - a + dt >= min_s:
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
    r.update(score_detection(ev, fl, onset))
    r.update(score_declarations(ev, fl))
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
    r.update(score_recovery(t, ops, df.nadir_err_deg.values, onset))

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
