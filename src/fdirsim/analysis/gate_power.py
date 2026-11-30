"""Realism gate (b): power balance closes over multiple orbits in each mode.

Runs the power + thermal truth models on the real orbit geometry (Basilisk:
Sun, eclipse, position) with *ideal* attitude per mode, so the check isolates
the energy bookkeeping from control performance:
  safe:     +y (main array) on the Sun, payload/tx off
  nominal:  +z nadir, +x along velocity, payload imaging in daylight
  downlink: nominal pointing, transmitter on continuously (worst case)
A simple 5/10 C bang-bang battery heater stands in for FSW thermal control.

Closure:  E_solar - shunt - MPPT loss - loads - DC-DC loss - battery losses
          == dE_chem + dE_C1  (+ fade adjustment), reported as a residual.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_yaml
from fdirsim.seeds import SeedTree
from fdirsim.sim.power import PowerSystem
from fdirsim.sim.thermal import ThermalNetwork
from fdirsim.sim.world import NS, World

ORBITS = 4
PERIOD = 5730.0


def attitude(mode, r, v, sun_hat_N):
    """DCM_BN for ideal pointing."""
    if mode == "safe":
        y = sun_hat_N
        h = np.cross(r, v)
        z = np.cross(y, h)
        z /= np.linalg.norm(z)
        x = np.cross(y, z)
    else:
        z = -r / np.linalg.norm(r)
        x = v - (v @ z) * z
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
    return np.vstack([x, y, z])


def run_mode(mode, orbits=ORBITS, dt=1.0, soc0=0.7, t0_c=15.0):
    craft = load_yaml("configs/spacecraft/6u_baseline.yaml")
    ground = load_yaml("configs/ground/leo_network.yaml")
    sc = Scenario.model_validate({"name": "gate_b", "seed": 0, "epoch_utc": "2026-11-29T00:00:00Z",
                                  "duration_s": orbits * PERIOD, "orbit": {"kind": "sso", "altitude_km": 550},
                                  "rates": {"dyn_hz": 5.0}})
    w = World(sc, craft, ground, SeedTree(0))
    w.init()
    pw = PowerSystem(craft, soc0, t0_c)
    th = ThermalNetwork(craft, t0_c)
    b = pw.batt
    e0, c10 = b.e_chem(), b.e_c1()
    heater = False
    n = int(orbits * PERIOD / dt)
    log = {k: [] for k in ("t", "soc", "v", "i", "p_solar", "p_load", "t_batt", "t_struct", "t_wing", "shadow")}
    for k in range(1, n + 1):
        w.step_to(int(k * dt * NS))
        r, v, _, _ = w.state()
        s = w.sun_pos_N() - r
        s_hat = s / np.linalg.norm(s)
        C = attitude(mode, r, v, s_hat)
        sun_b = C @ s_hat
        nadir_b = C @ (-r / np.linalg.norm(r))
        shadow = w.shadow_factor()
        temps = th.temps_c()
        if temps["battery"] < 5.0:
            heater = True
        elif temps["battery"] > 10.0:
            heater = False
        sw = {"payload": mode != "safe" and shadow > 0.5, "tx": mode == "downlink",
              "heater_battery": heater, "star_tracker": True}
        po = pw.step(dt, sun_b, shadow, temps, sw, rw_mech_w=0.0, rw_torque_abs=0.0005)
        # electrical power leaves the cell-covered nodes; that energy is not heat there
        elec = {}
        for pnl, p in zip(pw.panels, pw.panel_power(sun_b, shadow, temps)):
            elec[pnl["node"]] = elec.get(pnl["node"], 0.0) + p
        th.step(dt, sun_b, shadow, nadir_b, np.linalg.norm(r) / 6378137.0, float(-nadir_b @ sun_b), elec, po.load_heat)
        if k % 10 == 0:
            for key, val in (("t", k * dt), ("soc", po.soc), ("v", po.v_batt), ("i", po.i_batt), ("p_solar", po.p_solar_used),
                             ("p_load", po.p_loads), ("t_batt", temps["battery"]), ("t_struct", temps["structure"]),
                             ("t_wing", temps["wing1"]), ("shadow", shadow)):
                log[key].append(float(val))
    resid, stored = pw.closure(e0, c10)
    L = pw.ledger
    through = L.solar_available + L.loads
    return {"mode": mode, "orbits": orbits, "dt_s": dt, "ledger_J": L.as_dict(), "delta_stored_J": stored,
            "residual_J": resid, "residual_frac_of_throughput": abs(resid) / through,
            "soc_start": soc0, "soc_end": b.soc, "soc_min": min(log["soc"]), "soc_max": max(log["soc"]),
            "v_min": min(log["v"]), "v_max": max(log["v"]),
            "t_batt_range_c": [min(log["t_batt"]), max(log["t_batt"])],
            "t_struct_range_c": [min(log["t_struct"]), max(log["t_struct"])],
            "t_wing_range_c": [min(log["t_wing"]), max(log["t_wing"])],
            "orbit_avg_solar_w": L.solar_available / (orbits * PERIOD),
            "orbit_avg_load_w": L.loads / (orbits * PERIOD), "uvlo": pw.uvlo}, log


def run(out_dir: Path = REPO_ROOT / "docs" / "gate" / "b_power"):
    out_dir.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    results = []
    fig, ax = plt.subplots(3, 3, figsize=(13, 8), sharex=True)
    for j, mode in enumerate(("safe", "nominal", "downlink")):
        res, log = run_mode(mode)
        results.append(res)
        th = np.array(log["t"]) / 3600
        ax[0, j].plot(th, log["soc"]); ax[0, j].set_title(f"{mode}: SOC"); ax[0, j].grid(alpha=.3)
        ax[1, j].plot(th, log["p_solar"], label="solar used"); ax[1, j].plot(th, log["p_load"], label="loads")
        ax[1, j].set_ylabel("W"); ax[1, j].legend(fontsize=7); ax[1, j].grid(alpha=.3)
        ax[2, j].plot(th, log["t_batt"], label="battery"); ax[2, j].plot(th, log["t_struct"], label="structure")
        ax[2, j].plot(th, log["t_wing"], label="wing"); ax[2, j].set_ylabel("degC"); ax[2, j].set_xlabel("h")
        ax[2, j].legend(fontsize=7); ax[2, j].grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out_dir / "power_modes.png", dpi=110)
    # step-size sensitivity of the residual (nominal mode, 1 orbit)
    conv = [run_mode("nominal", orbits=1, dt=d)[0]["residual_frac_of_throughput"] for d in (1.0, 0.25)]
    out = {"modes": results, "residual_vs_dt_nominal_1orbit": {"dt1.0": conv[0], "dt0.25": conv[1]},
           "tolerance_residual_frac": 0.005}
    out["pass"] = all(r["residual_frac_of_throughput"] < 0.005 for r in results)
    (out_dir / "result.json").write_text(json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    o = run()
    for r in o["modes"]:
        print(r["mode"], "resid %.3g J (%.2e of throughput)" % (r["residual_J"], r["residual_frac_of_throughput"]),
              "SOC %.3f->%.3f [%.3f,%.3f]" % (r["soc_start"], r["soc_end"], r["soc_min"], r["soc_max"]),
              "avg solar %.1f W load %.1f W" % (r["orbit_avg_solar_w"], r["orbit_avg_load_w"]),
              "Tbatt", [round(x, 1) for x in r["t_batt_range_c"]], "Tstruct", [round(x, 1) for x in r["t_struct_range_c"]],
              "Twing", [round(x, 1) for x in r["t_wing_range_c"]], "V", round(r["v_min"], 2), round(r["v_max"], 2))
    print("dt sensitivity", o["residual_vs_dt_nominal_1orbit"], "PASS" if o["pass"] else "FAIL")
