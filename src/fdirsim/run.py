"""Closed-loop simulation: Basilisk truth + power/thermal + devices + F Prime FSW + comms.

Tick order (10 Hz): truth at t_k -> devices sample -> FSW tick (lockstep) ->
actuator commands held over [t_k, t_k+1] -> Basilisk steps to t_k+1.
The OBC is a physical device here: it is unpowered under EPS UVLO, reset by
the hardware watchdog, and boots for `boot_time_s` before FSW starts.

Usage: python -m fdirsim.run scenarios/<name>.yaml [--out runs/<dir>]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import struct
import subprocess
import time
from pathlib import Path

import numpy as np
import pandas as pd

from fdirsim.bridge import protocol as P
from fdirsim.bridge.fsw_process import FSW_BIN, FSW_DICT, FswProcess
from fdirsim.comms.fprime_dict import Dictionary, EventRec, TlmSample
from fdirsim.comms.null import NullRadio
from fdirsim.devices import models as M
from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_scenario, resolve_configs
from fdirsim.seeds import SeedTree
from fdirsim.sim import model_error
from fdirsim.sim.power import PowerSystem
from fdirsim.sim.thermal import ThermalNetwork
from fdirsim.sim.world import NS, World

SEQ_DIR = REPO_ROOT / "fsw" / "build-artifacts" / "seq"


class Simulation:
    def __init__(self, scenario: Scenario, out_dir: Path, *, comms=None, faults=None,
                 egse_channels: list[str] | None = None, use_fsw: bool | None = None):
        self.sc = scenario
        self.out = Path(out_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.craft, self.ground = resolve_configs(scenario)
        self.seeds = SeedTree(scenario.seed)
        self.craft = model_error.apply(self.craft, self.seeds, scenario.model_error)
        self.dt = 1.0 / scenario.rates.fsw_hz
        self.world = World(scenario, self.craft, self.ground, self.seeds)
        ini = scenario.initial
        self.power = PowerSystem(self.craft, ini.soc, ini.temperature_c)
        self.thermal = ThermalNetwork(self.craft, ini.temperature_c)
        hz = scenario.rates.fsw_hz
        a = self.craft["adcs"]
        th = self.craft["thermal"]
        self.dev = {
            "gyro": M.Gyro(a["gyro"], self.seeds.rng("dev.gyro"), hz),
            "st": M.StarTracker(a["star_tracker"], self.seeds.rng("dev.st"), hz),
            "css": M.SunSensors(a["css"], self.seeds.rng("dev.css"), hz, albedo=th["albedo"]),
            "mag": M.Magnetometer(a["magnetometer"], self.seeds.rng("dev.mag"), hz),
            "rw": M.RwTach(a["rw"], self.seeds.rng("dev.rw"), hz),
            "eps": M.EpsSensors(self.craft["eps"], self.seeds.rng("dev.eps"), hz),
            "thermal": M.ThermalSensors(self.craft["thermal_sensors"], self.seeds.rng("dev.thermal"), hz),
            "gps": M.Gps(self.craft["gps"], self.seeds.rng("dev.gps"), hz),
            "payload": M.Payload(self.craft["comms"], self.seeds.rng("dev.payload"), hz),
        }
        self.act = M.Actuators(self.craft)
        self.comms = comms or NullRadio()
        if hasattr(self.comms, "bind"):
            self.comms.bind(self.world)
        self.faults = faults
        self.use_fsw = (scenario.fsw == "fprime") if use_fsw is None else use_fsw
        self.dict = Dictionary(FSW_DICT) if FSW_DICT.exists() else None
        obc = self.craft["obc"]
        self.clock_offset = obc["clock_offset_s"]
        self.clock_drift = obc["clock_drift_ppm"] * 1e-6
        self.boot_time = obc["boot_time_s"]
        self.wdog_timeout = obc["watchdog_timeout_s"]
        self.epoch_unix = self.world.epoch.timestamp()
        self.obc_dir = self.out / "obc"
        self.fsw = FswProcess(self.obc_dir, fdir=scenario.fdir) if self.use_fsw else None
        self.egse_channels = set(egse_channels or [])
        # state
        self.obc_on = False
        self.boot_until = 0.0 if self.use_fsw else math.inf
        self.last_strokes, self.last_stroke_t = -1, 0.0
        self.resets = []
        self.temps = self.thermal.temps_c()
        self.pw_out = None
        self.cpu_ns = {}
        self.cpu_tick_max_ns = 0
        self.egse_latest: dict[str, object] = {}
        self.events: list[dict] = []
        self.rows: list[dict] = []
        self.wall = {"world": 0.0, "fsw": 0.0, "other": 0.0}
        self.record_items = False
        self.item_log: list = []
        self.output_log: list = []

    # ------------------------------------------------------------------ OBC lifecycle
    def obc_time_ns(self, t):
        return int(round((self.epoch_unix + t + self.clock_offset + self.clock_drift * t) * 1e9))

    def _boot(self, t):
        seq = self.obc_dir / "seq"
        seq.mkdir(parents=True, exist_ok=True)
        for f in SEQ_DIR.glob("*.bin"):
            shutil.copy(f, seq / f.name)
        self.fsw.start()
        self.obc_on = True
        self.last_strokes, self.last_stroke_t = -1, t

    def obc_reset(self, t, reason):
        """OBC loses power/state; reboots after boot_time (if powered)."""
        if self.fsw is not None and self.obc_on:
            self.fsw.kill()
        self.obc_on = False
        self.act.safe_off()
        self.boot_until = t + self.boot_time
        self.resets.append({"t": t, "reason": reason})

    # ------------------------------------------------------------------ truth snapshot
    def truth(self, k, t):
        w = self.world
        r, v, sig, om = w.state()
        C = w.dcm_BN()
        po = self.pw_out
        return M.Truth(t=t, tick=k, r_N=r, v_N=v, sigma_BN=sig, omega_BN_B=om, dcm_BN=C, sun_N=w.sun_pos_N(),
                       moon_N=w.moon_pos_N(), shadow=w.shadow_factor(), b_N=w.b_field_N(),
                       wheel_speeds=w.wheel_speeds(), dcm_PN=np.array(w.earth_msg.read().J20002Pfix),
                       temps_c=dict(self.temps), v_batt=po.v_batt if po else self.power.batt.v_term,
                       i_batt=po.i_batt if po else 0.0, panel_i=po.panel_i if po else [0, 0, 0],
                       mtq_cmd=self.act.mtq.copy(), switches=dict(self.act.switches), uvlo=self.power.uvlo)

    # ------------------------------------------------------------------ main loop
    def run(self, duration_s: float | None = None, on_tick=None):
        dur = self.sc.duration_s if duration_s is None else duration_s
        n = int(round(dur / self.dt))
        dt_ns = int(round(self.dt * NS))
        self.world.init()
        if self.faults is not None:
            self.faults.attach(self)
        try:
            for k in range(n):
                self._tick(k, k * self.dt, dt_ns)
                if on_tick is not None:
                    on_tick(self, k)
        finally:
            if self.fsw is not None:
                self.fsw.close()
        return self.finish()

    def _tick(self, k, t, dt_ns):
        w0 = time.perf_counter()
        tr = self.truth(k, t)
        if self.faults is not None:
            self.faults.update(self, t, tr)
        # ---- electrical power (10 Hz) and thermal (1 Hz)
        u = self.act.rw_torque
        rw_mech = float(np.sum(u * tr.wheel_speeds))
        self.pw_out = self.power.step(self.dt, tr.sun_hat_B, tr.shadow, self.temps, self.act.switches,
                                      rw_mech_w=rw_mech, rw_torque_abs=float(np.sum(np.abs(u))), mtq_dipole=self.act.mtq)
        if k % int(round(1 / self.dt)) == 0:
            elec = {}
            for pnl, p in zip(self.power.panels, self.power.panel_power(tr.sun_hat_B, tr.shadow, self.temps)):
                elec[pnl["node"]] = elec.get(pnl["node"], 0.0) + p
            r = np.linalg.norm(tr.r_N)
            self.temps = self.thermal.step(1.0, tr.sun_hat_B, tr.shadow, tr.nadir_B, r / 6378137.0,
                                           float(-tr.nadir_B @ tr.sun_hat_B), elec, self.pw_out.load_heat)
        # ---- OBC power state / watchdog / boot
        if self.use_fsw:
            if self.power.uvlo and (self.obc_on or self.boot_until <= t):
                if self.obc_on:
                    self.obc_reset(t, "uvlo")
                self.boot_until = math.inf
            elif not self.power.uvlo and not self.obc_on and self.boot_until == math.inf:
                self.boot_until = t + self.boot_time
            if not self.obc_on and t >= self.boot_until:
                self._boot(t)
        # ---- devices -> items
        items = []
        if not self.power.uvlo:
            self.dev["st"].powered = self.act.switches.get("star_tracker", True)
            for d in self.dev.values():
                if d.due(k):
                    f = d.sample(tr)
                    if f is not None:
                        items.append((d.dev_id, f))
        w1 = time.perf_counter()
        # ---- comms (radio modem is powered by the EPS too)
        rx, status = self.comms.step(t, tr, self._last_tx if hasattr(self, "_last_tx") else [], self.act.switches)
        self._last_tx = []
        if not self.power.uvlo:
            items.append((P.Dev.RADIO_STATUS, status))
            for chunk in rx:
                items.append((P.Dev.RADIO_RX, chunk))
        for seu in getattr(self, "pending_seu", []):
            items.append((P.Dev.SEU, seu))          # radiation acts on powered or unpowered RAM alike
        self.pending_seu = []
        if self.record_items:
            self.item_log.append((k, self.obc_time_ns(t), [(d, bytes(f)) for d, f in items]))
        # ---- flight software
        if self.use_fsw and self.obc_on:
            try:
                done = self.fsw.tick(k, self.obc_time_ns(t), items)
                if self.record_items:
                    self.output_log.append((k, dict(done.actuators), list(done.radio_frames)))
            except (ConnectionError, OSError):
                self.obc_reset(t, "fsw_crash")
                done = None
            if done is not None:
                self.act.apply(done.actuators)
                self._last_tx = done.radio_frames
                if done.sched:
                    tot = 0
                    for name, ns in zip(self.fsw.task_names, done.sched["task_cpu_ns"]):
                        self.cpu_ns[name] = self.cpu_ns.get(name, 0) + ns
                        tot += ns
                    self.cpu_tick_max_ns = max(self.cpu_tick_max_ns, tot)
                if done.wdog_strokes != self.last_strokes:
                    self.last_strokes, self.last_stroke_t = done.wdog_strokes, t
                elif t - self.last_stroke_t > self.wdog_timeout:
                    self.obc_reset(t, "watchdog")
                self._egse(t, done)
        w2 = time.perf_counter()
        # ---- actuators -> Basilisk inputs for [t, t+dt]
        self.act.enforce_faults()
        self.world.set_rw_torque(self.act.rw_torque)
        self.world.set_mtb_dipole(self.act.mtq)
        self.world.set_residual_dipole_torque(np.array(self.craft["adcs"]["residual_dipole_am2"]),
                                              extra_B=np.array(self.craft["adcs"].get("disturbance_torque_nm", [0, 0, 0]), float))
        self._sig_prev = tr.sigma_BN.copy()
        self._log(k, t, tr)
        w3 = time.perf_counter()
        self.world.step_to((k + 1) * dt_ns)
        w4 = time.perf_counter()
        self.wall["world"] += w4 - w3
        self.wall["fsw"] += w2 - w1
        self.wall["other"] += (w1 - w0) + (w3 - w2)

    def _egse(self, t, done):
        """Decode the EGSE tap (analysis only; the ground model never sees this)."""
        if self.dict is None:
            return
        for pkt in done.egse:
            for rec in self.dict.decode_packet(pkt):
                if isinstance(rec, TlmSample):
                    short = rec.name.split(".", 1)[-1]
                    if self.egse_channels and short not in self.egse_channels:
                        continue
                    if isinstance(rec.value, list):
                        for i, x in enumerate(rec.value):
                            self.egse_latest[f"{short}[{i}]"] = x
                    else:
                        self.egse_latest[short] = rec.value
                elif isinstance(rec, EventRec):
                    self.events.append({"t": t, "fsw_t": rec.t, "name": rec.name, "severity": rec.severity,
                                        "text": rec.text})

    # ------------------------------------------------------------------ logging
    def _log(self, k, t, tr):
        if k % int(round(1 / (self.sc.rates.truth_log_hz * self.dt))) != 0:
            return
        C = tr.dcm_BN
        sun_b = tr.sun_hat_B
        nadir_b = tr.nadir_B
        row = {"t": t, "rate_deg_s": float(np.degrees(np.linalg.norm(tr.omega_BN_B))),
               "wx": tr.omega_BN_B[0], "wy": tr.omega_BN_B[1], "wz": tr.omega_BN_B[2],
               "sun_err_deg": math.degrees(math.acos(min(max(float(sun_b[1]), -1.0), 1.0))),
               "nadir_err_deg": math.degrees(math.acos(min(max(float(nadir_b[2]), -1.0), 1.0))),
               "shadow": tr.shadow, "soc": self.power.batt.soc, "v_batt": self.power.batt.v_term,
               "i_batt": self.power.batt.i, "uvlo": self.power.uvlo, "obc_on": self.obc_on,
               "p_solar": self.pw_out.p_solar_used, "p_load": self.pw_out.p_loads,
               "h_wheel_mNms": float(np.linalg.norm((self.world.rw_axes.T * 2.387e-5) @ tr.wheel_speeds) * 1e3),
               "st_status": self.dev["st"].geometry_status(tr) if self.dev["st"].powered else -1}
        for i, s in enumerate(tr.wheel_speeds):
            row[f"rw{i}_rpm"] = float(s * 60 / (2 * math.pi))
        for i, q in enumerate(tr.sigma_BN):
            row[f"sigma{i}"] = float(q)
        sp = getattr(self, "_sig_prev", tr.sigma_BN)   # truth at the previous tick = Adcs telemetry sample time
        for i, q in enumerate(sp):
            row[f"sigma_tm{i}"] = float(q)
        row["gyro_bias_true_degh"] = float(np.linalg.norm(self.dev["gyro"].bias) * 180 / math.pi * 3600)
        for i, b in enumerate(self.dev["gyro"].bias):
            row[f"gyro_bias{i}_degh"] = float(b * 180 / math.pi * 3600)
        for n, v in self.temps.items():
            row[f"T_{n}"] = v
        row.update({f"sw_{k_}": v for k_, v in self.act.switches.items()})
        row["mtq_norm"] = float(np.linalg.norm(self.act.mtq))
        row.update({f"egse.{k_}": v for k_, v in self.egse_latest.items()})
        self.rows.append(row)

    def finish(self):
        df = pd.DataFrame(self.rows)
        df.to_parquet(self.out / "truth.parquet")
        if self.events:
            pd.DataFrame(self.events).to_parquet(self.out / "fsw_events.parquet")
        self.comms.finish(self.out)
        if self.faults is not None:
            fl = self.faults.frame_log()
            if len(fl):
                fl.to_parquet(self.out / "faults.parquet")
        h = hashlib.sha256(pd.util.hash_pandas_object(df.drop(columns=[c for c in df.columns if c.startswith("wall")], errors="ignore"),
                                                      index=True).values.tobytes()).hexdigest()
        summary = {"scenario": self.sc.name, "seed": self.sc.seed, "duration_s": self.sc.duration_s,
                   "truth_sha256": h, "resets": self.resets, "fsw_boots": self.fsw.boots if self.fsw else 0,
                   "cpu_ms_by_task": {k: v / 1e6 for k, v in self.cpu_ns.items()},
                   "cpu_tick_max_us": self.cpu_tick_max_ns / 1e3, "wall_s": self.wall,
                   "fsw_memory": getattr(self.fsw, "last_memory", {}) if self.fsw else {},
                   "git": _git_sha(), "energy_ledger_J": self.power.ledger.as_dict()}
        (self.out / "summary.json").write_text(json.dumps(summary, indent=1, default=float))
        return summary, df


def _git_sha():
    try:
        return subprocess.check_output(["git", "-C", str(REPO_ROOT), "rev-parse", "--short", "HEAD"], text=True).strip()
    except Exception:
        return "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("--out", default=None)
    ap.add_argument("--duration", type=float, default=None)
    a = ap.parse_args()
    sc = load_scenario(a.scenario)
    out = Path(a.out or REPO_ROOT / "runs" / f"{sc.name}_s{sc.seed}")
    if out.exists():
        shutil.rmtree(out / "obc", ignore_errors=True)
    from fdirsim.faults.injector import FaultInjector
    from fdirsim.comms.link import GroundSegment
    sim = Simulation(sc, out, comms=GroundSegment(sc, sim_seeds=SeedTree(sc.seed)), faults=FaultInjector(sc))
    summary, _ = sim.run(a.duration)
    print(json.dumps({k: summary[k] for k in ("scenario", "truth_sha256", "resets", "cpu_tick_max_us", "wall_s")}, indent=1))


if __name__ == "__main__":
    main()
