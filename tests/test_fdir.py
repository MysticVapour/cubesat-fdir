"""Phase 2 FDIR in closed loop: accommodation works, and its authority limits hold (needs the flight binary)."""
import shutil
import subprocess

import numpy as np
import pandas as pd
import pytest

from fdirsim.comms.link import GroundSegment
from fdirsim.faults.injector import FaultInjector
from fdirsim.run import Simulation
from fdirsim.scenario.schema import REPO_ROOT, Scenario, load_yaml
from fdirsim.seeds import SeedTree

pytestmark = [pytest.mark.fsw, pytest.mark.slow]
T0 = 2400.0          # fault onset; the first pass (about 1340-1800 s) commissions the vehicle


def fly(tmp_path, faults, hours, fdir=True, cmds=(), model_error=0.0):
    sc = Scenario.model_validate(dict(load_yaml("scenarios/nominal_1day.yaml"), name="t", seed=11, fdir=fdir, model_error=model_error,
                                      duration_s=hours * 3600, ground_commands=list(cmds),
                                      faults=[dict(f, id=f"f{i}") for i, f in enumerate(faults)]))
    sim = Simulation(sc, tmp_path, comms=GroundSegment(sc, SeedTree(sc.seed)), faults=FaultInjector(sc))
    _, df = sim.run()
    ev = pd.read_parquet(tmp_path / "fsw_events.parquet")
    ev["short"] = ev.name.str.split(".").str[-1]
    df["mode"] = df["egse.modeMgr.Mode"].ffill()
    return df, ev


def declared(ev):
    return [t.split(":")[1].split()[0] for t in ev[ev.short == "FaultDeclared"].text]


def test_frozen_tracker_is_rejected_and_pointing_holds(tmp_path):
    df, ev = fly(tmp_path, [{"type": "st_frozen", "onset_s": T0, "duration_s": 1500}], 1.2)
    assert declared(ev) == ["STAR_TRACKER"]
    a = df[df.t > T0]
    assert a["mode"].isin(["NOMINAL", "DOWNLINK"]).all()
    assert a.nadir_err_deg.max() < 2.0 and a.rate_deg_s.max() < 0.2


def test_gyro_dropout_flies_on_substitute_rate(tmp_path):
    df, ev = fly(tmp_path, [{"type": "gyro_dropout", "onset_s": T0, "duration_s": 1200}], 1.2)
    assert declared(ev) == ["GYRO"]
    a = df[df.t > T0]
    assert a["mode"].isin(["NOMINAL", "DOWNLINK"]).all() and a.nadir_err_deg.max() < 3.0


def test_disabled_fdir_is_the_baseline(tmp_path):
    df, ev = fly(tmp_path, [{"type": "rw_failed", "target": "rw2", "onset_s": T0}], 0.8, fdir=False)
    assert not ev.name.str.contains("fdir").any()
    assert (ev.short == "SafeSequenceStarted").sum() == 1 and df["mode"].iloc[-1] == "SAFE"


def test_kill_switch_restores_baseline_behaviour(tmp_path):
    df, ev = fly(tmp_path, [{"type": "rw_failed", "target": "rw2", "onset_s": T0}], 1.2,
                 cmds=[{"t": 1500, "cmd": "Flight.fdir.FDIR_ENABLE", "args": [False]}])
    assert "Resume" not in set(ev.short) and declared(ev) == []
    assert (ev.short == "SafeSequenceStarted").sum() == 1 and df["mode"].iloc[-1] == "SAFE"


def test_ground_safe_command_is_never_overridden(tmp_path):
    df, ev = fly(tmp_path, [], 1.5, cmds=[{"t": 1500, "cmd": "Flight.modeMgr.SET_MODE", "args": ["SAFE"]}])
    assert "Resume" not in set(ev.short)
    assert (df[df.t > 1700]["mode"] == "SAFE").all()


def test_reboot_resumes_operations(tmp_path):
    df, ev = fly(tmp_path, [{"type": "obc_reset", "onset_s": T0}], 1.0)
    assert (ev.short == "Resume").sum() == 1
    assert df["mode"].iloc[-1] in ("NOMINAL", "DOWNLINK")


def test_memory_upset_is_scrubbed(tmp_path):
    _, ev = fly(tmp_path, [{"type": "seu", "onset_s": T0, "params": {"region": 0, "byte": 3, "bit": 5}}], 0.7)
    assert declared(ev) == ["MEMORY"]


def test_seized_wheel_is_found_and_dropped(tmp_path):
    df, ev = fly(tmp_path, [{"type": "rw_stuck", "target": "rw3", "onset_s": T0}], 1.0)
    assert declared(ev) == ["REACTION_WHEEL"] and "WheelExcluded" in set(ev.short)
    a = df[df.t > T0]
    assert a["mode"].isin(["NOMINAL", "DOWNLINK"]).all() and a.nadir_err_deg.max() < 3.0


def test_no_declarations_on_an_imperfect_but_healthy_vehicle(tmp_path):
    df, ev = fly(tmp_path, [], 1.5, model_error=1.0)
    assert declared(ev) == []
    assert df[[f"rw{i}_rpm" for i in range(4)]].abs().max().max() < 2000      # hidden wheel mode stays bounded


@pytest.mark.skipif(shutil.which("g++") is None, reason="no C++ compiler")
def test_onboard_field_model_matches_truth_model(tmp_path):
    """Degree-8 flight model vs the degree-12 truth field: close, but not identical by construction."""
    df_sc = Scenario.model_validate(dict(load_yaml("scenarios/nominal_1day.yaml"), name="b", seed=1, duration_s=6000, fsw="none"))
    sim = Simulation(df_sc, tmp_path / "w")
    pts = []

    def grab(s, k):
        if k % 1000 == 0:
            tr = s.truth(k, k * 0.1)
            pts.append((*(tr.dcm_PN @ tr.r_N), s.epoch_unix + k * 0.1, *(tr.dcm_PN @ tr.b_N)))
    sim.run(on_tick=grab)
    src = tmp_path / "m.cpp"
    src.write_text('#include "Components/Common/Geo.hpp"\n#include <cstdio>\nint main(){double x,y,z,t;'
                   'while(scanf("%lf %lf %lf %lf",&x,&y,&z,&t)==4){auto b=Fsw::wmmEcef({x,y,z},t);'
                   'printf("%.12e %.12e %.12e\\n",b.x,b.y,b.z);}}')
    subprocess.run(["g++", "-std=c++14", "-I", str(REPO_ROOT / "fsw"), str(src), "-o", str(tmp_path / "m")], check=True)
    out = subprocess.run([str(tmp_path / "m")], input="\n".join(" ".join(map(repr, map(float, p[:4]))) for p in pts),
                         capture_output=True, text=True, check=True).stdout
    b = np.array([[float(v) for v in ln.split()] for ln in out.splitlines()])
    err = np.linalg.norm(b - np.array(pts)[:, 4:], axis=1) * 1e9
    print("field model error nT: mean", err.mean(), "max", err.max())
    assert len(err) == len(pts) and err.max() < 600.0
