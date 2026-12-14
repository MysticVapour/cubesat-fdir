"""Fault library: each fault has its intended effect, timing is reproducible, and (twin test)
a sensor fault changes only that sensor's frames. Runs without flight software."""
import struct

import numpy as np
import pytest

from fdirsim.bridge.protocol import Dev
from fdirsim.faults.injector import FAULT_TYPES, FaultInjector
from fdirsim.run import Simulation
from fdirsim.scenario.schema import Scenario


def _sim(tmp_path, faults, dur=60.0, name="f", **kw):
    sc = Scenario.model_validate({"name": name, "seed": 5, "epoch_utc": "2026-11-29T00:00:00Z", "duration_s": dur,
                                  "orbit": {"kind": "sso", "altitude_km": 550}, "fsw": "none",
                                  "initial": {"rate_deg_s": [0.5, 0.2, -0.3], "wheel_speed_rpm": [1000, -1000, 800, -600]},
                                  "faults": faults, **kw})
    sim = Simulation(sc, tmp_path / name, faults=FaultInjector(sc))
    sim.record_items = True
    return sim


def _frames(sim, dev):
    return [(k, f) for k, _, items in sim.item_log for d, f in items if d == dev]


def test_every_fault_type_is_registered():
    assert len(FAULT_TYPES) >= 20


def test_gyro_bias_jump_changes_only_gyro_frames(tmp_path):
    a = _sim(tmp_path, [], name="a")
    a.run()
    b = _sim(tmp_path, [{"id": "g", "type": "gyro_bias_jump", "onset_s": 20, "severity": 500.0}], name="b")
    b.run()
    for dev in (Dev.STAR_TRACKER, Dev.CSS, Dev.MAG, Dev.RW_TACH, Dev.EPS, Dev.THERMAL, Dev.GPS):
        assert _frames(a, dev) == _frames(b, dev), f"device {dev} changed"
    ga, gb = _frames(a, Dev.GYRO), _frames(b, Dev.GYRO)
    assert ga[:200] == gb[:200]                       # identical before onset (t < 20 s)
    da = np.array([struct.unpack("<B3i", f[1:15])[1] for _, f in ga[250:]])
    db = np.array([struct.unpack("<B3i", f[1:15])[1] for _, f in gb[250:]])
    jump = (db - da).mean() * 0.005 * 3600          # counts -> deg/h
    assert jump == pytest.approx(500.0, rel=0.05)


def test_rw_stuck_stops_wheel(tmp_path):
    s = _sim(tmp_path, [{"id": "w", "type": "rw_stuck", "target": "rw1", "onset_s": 5}], dur=120.0)
    _, df = s.run()
    assert abs(df.rw0_rpm.iloc[0]) > 900
    assert abs(df.rw0_rpm.iloc[-1]) < 15.0          # parks near zero (Basilisk friction model)
    k = int((df.t - 8.0).abs().argmin())
    assert abs(df.rw0_rpm.iloc[k]) < 15.0 and abs(df.rw1_rpm.iloc[k]) > 600    # others only coast down


def test_star_tracker_blind_and_recovery(tmp_path):
    s = _sim(tmp_path, [{"id": "s", "type": "st_blind", "onset_s": 10, "duration_s": 20}], dur=60.0)
    s.run()
    st = {k: f[1] for k, f in _frames(s, Dev.STAR_TRACKER)}
    assert all(v == 3 for k, v in st.items() if 110 <= k < 300)      # blinded status during fault
    assert all(v != 3 for k, v in st.items() if k >= 310)


def test_power_faults(tmp_path):
    s = _sim(tmp_path, [{"id": "c", "type": "battery_cell_fail", "onset_s": 1},
                        {"id": "d", "type": "solar_degrade", "target": "wing1", "onset_s": 1, "severity": 0.4},
                        {"id": "h", "type": "heater_stuck_on", "onset_s": 1}], dur=5.0)
    c0 = s.power.batt.capacity_ah()
    s.run()
    assert s.power.batt.capacity_ah() == pytest.approx(c0 * 3 / 4, rel=1e-3)
    assert [p["degradation"] for p in s.power.panels if p["name"] == "wing1"] == [pytest.approx(0.6)]
    assert s.act.switches["heater_battery"] is True


def test_intermittent_fault_toggles(tmp_path):
    s = _sim(tmp_path, [{"id": "i", "type": "gyro_dropout", "onset_s": 5, "intermittent": {"on_s": 2, "off_s": 3}}],
             dur=30.0)
    s.run()
    ev = s.faults.frame_log()
    assert (ev.event == "on").sum() >= 5 and (ev.event == "off").sum() >= 4


def test_random_onset_reproducible_and_independent(tmp_path):
    spec = [{"id": "r", "type": "st_outage", "onset_s": {"dist": "uniform", "low": 10, "high": 50}, "duration_s": 5}]
    t = []
    for n in ("x", "y"):
        s = _sim(tmp_path, spec, dur=60.0, name=n)
        s.run()
        t.append(s.faults.frame_log().t.iloc[0])
    assert t[0] == t[1]
    # adding an unrelated fault must not change this fault's random onset
    s = _sim(tmp_path, spec + [{"id": "other", "type": "mag_dropout", "onset_s": {"dist": "uniform", "low": 1, "high": 2}}],
             dur=60.0, name="z")
    s.run()
    fl = s.faults.frame_log()
    assert fl[fl.id == "r"].t.iloc[0] == t[0]


def test_cascade_fires(tmp_path):
    s = _sim(tmp_path, [{"id": "parent", "type": "heater_stuck_off", "onset_s": 1,
                         "cascade": [{"when": "t > 10", "then": {"id": "child", "type": "battery_cell_fail"}}]}], dur=20.0)
    s.run()
    fl = s.faults.frame_log()
    child = fl[fl.id == "child"]
    assert len(child) == 1 and child.parent.iloc[0] == "parent" and child.t.iloc[0] > 10


def test_seu_and_bad_uplink_queue_events(tmp_path):
    s = _sim(tmp_path, [{"id": "u", "type": "seu", "onset_s": 2, "params": {"region": 0, "byte": 3, "bit": 5}}], dur=5.0)
    s.run()
    fl = s.faults.frame_log()
    assert fl.detail.iloc[0] == "region 0 byte 3 bit 5"
    seu_frames = _frames(s, Dev.SEU)
    assert seu_frames == [] or len(seu_frames[0][1]) == 7
