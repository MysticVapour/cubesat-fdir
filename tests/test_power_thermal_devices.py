import math
import re
import struct
from pathlib import Path

import numpy as np
import pytest

from fdirsim.bridge.protocol import DeviceFrame, encode_tick
from fdirsim.devices import models as M
from fdirsim.scenario.schema import load_yaml
from fdirsim.sim.power import Battery, EnergyLedger, PowerSystem
from fdirsim.sim.thermal import SIGMA, ThermalNetwork

CRAFT = load_yaml("configs/spacecraft/6u_baseline.yaml")
SRC = Path(__file__).resolve().parents[1] / "src" / "fdirsim"


# ----------------------------------------------------------------------------- power
def _discharge_energy(temp_c, p_w=15.0, dt=5.0):
    b = Battery(CRAFT["battery"], 1.0, temp_c)
    L = EnergyLedger()
    e = 0.0
    for _ in range(200000):
        i, ok = b.current_for_power(-p_w)
        if not ok or b.ocv_pack() + i * b.r0_pack() + b.v_rc < b.s * b.v_min:
            break
        b.step(i, dt, L)
        e += p_w * dt
    return e / 3600.0


def test_cold_battery_delivers_less_energy():
    warm, cold = _discharge_energy(25.0), _discharge_energy(-15.0)
    assert 60 < warm < 100          # Wh, 2S4P of 3.2 Ah cells ~ 92 Wh nameplate
    assert cold < 0.97 * warm


def test_rest_voltage_equals_ocv_table():
    b = Battery(CRAFT["battery"], 0.5, 25.0)
    assert b.ocv_cell() == pytest.approx(3.72, abs=1e-9)


def test_capacity_fade_with_cycling():
    b = Battery(CRAFT["battery"], 0.5, 25.0)
    c0 = b.capacity_ah()
    b.ah_throughput = 2 * 1000 * b.c_cell_ah_bol * b.p      # 1000 equivalent full cycles
    assert b.capacity_ah() == pytest.approx(c0 * (1 - 1000 * CRAFT["battery"]["fade_per_equiv_cycle"]), rel=1e-6)


def test_power_closure_short():
    pw = PowerSystem(CRAFT, 0.5, 20.0)
    b = pw.batt
    e0, c0 = b.e_chem(), b.e_c1()
    rng = np.random.default_rng(0)
    temps = {"battery": 20.0, "structure": 20.0, "wing1": 20.0, "wing2": 20.0}
    for k in range(3000):
        shadow = 1.0 if (k // 600) % 2 == 0 else 0.0
        sun = np.array([0, 1.0, 0]) if shadow else np.array([1.0, 0, 0])
        sw = {"payload": rng.random() < .5, "tx": rng.random() < .3, "heater_battery": False, "star_tracker": True}
        pw.step(1.0, sun, shadow, temps, sw, rw_mech_w=0.2, rw_torque_abs=0.001)
    resid, stored = pw.closure(e0, c0)
    # first-order discretisation term (terminal power uses start-of-step V_rc); random 1 s load switching
    assert abs(resid) < 5e-5 * (pw.ledger.solar_available + pw.ledger.loads)


# ----------------------------------------------------------------------------- thermal
def test_single_node_radiative_equilibrium():
    craft = {"structure": {"facets": [{"name": "a", "area": 0.1, "normal": [1, 0, 0]}]},
             "solar": {"panels": []},
             "thermal": {"nodes": {"n": {"mass": 1.0, "cp": 500.0, "facets": ["a"]}}, "conductance_w_per_k": {},
                         "surface": {"body": {"alpha": 0.5, "eps": 0.8}, "cells": {"alpha": 0.9, "eps": 0.85},
                                     "wing_back": {"alpha": 0.4, "eps": 0.85}},
                         "dissipation_node": {"q": "n"}, "albedo": 0.3, "earth_ir_w_m2": 237.0,
                         "solar_constant_w_m2": 1361.0}}
    th = ThermalNetwork(craft, 0.0)
    for _ in range(40000):
        th.step(1.0, np.array([-1.0, 0, 0]), 0.0, np.array([-1.0, 0, 0]), 1.1, 0.0, {}, {"q": 10.0})
    t_expect = (10.0 / (0.8 * SIGMA * 0.1)) ** 0.25 - 273.15
    assert th.temps_c()["n"] == pytest.approx(t_expect, abs=0.05)


# ----------------------------------------------------------------------------- devices
def _truth(**kw):
    base = dict(t=0.0, tick=0, r_N=np.array([6928e3, 0, 0]), v_N=np.array([0, 7.6e3, 0]), sigma_BN=np.zeros(3),
                omega_BN_B=np.zeros(3), dcm_BN=np.eye(3), sun_N=np.array([0, 1.496e11, 0]),
                moon_N=np.array([0, 0, -3.84e8]), shadow=1.0, b_N=np.array([2e-5, 0, 3e-5]),
                wheel_speeds=np.zeros(4), dcm_PN=np.eye(3))
    base.update(kw)
    return M.Truth(**base)


def test_gyro_noise_matches_arw():
    cfg = dict(CRAFT["adcs"]["gyro"], bias_walk_deg_hr_rt_hr=0.0, bias_init_deg_hr=[0, 0, 0])
    g = M.Gyro(cfg, np.random.default_rng(1), 10.0)
    tr = _truth()
    x = np.array([struct.unpack("<B3i", g.sample(tr)[1:])[1:] for _ in range(20000)]) * g.lsb
    sig_expected = cfg["arw_deg_rt_hr"] / 60 * math.pi / 180 / math.sqrt(0.1)
    assert x.std(axis=0) == pytest.approx([sig_expected] * 3, rel=0.05)


def test_gyro_bias_random_walk_grows_like_sqrt_t():
    cfg = dict(CRAFT["adcs"]["gyro"], bias_init_deg_hr=[0, 0, 0], bias_bound_deg_hr=1e6)
    ends = []
    for s in range(200):
        g = M.Gyro(cfg, np.random.default_rng(s), 10.0)
        for _ in range(3600):
            g.bias = np.clip(g.bias + g.sig_rrw * g.rng.normal(size=3), -g.bound, g.bound)
        ends.append(g.bias[0])
    # 1-sigma after 360 s: rrw * sqrt(t)
    expect = cfg["bias_walk_deg_hr_rt_hr"] / 3600 / 60 * math.pi / 180 * math.sqrt(360.0)
    assert np.std(ends) == pytest.approx(expect, rel=0.15)


def test_star_tracker_sun_exclusion_and_reacq():
    st = M.StarTracker(CRAFT["adcs"]["star_tracker"], np.random.default_rng(0), 10.0)
    # boresight is -z body; point -z at the Sun: body z = -y_N
    dcm_sun = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    assert st.geometry_status(_truth(dcm_BN=dcm_sun)) == M.ST_SUN
    # boresight to zenith (+x_N): 180 deg from Earth centre, 90 deg from Sun (+y_N) and Moon (-z_N)
    dcm_ok = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)     # body -z -> +x_N
    tr = _truth(dcm_BN=dcm_ok)
    assert st.geometry_status(tr) == M.ST_VALID
    statuses = []
    for k in range(120):
        tr.t = k * 0.2
        statuses.append(st.sample(tr)[1])
    first_valid = statuses.index(M.ST_VALID) * 0.2
    assert first_valid == pytest.approx(CRAFT["adcs"]["star_tracker"]["reacq_s"], abs=0.21)
    assert st.geometry_status(_truth(dcm_BN=dcm_ok, omega_BN_B=np.radians([3, 0, 0]))) == M.ST_RATE


def test_magnetometer_quantisation():
    m = M.Magnetometer(dict(CRAFT["adcs"]["magnetometer"], noise_nT=0.0, bias_nT=[0, 0, 0]), np.random.default_rng(0), 10.0)
    c = struct.unpack("<3i", m.sample(_truth())[1:])
    assert c[0] * 13e-9 == pytest.approx(2e-5, abs=13e-9)


# ----------------------------------------------------------------------------- information boundary
def test_only_device_layer_builds_device_frames():
    allowed = {"devices", "bridge", "comms"}
    offenders = []
    for p in SRC.rglob("*.py"):
        rel = p.relative_to(SRC).parts
        if rel[0] in allowed:
            continue
        if re.search(r"\bDeviceFrame\s*\(", p.read_text()):
            offenders.append(str(p))
    assert not offenders, offenders


def test_bridge_rejects_non_device_payloads():
    with pytest.raises(TypeError):
        encode_tick(0, 0, [(1, b"\x00" * 13)])
    with pytest.raises(ValueError):
        encode_tick(0, 0, [(32, DeviceFrame(b"\x00"))])      # actuator id is not an FSW input


def test_frozen_star_tracker_repeats_its_last_output():
    """A hung tracker repeats its last emitted frame (status + quaternion), never a stale 'valid' fix (D26)."""
    dcm_ok = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)
    dcm_sun = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)
    st = M.StarTracker(CRAFT["adcs"]["star_tracker"], np.random.default_rng(0), 10.0)
    for k in range(200):                                   # acquire a valid fix
        f = st.sample(_truth(t=k * 0.2, dcm_BN=dcm_ok))
    assert f[1] == M.ST_VALID
    f_sun = st.sample(_truth(t=40.0, dcm_BN=dcm_sun))      # then lose it (Sun in the field of view)
    assert f_sun[1] == M.ST_SUN
    st.faults["frozen"] = True                             # freeze while reporting "no solution"
    for k in range(50):
        f = st.sample(_truth(t=40.2 + k * 0.2, dcm_BN=dcm_ok))
        assert f[1] == M.ST_SUN                            # keeps saying "no solution"
    # freeze while valid: the same quaternion is repeated, flagged valid, while the body rotates
    st2 = M.StarTracker(CRAFT["adcs"]["star_tracker"], np.random.default_rng(1), 10.0)
    for k in range(200):
        f0 = st2.sample(_truth(t=k * 0.2, dcm_BN=dcm_ok))
    st2.faults["frozen"] = True
    rot = np.array([[1, 0, 0], [0, 0.98, 0.199], [0, -0.199, 0.98]])
    f1 = st2.sample(_truth(t=40.2, dcm_BN=rot @ dcm_ok))
    assert f1[1] == M.ST_VALID and f1[2:18] == f0[2:18]
