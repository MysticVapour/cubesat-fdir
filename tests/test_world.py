import math

import numpy as np
import pytest

from fdirsim.scenario.schema import Scenario, load_yaml
from fdirsim.seeds import SeedTree
from fdirsim.sim import world as W


def _scenario(**kw):
    base = {"name": "t", "seed": 3, "epoch_utc": "2026-11-29T00:00:00Z", "duration_s": 600,
            "orbit": {"kind": "sso", "altitude_km": 550}}
    base.update(kw)
    return Scenario.model_validate(base)


def _world(sc):
    return W.World(sc, load_yaml(sc.spacecraft_file), load_yaml(sc.ground_file), SeedTree(sc.seed))


def test_sso_inclination_gives_solar_rate_precession():
    a = W.R_EARTH + 550e3
    i = W.sso_inclination(a)
    n = math.sqrt(W.MU_EARTH / a**3)
    raan_dot = -1.5 * n * W.J2_EARTH * (W.R_EARTH / a) ** 2 * math.cos(i)
    assert raan_dot == pytest.approx(2 * math.pi / (365.2422 * 86400), rel=1e-9)
    assert 97.4 < math.degrees(i) < 97.8


def test_inertia_physical():
    craft = load_yaml("configs/spacecraft/6u_baseline.yaml")
    m, I, _ = W.mass_properties(craft)
    ev = np.linalg.eigvalsh(I)
    assert (ev > 0).all()
    assert ev[0] + ev[1] >= ev[2] and ev[0] + ev[2] >= ev[1]      # triangle inequality


def test_wgs84_ecef_known_point():
    # equator / prime meridian, sea level -> semi-major axis on x
    assert np.allclose(W.wgs84_ecef(0, 0, 0), [6378137.0, 0, 0])
    # north pole -> semi-minor axis
    assert W.wgs84_ecef(90, 0, 0)[2] == pytest.approx(6356752.314, abs=1e-3)


def _final(hz, seconds, rate, rpm):
    w = _world(_scenario(rates={"dyn_hz": hz}, initial={"rate_deg_s": rate, "wheel_speed_rpm": rpm}))
    w.init()
    w.step_to(seconds * W.NS)
    return w.state()


@pytest.mark.slow
def test_integrator_step_convergence():
    """50 Hz vs 100 Hz with a tumble, wheels turning throughout: orbit and attitude agree."""
    (r1, _, s1, w1), (r2, _, s2, w2) = (_final(hz, 100, [3.0, -2.0, 4.0], [4000.0] * 4) for hz in (50.0, 100.0))
    assert np.linalg.norm(r1 - r2) < 1.0                  # metres
    assert np.linalg.norm(w1 - w2) < 1e-6                 # rad/s
    assert np.linalg.norm(s1 - s2) < 1e-5


@pytest.mark.slow
def test_step_error_with_stopped_wheels_is_below_gyro_drift():
    """Dry friction is discontinuous at zero speed; the resulting creep must stay below the gyro bias walk (3 deg/h)."""
    (_, _, _, w1), (_, _, _, w2) = (_final(hz, 300, [0.3, -0.2, 0.1], [0.0] * 4) for hz in (50.0, 200.0))
    assert np.degrees(np.linalg.norm(w1 - w2)) * 3600 < 3.0


def test_wheel_friction_matches_the_configuration():
    """Coast-down measures Coulomb + viscous drag: Basilisk drops the Coulomb term unless told not to (erratum E1)."""
    w = _world(_scenario(initial={"wheel_speed_rpm": [1000.0] * 4}))
    cfg = load_yaml("configs/spacecraft/6u_baseline.yaml")["adcs"]["rw"]
    w.init()
    w.step_to(W.NS)
    a = w.wheel_speeds()
    w.step_to(11 * W.NS)
    b = w.wheel_speeds()
    drag = -w.rws.ReactionWheelData[0].Js * (b - a) / 10.0
    expect = float(cfg["coulomb_nm"]) + cfg["viscous_nms_per_rad_s"] * 0.5 * (a + b)
    assert np.allclose(drag, expect, rtol=0.02)


def test_tumble_free_angular_momentum_bounded():
    """Torque-free check: with only small environmental torques, |H| drifts by < 1e-3 relative over 10 min."""
    w = _world(_scenario(initial={"rate_deg_s": [5.0, 0.0, 2.0]}))
    w.init()
    def H():
        _, _, _, om = w.state()
        return np.linalg.norm(w.inertia @ om)
    h0 = H()
    w.step_to(600 * W.NS)
    assert abs(H() - h0) / h0 < 1e-3
