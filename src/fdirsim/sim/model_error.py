"""Model error: the simulated vehicle differs from what the flight software believes about it.

The flight software is never touched. `apply()` perturbs the *truth* configuration, so on-board inertia, wheel,
sensor, array and battery constants become wrong by realistic amounts. All draws come from named streams of the
scenario seed, so both arms and the no-fault twin of a seed fly the same imperfect vehicle. `level` scales one fixed
set of draws: level 1 = errors expected after ground calibration [ASSUMED], level 3 = the same errors three times larger.
"""
from __future__ import annotations

import copy
import math

import numpy as np

# half-width of the uniform distribution at level 1; all [ASSUMED], typical of a CubeSat after ground calibration
SPREAD = {
    "mass_moment_diag": 0.025,      # stretch of the mass distribution per axis (about 5 % in each moment of inertia)
    "mass_moment_off": 0.010,       # shear of the mass distribution: products of inertia
    "rw_axis_deg": 0.5,             # wheel spin-axis tilt, each of two directions
    "rw_inertia": 0.02,
    "rw_torque_gain": 0.03,
    "rw_friction_log2": 0.5,        # friction factor 2^(+-0.5) at level 1, 2^(+-1.5) at level 3
    "mtq_gain": 0.05,
    "residual_dipole_am2": 0.006,   # added per axis
    "gyro_scale": 0.01,
    "gyro_align_deg": 0.3,
    "st_align_deg": 0.05,
    "mag_bias_nT": 400.0,           # added per axis
    "mag_scale": 0.01,
    "mag_align_deg": 1.0,
    "css_gain": 0.05,
    "array_power": 0.05,
    "battery_capacity": 0.05,
    "battery_resistance": 0.15,
}


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def rot(v):
    """Rotation matrix for a small rotation vector (rad)."""
    a = float(np.linalg.norm(v))
    if a < 1e-15:
        return np.eye(3)
    k = skew(np.asarray(v) / a)
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


def perturb_inertia(inertia, stretch):
    """Inertia of the same body with its mass distribution stretched by (1 + stretch): physical by construction."""
    s = 0.5 * np.trace(inertia) * np.eye(3) - inertia           # second moments of mass
    f = np.eye(3) + stretch
    s = f @ s @ f.T
    return np.trace(s) * np.eye(3) - s


def apply(craft: dict, seeds, level: float) -> dict:
    """Return a copy of the spacecraft config with model errors; the input is returned unchanged at level 0."""
    if not level:
        return craft
    c = copy.deepcopy(craft)

    def u(name, n=None):
        x = seeds.rng(f"model_error.{name}").uniform(-1, 1, n)
        return x * SPREAD[name] * level
    d2r = math.pi / 180
    diag, off = u("mass_moment_diag", 3), u("mass_moment_off", 3)
    c["structure"]["stretch"] = (np.diag(diag) + np.array([[0, off[0], off[1]], [off[0], 0, off[2]], [off[1], off[2], 0]])).tolist()
    n = c["adcs"]["rw"]["count"]
    c["adcs"]["rw"]["error"] = {
        "axis_tilt_rad": (u("rw_axis_deg", (n, 2)) * d2r).tolist(), "inertia": u("rw_inertia", n).tolist(),
        "torque_gain": u("rw_torque_gain", n).tolist(), "friction_factor": (2.0 ** u("rw_friction_log2", n)).tolist()}
    c["adcs"]["mtq"]["gain_error"] = u("mtq_gain", 3).tolist()
    c["adcs"]["residual_dipole_am2"] = (np.array(c["adcs"]["residual_dipole_am2"]) + u("residual_dipole_am2", 3)).tolist()
    c["adcs"]["gyro"]["matrix"] = ((np.eye(3) + np.diag(u("gyro_scale", 3))) @ rot(u("gyro_align_deg", 3) * d2r)).tolist()
    c["adcs"]["star_tracker"]["misalign_rad"] = (u("st_align_deg", 3) * d2r).tolist()
    m = c["adcs"]["magnetometer"]
    m["bias_nT"] = (np.array(m["bias_nT"]) + u("mag_bias_nT", 3)).tolist()
    m["matrix"] = ((np.eye(3) + np.diag(u("mag_scale", 3))) @ rot(u("mag_align_deg", 3) * d2r)).tolist()
    c["adcs"]["css"]["gain"] = (1 + u("css_gain", 6)).tolist()
    c["solar"]["packing_factor"] *= 1 + float(u("array_power"))
    b = c["battery"]
    b["cell_capacity_ah"] *= 1 + float(u("battery_capacity"))
    r = 1 + float(u("battery_resistance"))
    b["cell_r0_ohm"] *= r
    b["cell_r1_ohm"] *= r
    return c
