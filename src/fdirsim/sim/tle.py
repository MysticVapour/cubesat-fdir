"""TLE helpers (Skyfield/SGP4). Used only to initialise and to *independently* check the orbit."""
from __future__ import annotations

from datetime import datetime
from pathlib import Path

import numpy as np
from skyfield.api import EarthSatellite, load

from fdirsim.scenario.schema import REPO_ROOT

TS = load.timescale(builtin=True)
RHO0_BSTAR = 0.15696615  # kg/m^2/ER, SGP4 reference density used in the B* definition


def read_tle(path: str | Path) -> EarthSatellite:
    p = Path(path)
    if not p.is_absolute():
        p = REPO_ROOT / p
    lines = [ln.rstrip() for ln in p.read_text().splitlines() if ln.strip()]
    name, l1, l2 = (lines[0], lines[1], lines[2]) if len(lines) >= 3 else ("sat", lines[0], lines[1])
    return EarthSatellite(l1, l2, name.strip(), TS)


def tle_epoch(path) -> datetime:
    return read_tle(path).epoch.utc_datetime()


def tle_state_gcrs(path, at: datetime):
    """Position/velocity (m, m/s) in GCRS (~J2000) from SGP4 at the given UTC time."""
    sat = read_tle(path)
    g = sat.at(TS.from_datetime(at))
    return np.array(g.position.m), np.array(g.velocity.m_per_s)


def ballistic_coeff_from_bstar(path) -> float:
    """B = Cd*A/m [m^2/kg] implied by the TLE B* (B* = rho0 * B / 2, rho0 in kg/m^2/ER)."""
    bstar = read_tle(path).model.bstar
    return 2.0 * bstar / RHO0_BSTAR
