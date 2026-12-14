"""Declarative scenario schema.

A scenario YAML fully determines a run: orbit, spacecraft, ground network,
link, operator, faults, duration and seed. Spacecraft and ground-network
definitions live in their own YAML files (``configs/``) and can be
overridden per scenario.
"""
from __future__ import annotations

from pathlib import Path
from typing import Annotated, Any, Literal, Union

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

REPO_ROOT = Path(__file__).resolve().parents[3]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


# --------------------------------------------------------------------------- orbit
class KeplerOrbit(Strict):
    kind: Literal["keplerian"] = "keplerian"
    sma_km: float
    ecc: float = 0.0
    inc_deg: float
    raan_deg: float
    argp_deg: float = 0.0
    ta_deg: float = 0.0


class SsoOrbit(Strict):
    """Sun-synchronous circular orbit: inclination from J2 condition, RAAN from LTAN."""
    kind: Literal["sso"] = "sso"
    altitude_km: float
    ltan_h: float = Field(10.5, description="local time of ascending node, hours")
    ecc: float = 0.001
    argp_deg: float = 0.0
    ta_deg: float = 0.0


class TleOrbit(Strict):
    """Initial state from a public TLE via SGP4 at the TLE epoch (used by gate a)."""
    kind: Literal["tle"] = "tle"
    tle_file: str


class CislunarOrbit(Strict):
    kind: Literal["cislunar"] = "cislunar"
    one_way_light_time_s: float = 1.28

    @model_validator(mode="after")
    def _not_yet(self):
        # Deliberately not silently supported: see ARCHITECTURE.md section 10.
        raise ValueError(
            "cislunar configuration is not implemented in Phase 0; it needs thrusters "
            "for momentum management (magnetorquers are useless at lunar distance)"
        )


Orbit = Annotated[Union[KeplerOrbit, SsoOrbit, TleOrbit, CislunarOrbit], Field(discriminator="kind")]


# --------------------------------------------------------------------------- faults
class Dist(Strict):
    """A scalar that is either fixed or drawn from a distribution (seeded)."""
    dist: Literal["fixed", "uniform", "exponential", "lognormal"] = "fixed"
    value: float | None = None
    low: float | None = None
    high: float | None = None
    mean: float | None = None
    median: float | None = None
    sigma: float | None = None


class FaultSpec(Strict):
    id: str
    type: str                                   # key into faults.library.FAULT_TYPES
    target: str | None = None                   # e.g. "rw2", "css3", "st"
    onset_s: float | Dist
    duration_s: float | Dist | None = None      # None = permanent
    severity: float | Dist = 1.0
    intermittent: dict[str, float | Dist] | None = None   # {"on_s": ..., "off_s": ...}
    params: dict[str, Any] = {}
    cascade: list[dict[str, Any]] = []          # [{"when": "<expr>", "then": FaultSpec-like}]


# --------------------------------------------------------------------------- top level
class Initial(Strict):
    rate_deg_s: list[float] | float | Dist = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    random_rate_deg_s: float | None = None     # if set: random direction, this magnitude
    soc: float = 0.8
    temperature_c: float = 20.0
    wheel_speed_rpm: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    sigma_BN: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class Rates(Strict):
    dyn_hz: float = 50.0
    fsw_hz: float = 10.0
    truth_log_hz: float = 1.0


class Scenario(Strict):
    name: str
    description: str = ""
    seed: int
    epoch_utc: str
    duration_s: float
    orbit: Orbit
    spacecraft_file: str = "configs/spacecraft/6u_baseline.yaml"
    spacecraft_overrides: dict[str, Any] = {}
    ground_file: str = "configs/ground/leo_network.yaml"
    ground_overrides: dict[str, Any] = {}
    initial: Initial = Initial()
    rates: Rates = Rates()
    fsw: Literal["fprime", "none"] = "fprime"
    model_error: float = 0.0                   # how far the true vehicle is from its on-board model (sim/model_error.py)
    fdir: bool = False                         # Phase 2 FDIR supervisor; False = baseline
    faults: list[FaultSpec] = []
    # ground-planned commands (test procedures / ops plans): queued for uplink at time t
    ground_commands: list[dict[str, Any]] = []
    auto_commission: bool = True
    record: list[str] = ["truth", "fsw_tlm", "ground", "faults", "contacts"]


def deep_merge(base: dict, over: dict) -> dict:
    out = dict(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def load_yaml(path: str | Path) -> dict:
    p = Path(path)
    if not p.is_absolute():
        p = REPO_ROOT / p
    with open(p) as f:
        return yaml.safe_load(f)


def load_scenario(path: str | Path) -> Scenario:
    return Scenario.model_validate(load_yaml(path))


def resolve_configs(sc: Scenario) -> tuple[dict, dict]:
    """Return (spacecraft, ground) config dicts with scenario overrides applied."""
    craft = deep_merge(load_yaml(sc.spacecraft_file), sc.spacecraft_overrides)
    ground = deep_merge(load_yaml(sc.ground_file), sc.ground_overrides)
    return craft, ground
