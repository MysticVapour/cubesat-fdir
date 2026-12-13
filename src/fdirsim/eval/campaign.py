"""Seeded Monte Carlo campaign generator (see docs/EVALUATION.md).

Every campaign is a pure function of (name, n_seeds, base_seed): the same call
always yields the same list of scenarios, so the baseline and the Phase 2 FDIR
are scored on identical runs.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from fdirsim.scenario.schema import Scenario, load_yaml
from fdirsim.seeds import SeedTree

HOUR = 3600.0
ONSET = (3 * HOUR, 15 * HOUR)
DURATION_S = 24 * HOUR

# fault type -> (subsystem, component)
TRUTH_CLASS = {
    "rw_failed": ("adcs-actuator", "rw"), "rw_friction": ("adcs-actuator", "rw"), "rw_stuck": ("adcs-actuator", "rw"),
    "gyro_bias_jump": ("adcs-sensor", "gyro"), "gyro_dropout": ("adcs-sensor", "gyro"), "gyro_stuck": ("adcs-sensor", "gyro"),
    "st_blind": ("adcs-sensor", "st"), "st_outage": ("adcs-sensor", "st"), "st_frozen": ("adcs-sensor", "st"),
    "css_fail": ("adcs-sensor", "css"), "mag_fault": ("adcs-sensor", "mag"), "mag_dropout": ("adcs-sensor", "mag"),
    "solar_degrade": ("power", "solar"), "solar_deploy_fail": ("power", "solar"),
    "battery_cell_fail": ("power", "battery"), "battery_capacity_loss": ("power", "battery"),
    "heater_stuck_off": ("thermal", "heater"), "heater_stuck_on": ("thermal", "heater"),
    "tx_degrade": ("comms", "tx"), "tx_fail": ("comms", "tx"), "rx_fail": ("comms", "rx"),
    "bad_uplink": ("comms", "uplink"), "obc_reset": ("computer", "obc"), "seu": ("computer", "memory"),
}

CONTACT_CONFIGS = {
    "normal": {},
    "sparse": {"stations": [s for s in load_yaml("configs/ground/leo_network.yaml")["stations"]
                            if s["name"] == "svalbard"]},
    "degraded": {"misc_losses_db": 8.0,
                 "scheduling": {"weather_outage_prob": 0.20, "station_outage_prob": 0.08}},
}

SEU_REGIONS = [(0, 32), (1, 16), (2, 24 * 20)]   # (region id, bytes): adcs gains, eps config, limit table


def _u(rng, lo, hi):
    return float(rng.uniform(lo, hi))


def sample_fault(rng: np.random.Generator, ftype: str, fid: str, onset: float) -> dict:
    """One fault spec with type-specific target / severity / duration ranges."""
    f = {"id": fid, "type": ftype, "onset_s": round(onset, 1)}
    if ftype in ("rw_failed", "rw_friction", "rw_stuck"):
        f["target"] = f"rw{int(rng.integers(1, 5))}"
        if ftype == "rw_friction":
            f["severity"] = round(float(rng.lognormal(math.log(30), 0.6)), 2)     # x nominal Coulomb friction
    elif ftype == "gyro_bias_jump":
        ax = rng.normal(size=3)
        f["severity"] = round(_u(rng, 300, 3000), 1)                                # deg/h
        f["params"] = {"axis": (ax / np.linalg.norm(ax)).round(4).tolist()}
    elif ftype in ("gyro_dropout",):
        f["duration_s"] = round(_u(rng, 60, 1800), 1)
    elif ftype == "st_outage":
        f["duration_s"] = round(_u(rng, 1800, 4 * HOUR), 1)
    elif ftype == "st_frozen":
        f["duration_s"] = round(_u(rng, 600, 2 * HOUR), 1)
    elif ftype == "css_fail":
        f["target"] = f"css{int(rng.integers(0, 6))}"
    elif ftype == "mag_fault":
        if rng.random() < 0.5:
            f["params"] = {"mode": "stuck", "counts": [int(x) for x in rng.integers(-3000, 3000, 3)]}
        else:
            f["severity"] = round(_u(rng, 5, 50), 1)                                 # x1000 nT offset on x
    elif ftype == "solar_degrade":
        f["target"] = "all"
        f["severity"] = round(_u(rng, 0.3, 0.7), 3)
    elif ftype == "solar_deploy_fail":
        f["target"] = "wing1" if rng.random() < 0.5 else "wing2"
    elif ftype == "battery_capacity_loss":
        f["severity"] = round(_u(rng, 0.3, 0.6), 3)
    elif ftype == "tx_degrade":
        f["severity"] = round(_u(rng, 0.9, 0.99), 4)                                 # power scale 0.1..0.01
    elif ftype == "rx_fail":
        f["duration_s"] = round(_u(rng, 4 * HOUR, 16 * HOUR), 1)
    elif ftype == "bad_uplink":
        f["params"] = {"kind": str(rng.choice(["bad_crc", "bad_length", "replay", "bad_opcode"]))}
    elif ftype == "seu":
        region, n = SEU_REGIONS[int(rng.integers(0, len(SEU_REGIONS)))]
        f["params"] = {"region": region, "byte": int(rng.integers(0, n)), "bit": int(rng.integers(0, 8))}
    return f


SINGLE_TYPES = ["rw_failed", "rw_friction", "rw_stuck", "gyro_bias_jump", "gyro_dropout", "st_outage", "st_frozen",
                "css_fail", "mag_fault", "solar_degrade", "solar_deploy_fail", "battery_cell_fail",
                "battery_capacity_loss", "heater_stuck_off", "heater_stuck_on", "tx_degrade", "rx_fail",
                "bad_uplink", "obc_reset", "seu"]


@dataclass
class CampaignRun:
    run_id: str
    seed: int
    contact: str
    category: str                   # none | single | multi
    fault_types: list = field(default_factory=list)
    twin_id: str | None = None
    scenario: dict = field(default_factory=dict)


def build_campaign(name: str = "phase1", n_seeds: int = 30, base_seed: int = 1000,
                   singles_per_seed: int = 4, multis_per_seed: int = 2) -> list[CampaignRun]:
    tree = SeedTree(base_seed)
    base = load_yaml("scenarios/nominal_1day.yaml")
    runs: list[CampaignRun] = []
    cfgs = list(CONTACT_CONFIGS)
    # balanced coverage of single fault types: deal types round-robin from a shuffled deck
    deck_rng = tree.rng(f"{name}.deck")
    deck = []
    for s in range(n_seeds):
        seed = base_seed + s
        contact = cfgs[s % len(cfgs)]
        rng = tree.rng(f"{name}.seed{seed}")

        def scen(run_id, faults):
            sc = dict(base, name=run_id, seed=seed, duration_s=DURATION_S, faults=faults,
                      ground_overrides=CONTACT_CONFIGS[contact])
            Scenario.model_validate(sc)
            return sc
        twin = f"{name}_s{seed}_twin"
        runs.append(CampaignRun(twin, seed, contact, "none", [], None, scen(twin, [])))
        for k in range(singles_per_seed):
            if not deck:
                deck = list(deck_rng.permutation(SINGLE_TYPES))
            ft = str(deck.pop())
            rid = f"{name}_s{seed}_single{k}"
            f = sample_fault(rng, ft, "f0", _u(rng, *ONSET))
            runs.append(CampaignRun(rid, seed, contact, "single", [ft], twin, scen(rid, [f])))
        for k in range(multis_per_seed):
            rid = f"{name}_s{seed}_multi{k}"
            if k == 0 and rng.random() < 0.5:
                # cascading pattern: heater stuck off; if the battery gets cold, a cell fails
                onset = _u(rng, *ONSET)
                faults = [{"id": "f0", "type": "heater_stuck_off", "onset_s": round(onset, 1),
                           "cascade": [{"when": "battery_temp_c < 0.0",
                                        "then": {"id": "f0c", "type": "battery_cell_fail"}}]},
                          sample_fault(rng, str(rng.choice(SINGLE_TYPES)), "f1", _u(rng, *ONSET))]
                fts = ["heater_stuck_off", "battery_cell_fail(cascade)", faults[1]["type"]]
            else:
                n = int(rng.integers(2, 4))
                types = list(rng.choice(SINGLE_TYPES, size=n, replace=False))
                faults = [sample_fault(rng, str(t), f"f{i}", _u(rng, *ONSET)) for i, t in enumerate(types)]
                fts = [str(t) for t in types]
            runs.append(CampaignRun(rid, seed, contact, "multi", fts, twin, scen(rid, faults)))
    return runs
