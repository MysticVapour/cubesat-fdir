import pytest
from pydantic import ValidationError

from fdirsim.scenario.schema import Scenario, load_scenario, resolve_configs
from fdirsim.seeds import SeedTree


def test_all_committed_scenarios_validate(repo_scenarios):
    assert repo_scenarios, "no scenarios committed"
    for p in repo_scenarios:
        sc = load_scenario(p)
        craft, ground = resolve_configs(sc)
        assert craft["battery"]["series"] >= 1
        assert len(ground["stations"]) >= 3


def test_unknown_keys_rejected():
    with pytest.raises(ValidationError):
        Scenario.model_validate({"name": "x", "seed": 1, "epoch_utc": "2026-01-01T00:00:00Z",
                                 "duration_s": 10, "orbit": {"kind": "sso", "altitude_km": 550},
                                 "typo_field": 3})


def test_cislunar_is_refused_loudly():
    with pytest.raises(ValidationError, match="thrusters"):
        Scenario.model_validate({"name": "x", "seed": 1, "epoch_utc": "2026-01-01T00:00:00Z",
                                 "duration_s": 10, "orbit": {"kind": "cislunar"}})


def test_seed_streams_independent_of_creation_order():
    a = SeedTree(7)
    x1 = a.rng("gyro").normal(size=5)
    b = SeedTree(7)
    _ = b.rng("new_stream_added_later").normal(size=100)
    x2 = b.rng("gyro").normal(size=5)
    assert (x1 == x2).all()


def test_seed_streams_differ_by_name_and_seed():
    assert SeedTree(7).u32("gyro") != SeedTree(7).u32("star_tracker")
    assert SeedTree(7).u32("gyro") != SeedTree(8).u32("gyro")


def test_no_numbers_parsed_as_strings_in_configs():
    """PyYAML (YAML 1.1) reads e.g. 2.25e9 as a string; catch that class of bug."""
    import re
    from fdirsim.scenario.schema import load_yaml
    num = re.compile(r"^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$")
    bad = []

    def walk(x, path):
        if isinstance(x, dict):
            for k, v in x.items():
                walk(v, f"{path}.{k}")
        elif isinstance(x, list):
            for i, v in enumerate(x):
                walk(v, f"{path}[{i}]")
        elif isinstance(x, str) and num.match(x):
            bad.append((path, x))
    for f in ("configs/spacecraft/6u_baseline.yaml", "configs/ground/leo_network.yaml"):
        walk(load_yaml(f), f)
    assert not bad, bad
