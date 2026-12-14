"""Model error: off by default, physical, reproducible, and nested across levels."""
import numpy as np

from fdirsim.scenario.schema import Scenario, load_yaml, resolve_configs
from fdirsim.seeds import SeedTree
from fdirsim.sim import model_error
from fdirsim.sim.world import mass_properties

CRAFT = resolve_configs(Scenario.model_validate(load_yaml("scenarios/nominal_1day.yaml")))[0]


def test_level_zero_changes_nothing():
    assert model_error.apply(CRAFT, SeedTree(1), 0.0) is CRAFT


def test_errors_are_reproducible_and_scale_with_level():
    a, b = (model_error.apply(CRAFT, SeedTree(5), 1.0) for _ in range(2))
    c = model_error.apply(CRAFT, SeedTree(5), 3.0)
    assert a == b and a != model_error.apply(CRAFT, SeedTree(6), 1.0)
    e = lambda x: x["adcs"]["rw"]["error"]["torque_gain"]
    assert np.allclose(3 * np.array(e(a)), e(c))
    assert CRAFT["adcs"]["gyro"].get("matrix") is None                 # input left alone


def test_perturbed_inertia_is_a_possible_body():
    _, i0, _ = mass_properties(CRAFT)
    spread = []
    for seed in range(300):
        _, i, _ = mass_properties(model_error.apply(CRAFT, SeedTree(seed), 3.0))
        p = np.sort(np.linalg.eigvalsh(i))
        assert np.allclose(i, i.T) and p[0] > 0 and p[0] + p[1] > p[2]
        spread.append(np.diag(i) / np.diag(i0) - 1)
    print("level 3 inertia error: rms", np.std(spread, axis=0), "max", np.abs(spread).max(0))
