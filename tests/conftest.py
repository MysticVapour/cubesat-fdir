import shutil
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
FSW_BIN = REPO / "fsw" / "build-artifacts" / "Linux" / "Flight" / "bin" / "Flight"


@pytest.fixture(scope="session")
def repo_scenarios():
    return sorted((REPO / "scenarios").glob("*.yaml"))


def pytest_collection_modifyitems(config, items):
    if FSW_BIN.exists():
        return
    skip = pytest.mark.skip(reason=f"flight binary not built ({FSW_BIN}); run `make fsw` / use Docker")
    for it in items:
        if "fsw" in it.keywords:
            it.add_marker(skip)
