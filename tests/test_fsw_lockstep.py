"""Flight software in the loop: determinism and radio flow control (run inside Docker)."""
import pytest

from fdirsim.bridge import spike

pytestmark = pytest.mark.fsw


def test_bit_identical_downlink(tmp_path):
    a = spike.run(1200, tmp_path / "a")
    b = spike.run(1200, tmp_path / "b")
    assert a["frames"] > 50
    assert a["crc_bad"] == 0
    assert a["sha256"] == b["sha256"]


def test_modem_backpressure_limits_frames(tmp_path):
    """With 1 free modem slot per tick the FSW may hand over at most ~1 frame per tick."""
    r = spike.run(600, tmp_path / "c", free_slots=1)
    assert r["frames"] <= 600 + 1
    r0 = spike.run(600, tmp_path / "d", free_slots=0)
    # only the priming frame can leave when the modem never has room
    assert r0["frames"] <= 1


def test_lockstep_overhead_reasonable(tmp_path):
    r = spike.run(3000, tmp_path / "e")
    assert r["us_per_tick"] < 2000, r["us_per_tick"]
