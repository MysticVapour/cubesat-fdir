"""End-to-end ground operations (needs the flight binary; ~2 min)."""
from pathlib import Path

import pandas as pd
import pytest

from fdirsim.comms.link import GroundSegment
from fdirsim.faults.injector import FaultInjector
from fdirsim.run import Simulation
from fdirsim.scenario.schema import Scenario
from fdirsim.seeds import SeedTree

pytestmark = [pytest.mark.fsw, pytest.mark.slow]


def test_timetagged_command_and_bad_uplinks(tmp_path):
    sc = Scenario.model_validate({
        "name": "ops", "seed": 7, "epoch_utc": "2026-11-29T00:00:00Z", "duration_s": 2.4 * 3600,
        "orbit": {"kind": "sso", "altitude_km": 550, "ltan_h": 10.5},
        "initial": {"rate_deg_s": [0.2, -0.1, 0.1], "soc": 0.8},
        "auto_commission": False,
        # uplinked at the first pass, executed on board at t = 5000 s (between passes)
        "ground_commands": [{"t": 0, "exec_t": 5000.0, "cmd": "Flight.modeMgr.PAYLOAD_ENABLE", "args": [False]}],
        "faults": [{"id": "crc", "type": "bad_uplink", "onset_s": 100, "params": {"kind": "bad_crc"}},
                   {"id": "replay", "type": "bad_uplink", "onset_s": 100, "params": {"kind": "replay"}},
                   {"id": "opc", "type": "bad_uplink", "onset_s": 100, "params": {"kind": "bad_opcode"}}]})
    sim = Simulation(sc, tmp_path, comms=GroundSegment(sc, SeedTree(sc.seed)), faults=FaultInjector(sc))
    sim.run()
    ev = pd.read_parquet(tmp_path / "fsw_events.parquet")
    names = set(ev.name.str.split(".").str[-1])
    assert "FileReceived" in names                                   # sequence file uplinked via FileUplink
    done = ev[ev.name.str.endswith("CS_SequenceComplete")]
    assert len(done) == 1
    # executed by the on-board clock: true time differs from 5000 s by the on-board clock error (< ~1.5 s)
    assert abs(done.t.iloc[0] - 5000.0) < 1.5
    # corrupted-CRC frame: dropped by the stock TC frame accumulator/deframer; replay: rejected by our gate.
    # Both carry CMD_NO_OP, which therefore must never have executed.
    assert "NoOpReceived" not in names
    assert "UplinkRejected" in names
    assert "InvalidCommand" in names or "OpCodeError" in names       # dispatcher rejects the unknown opcode
    clock = pd.read_parquet(tmp_path / "clock_corr.parquet")
    assert len(clock) > 0
