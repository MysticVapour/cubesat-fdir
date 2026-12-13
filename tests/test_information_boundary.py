"""Information boundary, enforced and tested end to end (needs the flight binary).

Replay test: record every byte the simulator hands the flight computer during a
closed-loop run, then feed exactly those bytes to a fresh flight-software process
with no simulator behind it. Actuator commands and every downlinked frame must be
identical: the FSW's behaviour is a pure function of its device inputs, so no
simulator truth can be reaching it by any other path.
"""
import pytest

from fdirsim.bridge.fsw_process import FswProcess
from fdirsim.bridge.protocol import DeviceFrame
from fdirsim.run import SEQ_DIR, Simulation
from fdirsim.scenario.schema import Scenario

pytestmark = pytest.mark.fsw


@pytest.mark.parametrize("fdir", [False, True])
def test_fsw_outputs_are_a_pure_function_of_device_bytes(tmp_path, fdir):
    sc = Scenario.model_validate({"name": "replay", "fdir": fdir, "seed": 3, "epoch_utc": "2026-11-29T00:00:00Z", "duration_s": 300,
                                  "orbit": {"kind": "sso", "altitude_km": 550},
                                  "initial": {"random_rate_deg_s": 4.0}})
    sim = Simulation(sc, tmp_path / "live")
    sim.record_items = True
    sim.run()
    assert len(sim.output_log) > 2500
    # replay into a fresh FSW (same "non-volatile" files: stored sequences)
    fsw = FswProcess(tmp_path / "replay" / "obc", fdir=fdir)
    (fsw.workdir / "seq").mkdir(parents=True, exist_ok=True)
    for f in SEQ_DIR.glob("*.bin"):
        (fsw.workdir / "seq" / f.name).write_bytes(f.read_bytes())
    fsw.start()
    live = {k: (a, r) for k, a, r in sim.output_log}
    n = 0
    for k, obc_ns, items in sim.item_log:
        if k not in live:
            continue
        d = fsw.tick(k, obc_ns, [(dev, DeviceFrame(b)) for dev, b in items])
        assert d.actuators == live[k][0], f"actuator divergence at tick {k}"
        assert d.radio_frames == live[k][1], f"downlink divergence at tick {k}"
        n += 1
    fsw.close()
    assert n == len(sim.output_log)
