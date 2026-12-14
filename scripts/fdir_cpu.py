"""Computing cost of the FDIR: same 2 h scenarios with it off and on, interleaved, on an otherwise idle machine.

Reports mean flight-software CPU time per 10 Hz tick (all tasks) and peak resident memory of the FSW process.
Desktop CPU time: only the ratio and the order of magnitude carry over to a flight computer.
"""
import shutil
import statistics as st
from pathlib import Path

from fdirsim.comms.link import GroundSegment
from fdirsim.faults.injector import FaultInjector
from fdirsim.run import Simulation
from fdirsim.scenario.schema import Scenario, load_yaml
from fdirsim.seeds import SeedTree

CASES = {"no fault": [], "gyro out": [{"id": "f0", "type": "gyro_dropout", "onset_s": 2400}]}
HOURS, REPS = 2.0, 3


def rss_kb(pid):
    try:
        return next(int(x.split()[1]) for x in Path(f"/proc/{pid}/status").read_text().splitlines() if x.startswith("VmHWM"))
    except (OSError, StopIteration):
        return 0


for name, faults in CASES.items():
    res = {False: [], True: []}
    for rep in range(REPS):
        for fdir in (False, True):
            sc = Scenario.model_validate(dict(load_yaml("scenarios/nominal_1day.yaml"), name="cpu", seed=77, fdir=fdir,
                                              duration_s=HOURS * 3600, faults=faults))
            d = Path("runs/cpu")
            shutil.rmtree(d, ignore_errors=True)
            sim = Simulation(sc, d, comms=GroundSegment(sc, SeedTree(77)), faults=FaultInjector(sc))
            mem = [0]

            def peek(s, k, mem=mem):
                if k % 5000 == 4999:
                    mem[0] = max(mem[0], rss_kb(s.fsw.proc.pid))
            sim.run(on_tick=peek)
            res[fdir].append((sum(sim.cpu_ns.values()) / 1e3 / (HOURS * 36000), mem[0]))
    for fdir, r in res.items():
        print(f"{name:9s} fdir={fdir!s:5s} us/tick {[round(x[0], 1) for x in r]} median {st.median(x[0] for x in r):.1f}  peak RSS {max(x[1] for x in r)} kB", flush=True)
