"""Ad-hoc closed-loop run with the ground segment; prints contacts, uplink, events, recorder state."""
import json
import sys
import time
from pathlib import Path

import pandas as pd

from fdirsim.comms.link import GroundSegment
from fdirsim.faults.injector import FaultInjector
from fdirsim.run import Simulation
from fdirsim.scenario.schema import load_scenario
from fdirsim.seeds import SeedTree

scn, hours, out = sys.argv[1], float(sys.argv[2]), Path(sys.argv[3])
sc = load_scenario(scn)
gs = GroundSegment(sc, SeedTree(sc.seed))
ch = ['modeMgr.Mode', 'recorder.SciBytes', 'recorder.HkBytes', 'recorder.SciDownBytes', 'recorder.LinkUp',
      'adcs.PointErrDeg', 'uplinkGate.Accepted', 'simHub.ClockAdjUs', 'limitMon.Trips']
sim = Simulation(sc, out, comms=gs, faults=FaultInjector(sc), egse_channels=ch)
t0 = time.time()
s, df = sim.run(hours * 3600)
print('wall', round(time.time() - t0, 1), 'resets', s['resets'])
c = pd.read_parquet(out / 'contacts.parquet')
c = c[c.aos < hours * 3600]
print(c[['station', 'aos', 'los', 'max_el', 'booked', 'weather_out', 'link_s', 'frames_down', 'frames_ok', 'max_rate', 'note']].to_string())
print(json.load(open(out / 'ground_stats.json')))
if (out / 'uplink.parquet').exists():
    print(pd.read_parquet(out / 'uplink.parquet').to_string())
ev = pd.read_parquet(out / 'fsw_events.parquet')
print(ev[~ev.name.str.contains('StLost|StAcq|Overflow')][['t', 'name', 'text']].head(30).to_string())
cols = ['t'] + [f'egse.{c}' for c in ch if f'egse.{c}' in df.columns] + ['nadir_err_deg', 'sun_err_deg', 'soc']
print(df[cols].iloc[::1200].to_string())
if (out / 'operator.parquet').exists():
    print(pd.read_parquet(out / 'operator.parquet').to_string())
