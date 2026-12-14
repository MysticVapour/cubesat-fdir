> **Known defect, found 2026-12-13: these results were flown with almost no wheel friction.** The simulator silently dropped the dry
> (Coulomb) bearing friction that the fidelity ledger documents, so wheels had about one sixth of the intended drag at 1000 rpm.
> With the documented friction, 2 h bench runs show the FDIR falsely declaring a healthy wheel faulty within a minute of boot, and then being
> unable to handle a real wheel failure. The numbers are what was measured, but they do **not** hold for the documented vehicle.
> See `docs/EVALUATION.md`, erratum E1.

## Reading these results

Written by hand after the held-out campaign (2026-12-13); the tables above are generated. Both arms flew once, with the
flight binary frozen beforehand (sha256 `ae998ba5...`, identical before and after). Nothing was retuned.

**What is established.** On faults of the modeled kinds, the FDIR cuts lost science from 19.6 % to 3.6 % and loses 2 missions
instead of 13 in 180.

**What drives the survival gain: one fault type.** 9 of the 11 saved missions include a frozen star tracker (`st_frozen`), which the
baseline does not check for. Without those 13 runs, losses are 4 against 2 in 167 runs (McNemar p = 0.5): no demonstrated
survival benefit. How often star trackers freeze in reality is an assumption of the fault deck, so the survival figure depends on that
assumption. The science gain does not: without those runs it is still 18.0 % against 3.7 % (-14.3 [-18.5, -10.2] pp).

**Time to recover looks worse (6.29 h against 5.50 h) because the run sets differ.** The FDIR avoids the easy outages, so the ones left
are slow battery and heater problems. On the 17 runs where both arms have an outage and recover, the medians are 4.2 h (FDIR) and 12.1 h.

**The two missions still lost**
- `s5001_single1` (`rx_fail`): dead receiver, no spare. Stated in advance as not fixable on board.
- `s5017_multi0` (wing not deployed, then 38 % battery capacity loss): **a design gap.** The protective safe mode starts when the on-board charge
  estimate reaches 36 %. After the capacity loss that estimate was wrong: it read 36 % when the true charge was about 18 %. Charge fell below
  10 %, which counts as a loss. The vehicle did recharge and resume. Bus voltage would have given an earlier warning. Not fixed, because
  changing the code now would invalidate the held-out test.

**Where the FDIR costs science.** In 12 of 180 runs it collected 0.2 to 1.1 h less than the baseline, nearly all solar, heater or battery faults where it
entered safe mode early to protect the battery.

**Missed detections among faults it is meant to see:** one sun sensor head (`s5001_single0`) and one memory upset (`s5024_single2`). Neither
caused an outage.

**Operator-model sensitivity** (the 11 `obc_reset` runs, with an operator who restarts operations after a reboot):

| Operator | Baseline science lost | FDIR science lost |
|---|---|---|
| Standard, 11 runs | 61.9 % | 1.5 % |
| Restarts operations, 11 runs | 44.5 % | 1.5 % |
| Restarts operations, all 180 faulted runs | 18.5 % | 3.6 % (difference -14.9 [-18.6, -11.4] pp) |

With that operator the baseline also keeps `s5011_multi0`, so losses are 12 against 2.

**Computing cost** (`scripts/fdir_cpu.py`, 2 h runs, 3 repeats, idle desktop, all flight tasks). Fault-free: 17.9 µs per 100 ms tick without FDIR, 18.9 µs with.
Gyro out: 15.5 and 17.5 µs, but there the baseline is in safe mode and has less to do, so the two are not like for like. Peak memory 8 to 10 MB in all cases, with no increase
visible above the variation between runs. With the assumed 25x slower flight computer, 2 µs is about 50 µs, or 0.05 % of a tick. That factor is an assumption, not a measurement.

**Why perfect isolation and zero false alarms should not be taken at face value.** The seeds are new, but the fault models are the ones the thresholds were
designed around, and the on-board inertia, wheel and array values match the simulator. The held-out set shows the design was not overfitted to
particular runs. It does not show how it copes with a vehicle that differs from its model. Phase 3 tests that.
