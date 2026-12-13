# Evaluation protocol (Phase 1)

Status: **fixed before the first campaign run (2026-12-03).** Changes after results exist are listed under "Amendments" with the reason, so no metric is quietly tuned to flatter a method.

All scoring uses **ground truth** (the simulator's state and the injected-fault log). That is legitimate here: scoring is done by the experimenter, never by flight software. Each FDIR approach (the baseline now, the Phase 2 system later) is scored on the *identical* scenario set: same seeds, same fault draws, same contact conditions.

## Terms
- **Run:** one 24 h closed-loop simulation (FSW + ground + link + operator).
- **Twin:** the same seed and contact configuration with no faults. Every faulted run has a twin, used for "science time lost".
- **Onset:** the true time a fault is injected (from `faults.parquet`). For multi-fault runs, the first onset.
- **Commissioned:** the operator has commanded NOMINAL at least once. Mission metrics count only after this.

## Mission-loss criteria (any one = mission lost)
| Criterion | Definition (truth) | Rationale |
|---|---|---|
| L1 Power loss | EPS under-voltage lockout occurs, or true SOC < 0.10 | Below this, the OBC browns out and Li-ion cells risk damage |
| L2 Attitude loss | True body rate > 2 °/s continuously for ≥ 30 min after commissioning | Uncontrolled tumble: no power-positive pointing and no reliable link |
| L3 Thermal | True battery temperature < −10 °C or > 50 °C continuously for ≥ 10 min | Outside typical Li-ion survival limits; charging below 0 °C plates lithium |
| L4 Command / telemetry link loss | Over the last 8 h of the run, no telemetry frame reaches the ground although ≥ 2 booked passes had geometric visibility | The vehicle can no longer be operated |

A run whose final 30 min would satisfy L2 or L3 but is cut off by the end of the run is counted as lost (conservative).

## Metrics
| Metric | Definition |
|---|---|
| **Mission survival rate** | Fraction of faulted runs with no loss criterion triggered. Wilson 95 % interval |
| **Time to detect (on board)** | Onset → first on-board reaction attributable to the fault: a red-limit violation (`LimitViolation`) or an autonomous mode change to SAFE/DETUMBLE. Undetected runs are reported as a fraction, not averaged in |
| **Time to detect (ground)** | Onset → first time the operator model sees an anomaly in downlinked telemetry |
| **Correct-isolation rate** | Among detected faulted runs: the subsystem the FDIR attributes the fault to equals the true subsystem. For the baseline, "isolation" is the subsystem of the first tripped limit (it has no isolation logic). Subsystems: ADCS-actuator, ADCS-sensor, power, thermal, comms, computer |
| **Time to recover** | Onset → start of the first period of ≥ 10 min in NOMINAL/DOWNLINK with true nadir error < 2°. Runs that never recover are reported as a fraction (censored); median over recovered runs |
| **False safe-mode entries per orbit-day** | Autonomous SAFE/DETUMBLE entries after commissioning in *no-fault* runs, plus entries before onset in faulted runs, per day of exposure |
| **Science time lost** | Science time = time imaging (payload on, ground below sunlit) with true nadir error < 2°. Lost = twin science time − run science time [h], and as a fraction of the twin's |
| **Breakdowns** | Every metric above, split by contact configuration (normal / sparse / degraded link), by fault class, and single vs multi-fault |

Confidence intervals: Wilson score intervals for proportions; percentile bootstrap (2000 resamples, fixed seed) for medians and means.

## Scenario campaign
- **Seeds:** each seed has one contact configuration, one twin (no faults) and several faulted variants.
- **Contact configurations:**
  - *normal*: 4-station network as in Phase 0.
  - *sparse*: Svalbard only, giving multi-hour gaps.
  - *degraded*: 4 stations, +6 dB link loss, weather/outage probability ×4, so packets are lost more often and data rates are lower.
- **Fault onset:** uniform in [3 h, 15 h] after epoch, which falls after commissioning in all configurations. Severities and durations are drawn per fault type from the ranges in `src/fdirsim/eval/campaign.py`.
- **Single faults:** every fault type in the library is sampled.
- **Multi-fault:** 2–3 independent faults with separate onsets, plus one cascading pattern (heater stuck off → a cell failure when the battery gets cold).

## Amendments

### A1 (2026-12-12): the scorer did not match this document
Found while preparing Phase 2, before any FDIR code was written. The definitions above are unchanged; the code was corrected to follow them, and all stored baseline runs were rescored (`fdirsim.eval.rescore`).
- **Isolation.** The definition separates ADCS-sensor from ADCS-actuator. The code lumped both into "adcs", which is why the first report showed 100 % subsystem isolation. A limit that cannot tell them apart (body rate, pointing error, re-tumble) now counts as *not isolated*. The lumped figure is still reported on its own line.
- **Recovery.** The definition requires true nadir error < 2°. The code used 5°. It now uses 2°. An *outage* (a run counted as disrupted) is ≥ 5 min outside "operations mode and nadir error < 5°"; that threshold had not been written down.

### A2 (2026-12-12): rules for the Phase 2 comparison, fixed before the FDIR was written
1. **Development set:** the Phase 1 campaign (base seed 1000). Its results have been studied, so it may be used for design and tuning but **not** for the headline claim.
2. **Held-out set:** the same generator with base seed 5000 (210 runs: new orbits of the fault deck, onsets, severities, noise, weather, operator draws). Both the baseline and the FDIR run on it once, after the FDIR code and thresholds are committed. If a bug forces a change afterwards, the change, the reason and both results are reported.
3. **On-board detection** also counts an FDIR `FaultDeclared` event. Its isolation is the component it names. Safe-mode and limit detections count exactly as for the baseline, whichever comes first.
4. **New metric, false declarations:** `FaultDeclared` events naming a component with no fault injected so far in that run, per orbit-day over all runs.
5. **Comparison:** runs are paired (same scenario in both arms). Differences are reported with a paired bootstrap interval (10 000 resamples over *seeds*, because runs sharing a seed are not independent), and survival with the exact McNemar test.
6. **Known limits stated in advance.** `rx_fail` cannot be fixed on board in this testbed (D27: no uplink lock, no transmission, and there is no redundant receiver). `tx_degrade`, `bad_uplink`, `battery_cell_fail` and `battery_capacity_loss` are not expected to be declared.
7. **Operator-model sensitivity.** The baseline recovers 0 of 6 `obc_reset` runs partly because the modeled operator never re-commissions after an unplanned reboot. A real team probably would. The baseline is left unchanged, but the comparison is also reported with those runs excluded and with an operator who does re-commission.

### Review notes on the first baseline campaign (2026-12-04)
These issues came up while checking `docs/BASELINE_RESULTS.md`. They affect how the numbers should be read. **Resolution:** issue 1 was fixed (D26) and issue 2 documented (D27); the whole campaign was then re-run, and `docs/BASELINE_RESULTS.md` now reflects the re-run. The first campaign's results remain in git history (commit ac0c606). During the re-run, one run (s1015_single0) received a spurious reset because a host-side socket timeout was scored as an on-board crash; that was fixed (D28) and the run repeated. Across the two campaigns, 206 of 210 runs have bit-identical truth (`truth_sha256`); the 4 that differ are the stale-freeze runs listed in item 1, none of which is now lost.

1. **`st_frozen` sometimes replays a stale attitude.** The fault repeats the star tracker's *last valid* quaternion and flags it valid. In 4 of the 8 runs with `st_frozen` (s1007_single2, s1012_single3, s1021_single2, s1028_multi0), the tracker had already lost its solution 10–15 min before onset. The "frozen" output was therefore a 10–15 min old attitude, and the on-board pointing error jumped to 41–64° within 2 min. A hung tracker that repeats its last *frame* would repeat the invalid status instead, so this variant is harsher than intended. In the other 4 runs the tracker was valid at onset. There the error grows at orbit rate (about 7° after 2 min), and the baseline still loses the vehicle within about 5 min, because nothing checks star-tracker updates against the gyro. That loss is genuine baseline behavior.
2. **Downlink requires uplink carrier lock (undocumented assumption).** `comms/link.py` reports zero free modem slots unless the receiver has locked to the ground carrier, so the spacecraft transmits only after ground carrier lock. With `rx_fail`, the spacecraft therefore goes completely silent. This produced both L4 losses: s1003_single0 (receiver down from hour 11.9 to past the end of the run) and s1016_multi1. Some missions do operate this way, but the assumption was not in the fidelity ledger, and it decides the outcome of every `rx_fail` run.

