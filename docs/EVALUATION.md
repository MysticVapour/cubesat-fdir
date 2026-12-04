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
(none yet)
