# cubesat-fdir

A high-fidelity, closed-loop testbed for autonomous **FDIR** (fault detection, isolation and recovery) on a 6U CubeSat. FDIR means noticing something is broken, working out what, and doing something safe about it.

- The physical world, environment and spacecraft run in **Basilisk**.
- The flight software is real **NASA F Prime** code, run deterministically in lockstep with the simulator.
- The ground segment sees only delayed, partial telemetry that survived the radio link.

**Status: complete (2026-12-15).** The final comparison is done and reported as flown. What was planned but not done is listed under [Not done](#not-done).

## Result
Both systems flew the same 210 simulated days (180 with faults) that were not used for design. The simulated spacecraft differs from the
on-board model by realistic after-calibration errors. 95 % intervals in brackets.

| | Baseline (limit check, then safe mode) | FDIR |
|---|---|---|
| Science time lost | 26.9 % [22.4, 31.7] | 4.8 % [3.6, 6.1] |
| Missions lost | 21 of 180 | 4 of 180 (all with a dead receiver; the baseline lost these too) |
| Faults detected on board | 47 % | 80 % |
| Right component named, when detected | 29 % | 100 % |
| False fault declarations | n/a | 5 in 210 days |

The science gain is robust. The survival gain is not: it rests mostly on one fault type (frozen star tracker) and on one day where a defect in the
attitude estimator, which both systems share, made the baseline lose control. Without both, losses are 5 against 4. Details, the defect and
all limits: [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md).

Earlier results (`docs/BASELINE_RESULTS.md`, `docs/PHASE2_RESULTS.md`) were flown without wheel dry friction and are superseded (`docs/EVALUATION.md`, erratum E1).

## Not done
These were planned and dropped when the project was closed. Each campaign takes 14 h or more on one laptop, so nothing was re-flown after the final result.
- **Fixing the estimator defect.** The star tracker update in `Adcs.cpp` accepts any fix without checking it against the current estimate, so one bad fix can
  wreck the gyro bias estimate. It decided seed 9026. Found after the final run, disclosed in [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md), not fixed.
- **The model-error study** at levels 0 and 3 (`docs/EVALUATION.md`, A4 item 5). The headline is flown at level 1 only, so how the FDIR degrades with a
  worse-calibrated vehicle is not measured.
- **Ablations** (which FDIR check buys how much), a systematic failure analysis beyond the runs discussed in the results, and a replay viewer.
- **Response to "the ground cannot hear me".** The FDIR has none, which lost one development run (`s1010_multi1`).

## Layout
```
src/fdirsim/   sim/ (Basilisk truth, power, thermal)  devices/ (sensors/actuators -> raw frames)
               bridge/ (lockstep protocol, FSW process)  comms/ (CCSDS, link, ground, operator)
               faults/ (declarative fault injection)  analysis/ (realism gate)  run.py (closed loop)
fsw/           F Prime project: Os/Coop (deterministic cooperative OS layer), Components/*, Flight deployment
configs/       spacecraft, ground network, reference TLE        scenarios/  declarative YAML scenarios
tests/         unit, physics, codec, determinism and information-boundary tests      docs/   all documentation
```

## Reproduce
Requirements: Docker with roughly 4 GB free, and `uv` for host-side tests. Everything is pinned: `uv.lock`, F Prime v4.4.2 at a checked commit, and Basilisk 2.12.2 with its data files baked into the image.

```bash
make image
```
```bash
make fsw
```
```bash
make test-all
```
```bash
make run SCENARIO=scenarios/nominal_1day.yaml
```

Realism gate evidence (writes `docs/gate/*`):
```bash
uv run python -m fdirsim.analysis.gate_orbit
```
```bash
uv run python -m fdirsim.analysis.gate_power
```
```bash
docker run --rm -v $PWD:/repo -w /repo cubesat-fdir:dev python -m fdirsim.analysis.gate_detumble
```
```bash
docker run --rm -v $PWD:/repo -w /repo cubesat-fdir:dev python -m fdirsim.analysis.gate_runs
```

Final FDIR comparison (about 14 h on an 11-core laptop; resumes if interrupted):
```bash
docker run --rm -v $PWD:/repo -w /repo cubesat-fdir:dev bash scripts/campaign_v2.sh heldout
```

Fast host tests (no flight binary needed):
```bash
make test-host
```

## Key documents
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): design, with a glossary of space terms.
- [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md): the final comparison and its limits.
- [docs/PHASE2_DESIGN.md](docs/PHASE2_DESIGN.md): what the FDIR checks, what it may do, and its weaknesses.
- [docs/EVALUATION.md](docs/EVALUATION.md): metrics and comparison rules, fixed in advance.
- [docs/FIDELITY_LEDGER.md](docs/FIDELITY_LEDGER.md): every modeled effect, its approximations, and its gaps.
- [docs/realism_report.md](docs/realism_report.md): gate (a)–(g) evidence.
- [docs/DEVICE_FRAMES.md](docs/DEVICE_FRAMES.md): byte-level simulator ⇄ FSW interface.
- [docs/ENVIRONMENT_AUDIT.md](docs/ENVIRONMENT_AUDIT.md): toolchain audit and the F Prime-on-macOS finding.
