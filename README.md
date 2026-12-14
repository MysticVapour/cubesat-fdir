# cubesat-fdir

A high-fidelity, closed-loop testbed for autonomous **FDIR** (fault detection, isolation and recovery) on a 6U CubeSat. FDIR means noticing something is broken, working out what, and doing something safe about it.

- The physical world, environment and spacecraft run in **Basilisk**.
- The flight software is real **NASA F Prime** code, run deterministically in lockstep with the simulator.
- The ground segment sees only delayed, partial telemetry that survived the radio link.

**Status: Phase 2 (autonomous FDIR) complete.** Phase 3 (model-error sensitivity, ablations, replay UI) has not started.

> **Known defect, found 2026-12-13: these results were flown with almost no wheel friction.** The simulator silently dropped the dry
> (Coulomb) bearing friction that the fidelity ledger documents, so wheels had about one sixth of the intended drag at 1000 rpm.
> With the documented friction, 2 h bench runs show the FDIR falsely declaring a healthy wheel faulty within a minute of boot, and then being
> unable to handle a real wheel failure. The numbers are what was measured, but they do **not** hold for the documented vehicle.
> See `docs/EVALUATION.md`, erratum E1.

## Result so far
Both systems flew the same 210 simulated days (180 with faults) that were not used for design. 95 % intervals in brackets.

| | Baseline (limit check, then safe mode) | FDIR |
|---|---|---|
| Science time lost | 19.6 % [15.9, 23.3] | 3.6 % [2.6, 4.7] |
| Missions lost | 13 of 180 | 2 of 180 |
| Faults detected on board | 45 % | 80 % |
| False fault declarations | n/a | 0 in 210 days |

Most of the survival gain comes from one fault type (frozen star tracker), and the on-board model matches the simulator closely, which flatters the FDIR. Details and
limits: [docs/PHASE2_RESULTS.md](docs/PHASE2_RESULTS.md).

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

Held-out FDIR comparison (about 13 h on an 11-core laptop; resumes if interrupted):
```bash
docker run --rm -v $PWD:/repo -w /repo cubesat-fdir:dev bash scripts/heldout.sh
```

Fast host tests (no flight binary needed):
```bash
make test-host
```

## Key documents
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): design, with a glossary of space terms.
- [docs/PHASE2_DESIGN.md](docs/PHASE2_DESIGN.md): what the FDIR checks, what it may do, and its weaknesses.
- [docs/EVALUATION.md](docs/EVALUATION.md): metrics and comparison rules, fixed in advance.
- [docs/FIDELITY_LEDGER.md](docs/FIDELITY_LEDGER.md): every modeled effect, its approximations, and its gaps.
- [docs/realism_report.md](docs/realism_report.md): gate (a)–(g) evidence.
- [docs/DEVICE_FRAMES.md](docs/DEVICE_FRAMES.md): byte-level simulator ⇄ FSW interface.
- [docs/ENVIRONMENT_AUDIT.md](docs/ENVIRONMENT_AUDIT.md): toolchain audit and the F Prime-on-macOS finding.
