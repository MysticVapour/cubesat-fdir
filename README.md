# cubesat-fdir

A high-fidelity, closed-loop testbed for autonomous **FDIR** (fault detection, isolation and recovery) on a 6U CubeSat. FDIR means noticing something is broken, working out what, and doing something safe about it.

- The physical world, environment and spacecraft run in **Basilisk**.
- The flight software is real **NASA F Prime** code, run deterministically in lockstep with the simulator.
- The ground segment sees only delayed, partial telemetry that survived the radio link.

**Status: Phase 0 (realism testbed) complete, waiting for review at the realism gate.** See [docs/realism_report.md](docs/realism_report.md). Phase 1 (baseline evaluation harness) has not started.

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

Fast host tests (no flight binary needed):
```bash
make test-host
```

## Key documents
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): design, with a glossary of space terms.
- [docs/FIDELITY_LEDGER.md](docs/FIDELITY_LEDGER.md): every modeled effect, its approximations, and its gaps.
- [docs/realism_report.md](docs/realism_report.md): gate (a)–(g) evidence.
- [docs/DEVICE_FRAMES.md](docs/DEVICE_FRAMES.md): byte-level simulator ⇄ FSW interface.
- [docs/ENVIRONMENT_AUDIT.md](docs/ENVIRONMENT_AUDIT.md): toolchain audit and the F Prime-on-macOS finding.
