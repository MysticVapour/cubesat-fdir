# Phase 0 plan — realistic testbed

Status: **draft for review** (2026-11-29). Order is chosen to retire the biggest risk (deterministic F Prime in the loop) early, before investing in physics detail. Each milestone ends with passing tests and a commit. Gate items (a)–(g) from the brief are tagged where their evidence gets produced.

## M0.0 — Repo skeleton and reproducibility (small)
- `pyproject.toml` + `uv.lock` (Python 3.12, pinned bsk 2.12.2, skyfield, numpy, pandas, pyarrow, pydantic, pytest).
- One `Dockerfile` (Ubuntu 24.04 arm64/x86_64; Basilisk + pinned F Prime v4.4.x + Python env). SPICE kernels are fetched at image build, not at runtime, so runs don't depend on the network.
- `Makefile`: `make image`, `make fsw`, `make test`, `make gate`, `make run SCENARIO=…`.
- Scenario schema v0 + loader; seed tree (`SeedSequence`) utility.
- **Tests:** schema round-trip; seed-tree independence (adding a stream doesn't change others).

## M0.1 — Truth world, orbit and environment (medium)
- Basilisk sim: spherical-harmonic gravity, Sun/Moon third body, MSIS drag, faceted SRP, eclipse, WMM field. 6U mass/inertia/facet model (parameters cited in the ledger).
- Independent comparison against Skyfield/SGP4 using a public TLE of a real SSO satellite and a real ground station → **gate (a)** evidence: orbit period, eclipse fraction over several days, AOS/LOS (pass start/end) times over 3 days.
  - Proposed tolerances (to confirm with you): period within 0.1%, eclipse entry/exit within 30 s, pass AOS/LOS within 30 s over 72 h. These are loose on purpose: SGP4 is itself a ~1 km-class model, and drag uncertainty dominates along-track error.
- Detumble physics prerequisite: magnetic field + MTQ effector working open-loop.
- **Tests:** energy/angular-momentum conservation with perturbations off; integrator step convergence (50 Hz vs 100 Hz); Skyfield comparison script.

## M0.2 — Lockstep F Prime spike (medium, highest risk, done early on purpose)
- Minimal F Prime deployment: `SimTickDriver`, one rate group, one dummy sensor driver, one telemetry channel, one actuator output.
- Python bridge: Unix socket, `TICK`/`DONE` protocol, launches/kills the FSW process, hardware watchdog.
- Prove: (1) single-threaded deterministic execution; (2) determinism with FSW in the loop (two runs → identical hashes, a partial **gate (g)**); (3) measured round-trip overhead per tick and simulated-time/wall-time ratio for one orbit.
- **Decision point:** if determinism or speed is unacceptable, I stop and bring you options before continuing.

## M0.3 — Devices, power, thermal (large)
- Device models per ARCHITECTURE §5, emitting raw `DeviceFrame`s, including the custom star tracker (exclusion cones, slew-rate limit, reacquisition) and magnetometer corruption while magnetorquers fire.
- Custom `LiIonBattery`, `ThermalNetwork`, `LoadModel`, residual dipole torque.
- Information-boundary static check + taint test (ARCHITECTURE §3).
- **Gate (b):** power balance closure. ∫(P_in − P_out − losses) dt = ΔE_battery over ≥3 orbits in each mode, with residual reported; target |residual| < 0.5% of throughput (to confirm).
- **Tests:** per-device statistics (noise std, bias-walk Allan-deviation slope, quantization step) checked against configured values; battery vs reference discharge curve shape; thermal node steady-state vs hand calculation.

## M0.4 — Flight software apps (large)
- Device drivers, simple attitude determination, B-dot detumble, sun-safe, 3-axis pointing, momentum management, `ModeManager`, `PowerManager`, `ThermalControl`, `LimitMonitor` + `CmdSequencer` safe-mode sequence, health, watchdog petting, `ResourceMonitor` with CPU/memory budgets per component.
- **Gate (c):** detumble from a realistic initial rate (proposed 10 °/s per axis worst case, swept over seeds) to < 0.5 °/s; time compared to published B-dot results (reference in ledger) and to an analytic order-of-magnitude estimate.
- **Gate (d):** wheel saturation under a constant disturbance, desaturation by magnetorquers with momentum trending down. Star tracker outage → attitude-error growth consistent with gyro bias walk (compared to the analytic √t / linear-drift envelope).
- **Tests:** mode transition table coverage; limit checker persistence logic; sequencer safe-mode end state.

## M0.5 — Comms and ground (large)
- CCSDS Space Packets (APID, sequence count, time code, CRC) in TM/TC transfer frames, using F Prime's CCSDS components where they fit **[verify]**; Python codec on the ground side.
- Recorder with finite capacity and real-time vs recorded TM; dump during passes.
- Link channel (elevation-dependent rate, frame erasure, bit errors, light-time), 3–4 stations, contact computation, booking lead time and shared-station conflicts, weather/outage.
- Uplink: immediate and time-tagged commands, sequence counters, rejection of malformed/out-of-order commands, on-board clock drift and ground correction.
- Operator model (response-time distribution, shifts, bounded by contacts).
- **Gate (e):** per-pass downlink volume vs telemetry generation, showing both a balanced configuration and one where the recorder demonstrably overflows (and what the overflow policy drops).
- **Tests:** packet/frame codec round-trip and CRC failure detection; sequence-gap detection; contact list vs Skyfield for the same stations.

## M0.6 — Fault library (medium)
- All faults from the brief as declarative types: RW friction/stuck/fail, gyro bias jump/dropout, star tracker blind/outage, sun sensor fail, solar array degradation/partial deploy, battery cell fail/capacity loss, heater stuck on/off, magnetometer fault, OBC reset, SEU bit flip, transmitter degradation, bad/malformed uplink. Random timing/duration/severity, intermittent and cascading, and multi-fault scenarios.
- **Tests:** each fault produces its intended physical/device effect and nothing else (a diff against a no-fault twin run with the same seed).

## M0.7 — Realism gate report
- `docs/realism_report.md` with gate (a)–(g) evidence: plots plus the numbers, every one from a committed run with its manifest. Finished fidelity ledger (**gate f**). Full determinism test across the whole stack with faults and comms active (**gate g**).
- **Stop for your review.** No Phase 1 work before your go-ahead.

## Things I need from you (now or at the relevant milestone)
1. Confirm or change the proposed gate tolerances (M0.1, M0.3, M0.4).
2. Reference satellite for gate (a): I propose picking a currently tracked 6U-class SSO CubeSat with a fresh public TLE at M0.1 time, plus a real station (e.g. Svalbard, which sees nearly every polar pass). Let me know if you have a preference.
3. Radio band assumption: S-band downlink (rate steps by elevation) + S-band or UHF uplink, both configurable.
