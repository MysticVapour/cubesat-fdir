# Architecture — CubeSat FDIR testbed

Status: **as built at the end of Phase 0** (2026-11-30). This was first written as a plan. The **[verify]** items have been resolved, and the notes marked *As built* record where reality differed.

## 0. Plain-language glossary (terms used below)

| Term | Meaning |
|---|---|
| **FDIR** | Fault Detection, Isolation and Recovery. Noticing something is broken, working out *what* is broken, and doing something safe about it. |
| **Safe mode** | A minimal survival configuration: point the solar panels at the Sun, shut off non-essential loads, wait for the ground. Safe, but no science gets done. |
| **Flight software (FSW)** | The code running on the satellite's own computer (the **OBC**, on-board computer). |
| **Truth / ground truth** | The simulator's exact internal state (true attitude, true battery charge, …). A real satellite never knows these, only noisy measurements of them. |
| **Attitude** | Which way the spacecraft is pointing (its orientation in space). |
| **Reaction wheel (RW)** | A spinning flywheel. Speeding it up or slowing it down twists the spacecraft the opposite way. The wheels gradually soak up momentum from disturbances, and eventually hit max speed (**saturation**). |
| **Magnetorquer (MTQ)** | An electromagnet that pushes against Earth's magnetic field to create a small torque. Used to dump wheel momentum (**desaturation**) and to stop an initial tumble (**detumble**). |
| **Star tracker** | A camera that recognises star patterns and reports attitude very precisely. It is blinded when the Sun, Earth or Moon is near its field of view, and fails if the spacecraft rotates too fast. |
| **Gyro / IMU** | Measures rotation rate. Its error (**bias**) slowly drifts over time. |
| **Sun sensor, magnetometer** | Measure the Sun direction and the local magnetic field. Coarse but robust. |
| **Eclipse** | The part of each orbit spent in Earth's shadow. No solar power then. |
| **SSO (sun-synchronous orbit)** | A near-polar low orbit whose plane keeps a fixed angle to the Sun all year. Typical for Earth-observing CubeSats. |
| **LEO** | Low Earth orbit, roughly 300–1000 km altitude, about 95-minute orbits. |
| **Contact / pass** | A window when the satellite is above a ground station's horizon (above its **elevation mask**, e.g. 10°) and can talk to it. In LEO a pass lasts about 5–12 minutes, with hours between passes. |
| **Telemetry (TM) / telecommand (TC)** | Data down from the satellite / commands up to it. |
| **Housekeeping (HK) telemetry** | Periodic health data (voltages, temperatures, modes). |
| **CCSDS** | The international standards body for space data formats. A **Space Packet** is its standard message: a 6-byte header with an **APID** (which app it belongs to), a sequence count, and a length. Packets ride inside fixed-size **transfer frames** protected by error-checking codes (**CRC**). |
| **Store-and-forward / recorder** | The satellite records telemetry to memory between passes and dumps it during the next pass. |
| **Light-time** | Radio signals travel at the speed of light: negligible in LEO, about 1.28 s one way to the Moon. |
| **Rate group** | A set of software tasks run together at a fixed rate (e.g. every 0.1 s = 10 Hz). |
| **Software bus** | A publish/subscribe message system that lets flight apps talk without calling each other directly. |
| **Watchdog** | A hardware timer that resets the computer if the software stops "petting" it, which catches hung software. |
| **SEU (single-event upset)** | A radiation particle flips a bit in memory. |
| **EKF** | Extended Kalman filter: an estimator that blends a model with noisy measurements. Its **innovations** (measurement minus prediction) are a classic fault signal. |

## 1. Big picture

Three separately-running pieces, and **only bytes cross between them**:

```
 ┌───────────────────────── SIM HOST PROCESS (Python) ────────────────────────────┐
 │                                                                                │
 │  TRUTH WORLD (Basilisk)            DEVICE LAYER                 GROUND SEGMENT │
 │  orbit, attitude, environment ──►  sensor models ──► raw device               │
 │  power/thermal physics             (noise, bias, quantize,   frames ─┐         │
 │  fault injector (edits models)     rate, outages)                    │         │
 │          ▲                                                           │         │
 │          │ actuator commands       actuator models ◄── raw command ◄─┤         │
 │          │ (torque/dipole/switch)  (limits, friction)    frames      │         │
 │                                                                      │         │
 │  RF LINK CHANNEL (contacts, frame loss, BER, light-time) ◄──────────►│ Ground  │
 │                                                                      │ stations│
 │  LOCKSTEP CLOCK: owns sim time, ticks FSW, records everything        │ operator│
 └──────────────────────────────────────┬───────────────────────────────┴─────────┘
                                        │ Unix socket: tick + device bytes ONLY
 ┌──────────────────────────────────────▼─────────────────────────────────────────┐
 │  FLIGHT SOFTWARE PROCESS (F Prime C++ binary, Linux, in Docker)                │
 │  device drivers ─► attitude determination ─► control ─► actuator drivers      │
 │  mode manager · limit checker · stored sequences · health · recorder · FDIR    │
 │  CCSDS framer/deframer ─► "radio" device                                       │
 └────────────────────────────────────────────────────────────────────────────────┘
```

### 1.1 Why F Prime (decision record, short)
- **F Prime** (NASA/JPL, used on the Ingenuity Mars helicopter and many CubeSats) builds and runs in our Linux container. Measured: framework build 29 s, deployment build 14 s, binary runs; see `ENVIRONMENT_AUDIT.md`. It provides components with typed ports, active/passive/queued components, rate groups, an event and telemetry system, a command dispatcher, a command sequencer, a parameter database, health pinging, and, in v4, CCSDS framing components **[verify]**.
- **cFS** (NASA Goddard) is equally real but Linux-first and heavier to stand up. Its classic Limit Checker and Stored Command apps are a closer match to the baseline we need, but F Prime's `CmdSequencer` covers stored commands, and a limit checker is a small custom component.
- **Cost of choosing either over a Python reimplementation:** a C++↔Python process boundary every tick, and harder determinism. We accept that because the process boundary *is* the information-hiding enforcement (§3).

## 2. Time and determinism

Real F Prime runs on wall-clock time with OS threads. That is non-deterministic, so we take control of time:

1. **The sim host owns time.** A `SimTickDriver` F Prime component replaces the Linux timer. Every base tick, the host sends `TICK(t_obc, device_bytes…)` and blocks until FSW replies `DONE(actuator_bytes…, cpu_stats)`. The FSW never reads the wall clock.
2. **Single-threaded execution inside FSW.** *As built:* F Prime v4.4's `ActiveComponentBase` already supports cooperative tasks: it uses a non-blocking state machine when `Os::Task::isCooperative()` is true. `fsw/Os/Coop` supplies three pieces:
   - a thread-less `Os::Task`;
   - a sim-time `Os::RawTime`, so framework timing telemetry is deterministic;
   - a `Scheduler` registered as F Prime's Task/Queue registry, which runs task slices round-robin in registration order until every task-owned queue is empty.

   Stock active components (command dispatcher, event logger, TlmChan, ComQueue, CmdSequencer, …) run **unmodified**. Measured cost is about 45 µs per tick for the lockstep round trip. Two independent 6000-tick runs were byte-identical.
3. **Rates.** Dynamics integration at 50 Hz (fine enough for wheel dynamics at our torque levels; to be checked by a convergence test). FSW base tick at 10 Hz. Rate groups: **10 Hz** (sensors, attitude control), **1 Hz** (mode manager, limit checks, power, HK telemetry), **0.1 Hz** (thermal control, recorder management). Sensors have their own update rates and sample-and-hold between updates.
4. **On-board clock ≠ truth clock.** FSW sees `t_obc = t_true + offset + drift·t + jitter`, which ground can correct by command.
5. **Seeding.** One scenario seed → `numpy.random.SeedSequence` spawns independent child streams per subsystem (each sensor, fault injector, link channel, weather, operator). Adding a new noise source cannot shift the random draws of existing ones.
6. **Determinism test:** same scenario + seed → byte-identical recorded truth, FSW telemetry, and ground logs (SHA-256 compared).

## 3. Information boundary (FSW never sees truth): how it is enforced

This is enforced structurally, not by convention:

1. **Process boundary.** FSW is a separate binary. Its only input is the socket, and the socket protocol only has message types for device frames (gyro packet, star tracker packet, …), tick, and radio bytes. There is no message type that could carry truth.
2. **Device layer is the only writer to the socket.** Device models read truth (they must, to produce a measurement) and emit *raw device frames*: integer counts, status flags, timestamps from the device's own clock, exactly like real hardware. The bridge encoder accepts only `DeviceFrame` objects, not Basilisk messages.
3. **Static checks** (*as built*). The bridge encoder accepts only `DeviceFrame` payloads with input device IDs. A test scans the source and fails if anything outside `devices/`, `bridge/` or `comms/` constructs a `DeviceFrame`. It caught two violations during development: SEU injection and the null radio.
4. **Replay test** (*as built*, stronger than the planned taint test). Record every byte handed to FSW in a closed-loop run, then feed exactly those bytes to a fresh FSW process with no simulator behind it. All actuator commands and downlinked frames must be identical (`tests/test_information_boundary.py`, passing). FSW behavior is therefore a pure function of its device inputs.
5. **The ground segment is equally blind.** The operator model only sees decoded downlink packets that survived the link channel, never truth and never FSW memory.
6. **EGSE tap.** A test-harness copy of FSW telemetry and events (the "umbilical" a satellite has on the ground) feeds the *analysis* log only. It flows FSW → host and is never shown to the ground or operator model.

## 4. Truth world (Basilisk)

Reuse Basilisk modules wherever they exist (all verified to import, see audit):
- **Orbit:** spherical-harmonic Earth gravity (for J2, which is what makes SSO work), Sun/Moon third-body gravity via SPICE, atmospheric drag (MSIS density, faceted drag), solar radiation pressure (faceted SRP).
- **Attitude:** rigid hub plus reaction wheel state effectors (with friction and torque/speed limits), gravity-gradient torque, drag/SRP torques. Residual magnetic dipole torque (m × B) via `extForceTorque` (custom, small).
- **Environment:** eclipse with penumbra, WMM magnetic field, Earth albedo/IR (`earthRadiationModel`) **[verify]** whether it feeds sun sensors.
- **Power:** solar panels (one Basilisk `simpleSolarPanel` per facet/deployable wing, with degradation applied through efficiency) feed a **custom battery** (see below). Loads come from a **custom per-mode load table** plus native RW power.
- **Custom physics modules:**
  - `LiIonBattery`: equivalent-circuit model (open-circuit voltage as a function of charge and temperature, series resistance plus one RC pair), temperature-dependent capacity and resistance, cycle/calendar capacity fade, cell-failure fault. Bus voltage = terminal voltage. Replaces `simpleBattery`, which is only a charge counter.
  - `ThermalNetwork`: a handful of lumped nodes (structure, battery, OBC, wheels, panels), radiative and conductive couplings, absorbed solar/albedo/IR, internal dissipation, heaters with thermostat. Deliberately coarse, and documented as such.
  - `LoadModel`: power draw per component per mode, plus heater and transmitter loads.

## 5. Device layer (sensor/actuator realism)

| Device | Basis | Added on top |
|---|---|---|
| Gyro | `imuSensor` (noise, bias walk, LSB quantization, saturation) | own update rate, timestamping, dropout/bias-jump faults |
| Star tracker | `starTracker` (noise) | **custom:** Sun/Earth/Moon exclusion cones, max slew rate for a valid solution, acquisition time after loss, update rate, quaternion quantization, validity flag |
| Sun sensors | `coarseSunSensor` | albedo contamination, per-head failure |
| Magnetometer | `magnetometer` (noise, bias, scale, saturation, *built-in stuck/spike fault states*) | magnetorquer-on corruption (FSW must duty-cycle) |
| Reaction wheels | RW effector | tachometer quantization, friction-growth/stuck faults |
| Magnetorquers | `MtbEffector` | dipole quantization, max dipole |
| Power/thermal sensors | custom | ADC quantization, sample rate |
| Radio | custom | TX power state, degradation fault |

## 6. Flight software (F Prime deployment)

Components (★ = custom, ◆ = stock F Prime used as-is or configured):

- ◆ Command dispatcher, event logger, telemetry channelizer, parameter DB, `CmdSequencer` (stored safe-mode and recovery sequences), health (ping-based liveness of each component), rate group driver and rate groups.
- ★ `SimTickDriver` (time source), ★ device driver components (decode raw frames, apply calibration).
- ★ `AttitudeDetermination` (start simple: star tracker when valid, else gyro propagation corrected by sun sensor + magnetometer; full EKF comes in Phase 2), ★ `AttitudeControl` (B-dot detumble, sun-safe pointing, 3-axis MRP feedback, wheel momentum management with magnetorquers). Where licensing and dependencies allow, port Basilisk's portable C FSW algorithms (`mrpFeedback`, `sunSafePoint`, `mtbMomentumManagement`) rather than rewriting them **[verify]**.
- ★ `ModeManager`: BOOT → DETUMBLE → SUN_ACQ/SAFE → NOMINAL ⇄ DOWNLINK, with guarded transitions.
- ★ `PowerManager`, ★ `ThermalControl` (heater thermostats in software).
- ★ `LimitMonitor`: the **baseline**. Per-channel red/yellow limits with persistence counts; on a red limit it triggers a `CmdSequencer` safe-mode sequence.
- ★ `DataRecorder`: the on-board store with finite capacity, priorities, and overwrite/stop policy. It splits real-time vs recorded TM.
- ◆/★ CCSDS framer and deframer, command authentication-lite (sequence counter + CRC + format checks; rejects malformed or out-of-order commands).
- ★ Watchdog petting. The hardware watchdog itself lives on the sim side and resets the FSW process if petting stops.
- ★ `ResourceMonitor`: per-component execution time per tick and static memory footprint, compared to budgets. **Caveat:** timings measured on a desktop CPU are scaled by a fixed factor to a representative CubeSat OBC class. That is a crude approximation and is labeled as one in the ledger.
- ★ `Recorder`: HK ring and science partition; real-time forwarding and paced playback (see §7).
- ★ `UplinkGate`: per-APID sequence check (a simplified COP-1 receiver, FARM) that rejects replayed or out-of-order commands. Stock F Prime only *warns* on sequence-count mismatches.
- ◆ `ComSplitter` ×2: EGSE tap of telemetry and events.
- Phase 2 only: ★ `Fdir` component(s), which must sit behind the same command-authority rules and fall back to `LimitMonitor` behavior.

*As built:* time-tagged commands are absolute-time CmdSequencer sequences, built on the ground (byte-identical to `fprime-seqgen`), uplinked through stock FileUplink, and started with `CS_RUN`. On-board clock error therefore becomes command-timing error, as on a real mission.

**OBC reset fault:** the sim kills and restarts the FSW process. RAM is lost; the parameter DB and a "non-volatile" recorder partition persist via files. **SEU fault:** a test-build-only port flips a chosen bit in a registered memory region (parameters, controller gains, telemetry buffers). This is a targeted emulation, not a full-memory radiation model, and the ledger says so.

## 7. Communications and ground segment (Python, sim side)

- **Link channel:** given a contact, computes slant range → free-space loss → Eb/N0 → selects a data-rate step, then applies frame erasure / bit errors at the resulting error rate, plus light-time delay. Outside contacts nothing passes. Basilisk's `linkBudget` module is a candidate to reuse **[verify]**.
- **Ground stations:** 3–4 configurable sites (lat/lon/alt, elevation mask, antenna, availability). Contacts come from the propagated *truth* orbit (physics decides when radio can physically pass; this is not information given to FSW).
- **Network scheduler:** stations are shared with other "customers" (a random background booking load). Passes must be booked a configurable lead time ahead; conflicts mean lost passes. Weather/outage is random per pass.
- **Ground software:** decodes frames/packets with the F Prime dictionary (using fprime-gds Python libraries headlessly **[verify]**), tracks the latest known state, and shows anomalies only once their telemetry has actually come down.
- **Operator model:** a stochastic response-time distribution (time from anomaly visible on the ground → decision → command queued), dependent on staffing shifts, bounded by the next uplink opportunity. It sends commands immediately (if in contact) or time-tagged for later execution.
- **Clock drift and correction:** ground estimates on-board clock offset from timestamps and can uplink corrections.

## 8. Fault injection

Declarative YAML in `scenarios/`. Each fault has a target, type, onset (fixed or random distribution), duration (permanent / fixed / intermittent with on/off distributions), severity, and optional cascade triggers (e.g. "if battery temp < X then cell failure becomes likely"). Faults act **only on the physical world or device models** (e.g. raise wheel friction, blind a star tracker, flip a bit, corrupt an uplinked command). FSW is never told a fault exists. Ground truth of injected faults is logged separately for scoring.

## 9. Configuration, outputs and reproducibility

- `scenarios/*.yaml` validated against a schema (pydantic). It covers orbit, spacecraft, stations, link, operator, faults, duration and seed.
- Outputs per run: truth log, FSW telemetry (as received on the ground *and* as generated on board), events, contacts, fault log, all in Parquet with a run manifest (git SHA, image digest, scenario hash, seed).
- Pinned dependencies (`uv.lock`), pinned F Prime version, a single Dockerfile, and `make` targets for every reproduce command.

## 10. Cislunar / lunar-relay configuration: what changes (honest note)

Switching orbit config is not just a different light-time:
- **Magnetorquers don't work there.** Earth's field at lunar distance is roughly 10⁻⁵–10⁻⁶ of its LEO strength, so momentum dumping needs **thrusters** and a propellant model. That is an addition to the baseline actuator set and needs your sign-off when we get there.
- There is no useful magnetometer or atmosphere; the radiation environment is harsher (more SEUs); and coverage is a few large dishes (DSN-like) with longer contacts and lower data rates.
- Orbit dynamics need Earth + Moon + Sun gravity (Basilisk supports this); NRHO/halo-style orbits need a reference trajectory.
- The architecture keeps all of these configurable, but I recommend treating cislunar as a follow-on after the LEO gate passes.

## 11. Risks (ranked)

1. **Deterministic, tick-driven F Prime** (§2). If it can't be made clean, the fallback is a fully passive component topology driven by our own scheduler component. This is still F Prime, but less idiomatic.
2. **Speed of Monte Carlo with a socket round-trip every 0.1 s.** Not yet measured; it is measured in M0.2.
3. **Thermal and battery model credibility.** Both are lumped approximations with parameters from literature/datasheets, not from a specific flight unit.
4. **CPU budget realism.** Desktop timings scaled to a flight processor are a rough proxy.
5. **Disk:** 36 GB free.

## 12. Repository layout (target)

```
src/
  sim/          truth world wiring, custom physics (battery, thermal, loads, dipole)
  devices/      sensor & actuator models → raw device frames
  bridge/       socket protocol, lockstep clock, watchdog, process control
  comms/        CCSDS packets/frames, link channel, light-time
  ground/       stations, contacts, scheduler, ground software, operator model
  faults/       fault library + injector
  scenario/     schema + loader
  analysis/     gate checks, metrics, Monte Carlo harness (Phase 1)
fsw/            F Prime project (deployment + custom components, C++)
scenarios/      YAML scenarios
tests/          unit, physics-closure, determinism, information-boundary tests
docs/           ARCHITECTURE, PHASE0_PLAN, FIDELITY_LEDGER, realism_report, DECISIONS
docker/         Dockerfile(s)
```
