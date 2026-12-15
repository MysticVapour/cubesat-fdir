# Fidelity ledger

Status: **Phase 0, realism-gate version (2026-11-30).** This file lists every modeled effect: how it is modeled, where its parameters come from, and what is knowingly approximated or missing. Gate item (f).

**Source:** **N** = native Basilisk module · **C** = custom code (ours) · **F** = stock F Prime · **N+C** = native plus our extension.
**Status:** implemented → tested (unit test) → gate-verified (evidence in `docs/realism_report.md`).
**Parameter tags** (from `configs/`): **[BSK]** Basilisk preset (itself from a vendor sheet); **[CDS]** CubeSat Design Specification; **[ASSUMED]** an engineering assumption typical of the class, *not* from a specific flight unit. Most parameters are [ASSUMED]; that is the main limitation of this testbed.

## Orbit and environment
| Effect | Model | Src | Parameters / reference | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Earth gravity incl. J2 | Spherical harmonics 8×8 | N | GGM03S (Basilisk support data) | Truncated field; no tides | gate-verified (a) |
| Sun/Moon gravity, ephemerides | Point masses, SPICE | N | JPL DE430, NAIF LSK/PCK | none material for LEO | gate-verified (a) |
| Drag | NRLMSISE-00 density + 10-facet drag | N | Picone et al. 2002; Cd 2.2 [ASSUMED]; **constant** F10.7 = 150, Ap = 15 | No space-weather variation; facet shadowing ignored; density model error is tens of % | gate-verified (a) |
| Solar radiation pressure | Faceted SRP with eclipse | N | specular 0.1, diffuse 0.3 [ASSUMED] | | implemented |
| Eclipse | Conical umbra/penumbra | N | | Spherical Earth, no refraction | gate-verified (a) |
| Magnetic field | WMM2025 | N | NOAA/BGS WMM2025 | Main field only | implemented |
| Earth albedo (sensors, thermal) | Uniform albedo 0.30 × flat-plate view factor × cos(solar zenith at sub-satellite point) | C | [ASSUMED] | Crude: no cloud map, no geometry integration (Basilisk's albedo module exists but is unused) | implemented |
| Earth IR (thermal) | 237 W/m² × view factor | C | [ASSUMED] | | implemented |
| Ground-station geometry | Basilisk `groundLocation` at WGS84 positions | N+C | approximate public site coordinates | Elevation uses geocentric "up" (≤0.2° from geodetic); flat 10° mask, no terrain | gate-verified (a) |
| Light time | range / c, plus configurable one-way delay | C | c = 299 792 458 m/s | | implemented |

## Attitude dynamics, actuators, disturbances
| Effect | Model | Src | Parameters / reference | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Rigid-body dynamics | Hub + wheel state effectors, RK4 at 50 Hz | N | 10 kg [ASSUMED, below CDS 12 kg]; inertia from uniform box + two wing plates | Rigid: no flexible panels; wings fixed in deployed geometry even if the deployment fault is active | tested (step convergence 50 vs 100 Hz) |
| Reaction wheels | 4 × RWP015 in a pyramid; torque/speed limits; Coulomb + viscous friction | N | [BSK] 15 mNms, 4 mN·m, 6000 rpm, Coulomb 5×10⁻⁵ N·m; viscous 1×10⁻⁷ [ASSUMED] | No jitter or imbalance. `rwFactory.create()` zeroes Coulomb friction unless `useRWfriction=True`; fixed 2026-12-13 (EVALUATION.md, E1) and now tested by coast-down. Dry friction is discontinuous at zero speed: a stopped wheel creeps by < 0.2 rpm, worth ~3×10⁻⁴ °/s of body rate at 50 Hz, below the gyro bias walk | gate-verified (d), re-run |
| Seized wheel (fault) | Coulomb friction raised to 6 mN·m (above motor authority) | N+C | | Basilisk's friction handling near zero speed parks the wheel at ~8 rpm, not exactly 0; friction ≥ 20 mN·m misbehaves numerically, hence this value | tested |
| Gravity gradient | Native | N | | | implemented |
| Residual magnetic dipole | m × B through external torque, updated at 10 Hz | C | (5, −3, 8) mA·m² [ASSUMED] | Constant dipole | implemented |
| Magnetorquers | Dipole × B, 0.2 A·m² max, 8-bit quantization, 7/10 duty cycle | N+C | [ASSUMED] | No hysteresis or core saturation | gate-verified (c) |
| Constant disturbance (test knob only) | Body-fixed torque | C | gate (d) uses 2×10⁻⁶ N·m | Test stimulus, not a physical model | — |

## Sensors (all produce raw device frames; see `docs/DEVICE_FRAMES.md`)
| Effect | Model | Src | Parameters | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Gyro | Farrenkopf: white angle random walk + bounded bias random walk + turn-on bias, scale-factor fault, 0.005 °/s LSB, ±400 °/s | C | ARW 0.3 °/√h, bias walk 3 °/h/√h [ASSUMED mid-grade MEMS] | No temperature-dependent bias, no g-sensitivity. Basilisk's IMU lumps noise into one bounded walk, hence custom | tested (ARW std, √t growth) |
| Star tracker | Noise 6″ cross / 40″ roll; Sun 45°, Earth-limb 25°, Moon 15° exclusion; 2 °/s slew limit; 8 s reacquisition; int32 quaternion | C | [ASSUMED, CubeSat tracker class] | Binary valid/invalid, no graceful degradation near limits, no stray light | gate-verified (d) |
| Frozen star tracker (fault) | Repeats its last emitted frame (status and quaternion) with fresh time tags | C | | If it freezes while reporting "no solution", it keeps reporting that (D26) | tested |
| Sun sensors | 6 cosine heads, 80° FOV, 1 % noise, 12-bit, albedo contamination | C | [ASSUMED] | Basilisk CSS exists; custom chosen for the common fault framework | implemented |
| Magnetometer | Noise 100 nT, bias, 13 nT LSB, ±100 µT, MTQ coupling 20 µT per A·m² | C | [ASSUMED] | FSW reads it only at the end of the MTQ-off window | implemented |
| Wheel tachometers | 1 rpm quantization, failure flags | C | | | implemented |
| EPS / thermal housekeeping | 12-bit ADC, 1 Hz, noise 1 LSB; thermistors 0.2 °C noise, 0.1 °C LSB | C | [ASSUMED] | | implemented |
| GPS | 8 m / 0.1 m/s noise, 1 Hz, fix flag | C | [ASSUMED] | No outage geometry; OBC clock is *not* disciplined to GPS time | implemented |
| Sample-and-hold, update rates | Device-specific rates; FSW sees frame age | C | | No bus arbitration delays | implemented |

## Power and thermal
| Effect | Model | Src | Parameters | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Solar arrays | Per panel: cosine × η(T) × packing × degradation × shadow; MPPT 92 % | C | η 29.5 % BOL [ASSUMED triple-junction GaAs], −0.22 %/°C | No string-level shadowing; no albedo onto arrays | gate-verified (b) |
| Battery | 2S4P, 1-RC equivalent circuit, OCV(SOC) table, Arrhenius R(T), coulombic efficiency, calendar + cycle fade, cell failure | C | Model structure after Plett, *Battery Management Systems* vol. 1; cell values [ASSUMED 18650 class] | Lumped pack, no balancing; cold-capacity loss emerges from R(T) only | gate-verified (b), tested (cold delivers less) |
| Bus, loads, DC-DC | Unregulated battery bus, constant 88 % DC-DC; per-component load table per switch state | C | [ASSUMED] | | gate-verified (b) |
| EPS under-voltage lockout | Hardware UVLO at 3.0 V/cell, recovery 3.6 V/cell; unpowers OBC and loads | C | [ASSUMED] | | implemented |
| Thermal | 6 lumped nodes, radiation/absorption per facet, conductive couplings, internal dissipation, heater | C | **Body finish α 0.35 / ε 0.25 was chosen as a thermal design parameter** so the body stays in a typical band | **Coarse**: trends and heater duty, not absolute temperatures to a few °C. The first draft (α 0.55 / ε 0.80) ran the body to −40 °C in nominal mode | gate-verified (b) temperature ranges |

## Flight computer and flight software
| Effect | Model | Src | Parameters | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Flight software framework | F Prime v4.4.2, stock CdhCore / CCSDS / FileHandling / CmdSequencer plus custom components | F+C | | Runs on a desktop CPU in Linux Docker, not flight hardware | gate-verified (g) |
| Scheduling | Cooperative OSAL (`fsw/Os/Coop`): thread-less tasks dispatched round-robin until all queues are idle, every 10 Hz tick; sim-time `RawTime` | C | rate groups 10 / 1 / 0.1 Hz | No preemption, interrupt latency or priority effects: execution is a sequential sweep | gate-verified (g) |
| CPU and memory budget | Per-task thread CPU time measured each tick and logged on the host (not telemetry) | C | scale factor 25× to a CubeSat OBC [ASSUMED] | **Crude proxy** | implemented |
| OBC reset / watchdog / UVLO | FSW process killed; 20 s boot; parameter DB and sequences persist as files | C | watchdog 5 s [ASSUMED] | **Recorder is RAM-backed** and loses data on reset (real recorders are often flash) | implemented |
| SEU | One bit flipped in a registered region: ADCS gains, EPS config, limit table | C | | Targeted emulation, not a full-memory radiation model; no latch-up | implemented |
| On-board clock | offset 0.35 s + 8 ppm drift; ground-commanded `CLOCK_ADJUST` | C | [ASSUMED] | Linear drift, no temperature dependence | implemented |
| On-board frames | J2000 ↔ Earth-fixed via GMST + IAU-1976 precession | C | | No nutation (≤ ~17″) or polar motion | implemented |
| ADCS control | B-dot; sun-safe PD (≈10–14° CSS/albedo-limited); nadir MRP PID with ω×(Iω+H_w) feed-forward and anti-windup; pyramid pseudo-inverse allocation; nominal bearing-friction feed-forward and damping of the zero-torque wheel mode; no wheel reconfiguration | C | gains in `Adcs.hpp` | Wheel drive modeled as pure torque mode (friction is compensated by software, with the nominal bearing value) | gate-verified (c, d) |
| Baseline FDIR | Limit table → stored safe sequence (CmdSequencer); returning to nominal needs a ground command | C+F | Limits in `fsw/Flight/Top/FlightTopology.cpp` | Classical by design; no wheel reconfiguration | implemented |
| Phase 2 FDIR (optional, `fdir: true`) | Analytic redundancy + 1 Hz supervisor, see `docs/PHASE2_DESIGN.md` | C | WMM2025 degree 8, low-precision Sun, cylindrical-type shadow test on board | **On-board inertia, wheel and array parameters match the simulator's values**, which flatters the checks; solar check sees available, not extracted, array power | implemented; closed-loop tests |

## Communications and ground
| Effect | Model | Src | Parameters | Approximations and gaps | Status |
|---|---|---|---|---|---|
| Packets and frames | CCSDS Space Packets; TM frames (1024 B, FECF), TC frames (CRC) via stock F Prime `Svc.Ccsds`; ground codec in Python | F+C | CCSDS 133.0-B, 132.0-B, 232.0-B | Channel coding not bit-exact: a post-decoding frame-error "waterfall" is used | tested |
| Uplink validation | TC CRC/length/SCID (stock); per-APID sequence gate (simplified COP-1 FARM, window 64, rejects replays) | F+C | | No retransmission (no full COP-1), no authentication/encryption | tested |
| Store-and-forward | 16 MiB HK ring (overwrite oldest) + 48 MiB science partition (overflow counted); real-time + playback paced by modem free space | C | [ASSUMED] | **Science content is synthetic filler; only the volume is modeled.** Real-time and played-back HK both go down (duplicates). Playback is capped at about 1.5 Mbps by on-board queue sizing (40 packets per tick, D23). HK is recorded every 10 s | gate-verified (e) |
| Link budget, adaptive rate | FSPL, antenna pattern (6 dBi, Gaussian lobe), atmosphere ∝ airmass, 0.5 dB scintillation; highest of 0.128–2.048 Mbps with ≥ 3 dB margin | C | [ASSUMED] | No polarization or pointing loss beyond the pattern; no Doppler | gate-verified (e) |
| Transmit enable | The spacecraft transmits only while its receiver is locked to a ground carrier (5 s acquisition); the modem reports zero free slots otherwise | C | [ASSUMED], ground-initiated downlink, common for licensing | No beacon and no fallback to scheduled transmission. A failed receiver therefore silences the downlink too, and this decides every `rx_fail` outcome (D27) | implemented |
| Frame loss, bit errors | FER = logistic waterfall of margin; failed frames erased or corrupted (CRC catches them) | C | [ASSUMED] | No burst/fade correlation beyond per-tick scintillation | tested |
| Contacts and booking | Ground predicts passes by J2-secular propagation (imperfect orbit knowledge); background demand 25 %, single antenna, 6 h lead time, weather 5 % + station outage 2 % per pass | C | [ASSUMED] | Synthetic statistics, not from a real network. Emergency re-booking not modeled | implemented |
| Ground processing, operator | 2 s processing; lognormal response (median 20 min staffed / 4 h unstaffed, σ 0.8); classical playbook; per-pass clock correlation on 10 s TimeMark events (calibrated 0.10 s latency, stale samples rejected) | C | **[ASSUMED]: no public dataset** | Single operator, no misdiagnosis | implemented |
| Time-tagged commands | Absolute-time sequences built on the ground, uplinked via FileUplink, run by CmdSequencer | F+C | | Executed against the on-board clock, so clock error becomes timing error (intended) | tested (format matches `fprime-seqgen`) |

## Known gaps (not modeled)
- **Flight software defect, known and not fixed:** the attitude estimator has no gate on star tracker corrections, so a large correction after a long gap is learned into the gyro-bias estimate. It caused safe-mode spin on seed 9026 of the final campaign (`docs/FINAL_RESULTS.md`). Shared by baseline and FDIR.
- Flexible structures, wheel jitter, slosh.
- Total-dose degradation of cells and electronics; latch-up.
- Space-weather variability (drag, magnetic storms).
- Doppler, ranging, multipath, ground antenna slew limits.
- Payload pointing requirements: "science" is daylight imaging time and data volume.
- Cislunar configuration: needs thrusters and propellant for momentum management (ARCHITECTURE §10). Not implemented; the schema refuses it.
