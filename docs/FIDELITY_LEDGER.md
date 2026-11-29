# Fidelity ledger (first draft)

Status: **draft, 2026-11-29. Nothing below is implemented or validated yet.**

**What this file is:** every physical or operational effect the testbed models, how it is modeled, where its parameters come from, and what is knowingly left out. It is updated at every milestone; gate item (f) is the finished version.

**Columns**
- **Source:** **N** = native Basilisk module, **C** = custom code (ours), **F** = stock F Prime, **N+C** = native plus our extension.
- **Status:** planned → implemented → tested → gate-verified.
- **Params:** "TBD" means not chosen yet. I will not fill these with guessed numbers; each gets a citation (datasheet, paper, or a stated engineering assumption, labeled as such) when implemented.

## Orbit and environment
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Earth gravity incl. J2 | Spherical harmonics (degree/order TBD, ~8) | N | Basilisk-shipped gravity coefficient file (which field model: to verify) | Truncated field; no solid/ocean tides | planned |
| Sun/Moon gravity | Point-mass third body via SPICE | N | JPL DE430 ephemeris (downloaded, see audit) | none material for LEO | planned |
| Atmospheric drag | NRLMSISE-00 density + faceted drag | N | Picone et al. (2002), JGR 107(A12). Solar/geomagnetic indices: fixed or historical, TBD | Drag coefficient is a fixed assumption; density model error is often tens of %; no co-rotating wind detail beyond the model | planned |
| Solar radiation pressure | Faceted SRP with shadow | N | facet optical properties TBD | simple specular/diffuse split | planned |
| Eclipse | Conical shadow incl. penumbra | N | | Spherical Earth; no atmospheric refraction | planned |
| Magnetic field | World Magnetic Model | N | WMM coefficient version shipped with Basilisk (to verify, WMM2025 preferred) | Main field only; no crustal or space-weather disturbance | planned |
| Earth albedo / IR | `earthRadiationModel` | N | to verify inputs/outputs | Likely uniform albedo, not a cloud map | planned |
| Light-time | range / c (LEO), ~1.28 s (lunar) | C | c = 299 792 458 m/s | none | planned |

## Attitude dynamics, actuators, disturbances
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Rigid-body dynamics | Hub + RW state effectors | N | 6U mass/inertia TBD (cite a public 6U configuration) | Rigid body: no flexible panels, no fuel slosh (no fuel in LEO config) | planned |
| Reaction wheels | Torque/speed limits, Coulomb + viscous friction | N | Basilisk preset for a CubeSat wheel (e.g. `BCT_RWP015`, `NanoAvionics_RW0` exist) vs datasheet, TBD | No jitter/imbalance, no bearing temperature effect on friction | planned |
| Gravity-gradient torque | Native effector | N | | | planned |
| Residual magnetic dipole | m × B torque | C | dipole magnitude TBD (engineering assumption, labeled) | Constant dipole; real residuals vary with current draw | planned |
| Magnetorquers | Commanded dipole × B, max dipole, quantization | N+C | max dipole TBD (datasheet) | No hysteresis/core saturation | planned |

## Sensors
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Gyro noise, bias walk, quantization, saturation | `imuSensor` | N+C | ARW/bias instability TBD from a MEMS gyro datasheet | Bias walk as bounded random walk; no temperature-dependent bias | planned |
| Star tracker noise | `starTracker` | N | accuracy TBD (CubeSat tracker datasheet) | | planned |
| Star tracker Sun/Earth/Moon exclusion, slew-rate limit, reacquisition | Geometric cones + rate threshold + delay | C | angles/rates TBD (datasheet) | Binary valid/invalid; no graceful accuracy degradation near limits; no stray-light model | planned |
| Coarse sun sensors | `coarseSunSensor` + albedo | N+C | | Cosine response | planned |
| Magnetometer | `magnetometer` (noise, bias, scale, saturation, stuck/spike faults) | N+C | TBD datasheet | Corruption while MTQs fire modeled as a gross additive error | planned |
| Sensor update rates, sample-and-hold, timestamps | Device layer | C | per-device rates TBD | Timestamps from device clocks; no bus arbitration delays | planned |
| ADC quantization (power/thermal sensors) | Device layer | C | bits TBD | | planned |

## Power and thermal
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Solar array output | One panel model per facet/wing; cosine law × efficiency × degradation factor | N+C | cell efficiency/area TBD | No cell temperature coefficient unless added; no string-level shadowing | planned |
| Battery | Equivalent circuit (OCV(SOC,T) + R0 + 1 RC), temperature-dependent capacity/resistance, capacity fade | C | Plett, *Battery Management Systems Vol. 1* (2015) for model structure; cell parameters TBD (18650-class datasheet) | Lumped pack; no cell balancing; fade model simplified | planned |
| Bus voltage, loads per mode | Battery terminal voltage; load table per mode | C | load table TBD | Unregulated battery bus; converter efficiency as a constant | planned |
| Thermal | ~5 lumped nodes, radiative/conductive couplings, heaters with thermostat | C | couplings TBD | **Coarse.** Not a validated thermal model; predicts trends, not absolute temperatures within a few °C | planned |

## Flight computer and software
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Flight software framework | F Prime v4.4 in Linux container | F | | Runs on a desktop CPU, not flight hardware | planned |
| Scheduling | Sim-driven tick, single-threaded rate groups | F+C | 10 Hz / 1 Hz / 0.1 Hz | No real-time preemption or interrupt latency | planned |
| CPU and memory budgets | Measured per component, scaled to a reference OBC | C | scale factor TBD | **Crude proxy.** Desktop→flight CPU scaling is not exact | planned |
| OBC reset | FSW process kill/restart; NV state persists | C | | Boot time is a modeled delay | planned |
| SEU | Targeted bit flips in registered memory regions | C | | Not a full-memory radiation model; no latch-up | planned |
| Watchdog | Sim-side timer, resets FSW if not petted | C | timeout TBD | | planned |
| On-board clock drift | offset + drift + jitter | C | drift rate TBD (oscillator class) | Linear drift; no temperature dependence | planned |

## Comms and ground
| Effect | Model | Source | Params / reference | Known approximations and gaps | Status |
|---|---|---|---|---|---|
| Packets and frames | CCSDS Space Packet + TM/TC transfer frames, CRC | F+C | CCSDS 133.0-B (Space Packet), 132.0-B (TM SDL), 232.0-B (TC SDL) | No channel coding (e.g. LDPC/Reed-Solomon) modeled bit-exact; coding gain folded into error-rate curve | planned |
| Link budget / data rate vs elevation | Free-space loss → Eb/N0 → rate step | C (maybe N `linkBudget`) | antenna/TX TBD | No atmospheric/rain loss beyond a margin term; no pointing loss detail | planned |
| Frame loss, bit errors | Error rate from Eb/N0 + random burst outages | C | | Independent errors (no burst model initially) | planned |
| Ground stations and contacts | Geometry from truth orbit, ~10° mask | C | real station coordinates TBD | Flat horizon mask (no terrain) | planned |
| Station booking, conflicts, weather | Random background load, lead time, outage probability | C | assumptions, labeled | Synthetic, not from a real network's statistics | planned |
| Operator response | Response-time distribution with staffing shifts, bounded by contacts | C | **engineering assumption**: no good public dataset exists that I know of | Single operator policy; no ground-side diagnosis errors | planned |
| Uplink validation | Sequence counters, CRC, format checks, time-tagged commands | F+C | | No cryptographic authentication | planned |

## Known gaps (not modeled at all, initially)
- Flexible structures, panel vibration, wheel jitter.
- Radiation dose effects beyond SEUs (degradation of cells and electronics over mission life).
- Space weather variability in drag and the magnetic field.
- Multipath, Doppler tracking/ranging, ground antenna slew limits.
- Payload-specific behavior (the "science" is an abstract data generator and pointing requirement).
- Cislunar configuration: thrusters and propellant are needed for momentum management there (see ARCHITECTURE §10).
