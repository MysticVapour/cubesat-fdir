# Environment audit — 2026-11-29

Every result below comes from a command run on this machine today.

## Host
| Item | Result |
|---|---|
| OS / CPU | macOS 27.0.1, Apple Silicon (arm64), 11 cores, 18 GB RAM |
| Disk | **45 GB free (90% full)**. Fine for Phase 0. Large Monte Carlo Parquet output and Docker images will need watching |
| Python | 3.11, 3.12, 3.13 (Homebrew). Project venv uses **3.12** |
| Tooling | `uv` 0.9.13, git 2.54, Apple clang 21. No system cmake/swig, none needed for Basilisk wheels |
| Docker | Docker.app 25.0.2 installed, **daemon not running** |

## Network
| Endpoint | Result |
|---|---|
| PyPI | reachable (HTTP 200) |
| GitHub API | reachable |
| CelesTrak (TLEs) | reachable. Realism gate (a) can use a live public TLE |
| NAIF (JPL SPICE kernels) | reachable. Basilisk downloaded `de430.bsp` and other kernels to `~/Library/Caches/bsk_support_data` on first run |

## Basilisk ("bsk")
- `bsk 2.12.2` installed from a **prebuilt arm64 wheel** (74.7 MB), no compiling needed. Also installed: skyfield 1.55, numpy 2.4.6, pandas, pyarrow, pytest, pyyaml.
- **Smoke test:** 10 kg spacecraft, 550 km sun-synchronous orbit (SSO), Earth + Sun gravity via SPICE ephemerides, eclipse model, 10 Hz integration, random initial tumble.
  - One orbit (5700 s) ran in **1.16 s of wall-clock time**. That is about 4900x real time, so Monte Carlo runs are cheap at this fidelity.
  - Eclipse fraction 0.275 for this one epoch and orbit plane. This is a sanity check only, not gate evidence. Eclipse fraction depends on beta angle (the angle between the orbit plane and the Sun direction).
  - **Determinism:** two runs with the same seed gave identical SHA-256 hashes of position and attitude; a different seed gave a different hash.

### Models Basilisk already provides (import verified)
Each model was imported successfully. Whether it is good enough for our purposes gets checked in Phase 0.1.

- **Dynamics/environment:** spacecraft hub, reaction wheels (`reactionWheelStateEffector`), gravity gradient, drag (`dragDynamicEffector`, facet drag), atmosphere (exponential, MSIS), magnetic field (WMM, centered dipole), eclipse.
- **Sensors:** IMU/gyro (`imuSensor`), star tracker, coarse sun sensors, magnetometer, `tempMeasurement`.
- **Actuators:** magnetorquers (`MtbEffector`).
- **Power:** `simpleSolarPanel`, `simpleBattery` (has a `batteryFaultInMsg` input), `simplePowerSink`, `simplePowerMonitor`, `ReactionWheelPower`, `antennaPower`.
- **Data/comms:** `simpleStorageUnit`, `partitionedStorageUnit`, `simpleTransmitter`, `spaceToGroundTransmitter`, `groundLocation`, `spacecraftLocation`, `simpleAntenna`, `linkBudget`.
- **Thermal:** only `sensorThermal` and `motorThermal`, which are single-component models.
- **Flight algorithms:** MRP feedback control, RW torque mapping, sun-safe pointing, sunline EKF/UKF, inertial UKF, magnetorquer momentum management (`mtbMomentumManagement`, `torque2Dipole`, `dipoleMapping`), RW null-space, location pointing, low-pass filter.

### Gaps already visible (custom modules needed)
- **Battery:** `SimpleBattery` exposes only capacity and initial charge. It has **no temperature dependence, internal resistance, or capacity fade**, so we need a custom battery model.
- **Thermal:** no spacecraft-level thermal network and no heater model. We need custom thermal nodes and heaters.
- **Flight software framework, CCSDS packets, ground network scheduling, operator model:** none of these exist in Basilisk. All custom.

## Flight software framework: cFS vs F Prime
| | Result |
|---|---|
| F Prime | v4.4.2 (released 2026-11-04). `fprime-bootstrap` created a project fine, but **`fprime-util generate` failed in all 4 native macOS attempts**. Three runs hit a CMake "Maximum recursion depth exceeded" in nested try-compile steps, with both CMake 3.26 (pinned by F Prime) and CMake 3.31. A fourth attempt outside the `/tmp` symlink failed in the same sub-build step. I deleted that log before reading its root cause, so I'm not claiming one. |
| cFS | v7.0.1 (2026-05). Not attempted natively: it targets Linux and its macOS support is unofficial. |
| Linux via Docker | Probably the workable route for either framework, but untested because the Docker daemon is not running. |

**Bottom line:** neither real framework runs natively on this Mac right now. There are two options, and the choice affects the architecture doc:
1. **Start Docker** and retry F Prime (my preference over cFS: Python-friendly tooling, a built-in ground system (GDS), and a cleaner path to Basilisk through a socket or shared-memory bridge). The cost is that every sim run goes through a container and a Python↔C++ boundary, which slows Monte Carlo runs and complicates bit-identical determinism.
2. **A faithful Python reimplementation** of the cFS-style architecture: software bus, rate-group scheduler, event/housekeeping services, stored command sequences, health and safety monitoring, watchdog. It runs inside the Basilisk process, deterministically, and would be clearly labeled a reimplementation. It is less flight-realistic but far easier to make deterministic and fast.

## Update: F Prime in Docker (Linux arm64), same day
Docker daemon started; it was up within about 6 s. Probe image: [docker/fprime-probe/Dockerfile](../docker/fprime-probe/Dockerfile) (Ubuntu 24.04, Python 3.12.3, fprime-bootstrap 1.6.0, bsk 2.12.2). Image size 1.62 GB; it built in 99 s.

| Step | Result |
|---|---|
| `fprime-util generate` | exit 0, 81 s (CMake 3.26, the same version that failed natively on macOS) |
| Framework build (`fprime-util build -j8`) | exit 0, 29 s, 829/829 targets |
| New deployment (`fprime-util new --deployment`) + build | exit 0, 14 s. Produced a 1.9 MB `FsDeploy` flight binary and `FsDeployTopologyDictionary.json` |
| Run the binary for 5 s | Started and was still running when killed at the timeout. It emitted F Prime events: a parameter-file-missing warning (expected, since no parameter file exists yet) and a stack-size clamp notice |
| Basilisk in the same container | `from Basilisk.simulation import spacecraft` OK |

**Conclusion:** F Prime is workable here **inside Linux Docker**, not natively on macOS. Basilisk and F Prime can live in one container.

**Not yet tested:** the F Prime ground system (GDS) connecting to the binary, or any Basilisk↔F Prime data exchange. Both are the first milestone of Phase 0.3.

**Disk:** free space dropped from 45 GB to **36 GB** after starting Docker and building the image (Docker's VM disk grows). Worth keeping an eye on.

## State of the project folder
- `~/Projects/cubesat-fdir/` has a `.venv` (Python 3.12, packages above), this report, and `docker/fprime-probe/`. No git repo yet, no source code, no pinned lockfile yet.
