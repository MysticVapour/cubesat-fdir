# Phase 2: FDIR design

FDIR = fault detection, isolation (working out *which* part is broken) and recovery. This document describes what the
Phase 2 system does, what it is allowed to do, and where it is weak. Results on unseen scenarios are in
`docs/PHASE2_RESULTS.md`; rules for that comparison are in
`docs/EVALUATION.md`, amendment A2.

> **Known defect, found 2026-12-13: these results were flown with almost no wheel friction.** The simulator silently dropped the dry
> (Coulomb) bearing friction that the fidelity ledger documents, so wheels had about one sixth of the intended drag at 1000 rpm.
> With the documented friction, 2 h bench runs show the FDIR falsely declaring a healthy wheel faulty within a minute of boot, and then being
> unable to handle a real wheel failure. The numbers are what was measured, but they do **not** hold for the documented vehicle.
> See `docs/EVALUATION.md`, erratum E1.

## Approach
**Analytic redundancy with fixed thresholds.** A CubeSat has few spare parts, but its sensors and actuators are tied
together by physics. If the wheels speed up, the body must turn the other way; if the gyro disagrees, one of them is wrong.
Each check predicts one measurement from others and compares. There is no learned model: the brief asks for one only if it
beats the transparent method, and the transparent method has not yet been shown to leave a gap that learning would fill.

The code has two parts, both inside the flight software process, so the information boundary is the same as for the
baseline (device frames in, commands out; checked by the replay test with FDIR on and off):
- `fsw/Components/Adcs/AdcsFdi.cpp`, 10 Hz: sensor and wheel checks, substitute estimates, three-wheel control.
- `fsw/Components/Fdir/Fdir.cpp`, 1 Hz: the supervisor. Declares faults, decides what is permitted, handles mode changes.

## Checks
| Component | Evidence | Threshold |
|---|---|---|
| Any stuck sensor | Output bit-identical from frame to frame (real noise always moves it) | gyro 1 s, star tracker 0.4 s, magnetometer 5 s |
| Gyro, sudden bias | Total angular momentum (body + wheels) cannot jump | 0.05 °/s |
| Star tracker | Fix disagrees with the propagated attitude; after 5 s the magnetometer and an on-board Earth field model decide who is right | 0.5° + 3 × own uncertainty |
| Magnetometer | Compared with the field model (needs position and attitude) | 2.5 µT for 5 s |
| Sun sensor heads | Reading below 30 % of what the Sun direction implies | 30 s |
| Wheels | Motor torque put in, minus speed gained = friction; also the wheel's own status flag | drag > 5×10⁻⁷ N·m·s/rad in two 20 s windows |
| Solar array | Measured power against Sun geometry, battery below 97 % | < 85 % of expected for 60 s |
| Heater, transmitter | Commanded switch state differs from the read-back | 10 s |
| Memory | Gains, power settings and limits compared with golden copies every second | any difference: restored |
| Computer reset | Non-volatile record shows the vehicle was already commissioned | at boot |

## Responses
- **Gyro lost:** fly on a rate computed from wheel reactions and magnetorquer torque, corrected by the star tracker, or by
  the magnetometer if the tracker is also out. A residual magnetic dipole is learned while everything is healthy.
- **Star tracker lost:** gyro plus slow magnetometer correction.
- **One wheel lost:** exact three-wheel torque solution.
- **Low or cold battery:** a planned trip to SAFE at 36 % charge or −2.5 °C, before the baseline limit trips, then back to
  operations once charge (70 %) or temperature (12 °C) has recovered.
- **Reboot or limit trip:** resume operations without waiting for the ground, if attitude, energy, temperature and limits
  are all good.

## Authority limits
| Limit | Value |
|---|---|
| Mode changes | Only operations → SAFE and SAFE → NOMINAL |
| Commissioning | Never enters operations before the ground has done so once |
| Ground SAFE | Never overridden |
| Wheels | At most one excluded |
| Baseline limits it may silence | Only wheel status and gyro validity, and only while actively compensating |
| Failed compensation | Pointing worse than 10° for 590 s re-arms those limits |
| Autonomous resumes | 12 per 12 h; wait doubles from 5 to 80 min after each limit trip |
| Supervisor dies or is disabled | Permissions lapse within 5 s; the vehicle is then the baseline |

With the FDIR flag off, 3 of 3 compared runs reproduced the stored baseline truth hashes exactly.

## Development results and their status
The FDIR flew the 210 development scenarios (base seed 1000): `results/phase1_fdir_dev/COMPARE_DEV.md`. These scenarios were
studied while designing the system, so **those numbers are optimistic and are not the headline claim**. No flight code was
changed after that campaign; the same binary flies the held-out set.

What the development campaign showed beyond the averages:
- **It lost one mission the baseline kept** (s1010_multi1: degraded transmitter, stuck-off heater, failed sun sensor head).
  The transmitter lost about 15 dB. The baseline was sitting in SAFE, whose Sun-pointing attitude happened to aim the antenna
  about 9 dB better at the last two low passes. The FDIR had resumed nadir pointing and no frame got through. The
  spacecraft has no evidence that the ground cannot hear it. Not tuned around: a change for one lucky geometry would be overfitting.
- **Protective SAFE trips cost science when the run ends soon after.** In seven faulted runs the FDIR collected 0.2 to 0.8 h less
  science than the baseline, mostly because it stopped at 36 % charge instead of running on.
- **A stuck-off heater is managed, not fixed.** The vehicle cycles between operations and SAFE to stay warm.

## Known weaknesses
- **The on-board model is too good.** Inertia (to three digits), wheel inertia and geometry, and array power match the
  simulator's values. A real vehicle knows them to a few percent. This flatters the momentum-balance checks and the substitute rate. Phase 3 must vary it.
  *(Later: version 2 was judged against a vehicle with after-calibration errors, model error level 1. Larger errors were not tested.)*
- **The charge estimate assumes a healthy battery.** After a capacity loss it reads high, so the protective safe mode starts too late. This
  lost one held-out mission (s5017_multi0). Adding bus voltage to the trigger is the obvious fix.
- **Thresholds were set against the same fault models used for evaluation.** New seeds test new timings and severities, not
  new kinds of failure.
- **Bit-identical tests need noisy sensors.** A real device with a coarse output could legitimately repeat.
- **The solar check uses a convenient simulator signal:** the power the array *could* deliver. It is only evaluated below 97 %
  charge, but a real converter may back off earlier.
- **Cannot help:** a dead receiver (no spare, and no transmission without uplink lock). **Not declared:** weak transmitter,
  battery capacity loss, failed battery cell, bad uplink (rejected by existing checks).
- **Computing cost** is small (about 1 to 2 µs per tick on a desktop CPU), but has not been measured on a flight computer.
