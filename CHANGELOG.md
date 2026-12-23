# Changelog

## 0.5.0 (December 2026)

### Added
- `vse.heading`: sideslip from the GNSS course and a heading that the tyre model calibrates only where it is reliable
- [Fourth protocol](docs/PROTOCOL_V4.md), benchmark with ablations, seven tests

### Result
- Recorded drives with GNSS: Ferrari 0.27°, limit 0.30° met. Corvette at Laguna Seca **0.50°, missed**. The error is lower than before in 7 of 8 drives, but a spin threw the heading off in one
- A check for spins was added afterwards. It gives 0.33° there, which is still above the limit and does not count as a test
- Without GNSS nothing changed: 0.58°, missed

## 0.4.0 (December 2026)

### Added
- Third protocol with a freeze file, new simulation seeds and six more recorded drives
- Less weight for the lateral acceleration when GNSS is used
- Report of the error with the offset of the reference removed

### Result
- Simulation: 11 of 11 criteria met. Recorded drives: 0.58° without and 0.39° with GNSS, limit 0.30° missed again. The coverage is missed too, 0.62 and 0.74 instead of 0.75

## 0.3.0 (December 2026)

### Added
- Option `consider` of the EKF: mass, centre of gravity and tyre stiffness count as uncertain without being estimated
- Second protocol with a freeze file, new seeds, one more simulated case and a criterion for the width of the intervals
- Recorded drives of a second car (Ferrari 250 LM) and of a second track (Laguna Seca), with checksums
- Continuous wheel speed signals in the reader for the recorded drives

### Result
- The missed criterion of version 0.2 (coverage with wrong vehicle data) is met: 0.95 instead of 0.77 on the same new seeds
- The limit of 0.30° on recorded drives is missed on both new recordings: 0.53° and 0.50° without GNSS
- With correct vehicle data the error grows from 0.15° to 0.22°

## 0.2.1 (December 2026)

### Security
- Python 3.11 is now the oldest supported version. Python 3.10 reached its end of life, and the last Pillow release for it has known vulnerabilities. The other pinned versions are unchanged.
- Code scanning with CodeQL and monthly dependency updates

## 0.2.0 (December 2026)

### Added
- Independent truth: two-track model with combined slip, load transfer and tyre relaxation, 12 regimes, held-out seeds
- Replay of recorded drives (Revs Vehicle Dynamics Database) with download script, checksums and a small test fixture
- Protocol with fixed splits, hypotheses and thresholds, held-out results and figures
- Event-based replay with one time base per sensor, late samples and lost samples
- Innovation gate, axle friction factors, NEES and coverage over an ensemble, effective number of samples
- Lock file, type check, format check, coverage limit, comparison of the original results and dependency audit in CI

### Changed
- `ruff format` applied to all files. Defaults of the original filters are unchanged, and `docs/figures/results.json` is reproduced exactly.

### Known differences, kept for reproducibility
- The original simulation subtracts the gravity part of body roll from the lateral acceleration. A real sensor adds it. The new sensor model does.
- The original filter treats the longitudinal acceleration as a pure drive force. `ax_is_accelerometer=True` is the correct form for a real sensor.

## 0.1.0 (December 2026)

- EKF and UKF for sideslip, yaw rate, friction and gyro bias on a simulated Formula Student car
