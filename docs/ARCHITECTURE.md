# Architecture

```mermaid
flowchart LR
  T[twotrack.py, scenarios.py<br>independent truth and sensors] --> L[SensorLog<br>one time base per sensor]
  R[datasets/revs.py<br>recorded drives] --> L
  O[simulate.py<br>original single-track simulation] --> F
  L --> P[replay.py<br>events in arrival order, rollback] --> F[filters.py<br>EKF / UKF on model.py]
  F --> C[consistency.py<br>errors, NEES, NIS, coverage]
  T -. truth .-> C
  R -. GNSS/INS reference .-> C
```

| Part | Task | Knows the truth |
|---|---|---|
| `model.py`, `filters.py` | single-track model with a tyre curve, EKF and UKF | no |
| `twotrack.py`, `scenarios.py` | truth with another model structure, driver, sensor errors | yes |
| `simulate.py`, `run.py` | original test programme, unchanged | yes |
| `datasets/revs.py` | reads a recording; sensors and reference are returned separately | gives the reference |
| `replay.py` | feeds samples to a filter in the order in which they arrive | no |
| `consistency.py` | errors and statistics | yes |

- **The truth is not shared with the estimator.** `twotrack.py` imports only the gravity constant from `model.py`.
- **Asynchronous samples.** Every stream has measurement times and arrival times. A sample that arrives up to 0.5 s late is inserted at its
  measurement time: the filter goes back to the state before it and repeats the later updates. Older samples are dropped and counted.
- **Outliers.** With `gate` set, an update whose NIS exceeds the chi-square quantile is refused. After `gate_reset` refusals in a row the next one is
  accepted, so a wrong state can recover.
- **Invalid values.** Non-finite samples are skipped. Wrong shapes, times that run backwards and unreadable files raise an error. `healthy()` reports a state or covariance that is not usable.
