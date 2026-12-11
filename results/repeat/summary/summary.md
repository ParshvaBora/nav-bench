
**dynamic world** (4 walking people)

| Controller | Runs | Success (95% CI) | Median time to goal | Path / straight line | Median min clearance | Runs within 3 cm | Median closest pass to a person | Runs touching a person | RMS ang. accel | Controller CPU |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| DWB | 30 | **97%** (83–99) | 28.2 s | 1.12 | 0.11 m | 7% | 0.30 m | 0% | 2.17 rad/s² | 38% |
| RPP | 30 | **100%** (89–100) | 29.7 s | 1.12 | 0.22 m | 0% | 0.30 m | 0% | 1.84 rad/s² | 13% |
| MPPI | 30 | **100%** (89–100) | 30.2 s | 1.12 | 0.27 m | 0% | 0.31 m | 0% | 0.62 rad/s² | 28% |
| Arc Pursuit (ours, C++) | 30 | **97%** (83–99) | 30.7 s | 1.10 | 0.26 m | 0% | 0.28 m | 0% | 0.89 rad/s² | 13% |

**static world** (shelves only)

| Controller | Runs | Success (95% CI) | Median time to goal | Path / straight line | Median min clearance | Runs within 3 cm | RMS ang. accel | Controller CPU |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| DWB | 30 | **100%** (89–100) | 27.7 s | 1.08 | 0.31 m | 0% | 1.57 rad/s² | 25% |
| RPP | 30 | **100%** (89–100) | 26.0 s | 1.07 | 0.47 m | 0% | 1.49 rad/s² | 14% |
| MPPI | 30 | **97%** (83–99) | 28.4 s | 1.07 | 0.47 m | 0% | 0.52 rad/s² | 32% |
| Arc Pursuit (ours, C++) | 30 | **100%** (89–100) | 26.8 s | 1.06 | 0.46 m | 0% | 0.75 rad/s² | 14% |
