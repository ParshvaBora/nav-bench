
**dynamic world** (4 walking people)

| Controller | Runs | Success (95% CI) | Median time to goal | Path / straight line | Median min clearance | Runs within 3 cm | Median closest pass to a person | Runs touching a person | RMS ang. accel | Controller CPU |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| DWB | 30 | **93%** (79–98) | 26.8 s | 1.12 | 0.17 m | 0% | 0.31 m | 0% | 2.28 rad/s² | 24% |
| RPP | 30 | **93%** (79–98) | 27.8 s | 1.09 | 0.26 m | 0% | 0.31 m | 0% | 1.74 rad/s² | 13% |
| MPPI | 30 | **93%** (79–98) | 29.1 s | 1.10 | 0.22 m | 0% | 0.30 m | 0% | 0.60 rad/s² | 28% |
| Arc Pursuit (ours, C++) | 30 | **100%** (89–100) | 33.4 s | 1.09 | 0.24 m | 0% | 0.28 m | 0% | 0.90 rad/s² | 13% |

**static world** (shelves only)

| Controller | Runs | Success (95% CI) | Median time to goal | Path / straight line | Median min clearance | Runs within 3 cm | RMS ang. accel | Controller CPU |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| DWB | 30 | **93%** (79–98) | 26.0 s | 1.09 | 0.38 m | 0% | 1.54 rad/s² | 23% |
| RPP | 30 | **97%** (83–99) | 26.3 s | 1.08 | 0.48 m | 0% | 1.56 rad/s² | 12% |
| MPPI | 30 | **100%** (89–100) | 29.0 s | 1.08 | 0.46 m | 0% | 0.51 rad/s² | 26% |
| Arc Pursuit (ours, C++) | 30 | **100%** (89–100) | 27.8 s | 1.07 | 0.47 m | 0% | 0.79 rad/s² | 13% |
