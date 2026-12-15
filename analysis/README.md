# Test-run analysis (MATLAB)

Metrics and figures for the runs that the server's test runner saves
(drive, turn and stand still).

## Use

1. Put the runs' CSVs in `data/`. These are the `run_<id>_<kind>.csv` files from
   "samples CSV" on the website, or from the server's `segway_tests/` folder. You
   can also set `dataDir` in `evaluate_tests.m` to that folder.
2. Optionally, add a line to `data/notes.csv` for each run:
   - `note`: what was different on the robot, e.g. `deadband 0.045`. It is shown
     in the figure titles.
   - `commanded`: the commanded distance (m) or angle (°) of a drive or turn. It
     is needed only when the server's `results.jsonl` is not in the data folder.
3. Run `evaluate_tests` in MATLAB, or from a shell:
   `matlab -batch "run('evaluate_tests.m')"`.

The script prints one table per test kind and writes everything to `figures/`:

| File | Content |
|---|---|
| `summary.csv` | every metric of every run (definitions in `run_metrics.m`) |
| `run_<id>_<kind>.pdf/.png` | one run: position, pitch, speed, motor duty, heading |
| `stand_still_position.*` | ToF position over time, one panel per stand-still run, same scale |
| `stand_still_metrics.*` | bars: pitch std, position std, drift, estimate error |
| `stand_still_spectrum.*` | amplitude spectrum of the position; shows slow sways |
| `stand_still_pitch.*` | distribution of pitch minus target |

The PDFs are vector graphics for the LaTeX report.

## How the ToF is used as ground truth

`tof_x_m` is the distance to the wall, so it changes by +dx or −dx when the robot
moves dx, depending on which way the sensor faces. `load_run.m` takes the sign from
the data and shifts the ToF so it starts on the Kalman estimate. From there:

- the ToF position is the robot's real position, whether or not the controller
  used the ToF (`use_tof`);
- the ToF position minus the Kalman estimate is the estimator's error.

This holds only while the ToF sees the wall. In a drive or turn that points it
elsewhere, the ToF metrics are missing or unreliable (check `tof_valid_pct`).

## Files

- `evaluate_tests.m`: the script to run (its settings are at the top)
- `load_run.m`: reads one run CSV
- `run_metrics.m`: computes the metrics
- `plot_run.m`, `plot_comparison.m`: the figures
- `position_spectrum.m`, `plot_colors.m`, `save_figure.m`: helpers
