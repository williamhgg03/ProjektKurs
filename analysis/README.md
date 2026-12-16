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
| `still_summary.csv`, `drive_summary.csv`, `turn_summary.csv` | the numbers behind the report's tables, without the runs in `excludeIds` |
| `comparison_summary.csv` | the same tests with the earlier LQR limits (`data_old_limits/`) |
| `still_position`, `drive_examples`, `drive_deadreckoning`, `turns`, `turn_tof` | the report's figures; copy the PDFs to `report/figures/` |
| `run_<id>_<kind>.pdf/.png` | one run: position, pitch, speed, motor duty, heading |
| `stand_still_position.*` | ToF position over time, one panel per stand-still run, same scale |
| `stand_still_metrics.*` | bars: pitch std, position std, drift, estimate error |
| `stand_still_spectrum.*` | amplitude spectrum of the position; shows slow sways |
| `stand_still_pitch.*` | distribution of pitch minus target |

The PDFs are vector graphics for the LaTeX report.

## How the ToF is used as ground truth

`tof_x_m` is the distance to the wall behind the robot, so it grows by dx when the
robot moves dx forwards. `load_run.m` shifts the ToF so it starts on the Kalman
estimate. From there:

- the ToF position is the robot's real position, whether or not the controller
  used the ToF (`use_tof`);
- the ToF position minus the Kalman estimate is the estimator's error.

This holds only while the ToF keeps seeing the same wall. In a turn the beam sweeps
over other surfaces, and the distance changes without the robot having moved.
`tof_accel_check.m` finds this by comparing the ToF with the accelerometer:
`tof_accel_max_mm` was at most 26 mm in the straight runs near a wall and 50 to
130 mm in the turns with the ToF on.

## Files

- `evaluate_tests.m`: the script to run (its settings are at the top)
- `load_run.m`: reads one run CSV
- `run_metrics.m`: computes the metrics
- `tof_accel_check.m`: compares the ToF with the accelerometer
- `plot_run.m`, `plot_comparison.m`: the figures of single runs and stand-still runs
- `plot_drive_examples.m`, `plot_deadreckoning.m`, `plot_still_sway.m`,
  `plot_turns.m`, `plot_turn_tof.m`: the figures of drives and turns
- `position_spectrum.m`, `plot_colors.m`, `save_figure.m`: helpers
