# Controller benchmark results (2026-12-09)

DWB, RPP and MPPI on the same route (scenario `free`, goal x=-4.23, y=2.15),
3 successful runs each, all at max_vel 0.20 m/s with the same goal checker
(10 cm / 0.25 rad).

| Controller | Runs used |
|---|---|
| RPP | 6, 7, 10 |
| DWB | 12, 13, 14 |
| MPPI | 15, 18, 20 |

- `final_comparison/`: the 9 runs (`runs.csv`, `paths/`) and the output of
  `scripts/plot_nav_metrics.py`: `summary.md`/`summary.csv`, `metrics.png`
  (mean ± std, runs as dots) and `paths_free.png` (walked paths).
- `averages/controller_averages.csv`: one row per controller with mean and
  std of every metric; `<controller>_free_runs.csv` holds the raw rows.
