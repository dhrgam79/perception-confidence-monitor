# Threshold calibration results (milestone 7)

Written by `calibrate_baseline` together with `src/confidence_monitor/config/baseline.yaml`.
Do not edit by hand; `test_baseline_replay_data` checks them against the replay data.
How the thresholds are chosen, and what the numbers mean: `docs/DECISIONS.md` 39-48.

| File | One row per | Columns |
|---|---|---|
| `split.csv` | evaluation clean image | `frame_index`, `image_id`, `half` (`calibration` or `held_out`) |
| `operating_curve.csv` | variant x operating point x held-out condition | the variant's window and alarm sides, calibration pool size, `target_not_nominal`, the chosen tail counts, the cross-validated estimate (`cv_not_nominal`, `cv_unsafe`), then `condition`, `severity`, `frames` and the measured `not_nominal_rate` and `unsafe_rate` |
| `thresholds/<variant>.yaml` | variant | the variant's bounds at the baseline target, in the format of `config/baseline.yaml` (milestone 8, DECISIONS 49); read by `run_step_streams` for the delay comparison, never by the monitor |
| `signal_separation.csv` | held-out condition x signal | mean window value, and `auc_lower` / `auc_higher`: the chance that a window under the condition is below / above a clean window of the same images (W = 30, no thresholds) |

All rates are shares of frames after warm-up, over 100 random orders of the 375
held-out images; a variant/target pair is missing from the curve when no tail count
meets that target.

To regenerate (about two minutes), from the repository root after `colcon build`:

```bash
./build/confidence_monitor/calibrate_baseline \
  --params src/confidence_monitor/config/monitor.yaml \
  --calibration src/confidence_monitor/config/calibration.yaml \
  --replay-dir data/replay \
  --baseline-out src/confidence_monitor/config/baseline.yaml \
  --results-dir results/calibration
```
