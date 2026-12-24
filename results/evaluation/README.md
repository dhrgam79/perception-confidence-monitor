# Ground-truth evaluation results (milestone 8)

Written by `tools/run_evaluation.sh`; do not edit by hand. `test_evaluation_reproduces`
reruns it in CI and fails unless every file here and in `results/figures/` comes out
byte for byte. How the numbers are defined and what they show: `docs/DECISIONS.md` 49-57.

Two sources:

- **Held-out step streams** (`config/evaluation.yaml`): 100 random orders of the 375
  held-out images per condition, 150 frames clean, then 225 under the condition. No
  image in them set a threshold. `evaluation/clean` as the condition is the control.
- **Ramps** (`config/scenarios/`): `noise_ramp`, `fog_ramp` and `clean_control` (their
  700 images, all clean). Their clean frames include calibration images, so their false
  alarms are not a held-out result.

Ground truth is over the monitor's own trailing window of 30 frames, kept detections
only (calibrated score >= 0.3), crowd-ignored detections left out of precision.
"Clean" columns are the same window on the same images, clean; a drop is
`1 - value / clean value`.

| File | One row per | Holds |
|---|---|---|
| `monitor_metrics.csv` | variant x condition (step streams) | clean false-alarm rate before the step; streams already alarmed at the step; detections within the 225 frames, median and 90th-percentile delay in frames (empty when it falls on a miss); the same for UNSAFE; steady-state alarm and UNSAFE rates and alarm onsets |
| `gt_tracking.csv` | condition (step streams, baseline) | mean windowed precision and recall, the clean reference, the drops, and the share of frames in each state |
| `gt_alarm_by_drop.csv` | corruption x measure x drop bin | how often the monitor is alarmed when precision or recall has dropped by that much (clean control frames included in each corruption's pool) |
| `gt_correlation.csv` | corruption | Spearman correlation of the state (NOMINAL 0, DEGRADED 1, UNSAFE 2) with precision, recall and their drops |
| `ramps.csv` | scenario x segment | state shares over the segment's steady frames, frames to the first alarm and first UNSAFE, precision and recall with their clean reference |
| `ramp_frames/<scenario>.csv` | ramp step | signals, state, windowed ground truth and the `clean_control` signals at that step; the input of `tools/plot_scenarios.py` |

Steady frames are those whose whole window lies after the step (or inside the
segment). Rates are shares of those frames.

To regenerate (about 20 seconds), from the repository root after `colcon build`:

```bash
tools/run_evaluation.sh build/confidence_monitor results /tmp/pcm_evaluation
```
